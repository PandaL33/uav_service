import logging
import json
from px4_msgs.msg import VehicleStatus
from geometry_msgs.msg import PoseStamped
from typing import Optional
from task_dispatcher.ros2_topic_subscriber import Ros2TopicSubscriber
from uav_command_sender import call_rkdrone_cmd
import math
import gpiod
import time
# 配置日志
logger = logging.getLogger('task_dispatcher.uav_action_manager')

class UavActionManager:
    """
    执行动作管理器，负责处理各种巡检任务动作
    """
    
    def __init__(self, node, topic_subscriber):
        """
        初始化执行动作管理器
        
        Args:
            node: ROS2节点实例
            topic_subscriber: ROS2主题订阅器实例
        """
        self.node = node
        self.topic_subscriber: Optional[Ros2TopicSubscriber] = topic_subscriber
        
        self.uav_current_state = "IDLE"
        self.is_landed = False
        self.is_armed = False
        
        self.goal_pose_pub_3d = getattr(self.node, 'goal_pose_pub_3d', None)
        if self.goal_pose_pub_3d is None:
            self.goal_pose_pub_3d = self.node.create_publisher(PoseStamped, "/goal_pose_3d", 10)
        
        self.last_log_time = time.time() 
        self.log_interval = 5.0  # 设置间隔为 5 秒
        
        logger.info('执行动作管理器初始化完成')
    def _call_comms(self, command: str) -> bool:
        """飞控命令统一由 comms 出口执行，本层只请求并记录受理结果。"""
        success, message = call_rkdrone_cmd(self.node, command)
        if success:
            logger.info(message)
        else:
            logger.error(message)
        return success

    def disarm(self):
        """请求 comms 上锁；重试与强制上锁条件由 comms 监护。"""
        return self._call_comms('DISARM')
        
    def exec_land_command(self):
        """处理降落状态"""
        time.sleep(2)
        self.current_state = 'LANDING'
        while self.current_state == 'LANDING':
            # 已停桨（PX4 落地后自动上锁）直接判定着陆完成。
            # 不能只依赖位置阈值：base_link 位于机身中心，落地后 z 不为 0，
            # 起落架高度不同时阈值可能永远不满足，导致停桨后仍原地死循环。
            status = self.topic_subscriber.get_vehicle_status()
            already_disarmed = (status is not None and
                                status.arming_state == VehicleStatus.ARMING_STATE_DISARMED)
            if already_disarmed:
                logger.info('检测到已停桨，判定已着陆')
            elif not self.is_landed:
                self.perform_action_walk_to_origin_pos()
            
            current_time = time.time()
            if current_time - self.last_log_time >= self.log_interval:
                robot_pos = self.topic_subscriber.get_position()
                logger.info(f'执行降落任务，当前点位置: ({robot_pos})')
                self.last_log_time = current_time  # 更新上次打印时间
                    
            # 检查是否已降落到地面
            # 定义原点
            origin = type('obj', (), {'x': 0.0, 'y': 0.0, 'z': 0.0})
            # 判断是否到达原点
            arrived = already_disarmed or self._uav_is_flying_to_point(origin)
            if arrived:
                logger.info('已着陆')
                self.current_state = 'DISARMING'
                time.sleep(1)
                # timeout_count = 0
                last_arming_state = None
                disarm_logged = False
                while self.current_state == 'DISARMING':
                    takeofftime, arming_state = self.topic_subscriber.get_takeoff_time_and_arming_state()
                    # 仅当状态变化时打印，避免 constant 状态刷屏
                    if arming_state != last_arming_state:
                        logger.info(f"arming_state: {arming_state}")
                        last_arming_state = arming_state
                    if arming_state == VehicleStatus.ARMING_STATE_DISARMED:
                        logger.info('无人机已上锁，任务完成')
                        self.current_state = 'IDLE'
                        self.is_landed = False
                        return
                    elif not disarm_logged:
                        # comms 负责降落监护和上锁重试；这里只等待，不再并发直发 DISARM。
                        robot_pos = self.topic_subscriber.get_position()
                        logger.info(f'等待 comms 完成降落和上锁，当前点位置: ({robot_pos})')
                        disarm_logged = True
                    time.sleep(0.2)
                          
            time.sleep(0.5)
            
    def land(self):
        """请求 comms 执行 LAND 及其 SZD/降落监护。"""
        return self._call_comms('LAND')

    def engage_position_mode(self):
        """请求 comms 切换 Position 模式。"""
        return self._call_comms('POSITION')
        
    def _uav_is_flying_to_point(self, target_position):
        """
        判断无人机是否到达目标点。
        
        增强点：
        1. 防御性检查：处理 None、缺失键、非数字类型。
        2. 维度兼容：自动处理 2D/3D 坐标差异。
        3. 异常捕获：防止数学计算错误。
        """
        
        # 1. 获取位置数据
        try:
            robot_pos = self.topic_subscriber.get_position()
            
            # 2. 基础有效性检查
            if robot_pos is None:
                logger.warning("获取无人机位置失败: 返回值为 None")
                return False
            
            # 3. 安全提取坐标 (使用 .get() 防止 KeyError，并转换为 float)
            def safe_get_coord(data, key, default=0.0):
                val = data.get(key, default)
                if val is None or not isinstance(val, (int, float)):
                    raise ValueError(f"坐标 {key} 无效: {val}")
                # 检查 NaN (Not a Number)
                if math.isnan(val) or math.isinf(val):
                    raise ValueError(f"坐标 {key} 为 NaN 或 Inf")
                return float(val)

            try:
                rx = safe_get_coord(robot_pos, 'x')
                ry = safe_get_coord(robot_pos, 'y')
                rz = safe_get_coord(robot_pos, 'z', default=robot_pos.get('z', 0.0)) # 兼容无 Z 轴情况
                
                # 处理目标点 (假设 target_position 是对象，具有 x,y,z 属性)
                # 如果 target_position 可能是字典，也需要做类似处理，这里假设是对象
                tx = float(getattr(target_position, 'x', 0.0))
                ty = float(getattr(target_position, 'y', 0.0))
                tz = float(getattr(target_position, 'z', 0.0))
                
            except (ValueError, TypeError, AttributeError) as e:
                logger.error(f"坐标数据格式错误: {e}")
                return False

            # 4. 计算距离 (使用 hypot 更稳健，或者手动计算)
            # 如果是 2D 巡检 (Z 轴忽略)，可以只算 xy 距离。这里默认 3D。
            dx = rx - tx
            dy = ry - ty
            dz = rz - tz
            
            distance = math.sqrt(dx**2 + dy**2 + dz**2)
            
            # 6. 判断结果
            if distance < 0.2 and rz < 0.2:
                return True
            
            circle_radius = math.sqrt(dx**2 + dy**2)
            if distance is not None and distance < 0.3 and circle_radius < 0.2: 
                logger.info(f"距离小于0.3米 (距离: {distance:.2f})，发送Land命令")
                # self.land()
                self.is_landed = True
                
            return False

        except Exception as e:
            # 捕获所有未预料的异常，防止节点崩溃
            logger.warning(f"判断飞行状态时发生未知错误: {e}")
            return False
    
    def perform_action_walk_to_origin_pos(self):
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.node.get_clock().now().to_msg()
        pose_msg.header.frame_id = "map"
        pose_msg.pose.position.x = 0.0
        pose_msg.pose.position.y = 0.0
        pose_msg.pose.position.z = 0.0
        # 0 角度直接写死
        pose_msg.pose.orientation.x = 0.0
        pose_msg.pose.orientation.y = 0.0
        pose_msg.pose.orientation.z = 0.0
        pose_msg.pose.orientation.w = 1.0
        
        self.goal_pose_pub_3d.publish(pose_msg)
        
        return pose_msg