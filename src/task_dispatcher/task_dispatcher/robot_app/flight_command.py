#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""飞控命令封装（对齐 task_dispatcher uav_action_manager）。

- 飞控命令（POSITION / LAND / DISARM）只经 comms 服务 /rkdrone/cmd 下发，
  不直发 PX4 /fmu/in/vehicle_command，不加任何额外控制
- /stop_planning 发布（ego_planner 控制入口：停轨迹并清目标点，交回飞控控制权）
- /goal_pose_3d 发布（航点目标点）
"""

import logging
import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from rkdrone_msgs.srv import RKDroneCmd
from std_msgs.msg import Empty, Float32

logger = logging.getLogger('robot_app_service.flight_command')

_CMD_CLIENT_ATTR = '_robot_app_rkdrone_cmd_client'


def call_rkdrone_cmd(node, command: str, timeout: float = 4.0,
                     wait_timeout: float = 3.0):
    """请求 comms /rkdrone/cmd 执行飞控命令，返回 (是否受理, 说明)。

    与 task_dispatcher uav_command_sender 一致：POSITION/LAND/DISARM 等命令
    统一经 comms 下发，复用其 SZD 慢降让位、offboard 状态机与落地监护上锁逻辑。
    """
    client = getattr(node, _CMD_CLIENT_ATTR, None)
    if client is None:
        try:
            client = node.create_client(RKDroneCmd, '/rkdrone/cmd')
        except Exception as exc:
            return False, f'创建 RKDroneCmd 客户端失败: {exc}'
        setattr(node, _CMD_CLIENT_ATTR, client)
    try:
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=wait_timeout):
            return False, 'RKDroneCmd 服务不可用'
        request = RKDroneCmd.Request()
        request.command = command
        future = client.call_async(request)
        deadline = time.monotonic() + max(0.1, float(timeout))
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            return False, f'RKDroneCmd {command} 响应超时'
        response = future.result()
    except Exception as exc:
        return False, f'RKDroneCmd {command} 调用异常: {exc}'
    if response is None:
        return False, f'RKDroneCmd {command} 无响应'
    if not response.success:
        return False, f'comms 拒绝命令 {command}'
    return True, f'comms 已受理 {command}'


def yaw_to_quaternion(yaw: float):
    """偏航角 -> 四元数 (x, y, z, w)，避免依赖 tf_transformations。"""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class FlightCommand:
    """飞控（经 comms）与 ego_planner 的底层命令发布器。"""

    def __init__(self, node):
        self.node = node
        # traj_server 收到 /stop_planning 后停止发送轨迹并清掉目标点/SZD 状态；
        # 无新目标点时它持续发送当前位置设定点，即原地悬停。
        self.stop_planning_pub = node.create_publisher(Empty, '/stop_planning', 10)
        self.goal_pose_3d_pub = node.create_publisher(PoseStamped, '/goal_pose_3d', 10)
        # 逐航点调速：与 task_dispatcher perform_action_manager 一致
        # 请求 /goal_vel_max，planner 处理后在 /goal_vel_max_ack 回确认；无 ack 时重发，仍无则乐观继续
        self.speed_pub = node.create_publisher(Float32, '/goal_vel_max', 10)
        self._speed_ack_value = None
        self._speed_ack_event = threading.Event()
        self._speed_adopted = 2.0
        self.speed_ack_sub = node.create_subscription(
            Float32, '/goal_vel_max_ack', self._on_speed_ack, 10)
        logger.info('飞控命令封装初始化完成')

    def _on_speed_ack(self, msg):
        try:
            self._speed_ack_value = float(msg.data)
            self._speed_ack_event.set()
        except Exception:
            pass

    def set_speed(self, speed, retries: int = 3, timeout: float = 0.3) -> float:
        """向 planner 下发巡航速度（m/s），返回生效速度。

        与现网 perform_action_manager 行为对齐：目标与已生效速度差 <= 1e-3 时不重复下发；
        等待 ack 超时后重发，最多 retries 次，仍无 ack 则乐观按目标速度继续（不阻塞任务）。
        """
        try:
            target = float(speed)
        except (TypeError, ValueError):
            return self._speed_adopted
        if not math.isfinite(target) or target <= 0:
            return self._speed_adopted
        if self._speed_adopted is not None and abs(target - self._speed_adopted) <= 1e-3:
            return self._speed_adopted
        for attempt in range(1, max(1, int(retries)) + 1):
            self._speed_ack_value = None
            self._speed_ack_event.clear()
            try:
                msg = Float32()
                msg.data = target
                self.speed_pub.publish(msg)
            except Exception as exc:
                logger.warning(f'发布 /goal_vel_max={target:.3f} 失败: {exc}')
            if self._speed_ack_event.wait(timeout):
                ack_val = self._speed_ack_value
                if ack_val is not None and math.isfinite(ack_val) and ack_val > 0:
                    self._speed_adopted = ack_val
                else:
                    self._speed_adopted = target
                logger.info(f'planner 已确认巡航速度 {self._speed_adopted:.3f} m/s '
                            f'(请求 {target:.3f}, 第{attempt}次)')
                return self._speed_adopted
        self._speed_adopted = target
        logger.warning(f'/goal_vel_max={target:.3f} 等待 ack 超时，按目标速度继续（planner 可能不支持调速）')
        return self._speed_adopted

    # ------------------------------------------------------------ 飞控（comms）
    def engage_position_mode(self):
        """切换 PX4 定点飞行模式：经 comms POSITION（同步其 OFFBOARD 状态机）。"""
        ok, msg = call_rkdrone_cmd(self.node, 'POSITION')
        if ok:
            logger.info('已通过 comms 切换定点飞行模式（Position）')
        else:
            logger.warning(f'comms POSITION 失败：{msg}')

    def land_native(self):
        """请求降落：经 comms LAND（SZD 让位 + offboard 退出 + 落地监护上锁）。"""
        ok, msg = call_rkdrone_cmd(self.node, 'LAND')
        if ok:
            logger.info('已通过 comms 请求 LAND')
        else:
            logger.warning(f'comms LAND 失败：{msg}')

    def disarm(self):
        """上锁命令：经 comms DISARM（处理软上锁闩锁/停规划）。"""
        ok, msg = call_rkdrone_cmd(self.node, 'DISARM')
        if ok:
            logger.info('已通过 comms 请求上锁')
        else:
            logger.warning(f'comms DISARM 失败：{msg}')

    # ------------------------------------------------------------ planner
    def publish_stop_planning(self):
        """通知 traj_server 停止轨迹发送（降落/返航/悬停前必须交回控制权）。"""
        try:
            self.stop_planning_pub.publish(Empty())
            logger.info('已发布 /stop_planning，planner 停止轨迹发送')
        except Exception as e:
            logger.error(f'发布 /stop_planning 失败: {e}')

    # ------------------------------------------------------------ 航点
    def make_goal_pose(self, x: float, y: float, z: float, d: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        qx, qy, qz, qw = yaw_to_quaternion(float(d))
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def publish_goal_3d(self, pose: PoseStamped):
        self.goal_pose_3d_pub.publish(pose)