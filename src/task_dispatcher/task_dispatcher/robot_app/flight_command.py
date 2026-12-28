#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""飞控命令封装。

- /fmu/in/vehicle_command 发布（DO_SET_MODE / NAV_LAND / ARM_DISARM）
- /stop_planning 发布（ego_planner 控制入口：停轨迹并清目标点，交回飞控控制权）
- /goal_pose_3d 发布（航点目标点）
"""

import logging
import math
import time

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleCommand
from rkdrone_msgs.srv import RKDroneCmd
from std_msgs.msg import Empty

logger = logging.getLogger('robot_app_service.flight_command')

_CMD_CLIENT_ATTR = '_robot_app_rkdrone_cmd_client'


def call_rkdrone_cmd(node, command: str, timeout: float = 4.0,
                     wait_timeout: float = 3.0):
    """请求 comms /rkdrone/cmd 执行飞控命令，返回 (是否受理, 说明)。

    与原 uav_service 保持一致：POSITION/LAND/DISARM 等命令必须经 comms，
    才能复用其 SZD 慢降让位、offboard 状态机、/stop_planning 与落地监护上锁逻辑，
    避免 App 直发 PX4 指令破坏原有 ego/build 流程。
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
    """PX4 与 ego_planner 的底层命令发布器。"""

    def __init__(self, node):
        self.node = node
        self.vehicle_command_pub = node.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)
        # traj_server 收到 /stop_planning 后停止发送轨迹并清掉目标点/SZD 状态；
        # 无新目标点时它持续发送当前位置设定点，即原地悬停。
        self.stop_planning_pub = node.create_publisher(Empty, '/stop_planning', 10)
        self.goal_pose_3d_pub = node.create_publisher(PoseStamped, '/goal_pose_3d', 10)
        logger.info('飞控命令封装初始化完成')

    # ------------------------------------------------------------ PX4
    def publish_vehicle_command(self, command, param1=0.0, param2=0.0, param7=0.0):
        msg = VehicleCommand()
        msg.param1 = param1
        msg.param2 = param2
        msg.param7 = param7
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.node.get_clock().now().nanoseconds / 1000)  # 微秒
        self.vehicle_command_pub.publish(msg)

    def engage_position_mode(self):
        """切换 PX4 定点飞行模式：优先走 comms POSITION（同步其 OFFBOARD 状态机），
        comms 不可用时回退直发 DO_SET_MODE，保证与原 uav_service 行为一致。"""
        ok, msg = call_rkdrone_cmd(self.node, 'POSITION')
        if ok:
            logger.info('已通过 comms 切换定点飞行模式（Position）')
            return
        logger.warning(f'comms POSITION 失败（{msg}），回退直发 DO_SET_MODE')
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 9.0)
        logger.info('已切换定点飞行模式（Position）')

    def land_native(self):
        """请求降落：优先走 comms LAND（SZD 满降让位 + offboard 退出 + /stop_planning
        + 落地监护自动上锁），comms 不可用时回退直发 PX4 原生 LAND 兜底。"""
        ok, msg = call_rkdrone_cmd(self.node, 'LAND')
        if ok:
            logger.info('已请求 comms LAND（含 SZD 延后与落地监护）')
            return
        logger.warning(f'comms LAND 失败（{msg}），回退直发 PX4 原生 LAND')
        self.publish_stop_planning()
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        logger.info('已下发 PX4 原生 LAND')

    def disarm(self):
        """上锁命令：优先走 comms DISARM（处理软上锁闩锁/停规划），不可用时回退直发。"""
        ok, msg = call_rkdrone_cmd(self.node, 'DISARM')
        if ok:
            logger.info('已通过 comms 请求上锁')
            return
        logger.warning(f'comms DISARM 失败（{msg}），回退直发上锁命令')
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
        logger.info('已发送上锁命令')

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