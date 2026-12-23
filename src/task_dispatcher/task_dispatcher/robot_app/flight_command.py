#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""飞控命令封装。

- /fmu/in/vehicle_command 发布（DO_SET_MODE / NAV_LAND / ARM_DISARM）
- /stop_planning 发布（ego_planner 控制入口：停轨迹并清目标点，交回飞控控制权）
- /goal_pose_3d 发布（航点目标点）
"""

import logging
import math

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleCommand
from std_msgs.msg import Empty

logger = logging.getLogger('robot_app_service.flight_command')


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
        """切换 PX4 定点飞行模式（与 uav_action_manager 参数一致）。"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 9.0)
        logger.info('已切换定点飞行模式（Position）')

    def land_native(self):
        """下发 PX4 原生降落（迫降语义，落地后由 comms 自动上锁）。"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        logger.info('已下发 PX4 原生 LAND')

    def disarm(self):
        """上锁命令。"""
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