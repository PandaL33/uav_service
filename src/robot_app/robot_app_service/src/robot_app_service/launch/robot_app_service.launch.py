"""robot_app_service 启动文件。

用法（RK3588 上）：
    ros2 launch robot_app_service robot_app_service.launch.py

同时启动：
- robot_app_service_node：命令接入 / 任务编排（DDS 节点）
- rosbridge_server（rosbridge_websocket）：为遥控器 App 提供 WebSocket JSON 接入，
  默认监听 0.0.0.0:9090，App 通过 ws://<机载IP>:9090 以 rosbridge v2 协议收发
  （协议见 docs/robot_app_uav_service_通信协议.md）
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    log_level = LaunchConfiguration('log_level')
    bridge_port = LaunchConfiguration('bridge_port')

    service_node = Node(
        package='robot_app_service',
        executable='robot_app_service_node',
        name='robot_app_service',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
    )

    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[{
            'port': bridge_port,
            'address': '0.0.0.0',
            # App 每次重连后会重新 advertise/subscribe，无需确保持久连接
            'use_compression': False,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('bridge_port', default_value='9090'),
        service_node,
        rosbridge_node,
        # 主节点退出（启动导入失败 / 运行期崩溃）时必须整体退出：
        # 否则 rosbridge 会继续监听 9090，App 能连上、能订阅，但调用服务只会得到
        # "Service /robot_app/command does not exist"，而 journal 里看不到任何线索。
        # 配合 systemd Restart=always 由整单元重启，故障可见且可自愈。
        RegisterEventHandler(
            OnProcessExit(
                target_action=service_node,
                on_exit=[Shutdown(reason='robot_app_service_node 已退出，整体重启')],
            )
        ),
    ])
