import os
import socket
import sys

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction

ROSBRIDGE_PORT = 9090


def _port_in_use(port):
    """检测本机 port 是否已被监听（先试连接，再试绑定）。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.settimeout(0.3)
        if s.connect_ex(('127.0.0.1', port)) == 0:
            return True
    finally:
        s.close()
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        # 复用地址：服务刚重启时旧连接可能处于 TIME_WAIT，不代表端口仍被监听
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(('0.0.0.0', port))
        return False
    except OSError:
        return True
    finally:
        s.close()


def _launch_rosbridge_if_free(context):
    """9090 未被占用才启动 rosbridge；已被 web_service 等占用则跳过。"""
    if _port_in_use(ROSBRIDGE_PORT):
        return [LogInfo(msg=f'[task_dispatcher] 端口 {ROSBRIDGE_PORT} 已被占用，跳过 rosbridge_websocket')]
    return [Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{
            'port': ROSBRIDGE_PORT,
            'address': '0.0.0.0',
            'use_compression': False,
        }],
    )]

# ---- 端点参数本地覆盖（凭证不进仓库） ----
# 依次尝试：环境变量 UAV_ENDPOINT_CONFIG 指向的文件 > 仓内 endpoint.local.json（已 gitignore）
#           > install 空间 share/task_dispatcher/endpoint.local.json > ~/.uav_service/endpoint.json
# 读不到则全部回落到下面的占位默认值（`ros2 launch ... mqtt_broker:=x` 仍可逐项覆盖）。
_LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, _LAUNCH_DIR)
from endpoint_config import load_endpoint_overlay  # noqa: E402

OVERLAY = load_endpoint_overlay(_LAUNCH_DIR)


def _default(name, builtin):
    return str(OVERLAY.get(name, builtin))


def generate_launch_description():
    # 声明启动参数并设置默认值，保持与节点文件中的默认值一致
    mqtt_broker = LaunchConfiguration('mqtt_broker')
    mqtt_port = LaunchConfiguration('mqtt_port')
    mqtt_username = LaunchConfiguration('mqtt_username')
    mqtt_password = LaunchConfiguration('mqtt_password')
    mqtt_topic = LaunchConfiguration('mqtt_topic')
    mqtt_response_topic = LaunchConfiguration('mqtt_response_topic')
    mqtt_client_id = LaunchConfiguration('mqtt_client_id')
    robot_sn = LaunchConfiguration('robot_sn')
    server_url = LaunchConfiguration('server_url')

    # 创建task_dispatcher节点
    task_dispatcher_node = Node(
        package='task_dispatcher',
        executable='task_dispatcher_node',
        name='task_dispatcher_node',
        output='screen',
        # 绑定 cpu0~2（与 systemd unit 的 CPUAffinity=0 1 2 保持一致）
        # 注意 prefix 必须是单个字符串，列表拆元素会被 launch 拼成 "taskset-c0,1,2" 导致启动失败。
        prefix=['taskset -c 0,1,2'],  # 绑定CPU核心0、1、2
        parameters=[
            {
                'mqtt_broker': mqtt_broker,
                'mqtt_port': mqtt_port,
                'mqtt_username': mqtt_username,
                'mqtt_password': mqtt_password,
                'mqtt_topic': mqtt_topic,
                'mqtt_response_topic': mqtt_response_topic,
                'mqtt_client_id': mqtt_client_id,
                'robot_sn': robot_sn,
                'server_url': server_url,
            }
        ]
    )
    
    # rosbridge WebSocket：按 9090 端口占用情况决定是否启动。
    # 与 web_service（rkdrone_launch/web_service.py）互斥：两边都会检测端口，
    # 先启动的一方拉起 rosbridge，另一方检测到已占用则跳过，避免双开冲突。
    launch_rosbridge = OpaqueFunction(function=_launch_rosbridge_if_free)

    # 创建启动描述
    return LaunchDescription([
        # 声明启动参数（占位默认；真值放 endpoint.local.json，见文件头注释）
        DeclareLaunchArgument(
            'mqtt_broker',
            default_value=_default('mqtt_broker', 'test'),
            description='MQTT代理服务器地址'
        ),
        DeclareLaunchArgument(
            'mqtt_port',
            default_value=_default('mqtt_port', '10883'),
            description='MQTT代理服务器端口'
        ),
        DeclareLaunchArgument(
            'mqtt_username',
            default_value=_default('mqtt_username', 'ropeok'),
            description='MQTT用户名'
        ),
        DeclareLaunchArgument(
            'mqtt_password',
            default_value=_default('mqtt_password', 'test'),
            description='MQTT密码'
        ),
        DeclareLaunchArgument(
            'mqtt_topic',
            default_value=_default('mqtt_topic', '/UAV/UAV00002/dn'),
            description='MQTT订阅主题'
        ),
        DeclareLaunchArgument(
            'mqtt_response_topic',
            default_value=_default('mqtt_response_topic', '/robot/up'),
            description='MQTT响应主题'
        ),
        DeclareLaunchArgument(
            'mqtt_client_id',
            default_value=_default('mqtt_client_id', 'task_dispatcher_002_server'),
            description='MQTT客户端ID'
        ),
        DeclareLaunchArgument(
            'robot_sn',
            default_value=_default('robot_sn', 'UAV00002'),
            description='机器人序列号'
        ),
        DeclareLaunchArgument(
            'server_url',
            default_value=_default('server_url', 'https://test.com:81'),
            description='服务器URL地址'
        ),
        DeclareLaunchArgument(
            'version',
            default_value='1.1',
            description='版本号'
        ),

        # 添加节点
        task_dispatcher_node,
        launch_rosbridge
    ])
