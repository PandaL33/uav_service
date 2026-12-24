#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from rclpy.qos_event import PublisherEventCallbacks, SubscriptionEventCallbacks
import paho.mqtt.client as mqtt
import json
import logging
from threading import Thread
import time
# 导入String消息类型
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from uav_command_sender import UavCommandSender
# 导入设备注册保活模块
from task_dispatcher.registration import Registration
# 导入机器人状态订阅处理类
from task_dispatcher.ros2_topic_subscriber import Ros2TopicSubscriber
# 导入告警上报器
from task_dispatcher.alarm_reporter import AlarmReporter
# 导入远程控制类
from task_dispatcher.remote_control import RemoteControl
# 导入巡检任务管理器
from task_dispatcher.cruise_task_manager import CruiseTaskManager
from task_dispatcher.cruise_uav_task_manager import CruiseUavTaskManager
# 导入视频预览管理器
from task_dispatcher.video_preview_manager import VideoPreviewManager
# 导入消息缓存管理器
from task_dispatcher.message_cache import message_cache_manager
# 导入PTZ控制器
from task_dispatcher.ptz_control import PtzControl
# 导入服务管理器
from task_dispatcher.service_manager import handle_service_list_request, handle_service_control_request
# 导入性能统计模块与开关
from task_dispatcher.perf_monitor import PerfMonitor
from task_dispatcher.config import ENABLE_PERF_LOG, PERF_LOG_INTERVAL, \
    DISABLE_QOS_EVENT_CALLBACKS
# 导入初始化定位管理器
from task_dispatcher.initial_pose_manager import InitialPoseManager
# 导入执行动作管理器
from task_dispatcher.perform_action_manager import PerformActionManager
# 导入地图管理器
from task_dispatcher.map_manager import MapManager
# 导入设备控制类
from task_dispatcher.device_control import DeviceControl
# 导入远程指令下发类
from task_dispatcher.command_deliver import CommandDeliver
# uav设备故障信息检查类
from task_dispatcher.preflight_check_node import PreFlightCheckNode
# PX4 时间同步（GPS 授时校准本机时钟）
from task_dispatcher.gps_time_sync import GpsTimeSync

# 配置日志
logging.basicConfig(
    level=logging.INFO,
    format='[%(asctime)s] [%(name)s] [%(levelname)s] [%(filename)s:%(lineno)d] %(message)s',
    datefmt='%Y-%m-%d %H:%M:%S'
)
logger = logging.getLogger('task_dispatcher')

_LOG_THROTTLE = {}  # key -> [上次输出时刻, 期间抑制条数]


def log_throttled(key, log_fn, message, interval=1.0):
    """限频日志：同一 key 最多每 interval 秒输出一条，并附带期间被压掉的条数。"""
    now = time.time()
    state = _LOG_THROTTLE.setdefault(key, [0.0, 0])
    if now - state[0] < interval:
        state[1] += 1
        return
    suppressed = state[1]
    state[1] = 0
    state[0] = now
    if suppressed > 0:
        message = f'{message} (期间抑制 {suppressed} 条)'
    log_fn(message)


def disable_default_qos_event_callbacks(node):
    """
    去掉 rclpy 给每个发布/订阅默认注册的 QoS 事件处理器。

    单线程 executor 每处理一条消息，都要用节点上的全部实体重建一次 WaitSet；这些
    处理器默认只用来打印“对端 QoS 不兼容”告警，却实测占了重建集的一半以上
    （58 个实体里 33 个是它），白白抬高 CPU。

    代价：不再有该告警。QoS 配错的表现为“订阅在但话题 0Hz”，开 ENABLE_PERF_LOG
    就能直接看出来。调用方显式传入 event_callbacks 时保持原样。
    """
    def wrap(method_name, factory):
        original = getattr(node, method_name)

        def wrapper(*args, **kwargs):
            if kwargs.get('event_callbacks') is None:
                kwargs['event_callbacks'] = factory()
            return original(*args, **kwargs)

        setattr(node, method_name, wrapper)

    wrap('create_subscription',
         lambda: SubscriptionEventCallbacks(use_default_callbacks=False))
    wrap('create_publisher',
         lambda: PublisherEventCallbacks(use_default_callbacks=False))


class TaskDispatcherNode(Node):
    """
    任务派发节点，负责订阅MQTT消息并调用下游ROS服务
    """
    
    def __init__(self):
        super().__init__('task_dispatcher_node')

        # 降低 executor 每轮 WaitSet 重建成本：必须在任何发布/订阅创建之前
        if DISABLE_QOS_EVENT_CALLBACKS:
            disable_default_qos_event_callbacks(self)

        # 共享发布端/订阅端：各管理器复用，避免同一话题在进程内重复建多个端点
        self.mission_event_pub = self.create_publisher(String, '/mission_event', 10)
        self._mission_event_callbacks = []
        self._mission_event_sub = self.create_subscription(
            String, '/mission_event', self._dispatch_mission_event, 10)
        self.uav_command_sender = UavCommandSender(self, topic_name='/uav_command')
        self.goal_pose_pub_3d = self.create_publisher(PoseStamped, '/goal_pose_3d', 10)

        # 注意：这里曾有一个 Px4TimeSync 模块试图用 MAVLink SYSTEM_TIME 给飞控对时，
        # 实测无效 —— PX4 只认 GPS UTC 与板载 RTC，不接受 companion 下发的时间
        # （发 SYSTEM_TIME、回 TIMESYNC 握手、换 component_id、先发 GCS 心跳均试过，
        # 飞控钟纹丝不动）。日志时间戳改由 px4_log_pull.py 在下载时校正。

        # MQTT相关参数
        self.declare_parameter('mqtt_broker', 'localhost')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('mqtt_username', '')
        self.declare_parameter('mqtt_password', '')
        self.declare_parameter('mqtt_topic', '/UAV/UAV00001/dn')
        self.declare_parameter('mqtt_response_topic', '/robot/up')
        self.declare_parameter('mqtt_client_id', 'task_dispatcher_86_server')
        self.declare_parameter('robot_sn', 'UAV00001')
        self.declare_parameter('server_url', 'https://192.168.200.131:8075')
        self.declare_parameter('version', '1.0')
        
        # 获取参数
        self.mqtt_broker = self.get_parameter('mqtt_broker').get_parameter_value().string_value
        self.mqtt_port = self.get_parameter('mqtt_port').get_parameter_value().integer_value
        self.mqtt_username = self.get_parameter('mqtt_username').get_parameter_value().string_value
        self.mqtt_password = self.get_parameter('mqtt_password').get_parameter_value().string_value
        self.mqtt_topic = self.get_parameter('mqtt_topic').get_parameter_value().string_value
        self.mqtt_response_topic = self.get_parameter('mqtt_response_topic').get_parameter_value().string_value
        self.mqtt_client_id = self.get_parameter('mqtt_client_id').get_parameter_value().string_value
        self.robot_sn = self.get_parameter('robot_sn').get_parameter_value().string_value
        self.server_url = self.get_parameter('server_url').get_parameter_value().string_value
        self.version = self.get_parameter('version').get_parameter_value().string_value
        
        # 初始化MQTT客户端
        logger.info(f'初始化MQTT客户端，客户端ID: {self.mqtt_client_id}')
        self.mqtt_client = mqtt.Client(client_id=self.mqtt_client_id)
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_message = self.on_mqtt_message
        self.mqtt_client.on_disconnect = self.on_mqtt_disconnect
        
        # 设置MQTT连接参数
        if self.mqtt_username and self.mqtt_password:
            self.mqtt_client.username_pw_set(self.mqtt_username, self.mqtt_password)

        # 性能统计（默认关闭，见 config.ENABLE_PERF_LOG）
        # 回调计数包装必须早于任何 create_subscription，所以放在各管理器之前
        self.perf_monitor = None
        if ENABLE_PERF_LOG:
            self.perf_monitor = PerfMonitor(self, None, PERF_LOG_INTERVAL)
            self.perf_monitor.install()

        # 初始化视频预览管理器
        # robot_sn 用于开机自动推流地址模板（config.AUTO_PUSH_URL 的 {sn}）
        self.video_preview_manager = VideoPreviewManager(
            node=self,
            mqtt_client=self.mqtt_client,
            response_topic=self.mqtt_response_topic,
            robot_sn=self.robot_sn
        )

        if self.perf_monitor is not None:
            self.perf_monitor.streams_owner = self.video_preview_manager
            self.perf_monitor.start()

        # 初始化Ros2TopicSubscriber，用于订阅机器人状态和告警信息
        self.ros_topic_subscriber = Ros2TopicSubscriber(
            self,
            mqtt_client=self.mqtt_client,
            enable_status_report=True,
            robot_sn=self.robot_sn,
            mqtt_response_topic=self.mqtt_response_topic,
            version=self.version,
            video_preview_manager=self.video_preview_manager
        )

        # 初始化告警上报器
        self.alarm_reporter = AlarmReporter(
            mqtt_client=self.mqtt_client,
            server_url=self.server_url,
            mqtt_alarm_topic=self.mqtt_response_topic,
            device_sn=self.robot_sn,
            version=self.version
        )
        # 设置告警处理回调
        self.ros_topic_subscriber.set_alarm_callback(self.alarm_reporter.process_alarm_message)

        # 初始化PTZ控制器
        self.ptz_controller = PtzControl(node=self)
        
        # 初始化定位管理器
        self.initial_pose_manager = InitialPoseManager(
            mqtt_client=self.mqtt_client,
            response_topic=self.mqtt_response_topic,
            node=self
        )

        # 初始化执行动作管理器
        self.perform_action_manager = PerformActionManager(
            node=self,
            ptz_controller=self.ptz_controller,
            topic_subscriber=self.ros_topic_subscriber
        )

        # 初始化远程控制类
        self.remote_control = RemoteControl(
            node=self,
            mqtt_client=self.mqtt_client,
            response_topic=self.mqtt_response_topic,
            ros_topic_subscriber=self.ros_topic_subscriber,
            ptz_controller=self.ptz_controller
        )

        # 初始化地图管理器
        self.map_manager = MapManager(
            node=self,
            mqtt_client=self.mqtt_client,
            mqtt_response_topic=self.mqtt_response_topic,
            ros_topic_subscriber=self.ros_topic_subscriber,
            server_url=self.server_url, 
            robot_sn=self.robot_sn, 
            version=self.version,
            perform_action_manager=self.perform_action_manager
        )
        # self.ros_topic_subscriber.set_map_callback(self.map_manager.handle_map_data)
        
        # 初始化设备控制类
        self.device_control = DeviceControl(
            node=self,
            mqtt_client=self.mqtt_client,
            response_topic=self.mqtt_response_topic
        )
        
        # 初始化远程指令下发类
        # uav_command_handler 用延迟绑定：COMMANDDELIVER 与 UAVCOMMAND 共用同一个即时指令执行体
        self.command_deliver = CommandDeliver(
            node=self,
            mqtt_client=self.mqtt_client,
            response_topic=self.mqtt_response_topic,
            uav_command_handler=lambda msg: self.cruise_uav_task_manager.process_uav_command(msg)
        )
        
        # 初始化巡检任务管理器
        self.cruise_uav_task_manager = CruiseUavTaskManager(
            node=self,
            mqtt_client=self.mqtt_client,
            response_topic=self.mqtt_response_topic,
            ros_topic_subscriber=self.ros_topic_subscriber,
            version=self.version,
            robot_sn=self.robot_sn,
            ptz_controller=self.ptz_controller,
            server_url=self.server_url,
            perform_action_manager=self.perform_action_manager,
            map_manager=self.map_manager
        )
        
        logger.info(f'已初始化远程控制节点，MQTT主题: {self.mqtt_topic}')

        # 合入 robot_app_service：同一进程内创建 App 节点并经平台桥共享数据/权限
        # （robot_app_interfaces 不可用时降级跳过，不影响 task_dispatcher 本身）
        self.platform_bridge = None
        self.robot_app_node = None
        self.robot_app_executor = None
        self.robot_app_thread = None
        self._start_embedded_robot_app()
        
        # 启动MQTT连接线程
        self.mqtt_connected = False
        self.mqtt_thread = Thread(target=self.connect_mqtt, daemon=True)
        self.mqtt_thread.start()
        
        # 启动心跳定时器
        self.create_timer(1.0, self.check_mqtt_connection)
        self.create_timer(60, self.check_ros_service_availability)
        # 失效降级互通：1Hz 执行层心跳 → safety 的 TASK_LAYER_ALIVE（§16.3-C）
        self.create_timer(1.0, self.publish_layer_heartbeat)

        # 每分钟一轮的 MQTT 活动统计（降噪：明细日志走 DEBUG，这里做汇总）
        self._mqtt_stats = {'msgs': 0, 'acks': 0, 'conn_ok': 0, 'disconn': 0}
        
        # 初始化设备注册保活模块
        self.registration_manager = Registration(
            mqtt_client=self.mqtt_client,
            response_topic=self.mqtt_response_topic,
            node=self,
            version=self.version
        )
        
        # 设置设备配置信息
        self.registration_manager.set_config({
            'sn': self.robot_sn,  # 使用客户端ID作为SN
            'username': "ropeokRobot",
            'password': "pwRopeokRobot32145",
            'model': 'D1Ultra',
            'softwareVer': 'v1.0',
            'hardwareVer': 'v1.0'
        })
        
        # 将机器人状态订阅器传递给注册保活模块
        # 这样心跳包就可以获取实时的机器人状态数据
        self.registration_manager.set_status_provider(self.ros_topic_subscriber)
        
        # 启动注册保活服务
        self.registration_manager.start()
        
        # 定时检查无人机设备故障信息，并上报
        self.uav_fault_inspection = True
        self.preflight_check_node = PreFlightCheckNode(
            node=self,
            topic_subscriber=self.ros_topic_subscriber,
        )
        #self.create_timer(300, self.check_uav_fault)

        # 无任务且未解锁时，每分钟订阅一次 PX4 GPS，用 GPS 时间校准本机时钟
        self.gps_time_sync = GpsTimeSync(
            node=self,
            topic_subscriber=self.ros_topic_subscriber,
            task_manager=self.cruise_uav_task_manager,
        )

        logger.info('任务派发节点已启动')

    def _start_embedded_robot_app(self):
        """创建 PlatformBridge 与嵌入式 RobotAppServiceNode，独立线程 MultiThreadedExecutor 运行。"""
        try:
            from rclpy.executors import MultiThreadedExecutor
            from task_dispatcher.robot_app.robot_app_service_node import RobotAppServiceNode
            from task_dispatcher.robot_app.platform_bridge import PlatformBridge
        except Exception as e:
            logger.warning(f'robot_app 合入模块不可用，跳过嵌入式 App 节点: {e}')
            return
        try:
            self.platform_bridge = PlatformBridge()
            self.platform_bridge.set_platform_busy_provider(
                lambda: bool(getattr(self.cruise_uav_task_manager, 'is_executing', False)))
            # 让平台任务管理器回调桥（任务落盘/地图归档/抢占）
            self.cruise_uav_task_manager.platform_bridge = self.platform_bridge
            # 平台 BuildMap 任务接收时通知桥存储并同步 App
            if getattr(self, 'map_manager', None) is not None:
                self.map_manager.platform_bridge = self.platform_bridge
            # 离线建图任务联网自动上传：复用 task_dispatcher 的 MQTT/服务器参数
            try:
                from task_dispatcher.robot_app.offline_build_map import get_store
                get_store().configure_upload({
                    'mqtt_broker': self.mqtt_broker,
                    'mqtt_port': self.mqtt_port,
                    'mqtt_username': self.mqtt_username,
                    'mqtt_password': self.mqtt_password,
                    'mqtt_topic': self.mqtt_topic,
                    'mqtt_response_topic': self.mqtt_response_topic,
                    'robot_sn': self.robot_sn,
                    'version': self.version,
                    'server_url': self.server_url,
                    'is_online': lambda: bool(getattr(self, 'mqtt_connected', False)),
                })
            except Exception as e:
                logger.warning(f'启动离线建图自动上传失败: {e}')

            self.robot_app_node = RobotAppServiceNode(platform_bridge=self.platform_bridge)
            self.platform_bridge.attach_app_node(self.robot_app_node)

            self.robot_app_executor = MultiThreadedExecutor(num_threads=4)
            self.robot_app_executor.add_node(self.robot_app_node)
            self.robot_app_thread = Thread(
                target=self.robot_app_executor.spin, daemon=True, name='robot_app_spin')
            self.robot_app_thread.start()
            logger.info('已启动嵌入式 robot_app 节点（/robot_app/command）')
        except Exception as e:
            logger.error(f'启动嵌入式 robot_app 节点失败: {e}')
            self.robot_app_node = None
            self.robot_app_executor = None
            self.robot_app_thread = None

    def connect_mqtt(self):
        """
        连接到MQTT代理
        """
        while rclpy.ok():
            try:
                if not self.mqtt_connected:
                    logger.debug(f'连接到MQTT代理: {self.mqtt_broker}:{self.mqtt_port}')
                    #重连前先停止旧的网络循环线程，避免线程泄漏导致CPU空转
                    self.mqtt_client.loop_stop()
                    self.mqtt_client.connect(self.mqtt_broker, self.mqtt_port, 60)
                    self.mqtt_client.loop_start()
                    self.mqtt_connected = True
                time.sleep(1)
            except Exception as e:
                logger.error(f'MQTT连接错误: {str(e)}')
                self.mqtt_connected = False
                try:
                    self.mqtt_client.loop_stop()
                except Exception:
                    pass
                time.sleep(5)  # 重连前等待5秒
    
    def on_mqtt_connect(self, client, userdata, flags, rc):
        """
        MQTT连接回调
        """
        if rc == 0:
            self._mqtt_stats['conn_ok'] += 1
            logger.debug('已成功连接到MQTT代理')
            self.mqtt_client.subscribe(self.mqtt_topic)
            logger.debug(f'已订阅主题: {self.mqtt_topic}')
        else:
            logger.error(f'MQTT连接失败，返回码: {rc}')
            self.mqtt_connected = False
    
    def on_mqtt_disconnect(self, client, userdata, rc):
        """
        MQTT断开连接回调
        """
        self._mqtt_stats['disconn'] += 1
        logger.warning(f'MQTT断开连接，返回码: {rc}')
        self.mqtt_connected = False
    
    def on_mqtt_message(self, client, userdata, msg):
        """
        MQTT消息回调
        """
        try:
            self._mqtt_stats['msgs'] += 1
            logger.debug(f'收到MQTT消息: 主题={msg.topic}, 载荷={msg.payload.decode()}')
            
            # 解析MQTT消息
            message_data = json.loads(msg.payload.decode())
            
            # 处理注册和心跳的响应（不区分大小写）
            cmd = message_data.get('cmd', '').upper()
            if cmd == 'ACK':
                self._mqtt_stats['acks'] += 1
                # 获取ACK中的seq
                seq = message_data.get('seq')
                if seq:
                    # 从缓存中查找原始上报消息
                    original_message = message_cache_manager.get_message_by_seq(seq)
                    if original_message:
                        original_cmd = original_message.get('cmd', '')
                        logger.debug(f'收到ACK响应，已找到原始消息: seq={seq}, cmd={original_cmd}')
                        # 根据原始cmd做相应处理
                        if original_cmd == 'Register':
                            self.registration_manager.handle_register_response(message_data)
                            logger.debug(f'收到注册响应，已处理: seq={seq}')
                        elif original_cmd == 'KeepAlive':
                            self.registration_manager.handle_keepalive_response(message_data)
                            logger.debug(f'收到心跳响应，已处理: seq={seq}')
                        elif original_cmd == 'ActionReport':
                            # ActionReport的ACK处理逻辑
                            logger.debug(f'收到任务状态上报响应，已处理: seq={seq}')
                        elif original_cmd == 'AlarmNotify':
                            # AlarmNotify的ACK处理逻辑
                            logger.debug(f'收到告警通知响应，已处理: seq={seq}')
                        elif original_cmd == 'StatusReport':
                            # StatusReport的ACK处理逻辑
                            logger.debug(f'收到状态报告响应，已处理: seq={seq}')
                        elif original_cmd == 'DeviceStatusReport':
                            # 设备状态上报的ACK无需额外业务处理，仅记录
                            logger.debug(f'收到设备状态上报响应，已处理: seq={seq}')
                        elif original_cmd == 'BuildMap':
                            # BuildMap的ACK处理逻辑
                            logger.debug(f'收到地图构建响应，已处理: seq={seq}')
                        else:
                            logger.warning(f'收到未知类型的ACK响应: seq={seq}, original_cmd={original_cmd}')
                    else:
                        logger.warning(f'收到ACK响应，但未找到对应的原始消息: seq={seq}')
                else:
                    logger.warning('收到ACK响应，但未包含seq字段')
            else:
                # 处理其他任务消息
                self.process_task_message(message_data)
            
        except json.JSONDecodeError as e:
            logger.error(f'解析MQTT消息失败: {str(e)}')
        except Exception as e:
            logger.error(f'处理MQTT消息时出错: {str(e)}')
    
    def process_task_message(self, message_data):
        """
        处理任务消息，调用相应的服务处理不同类型的命令
        根据命令码规范，命令不区分大小写
        """
        try:
            # 获取命令码（不区分大小写）
            cmd = message_data.get('cmd', '').upper()
            # 标准化命令码为大写格式
            message_data['cmd'] = cmd
            
            # 定义命令处理函数字典
            command_handlers = {
                #'REGISTER': lambda: self._handle_register(message_data),
                #'KEEPALIVE': lambda: self._handle_keepalive(message_data),
                #'STATUSREPORT': lambda: self._handle_status_report(message_data),
                #'SETCONFIG': lambda: self._handle_set_config(message_data),
                #'GETCONFIG': lambda: self._handle_get_config(message_data),
                #'GETSTATUS': lambda: self._handle_get_status(message_data),
                'PLAYVIDEO': lambda: self._handle_process_play_video(message_data, '播放视频'),
                'STOPVIDEO': lambda: self._handle_process_stop_video(message_data, '停止视频'),
                'REMOTECONTROL': lambda: self._handle_remote_control(message_data, '远程控制'),
                'BUILDMAP': lambda: self._handle_build_map(message_data, '启动地图构建'),
                'STOPBUILDMAP': lambda: self._handle_stop_build_map(message_data, '停止地图构建'),
                'SETCRUISETASK': lambda: self._handle_cruise_task(message_data, '设置并启动巡检任务'),
                'GETCRUISETASK': lambda: self._handle_cruise_task(message_data, '获取巡检任务'),
                'EXECCRUISETASK': lambda: self._handle_cruise_task(message_data, '启动巡检任务'),
                'STOPCRUISETASK': lambda: self._handle_cruise_task(message_data, '停止巡检任务'),
                #'ALARMNOTIFY': lambda: self._handle_alarm_notify(message_data)
                'GETPTZINFO': lambda: self._handle_get_ptz_info(message_data, '获取PTZ信息'),
                'SERVICELIST': lambda: self._handle_get_service_list(message_data, '获取服务列表'),
                'SERVICECONTROL': lambda: self._handle_service_control(message_data, '服务控制'),
                'INITIALPOSE': lambda: self._handle_initial_pose(message_data, '初始化定位信息'),
                'DEVICECONTROL': lambda: self._handle_device_control(message_data, '设备控制'),
                'COMMANDDELIVER': lambda: self._handle_command_deliver(message_data, '远程指令下发'),
                # 平台即时飞控指令：悬停(暂停) / 续航 / 降落（即迫降）/ 直线返航 / 沿线返航
                # 两种写法都收：命令码直接给（cmd=LAND），或走通道码（cmd=UAVCOMMAND + body.command）
                'UAVCOMMAND': lambda: self._handle_uav_command(message_data, '平台即时飞控指令'),
                'LAND': lambda: self._handle_uav_command(message_data, '平台下发原地降落'),
                'HOVER': lambda: self._handle_uav_command(message_data, '平台下发悬停'),
                'CONTINUE': lambda: self._handle_uav_command(message_data, '平台下发续航'),
                'CONTINUETASK': lambda: self._handle_uav_command(message_data, '平台下发续航'),
                'RESUME': lambda: self._handle_uav_command(message_data, '平台下发续航'),
                'RESUMETASK': lambda: self._handle_uav_command(message_data, '平台下发续航'),
                'RTL': lambda: self._handle_uav_command(message_data, '平台下发直线返航'),
                'RTLROUTE': lambda: self._handle_uav_command(message_data, '平台下发沿线返航'),
                'EMERGENCYLAND': lambda: self._handle_uav_command(message_data, '平台下发迫降'),
            }
            
            # 根据命令码调用相应的处理函数
            if cmd in command_handlers:
                command_handlers[cmd]()
            else:
                # 未知命令
                logger.warning(f'收到未知命令: {cmd}')
                self.send_ack_response(message_data, 400, '未知命令', {})
                
        except json.JSONDecodeError as e:
            logger.error(f'解析消息失败: {str(e)}')
            self.send_ack_response(message_data, 400, f'解析错误: {str(e)}', {})
        except Exception as e:
            logger.error(f'处理任务消息时出错: {str(e)}')
            self.send_ack_response(message_data, 500, f'处理错误: {str(e)}', {})
    
    def _handle_register(self, message_data):
        """处理注册命令"""
        logger.info('收到注册命令')
        #self.registration_manager.handle_register_request(message_data)
    
    def _handle_keepalive(self, message_data):
        """处理心跳上报命令"""
        logger.info('收到心跳上报命令')
        #self.registration_manager.handle_keepalive_request(message_data)
    
    def _handle_status_report(self, message_data):
        """处理状态上报命令"""
        logger.info('收到状态上报命令')
        # 状态上报通常是从设备到服务器，这里可能需要根据实际需求调整
        #self.send_ack_response(message_data, 200, 'ok', {})
    
    def _handle_set_config(self, message_data):
        """处理参数配置命令"""
        logger.info('收到参数配置命令')
        #if hasattr(self.registration_manager, 'handle_set_config'):
        #    self.registration_manager.handle_set_config(message_data)
        #else:
        #    self.send_ack_response(message_data, 501, '功能未实现', {})
    
    def _handle_get_config(self, message_data):
        """处理获取参数配置命令"""
        logger.info('收到获取参数配置命令')
        #if hasattr(self.registration_manager, 'handle_get_config'):
        #    self.registration_manager.handle_get_config(message_data)
        #else:
        #    self.send_ack_response(message_data, 501, '功能未实现', {})
    
    def _handle_get_status(self, message_data):
        """处理获取状态命令"""
        logger.info('收到获取状态命令')
        #if hasattr(self.ros_topic_subscriber, 'get_current_status'):
        #    status = self.ros_topic_subscriber.get_current_status()
        #    self.send_ack_response(message_data, 200, 'ok', {'status': status})
        #else:
        #    self.send_ack_response(message_data, 501, '功能未实现', {})
    
    def _handle_not_implemented(self, message_data, command_name):
        """处理未实现的功能"""
        logger.info(f'收到{command_name}命令')
        #self.send_ack_response(message_data, 501, '功能未实现', {})

    def _handle_build_map(self, message_data, command_name):
        """处理构建地图命令"""
        logger.info(f'收到{command_name}命令')
        try:
            # 调用地图管理器的build_map方法
            self.map_manager.build_map(message_data)
        except Exception as e:
            logger.error(f'处理{command_name}命令时出错: {str(e)}')
            self.send_ack_response(message_data, 500, f'处理错误: {str(e)}', {})

    def _handle_stop_build_map(self, message_data, command_name):
        """处理停止构建地图命令"""
        logger.info(f'收到{command_name}命令')
        try:
            # 调用地图管理器的stop_build_map方法
            self.map_manager.stop_build_map(message_data)
        except Exception as e:
            logger.error(f'处理{command_name}命令时出错: {str(e)}')
            self.send_ack_response(message_data, 500, f'处理错误: {str(e)}', {})
    
    def _handle_process_play_video(self, message_data, command_name):
        """处理播放视频命令"""
        logger.info(f'收到{command_name}命令')
        self.video_preview_manager.process_play_video(message_data)
    
    def _handle_process_stop_video(self, message_data, command_name):
        """处理停止视频命令"""
        logger.info(f'收到{command_name}命令')
        self.video_preview_manager.process_stop_video(message_data)

    def _handle_remote_control(self, message_data, command_name):
        """处理远程控制命令"""
        logger.info(f'收到{command_name}命令')
        self.remote_control.process_remote_control(message_data)
    
    def _handle_cruise_task(self, message_data, command_name):
        """处理巡检任务相关命令"""
        logger.info(f'收到{command_name}命令')
        self.cruise_uav_task_manager.process_cruise_task(message_data)
    
    def _handle_alarm_notify(self, message_data, command_name):
        """处理告警上报命令"""
        logger.info(f'收到{command_name}命令')
        #if hasattr(self.alarm_reporter, 'process_alarm_notify'):
        #    self.alarm_reporter.process_alarm_notify(message_data)
        #else:
        #    self.send_ack_response(message_data, 200, 'ok', {})

    def _handle_get_ptz_info(self, message_data, command_name):
        """处理获取PTZ信息命令"""
        logger.info(f'收到{command_name}命令')
        ptz_info = self.ptz_controller.get_ptz_info(message_data)
        self.send_ack_response(message_data, 200, 'ok', ptz_info)
    
    def _handle_device_control(self, message_data, command_name):
        """处理设备控制命令"""
        logger.info(f'收到{command_name}命令')
        self.device_control.process_device_control(message_data)
    
    def _handle_command_deliver(self, message_data, command_name):
        """处理远程指令下发命令"""
        logger.info(f'收到{command_name}命令')
        self.command_deliver.process_command_deliver(message_data)

    def _handle_uav_command(self, message_data, command_name):
        """处理平台即时飞控指令（悬停(暂停)/续航/降落（即迫降）/直线返航/沿线返航）。

        与航线任务共用同一个执行体（CruiseUavTaskManager），保证接管顺序、
        停规划入口和上报格式完全一致。
        """
        logger.info(f'收到{command_name}命令')
        self.cruise_uav_task_manager.process_uav_command(message_data)

    def _handle_get_service_list(self, message_data, command_name):
        """处理获取服务列表命令"""
        logger.info(f'收到{command_name}命令')
        service_list = handle_service_list_request()
        self.send_ack_response(message_data, 200, 'ok', service_list)
    
    def _handle_service_control(self, message_data, command_name):
        """处理服务控制命令"""
        logger.info(f'收到{command_name}命令')
        body = message_data.get('body', {'services': []}) or {}
        services = body.get('services', []) or []
        # 平台停服/重启前先终止当前任务并清除 comms 的 goal/自动切换状态，
        # 否则任务线程或 comms 会继续尝试解锁/起飞。
        if any(isinstance(s, dict) and s.get('control') in ('stop', 'restart') for s in services):
            try:
                self.cruise_uav_task_manager.cancel_for_service_stop(
                    f'{command_name}: {services}')
            except Exception as e:
                logger.warning(f'停服前取消任务失败: {e}')
        service_control_result = handle_service_control_request(services)
        self.send_ack_response(message_data, 200, 'ok', service_control_result)
    
    def _handle_initial_pose(self, message_data, action_name):
        """处理初始化定位信息命令"""
        logger.info(f'收到{action_name}命令')
        self.initial_pose_manager.process_initial_pose(message_data)
        
    def send_ack_response(self, original_message, status, error, body):
        """
        发送ACK响应消息
        
        Args:
            original_message: 原始请求消息
            status: 状态码 (200=成功, 其他=失败)
            error: 错误描述
            body: 响应体数据
        """
        try:
            # 构建响应消息
            response = {
                'sn': original_message.get('sn', ''),
                'ver': original_message.get('ver', '1.0'),
                'seq': original_message.get('seq', 0),
                'type': 2,
                'ts': int(time.time() * 1000),
                'cmd': 'Ack',
                'status': status,
                'error': error,
                'body': body
            }
            
            # 发送响应
            response_json = json.dumps(response, ensure_ascii=False)
            self.mqtt_client.publish(self.mqtt_response_topic, response_json)
            logger.info(f'已发送ACK响应: {response_json}')
            
        except Exception as e:
            logger.error(f'发送ACK响应失败: {str(e)}')
    
    def register_mission_event_callback(self, callback):
        """/mission_event 统一订阅，各管理器注册自己的回调。"""
        self._mission_event_callbacks.append(callback)

    def _dispatch_mission_event(self, msg):
        for callback in list(self._mission_event_callbacks):
            try:
                callback(msg)
            except Exception as e:
                logger.warning(f'/mission_event 回调执行失败: {e}')

    def publish_layer_heartbeat(self):
        """1Hz 执行层心跳（/mission_event，source=executor）。

        safety 侧 2.5s 未收到即判 TASK_LAYER_ALIVE=0；复用任务事件通道，不新增话题。
        同时携带真实任务占用状态，供 RC 手飞断链保护区分“无任务”和“任务暂停中”。
        """
        manager = getattr(self, 'cruise_uav_task_manager', None)
        if manager is None:
            task_state, mission_phase = 'UNKNOWN', 'NO_MANAGER'
        else:
            thread = getattr(manager, '_task_thread', None)
            if getattr(manager, 'task_paused', False):
                task_state, mission_phase = 'PAUSED', 'PAUSED'
            elif getattr(manager, 'instant_cmd', None):
                task_state = 'ACTIVE'
                mission_phase = str(manager.instant_cmd)
            elif getattr(manager, 'is_executing', False):
                task_state, mission_phase = 'ACTIVE', 'EXECUTING'
            elif thread is not None and thread.is_alive():
                task_state, mission_phase = 'ACTIVE', 'FINISHING'
            else:
                task_state, mission_phase = 'IDLE', 'IDLE'
        seq = int(getattr(self, '_task_state_seq', 0)) + 1
        self._task_state_seq = seq
        payload = {
            'event': 'HEARTBEAT',
            'source': 'executor',
            'flight_epoch': 'NA',
            'goal_seq': 'NA',
            'task_active': task_state in ('ACTIVE', 'PAUSED'),
            'task_state': task_state,
            'task_seq': seq,
            'mission_phase': mission_phase,
        }
        self.mission_event_pub.publish(String(
            data=json.dumps(payload, ensure_ascii=False, separators=(',', ':'))))

    def check_mqtt_connection(self):
        """
        检查MQTT连接状态，确保连接正常
        """
        if not self.mqtt_connected:
            log_throttled('mqtt_disconnected', logger.warning, 'MQTT连接已断开，尝试重新连接...', 10.0)
            # 如果连接断开，启动新的连接线程
            if not self.mqtt_thread.is_alive():
                self.mqtt_thread = Thread(target=self.connect_mqtt, daemon=True)
                self.mqtt_thread.start()
    def check_uav_fault(self):
        """
        检查无人机设备故障信息
        """
        log_throttled('uav_fault_check', logger.info, '检查无人机设备故障信息', 30.0)
        if self.ros_topic_subscriber._enable_status_report:
            self.uav_fault_inspection = True
            check_code, report = self.preflight_check_node._start_check()
            if check_code == 1:
                self.uav_fault_inspection = False
                self.ros_topic_subscriber._device_status_report.update_fault_status(report)
    
    def get_uav_fault_inspection(self):
        return self.uav_fault_inspection
                
    def check_ros_service_availability(self):
        """
        检查服务是否可用，并输出本分钟内 MQTT 活动统计汇总（替代逐条刷屏明细）
        """
        stats = self._mqtt_stats
        logger.info('近1分钟 MQTT 统计: 收到消息=%d, ACK=%d, 连接成功=%d, 断开=%d (mqtt_connected=%s)',
                    stats['msgs'], stats['acks'], stats['conn_ok'], stats['disconn'],
                    self.mqtt_connected)
        stats['msgs'] = stats['acks'] = stats['conn_ok'] = stats['disconn'] = 0
    
    def shutdown(self):
        """
        关闭节点，清理资源
        """
        logger.info('正在关闭任务派发节点...')
        
        # 停止注册保活服务
        if hasattr(self, 'registration_manager'):
            self.registration_manager.stop()
            
        # 停止MQTT客户端
        if hasattr(self, 'mqtt_client'):
            self.mqtt_client.loop_stop()
            self.mqtt_client.disconnect()
        
        # 清理告警上报器引用
        if hasattr(self, 'alarm_reporter'):
            self.alarm_reporter = None
        
        # 清理机器人状态订阅器引用
        if hasattr(self, 'ros_topic_subscriber'):
            self.ros_topic_subscriber = None
            
        # 清理远程控制引用
        if hasattr(self, 'remote_control'):
            self.remote_control = None
        
        # 清理巡检任务管理器引用
        if hasattr(self, 'cruise_uav_task_manager'):
            self.cruise_uav_task_manager.shutdown()
            self.cruise_uav_task_manager = None
        
        # 清理视频预览管理器引用
        if hasattr(self, 'video_preview_manager'):
            self.video_preview_manager.shutdown()
            self.video_preview_manager = None
        
        if hasattr(self, 'initial_pose_manager'):
            self.initial_pose_manager.shutdown()
            self.initial_pose_manager = None

        if hasattr(self, 'gps_time_sync'):
            self.gps_time_sync.shutdown()
            self.gps_time_sync = None

        # 关闭嵌入式 robot_app 节点
        try:
            if getattr(self, 'robot_app_executor', None) is not None:
                self.robot_app_executor.shutdown()
            if getattr(self, 'robot_app_node', None) is not None:
                self.robot_app_node.destroy_node()
        except Exception as e:
            logger.warning(f'关闭嵌入式 robot_app 节点时出错: {e}')
        self.robot_app_node = None
        self.robot_app_executor = None
        self.robot_app_thread = None

        logger.info('任务派发节点已关闭')

def main(args=None):
    """
    主函数
    """
    rclpy.init(args=args)
    
    try:
        # 创建节点
        task_dispatcher_node = TaskDispatcherNode()
        
        # 运行节点：开启性能统计时用带计时的 executor，
        # 才能把「取消息(含反序列化)」和「回调计算」的耗时拆开
        monitor = getattr(task_dispatcher_node, 'perf_monitor', None)
        rclpy.spin(task_dispatcher_node,
                   executor=monitor.create_executor() if monitor else None)
        
    except KeyboardInterrupt:
        logger.info('接收到中断信号，准备退出...')
    finally:
        # 关闭节点
        if 'task_dispatcher_node' in locals():
            task_dispatcher_node.shutdown()
        rclpy.shutdown()
        logger.info('程序已退出')

if __name__ == '__main__':
    main()
