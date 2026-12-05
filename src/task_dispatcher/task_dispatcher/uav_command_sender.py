import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rkdrone_msgs.srv import RKDroneCmd
import time
import logging
import threading


# 配置日志
logger = logging.getLogger('task_dispatcher')

_RKDRONE_CMD_CLIENT_ATTR = '_shared_rkdrone_cmd_client'
_RKDRONE_CMD_SERVICE_ATTR = '_shared_rkdrone_cmd_service'
_RKDRONE_CMD_DISCOVERY_LOCK = threading.Lock()


def get_rkdrone_cmd_client(node: Node, wait_timeout: float = 5.0):
    """返回节点级共享的 /rkdrone/cmd 客户端，避免各管理器重复创建实体。"""
    client = getattr(node, _RKDRONE_CMD_CLIENT_ATTR, None)
    if client is not None:
        return client
    with _RKDRONE_CMD_DISCOVERY_LOCK:
        client = getattr(node, _RKDRONE_CMD_CLIENT_ATTR, None)
        if client is not None:
            return client

        candidates = [
            name for name, types in node.get_service_names_and_types()
            if 'rkdrone_msgs/srv/RKDroneCmd' in types
        ]
        if '/rkdrone/cmd' in candidates:
            service_name = '/rkdrone/cmd'
        elif len(candidates) == 1:
            service_name = candidates[0]
        else:
            logger.error(f'无法唯一确定 RKDroneCmd 服务: {candidates}')
            return None

        client = node.create_client(RKDroneCmd, service_name)
        setattr(node, _RKDRONE_CMD_CLIENT_ATTR, client)
        setattr(node, _RKDRONE_CMD_SERVICE_ATTR, service_name)
    if wait_timeout > 0 and not client.wait_for_service(timeout_sec=wait_timeout):
        logger.warning(f'RKDroneCmd 服务 {service_name} 在 {wait_timeout}s 内未就绪')
    return client


def call_rkdrone_cmd(node: Node, command: str, timeout: float = 5.0,
                     wait_timeout: float = 5.0):
    """请求 comms 执行飞控命令；返回 (是否收到 success=true, 说明)。

    服务返回仅表示 comms 是否受理，不代表 PX4 已完成起飞或降落。
    """
    client = get_rkdrone_cmd_client(node, wait_timeout=wait_timeout)
    if client is None:
        return False, '未找到唯一的 RKDroneCmd 服务'
    if not client.service_is_ready() and not client.wait_for_service(timeout_sec=wait_timeout):
        return False, 'RKDroneCmd 服务不可用'

    request = RKDroneCmd.Request()
    request.command = command
    try:
        future = client.call_async(request)
        deadline = time.monotonic() + max(0.1, float(timeout))
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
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

class UavCommandSender:
    """
    轻量级命令发送器。
    """
    
    def __init__(self, node: Node, topic_name: str = '/uav_command'):
        self.node = node
        self.topic_name = topic_name
        
        # 定义 QoS 策略 (可靠传输)
        self.qos_profile = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST
        )
        
        self.publisher = self.node.create_publisher(String, self.topic_name, self.qos_profile)

    def send_command(self, command_data: str, wait_for_subscribers: bool = True, timeout: float = 2.0) -> bool:
        """
        发送命令。
        使用 time.sleep 轮询等待订阅者，完全避开 ROS 执行器。
        """
        try:

            logger.info(f"准备发送 '{command_data}' 到话题 '{self.topic_name}'")

            # 2. 等待订阅者 
            if wait_for_subscribers:
                start_time = time.time()
                while self.publisher.get_subscription_count() == 0:
                    if time.time() - start_time > timeout:
                        logger.warning(f"等待订阅者超时 ({timeout}s)。将尝试发送。")
                        break

                    time.sleep(0.05) 
                
                if self.publisher.get_subscription_count() > 0:
                    logger.info("订阅者已就绪。")
                else:
                    logger.warning("未检测到订阅者。请确认对方节点已启动。")

            # 3. 发布消息
            msg = String()
            msg.data = command_data
            self.publisher.publish(msg)
            
            # 4. 短暂休眠，确保数据发出
            time.sleep(0.05)
            
            logger.info("命令发送成功。")
            return True

        except Exception as e:
            logger.error(f"发送失败: {e}", exc_info=True)
            return False
            
            