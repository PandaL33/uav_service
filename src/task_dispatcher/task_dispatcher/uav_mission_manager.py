
from std_msgs.msg import String
from px4_msgs.msg import VehicleStatus
import gpiod
import logging
import asyncio
import threading
import time
import math
from task_dispatcher.config import ENABLE_DOCK_CONTROL
from typing import Optional
from task_dispatcher.ros2_topic_subscriber import Ros2TopicSubscriber
from dock_control_client import DockControlClient
from uav_command_sender import call_rkdrone_cmd


# 配置日志
logger = logging.getLogger('task_dispatcher.uav_mission_manager')


class UavMissionManager:
    """旧 /uav_command 入口。

    飞控命令统一转发给 comms，由 comms 独占 PX4 vehicle command、offboard
    心跳和轨迹设定点出口。这里不再运行解锁/起飞/GOTO/LAND 飞行状态机。
    """

    def __init__(self, node, topic_subscriber: Optional[Ros2TopicSubscriber]):
        self.node = node
        self.topic_subscriber = topic_subscriber

        self.command_sub = self.node.create_subscription(
            String,
            'uav_command',
            self.command_callback,
            10
        )

        # 机舱控制仍由任务层负责；复用现有客户端，不重复创建 DDS 实体。
        self.dock_control_client = DockControlClient(node)
        self._dock_sequence_pending = False
        self._dock_sequence_thread = None
        self._takeoff_lock = threading.Lock()
        self._takeoff_thread = None
        if ENABLE_DOCK_CONTROL and self.topic_subscriber is not None:
            # 低频检查共享的 vehicle_status 缓存，不额外订阅 /fmu/out。
            self.node.create_timer(1.0, self._check_manual_landed_for_dock)

        logger.info('无人机命令转发器已启动；PX4 控制由 comms 执行')

    def command_callback(self, msg):
        """处理无人机任务命令；服务请求异步提交，不阻塞主 executor。"""
        command = msg.data
        logger.info(f'收到命令：{command}')

        if command.startswith('GPIO:'):
            try:
                parts = command.split(':')
                if len(parts) == 2:
                    value = int(parts[1])
                    self.control_gpio(value)
                else:
                    logger.error(f'GPIO 命令格式错误：{command}，应为 GPIO:value')
            except ValueError as exc:
                logger.error(f'GPIO 命令参数解析失败：{command}, 错误：{exc}')
        elif command == 'OFFBOARD':
            self._start_simple_command(command)
        elif command == 'TAKEOFF' or command.startswith('TAKEOFF:'):
            height = 1.0 if command == 'TAKEOFF' else None
            if height is None:
                try:
                    height = float(command.split(':', 1)[1])
                    if not math.isfinite(height) or height <= 0.0:
                        raise ValueError(height)
                except (ValueError, IndexError):
                    logger.error(f'起飞高度无效：{command}，使用默认高度 1 米')
                    height = 1.0
            self._start_manual_takeoff(height)
        elif command == 'LAND':
            self._start_simple_command(command)
        elif command.startswith('GOTO:'):
            logger.error('旧 GOTO NED 直飞入口已停用；请使用 /goal_pose_3d 规划目标点')
        else:
            logger.warning(f'未知命令：{command}')

    def _start_simple_command(self, command: str):
        def _send():
            accepted, message = call_rkdrone_cmd(
                self.node, command, timeout=5.0, wait_timeout=5.0)
            if accepted:
                logger.info(message)
                if command == 'LAND' and ENABLE_DOCK_CONTROL:
                    # comms 已受理；实际落地仍由 1Hz 检查共享 arming 状态确认。
                    self._dock_sequence_pending = True
            else:
                logger.error(message)

        threading.Thread(
            target=_send,
            daemon=True,
            name=f'uav-command-{command.lower()}'
        ).start()

    def _start_manual_takeoff(self, height: float):
        with self._takeoff_lock:
            if self._takeoff_thread is not None and self._takeoff_thread.is_alive():
                logger.error('已有手动起飞流程在执行，忽略新的 TAKEOFF 命令')
                return
            self._takeoff_thread = threading.Thread(
                target=self._manual_takeoff_worker,
                args=(float(height),),
                daemon=True,
                name='manual-takeoff-sequence'
            )
            self._takeoff_thread.start()

    def _prepare_position_before_arm(self, status) -> bool:
        """disarmed 时先确保 POSITION，避免残留 OFFBOARD/HOLD 下 ARM 被拒。

        返回是否可以继续 ARM。已 armed 的调用方不应进入本函数。
        """
        if status.nav_state == VehicleStatus.NAVIGATION_STATE_POSCTL:
            return True
        accepted, message = call_rkdrone_cmd(self.node, 'POSITION')
        if not accepted:
            logger.error(f'手动起飞 POSITION 未受理：{message}')
            return False
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            status = self.topic_subscriber.get_vehicle_status()
            if status is not None and status.nav_state == VehicleStatus.NAVIGATION_STATE_POSCTL:
                return True
            time.sleep(0.2)
        logger.error('手动起飞中止：等待 PX4 切换到 POSITION 超时')
        return False

    def _manual_takeoff_worker(self, height: float):
        """一次性 POSITION -> ARM -> TAKEOFF -> OFFBOARD 编排；所有 PX4 命令经 comms。"""
        if self.topic_subscriber is None:
            logger.error('手动起飞失败：没有共享 PX4 状态缓存')
            return

        status = self.topic_subscriber.get_vehicle_status()
        if status is None:
            logger.error('手动起飞失败：尚无 vehicle_status')
            return
        if status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            if not self._prepare_position_before_arm(status):
                return
            accepted, message = call_rkdrone_cmd(self.node, 'ARM')
            if not accepted:
                logger.error(f'手动起飞 ARM 未受理：{message}')
                return
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline:
                status = self.topic_subscriber.get_vehicle_status()
                if status is not None and status.arming_state == VehicleStatus.ARMING_STATE_ARMED:
                    break
                time.sleep(0.2)
            else:
                logger.error('手动起飞中止：等待 PX4 armed 超时')
                return

        local_pos = self.topic_subscriber.get_vehicle_local_position()
        initial_altitude = -float(local_pos.z) if local_pos is not None else 0.0
        accepted, message = call_rkdrone_cmd(self.node, f'TAKEOFF:{height:.3f}')
        if not accepted:
            logger.error(f'手动起飞 TAKEOFF 未受理：{message}')
            return

        # 保留旧实现“达到目标高度 90% 后切 OFFBOARD”的顺序，避免在起飞斜坡
        # 早期用 offboard 打断 PX4。这里只读位置，不发布任何设定点。
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            status = self.topic_subscriber.get_vehicle_status()
            if status is not None and status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                logger.info('手动起飞：PX4 已进入 OFFBOARD')
                return
            if status is not None and status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                logger.error('手动起飞中止：PX4 已进入 LAND')
                return
            local_pos = self.topic_subscriber.get_vehicle_local_position()
            if local_pos is not None and getattr(local_pos, 'z_valid', False):
                altitude_rise = -float(local_pos.z) - initial_altitude
                if altitude_rise >= max(0.3, 0.9 * height):
                    break
            time.sleep(0.2)
        else:
            logger.error('手动起飞：等待目标高度超时，不发送 OFFBOARD；请检查 PX4 状态')
            return

        accepted, message = call_rkdrone_cmd(self.node, 'OFFBOARD')
        if accepted:
            logger.info(f'手动起飞高度 {height:.2f}m 已达成，OFFBOARD 请求已由 comms 受理')
        else:
            logger.error(f'手动起飞 OFFBOARD 未受理：{message}')

    def _check_manual_landed_for_dock(self):
        """手动 LAND 后沿用旧行为：确认上锁再执行机舱收尾。"""
        if not self._dock_sequence_pending or self.topic_subscriber is None:
            return
        status = self.topic_subscriber.get_vehicle_status()
        if status is None or status.arming_state != VehicleStatus.ARMING_STATE_DISARMED:
            return
        self._dock_sequence_pending = False
        self._dock_sequence_thread = threading.Thread(
            target=self._run_dock_land_sequence,
            daemon=True,
            name='manual-land-dock-sequence'
        )
        self._dock_sequence_thread.start()

    def _run_dock_land_sequence(self):
        try:
            dock_status, dock_msg = asyncio.run(
                self.dock_control_client.land_sequence()
            )
            logger.info(f'降落机舱收尾: status={dock_status}, msg={dock_msg}')
        except Exception as exc:
            logger.error(f'降落机舱收尾异常: {exc}')

    def control_gpio(self, value):
        """
        使用 python3-libgpiod 库控制 GPIO 引脚的电平
        gpio:GPIO3_C1 编号:113
        参数:
            value: 电平值 (0 或 1)
        """
        if value not in [0, 1]:
            logger.error(f'GPIO 值必须为 0 或 1，当前值：{value}')
            return

        # 固定配置：控制器编号为 3，引脚编号为 17
        controller_id = 3
        gpio_pin = 17

        try:
            logger.info(f'执行 GPIO 控制：控制器={controller_id}, pin={gpio_pin}, value={value}')

            chip = gpiod.Chip("3", gpiod.Chip.OPEN_BY_NUMBER)
            gpio3_c1 = chip.get_line(gpio_pin)
            gpio3_c1.request(
                consumer="gpio",
                type=gpiod.LINE_REQ_DIR_OUT,
                default_vals=[0]
            )
            gpio3_c1.set_value(value)

            logger.info(f'GPIO {gpio_pin} 设置为 {"高电平" if value == 1 else "低电平"} 成功')

            gpio3_c1.release()
            chip.close()

        except FileNotFoundError:
            logger.error(f'未找到 GPIO 设备：gpio3_c1, 请确保已加载 gpio 模块')
        except PermissionError:
            logger.error(
                f'GPIO 权限不足：请运行 sudo chmod 666 gpio3_c1 或将用户加入 gpio 组'
            )
        except Exception as exc:
            logger.error(f'GPIO 控制异常：{exc}')
