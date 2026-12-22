#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PX4 GPS 授时

机载板无 RTC 电池，离线开机后系统时钟可能偏差很大。本模块在「无任务且未解锁」时
每分钟临时订阅一次 PX4 的 GPS 原始话题，读取 GPS 模块提供的 UTC 时间；若时间有效
且与本机时间相差超过 10 分钟，则用其校准系统时钟。

按需订阅：每轮只在需要时创建订阅，拿到有效 GPS 时间（或超时）后立即退订，
避免常驻订阅高频 GPS 话题给单线程 executor / DDS 链路增加额外负担。
"""

import logging
import subprocess
import time

from px4_msgs.msg import SensorGps, VehicleStatus
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

logger = logging.getLogger('task_dispatcher')

# PX4 uXRCE-DDS 将 uORB sensor_gps 发布到该话题（类型 px4_msgs/msg/SensorGps）
GPS_TIME_TOPIC = '/fmu/out/vehicle_gps_position'

CHECK_PERIOD_SEC = 60.0          # 每分钟尝试一次
SUBSCRIBE_TIMEOUT_SEC = 10.0     # 单轮订阅最长等待时间
TIME_DIFF_THRESHOLD_SEC = 600.0  # 与本机时间相差超过 10 分钟才校准
# GPS UTC 时间合理下界，过滤冷启动/无定位时的异常值（2020-01-01T00:00:00Z）
MIN_VALID_UTC_EPOCH = 1577836800.0


class GpsTimeSync:
    """无任务、未解锁时按分钟用 PX4 GPS 时间校准本机时钟。"""

    def __init__(self, node, topic_subscriber, task_manager):
        self.node = node
        self.topic_subscriber = topic_subscriber
        self.task_manager = task_manager

        self._qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._sub = None
        self._timeout_timer = None
        self._check_timer = self.node.create_timer(CHECK_PERIOD_SEC, self._check_and_subscribe)
        logger.info('GPS 授时已启动：无任务且未解锁时每 %gs 订阅一次 %s',
                    CHECK_PERIOD_SEC, GPS_TIME_TOPIC)

    def _is_task_idle(self) -> bool:
        """与 /mission_event 执行层心跳保持同一套「无任务」判定。"""
        manager = self.task_manager
        if manager is None:
            return False
        thread = getattr(manager, '_task_thread', None)
        if getattr(manager, 'task_paused', False):
            return False
        if getattr(manager, 'instant_cmd', None):
            return False
        if getattr(manager, 'is_executing', False):
            return False
        if thread is not None and thread.is_alive():
            return False
        return True

    def _is_disarmed(self) -> bool:
        status = self.topic_subscriber.get_vehicle_status()
        if status is None:
            return False
        return int(status.arming_state) == int(VehicleStatus.ARMING_STATE_DISARMED)

    def _check_and_subscribe(self):
        if self._sub is not None:
            return
        if not self._is_task_idle() or not self._is_disarmed():
            return

        self._sub = self.node.create_subscription(
            SensorGps, GPS_TIME_TOPIC, self._on_gps, self._qos)
        self._timeout_timer = self.node.create_timer(
            SUBSCRIBE_TIMEOUT_SEC, self._on_timeout)
        logger.info('GPS 授时：无任务且未解锁，开始本轮订阅 %s', GPS_TIME_TOPIC)

    def _on_timeout(self):
        if self._sub is not None:
            logger.warning('GPS 授时：%gs 内未收到有效 GPS 时间，本轮放弃',
                           SUBSCRIBE_TIMEOUT_SEC)
        self._close()

    def _on_gps(self, msg: SensorGps):
        try:
            time_utc_usec = int(msg.time_utc_usec)
            fix_type = int(msg.fix_type)
            # 时间有效需满足：3D 及以上定位，且 GPS UTC 时间非零、处于合理范围
            if fix_type < int(SensorGps.FIX_TYPE_3D) or time_utc_usec <= 0:
                return
            gps_epoch = time_utc_usec / 1e6
            if gps_epoch < MIN_VALID_UTC_EPOCH:
                return

            diff = gps_epoch - time.time()
            self._close()

            if abs(diff) <= TIME_DIFF_THRESHOLD_SEC:
                logger.info('GPS 授时：GPS 时间与本机相差 %.1fs（阈值 %gs），无需校准',
                            diff, TIME_DIFF_THRESHOLD_SEC)
                return

            self._set_system_time(gps_epoch, diff)
        except Exception as e:
            logger.error('GPS 授时：处理 GPS 消息异常: %s', e)
            self._close()

    def _set_system_time(self, gps_epoch: float, diff: float):
        epoch = int(round(gps_epoch))
        # 与节点内其它提权调用保持一致走 sudo；-n 避免无密码权限时交互卡住
        cmd = ['sudo', '-n', 'date', '-u', '-s', f'@{epoch}']
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            if result.returncode == 0:
                logger.info('GPS 授时：本机时间已校准，差值 %.1fs，当前时间 %s',
                            diff, time.strftime('%Y-%m-%d %H:%M:%S'))
            else:
                logger.error('GPS 授时：设置系统时间失败(rc=%s): %s',
                             result.returncode,
                             (result.stderr or result.stdout).strip())
        except Exception as e:
            logger.error('GPS 授时：设置系统时间异常: %s', e)

    def _close(self):
        sub, self._sub = self._sub, None
        if sub is not None:
            try:
                self.node.destroy_subscription(sub)
            except Exception as e:
                logger.debug('GPS 授时：关闭订阅失败: %s', e)

        timer, self._timeout_timer = self._timeout_timer, None
        if timer is not None:
            try:
                self.node.destroy_timer(timer)
            except Exception as e:
                logger.debug('GPS 授时：关闭超时定时器失败: %s', e)

    def shutdown(self):
        if getattr(self, '_check_timer', None) is not None:
            try:
                self.node.destroy_timer(self._check_timer)
            except Exception:
                pass
            self._check_timer = None
        self._close()
