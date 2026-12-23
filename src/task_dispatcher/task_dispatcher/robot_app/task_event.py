#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""任务状态上报。

替代 uav_service 的 MQTT 任务回执：所有任务/即时指令状态统一经
/robot_app/task_event（std_msgs/String + JSON）发布给遥控器 App。

JSON 结构：
    {"taskId": "...", "event": "STARTED|IN_PROGRESS|COMPLETED|ABORTED|CANCELED|...",
     "progress": 0-100, "message": "...", ...扩展字段}

QoS：RELIABLE + TRANSIENT_LOCAL，App 断线重连后仍可收到最后一帧状态。
"""

import json
import logging
import time

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

logger = logging.getLogger('robot_app_service.task_event')

TOPIC_TASK_EVENT = '/robot_app/task_event'

# 事件名（与 uav_service TaskStatus 语义对齐）
class TaskEvent:
    STARTED = 'STARTED'
    IN_PROGRESS = 'IN_PROGRESS'
    COMPLETED = 'COMPLETED'
    ABORTED = 'ABORTED'
    CANCELED = 'CANCELED'
    HOVER_PAUSED = 'HOVER_PAUSED'
    RESUMED = 'RESUMED'
    LANDED = 'LANDED'
    HOVERING = 'HOVERING'
    RTL_DONE = 'RTL_DONE'
    ACCEPTED = 'ACCEPTED'
    REJECTED = 'REJECTED'
    # 平台任务列表变更（taskId 为空），App 收到后重新 TASKS:LOAD 刷新列表
    TASKS_CHANGED = 'TASKS_CHANGED'


class TaskEventPublisher:
    """任务事件发布器。"""

    def __init__(self, node):
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = node.create_publisher(String, TOPIC_TASK_EVENT, qos)

    def publish(self, task_id: str, event: str, progress: int = 0,
                message: str = '', **extra):
        payload = {
            'taskId': task_id or '',
            'event': event,
            'progress': int(progress),
            'message': message,
            'ts': int(time.time() * 1000),
        }
        payload.update(extra)
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.pub.publish(msg)
        logger.info(f'[task_event] {msg.data}')