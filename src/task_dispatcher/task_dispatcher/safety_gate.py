#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""任务层的 safety 状态门控（不直接写飞控）。

SHADOW/OFF/DELEGATE 只观测，不改变既有任务行为；ARMED 下：

* DEGRADED + HOLD：暂停停滞计时/不可达计数，等待 safety 恢复或接管结束；
* LAND / RETURN / LANDED：终止当前航线动作，不能继续跳点或另起一套返航；
* 曾收到 ARMED 状态后超时：按未知安全状态暂停，避免带着旧位置继续判失败。

本模块不依赖 rclpy，便于纯单元测试。
"""

import json
import time
from typing import Any, Dict, Optional


RUN = 'RUN'
PAUSE = 'PAUSE'
ABORT_ROUTE = 'ABORT_ROUTE'


class TaskSafetyGate:
    def __init__(self, clock=time.monotonic, stale_s: float = 1.0) -> None:
        self._clock = clock
        self.stale_s = float(stale_s)
        self.mode = ''
        self.state = ''
        self.decision = ''
        self.reason = ''
        self.last_update: Optional[float] = None

    def update(self, payload: Dict[str, Any], now: Optional[float] = None) -> None:
        if not isinstance(payload, dict):
            return
        self.mode = str(payload.get('mode', '') or '').upper()
        self.state = str(payload.get('state', '') or '').upper()
        self.decision = str(payload.get('decision', '') or '').upper()
        self.reason = str(payload.get('reason', '') or '')
        self.last_update = self._clock() if now is None else now

    def on_message(self, msg) -> bool:
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError, AttributeError):
            return False
        if not isinstance(payload, dict):
            return False
        self.update(payload)
        return True

    @property
    def armed(self) -> bool:
        return self.mode == 'ARMED'

    def action(self, now: Optional[float] = None) -> str:
        # 从未见过 ARMED 状态：保留未部署 safety 时的兼容行为。
        if not self.armed or self.last_update is None:
            return RUN
        now = self._clock() if now is None else now
        # 已看到终端状态后即使状态话题短暂过期，也不能恢复航线执行。
        if self.state in ('LAND', 'RETURN', 'LANDED'):
            return ABORT_ROUTE
        if now - self.last_update > self.stale_s:
            return PAUSE
        if self.state == 'DEGRADED' and self.decision == 'HOLD':
            return PAUSE
        return RUN
