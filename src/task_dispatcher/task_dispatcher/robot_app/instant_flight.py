#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""平台即时飞控指令（port of cruise_uav_task_manager 即时指令部分）。

支持：HOVER（悬停/暂停）、CONTINUE（续航）、LAND（降落/迫降语义）、RTL（直线返航）。

控制权语义（与 uav_service 一致）：
- 除 CONTINUE 外，接管前先 set_stop_action(True) 停掉航线目标点发布，
  并发布 /stop_planning 把控制权从 ego_planner 交回飞控，
  否则 planner 的 offboard 设定点会与 PX4 原生 LAND/RTL 抢控制。
- HOVER 对在飞任务是“暂停”：任务状态保留，航线线程停靠在当前航点，等 CONTINUE 续航。
- RTL：先规划回原点悬停点 (0,0,1)，到达后发 (0,0,0)，末段 SZD 安全区自动降落；
  受阻则迫降（NAV_LAND）+ 超时补上锁兜底。
"""

import logging
import math
import threading
import time

from .config import LAND_TIMEOUT
from .flight_command import FlightCommand
from .goal_executor import GOAL_UNREACHABLE
from .task_event import TaskEvent

logger = logging.getLogger('robot_app_service.instant_flight')

# 支持的即时指令
KINDS = ('HOVER', 'CONTINUE', 'LAND', 'RTL', 'RTL_ROUTE')

# 别名归一（沿用 uav_service 语义）
_ALIASES = {
    'HOVER': 'HOVER', 'HOLD': 'HOVER', 'PAUSE': 'HOVER', 'SUSPEND': 'HOVER', '悬停': 'HOVER',
    'CONTINUE': 'CONTINUE', 'CONTINUE_TASK': 'CONTINUE', 'RESUME': 'CONTINUE',
    'RESUME_TASK': 'CONTINUE', '继续任务': 'CONTINUE', '恢复任务': 'CONTINUE', '继续': 'CONTINUE',
    'LAND': 'LAND', '降落': 'LAND',
    'RTL': 'RTL', 'RTL_STRAIGHT': 'RTL', 'RETURN': 'RTL', 'RETURN_HOME': 'RTL',
    '返航': 'RTL', '直线返航': 'RTL',
    'RTL_ROUTE': 'RTL_ROUTE', 'RTLROUTE': 'RTL_ROUTE', 'RTL_BY_WAYPOINTS': 'RTL_ROUTE',
    'RETURN_ROUTE': 'RTL_ROUTE', '沿线返航': 'RTL_ROUTE',
}


def normalize_kind(raw):
    if not isinstance(raw, str):
        return None
    key = raw.strip().upper()
    if key in _ALIASES:
        return _ALIASES[key]
    return _ALIASES.get(raw.strip())


class InstantFlightController:
    """即时飞控指令控制器（同一时刻只执行一条）。"""

    def __init__(self, node, flight_command: FlightCommand, telemetry,
                 goal_executor, task_event_publisher, cruise_manager):
        self.node = node
        self.fc = flight_command
        self.telemetry = telemetry
        self.executor = goal_executor
        self.events = task_event_publisher
        self.cruise = cruise_manager  # CruiseManager，可为 None

        self._lock = threading.Lock()
        self.instant_cmd = None

    # ------------------------------------------------------------ 入口
    def process(self, kind_raw, action_id: str = '', params: dict = None) -> dict:
        """处理即时指令，返回受理结果 {'accepted': bool, 'reason': str, 'kind': str}。"""
        kind = normalize_kind(kind_raw)
        if kind is None:
            return {'accepted': False, 'reason': f'unknown flight command: {kind_raw}',
                    'kind': ''}

        with self._lock:
            busy = None
            reject = None
            paused_task = None
            aborted_task = None
            if self.instant_cmd is not None:
                busy = self.instant_cmd
            elif kind == 'CONTINUE' and not (self.cruise and self.cruise.is_paused_with_task()):
                reject = 'no paused task to continue'
            else:
                self.instant_cmd = kind
                in_flight = self.cruise is not None and self.cruise.is_running()
                if kind == 'HOVER' and in_flight:
                    # 悬停=暂停：不清任务状态，航线线程停靠当前航点等 CONTINUE
                    paused_task = self.cruise.current_task_id
                    self.cruise.mark_paused()
                elif kind == 'CONTINUE':
                    paused_task = self.cruise.current_task_id if self.cruise else None
                elif in_flight:
                    aborted_task = self.cruise.abort(f'即时指令 {kind} 接管')

            if busy or reject:
                reason = f'another instant command in progress: {busy}' if busy else reject
                logger.warning(f'[即时指令] 拒绝 {kind}: {reason}')
                return {'accepted': False, 'reason': reason, 'kind': kind}

        try:
            # 1) 接管：停目标点发布（CONTINUE 例外，只放行）
            if kind != 'CONTINUE':
                self.executor.set_stop_action(True)
            # 2) 停规划：交回飞控控制权（CONTINUE 不停规划，续航后线程重发目标点）
            if kind != 'CONTINUE':
                self.fc.publish_stop_planning()

            self.events.publish(
                action_id or 'flight', TaskEvent.ACCEPTED,
                message=f'已受理 {kind}',
                command=kind, abortedTaskId=aborted_task or '',
                pausedTaskId=paused_task or '')
            logger.info(f'[即时指令] 受理 {kind} actionId={action_id} '
                        f'中止任务={aborted_task} 暂停任务={paused_task}')

            threading.Thread(
                target=self._execute,
                args=(kind, action_id, params or {}, aborted_task, paused_task),
                daemon=True).start()
            return {'accepted': True, 'reason': 'ok', 'kind': kind}
        except Exception as e:
            logger.error(f'[即时指令] 处理 {kind} 异常: {e}')
            with self._lock:
                self.instant_cmd = None
            return {'accepted': False, 'reason': f'internal error: {e}', 'kind': kind}

    # ------------------------------------------------------------ 执行体
    def _execute(self, kind, action_id, params, aborted_task, paused_task):
        """即时指令执行体（独立线程，避免占住服务回调线程）。"""
        status, message = 'ABORTED', f'{kind} 执行失败'

        # 接管竞态修复：等旧任务线程真正退出再放开 stop（避免双目标发布）
        if aborted_task and self.cruise is not None:
            self.cruise.wait_stopped(timeout=5.0)

        try:
            if kind == 'HOVER':
                if paused_task:
                    status, message = 'COMPLETED', \
                        f'HOVER_PAUSED 任务 {paused_task} 已暂停悬停，可发 CONTINUE 续航'
                else:
                    # 无在飞任务：已停规划且不再下发目标点，traj_server 持续发
                    # 当前位置设定点 = 原地悬停
                    status, message = 'COMPLETED', 'HOVERING 已停止规划，原地悬停'
            elif kind == 'CONTINUE':
                # 先恢复目标点下发能力，再解开停靠门（顺序不能反）
                self.executor.set_stop_action(False)
                if self.cruise is not None:
                    self.cruise.mark_resumed()
                status, message = 'COMPLETED', f'RESUMED 已继续任务 {paused_task}'
            elif kind == 'LAND':
                self.fc.land_native()
                status, message = self._finish_after_descent(kind, params)
            elif kind == 'RTL':
                status, message = self._return_home_straight(action_id, params)
            elif kind == 'RTL_ROUTE':
                status, message = self._return_home_along_route(action_id, params)
        except Exception as e:
            logger.exception(f'[即时指令] {kind} 执行异常: {e}')
            status, message = 'ABORTED', f'执行异常: {e}'
        finally:
            self.events.publish(action_id or 'flight', status,
                                message=message, command=kind)
            with self._lock:
                self.instant_cmd = None
            # 交还“可下发目标点”的能力；不重新起规划，等下一条任务/指令
            self.executor.set_stop_action(False)
            logger.info(f'[即时指令] {kind} 结束: status={status} message={message}')

    # ------------------------------------------------------------ 降落确认
    def _finish_after_descent(self, kind, params) -> tuple:
        """落地确认：只读 arming 状态，超时补发上锁。"""
        if self._wait_landed(params.get('land_timeout', LAND_TIMEOUT)):
            self.events.publish('flight', 'LANDED', message='原地降落完成并已上锁')
            return 'COMPLETED', 'LANDED 原地降落完成并已上锁'
        self.fc.disarm()
        return 'ABORTED', f'{kind} 在 {params.get("land_timeout", LAND_TIMEOUT)}s 内未确认落地，已补发上锁命令'

    def _wait_landed(self, timeout: float) -> bool:
        deadline = time.time() + max(5.0, float(timeout))
        while time.time() < deadline:
            if self.telemetry.is_disarmed():
                logger.info('[即时指令] 已确认落地并上锁')
                return True
            time.sleep(0.5)
        return False

    # ------------------------------------------------------------ 沿线返航
    @staticmethod
    def _flip_yaw(d) -> float:
        """回程机头反向 180°，归一到 [-pi, pi]。"""
        v = float(d or 0.0) + math.pi
        return (v + math.pi) % (2.0 * math.pi) - math.pi

    def _return_home_along_route(self, action_id, params) -> tuple:
        """沿线返航：只回溯已到达的关键点(key=true)，无关键点则倒序全部来路航点，
        每段由 planner 自主避障，单段不可达跳过，最后走直线返航回原点降落。"""
        self.executor.set_stop_action(False)
        history = []
        if self.cruise is not None:
            with self.cruise._lock:
                history = list(self.cruise.visited_waypoints)
        if not history:
            logger.warning('[沿线返航] 无已到达航点记录，退化为直线返航')
            return self._return_home_straight(action_id, params)

        key_points = [p for p in history if p.get('key')]
        if key_points:
            back_points = list(reversed(key_points))
            logger.info(f'[沿线返航] 已到达 {len(history)} 点，其中关键点 {len(back_points)} 个，只回溯关键点')
        else:
            back_points = list(reversed(history))
            logger.info(f'[沿线返航] 航线未标记关键点，倒序退回全部 {len(back_points)} 个来路航点')
        try:
            max_points = int(params.get('route_max_points', 0) or 0)
        except (TypeError, ValueError):
            max_points = 0
        if max_points > 0:
            back_points = back_points[:max_points]
        flown = skipped = 0
        for pos in back_points:
            back = {'x': pos['x'], 'y': pos['y'], 'z': pos['z'],
                    'd': self._flip_yaw(pos.get('d', 0.0))}
            result = self.executor.walk_to_pos_3d(back, task_id=action_id)
            if result.get('success', False):
                flown += 1
                continue
            msg = result.get('message', '')
            if msg.startswith(GOAL_UNREACHABLE):
                logger.warning(f'[沿线返航] 该航点不可达，跳过继续退回更近的点: {back}')
                skipped += 1
                continue
            logger.error(f'[沿线返航] 退回过程被中止: {msg}')
            break
        logger.info(f'[沿线返航] 回溯航点 {len(back_points)} 个: 实退={flown} 跳过={skipped}')
        return self._return_home_straight(action_id, params)

    # ------------------------------------------------------------ 直线返航
    def _return_home_straight(self, action_id, params) -> tuple:
        """直线返航：先发 (0,0,1) 规划回原点悬停点，到达后发 (0,0,0)，
        末段由 planner 的 SZD 安全区自动切降落；受阻迫降兜底。"""
        self.executor.set_stop_action(False)  # 允许下发新目标点，planner 重新起规划
        land_timeout = params.get('land_timeout', LAND_TIMEOUT)
        hover_pos = {'x': 0.0, 'y': 0.0, 'z': 1.0, 'd': 0.0}
        result = self.executor.walk_to_pos_3d(hover_pos, task_id=action_id)
        if not result.get('success', False):
            logger.error(f'[直线返航] 去原点悬停点 (0,0,1) 受阻: {result.get("message", "")}')
            self.fc.land_native()
            if self._wait_landed(land_timeout):
                return 'ABORTED', 'RTL 受阻已迫降并上锁'
            self.fc.disarm()
            return 'ABORTED', 'RTL 受阻已迫降，但未确认落地，已补发上锁命令'
        # 到达 (0,0,1) 后发 (0,0,0)：SZD 安全区自动降落，含受阻迫降
        origin = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'd': 0.0}
        self.executor.walk_to_pos_3d(origin, task_id=action_id)
        if self._wait_landed(land_timeout):
            return 'COMPLETED', 'RTL_DONE 已回原点并降落上锁'
        self.fc.disarm()
        return 'ABORTED', f'已回原点但 {land_timeout}s 内未确认落地，已补发上锁命令'