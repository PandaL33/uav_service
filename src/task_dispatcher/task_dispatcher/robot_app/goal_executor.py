#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""航点目标执行器（port of perform_action_manager.perform_action_walk_to_pos_3d）。

职责：向 ego_planner 持续发布 /goal_pose_3d 并判定到达/不可达/停止。
- 到达：3D 距离 < ARRIVAL_DIST，且 planner 未对本航点上报不可达
- 不可达（返回 message 前缀 GOAL_UNREACHABLE）：
    a) planner 上报 OBSTACLE/PLAN_FAILED/REPLAN_FAILED（/mission_event 观测，2s 去重）
    b) 内部停滞计时：每 STALL_SAMPLE_INTERVAL 采样一次推进量，
       累计 STALL_TIME_LIMIT 无推进（兜底，避免悬停耗尽电量）
- 停止：stop_action 置位（即时指令接管/HOVER 暂停）时返回 STOPPED

编排层（cruise_manager / instant_flight）根据返回值决定重试/跳点/返航/迫降。
"""

import logging
import math
import threading
import time

from std_msgs.msg import String

from .config import (ARRIVAL_DIST, STALL_SAMPLE_INTERVAL, STALL_TIME_LIMIT)
from .flight_command import FlightCommand

logger = logging.getLogger('robot_app_service.goal_executor')

STOPPED = 'STOPPED'
GOAL_UNREACHABLE = 'GOAL_UNREACHABLE'


class GoalExecutor:
    """单航点飞行执行器。"""

    def __init__(self, node, flight_command: FlightCommand, telemetry,
                 task_event_publisher):
        self.node = node
        # 互斥锁：保护 planner 不可达观测状态（_planner_unreach_t/_last_obstacle_ts）
        self._lock = threading.Lock()
        self.fc = flight_command
        self.telemetry = telemetry
        self.events = task_event_publisher

        # 停止标志：即时指令（HOVER/RTL/LAND）接管前置位，恢复/新任务时清零
        self._stop_action = False
        # 停止置位与 /goal_pose_3d 发布互斥：保证停止时 /stop_planning 之后不会
        # 再补发目标点，否则 comms 会把它当成“新目标”恢复轨迹输出、重新规划继续飞
        self._publish_lock = threading.Lock()

        # planner 不可达观测（/mission_event 上报 OBSTACLE/PLAN_FAILED/REPLAN_FAILED）
        self._planner_unreach_t = None
        self._last_obstacle_ts = 0.0
        self._unreach_dedup_win = 2.0
        self.node.create_subscription(
            String, '/mission_event', self._mission_event_cb, 10)

    # ------------------------------------------------------------ 停止控制
    def set_stop_action(self, stop: bool):
        with self._publish_lock:
            self._stop_action = stop

    def publish_goal_if_running(self, pose) -> bool:
        """未请求停止时才发布 /goal_pose_3d；与 set_stop_action 互斥，返回是否已发布。"""
        with self._publish_lock:
            if self._stop_action:
                return False
            self.fc.publish_goal_3d(pose)
            return True

    # ------------------------------------------------------------ planner 观测
    def _mission_event_cb(self, msg: String):
        """记录 ego planner 的不可达上报（只观测/去重，不计数）。"""
        try:
            import json
            data = json.loads(msg.data)
            if data.get('event') != 'GOAL_UNREACHABLE' or data.get('source') != 'planner':
                return
            if data.get('reason') not in ('OBSTACLE', 'PLAN_FAILED', 'REPLAN_FAILED'):
                return
            now = time.time()
            with self._lock:
                if now - self._last_obstacle_ts < self._unreach_dedup_win:
                    return
                self._last_obstacle_ts = now
                self._planner_unreach_t = now
            logger.warning(f'[mission_event] ego planner 上报 {data.get("reason")}')
        except Exception:
            pass

    @property
    def planner_unreachable_pending(self):
        with self._lock:
            return self._planner_unreach_t is not None

    # ------------------------------------------------------------ 主流程
    def walk_to_pos_3d(self, pos: dict, task_id: str = '') -> dict:
        """飞向目标点 pos={x,y,z,d}。

        返回：
            {'success': True, 'message': '...'}                     到达
            {'success': False, 'message': 'GOAL_UNREACHABLE...'}    不可达
            {'success': False, 'message': 'STOPPED ...'}            被即时指令停止/暂停
        """
        self._lock = getattr(self, '_lock', threading.Lock())
        try:
            if not pos or not all(k in pos for k in ('x', 'y', 'z', 'd')):
                return {'success': False, 'message': '缺少必须参数: pos(x,y,z,d)'}
            x, y, z = float(pos['x']), float(pos['y']), float(pos['z'])
            d = float(pos['d'])
            logger.info(f'执行飞行动作: 目标(x={x}, y={y}, z={z}, d={d})')

            pose = self.fc.make_goal_pose(x, y, z, d)

            with self._lock:
                self._planner_unreach_t = None  # 新一次航点尝试，清空 planner 上报

            stall_accum = 0.0
            last_dist = self._target_dist(x, y, z)
            last_sample_t = time.time()

            while True:
                if not self.publish_goal_if_running(pose):
                    cur = self.telemetry.get_position()
                    logger.info(f'收到停止指令，飞行动作提前结束, 当前位置: {cur}')
                    return {'success': False, 'message': f'{STOPPED} 收到停止指令'}

                to_target = self._dist_to(x, y, z) < ARRIVAL_DIST
                with self._lock:
                    planner_pending = self._planner_unreach_t is not None
                # planner 已报不可达时距离判据不能压过它（航点可能设在障碍里）
                if to_target and not planner_pending:
                    logger.info(f'飞行动作执行成功, 当前位置: {self.telemetry.get_position()}')
                    time.sleep(1.0)
                    return {'success': True,
                            'message': f'到达目标点(x={x}, y={y}, z={z}, d={d})'}

                # 起飞前不累计停滞（起桨/离地阶段静止属正常），持续重发目标点
                if not self.telemetry.is_airborne():
                    stall_accum = 0.0
                    last_dist = self._target_dist(x, y, z)
                    last_sample_t = time.time()
                    time.sleep(0.2)
                    continue

                # 停滞采样
                now = time.time()
                if now - last_sample_t >= STALL_SAMPLE_INTERVAL:
                    cur_dist = self._target_dist(x, y, z)
                    if cur_dist < last_dist - 0.05:
                        # 有推进：复位停滞计时
                        stall_accum = 0.0
                        last_dist = cur_dist
                    else:
                        stall_accum += now - last_sample_t
                    last_sample_t = now
                    if stall_accum >= STALL_TIME_LIMIT:
                        logger.error(f'航点停滞 {stall_accum:.1f}s 无推进，判定不可达: '
                                     f'目标(x={x}, y={y}, z={z})')
                        self.events.publish(
                            task_id or 'goal', 'GOAL_UNREACHABLE',
                            message='STALLED',
                            goal=f'{{"x":{x},"y":{y},"z":{z}}}')
                        return {'success': False,
                                'message': f'{GOAL_UNREACHABLE} 停滞无推进 {STALL_TIME_LIMIT}s'}

                time.sleep(0.2)
        except Exception as e:
            logger.exception(f'飞行动作执行异常: {e}')
            return {'success': False, 'message': f'执行异常: {e}'}

    # ------------------------------------------------------------ 工具
    def _target_dist(self, x, y, z):
        return self._dist_to(x, y, z)

    def _dist_to(self, x, y, z):
        cur = self.telemetry.get_position()
        return math.sqrt((cur['x'] - x) ** 2 + (cur['y'] - y) ** 2 +
                         (cur['z'] - z) ** 2)