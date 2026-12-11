#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
import types
import unittest
from pathlib import Path

PKG_DIR = Path(__file__).resolve().parent
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from safety_gate import ABORT_ROUTE, PAUSE, RUN, TaskSafetyGate


class _Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def _state(mode='ARMED', state='MISSION', decision='', reason='OK'):
    return {'mode': mode, 'state': state, 'decision': decision,
            'reason': reason}


class TestTaskSafetyGate(unittest.TestCase):
    def setUp(self):
        self.clock = _Clock()
        self.gate = TaskSafetyGate(clock=self.clock, stale_s=1.0)

    def test_never_seen_armed_keeps_legacy_behavior(self):
        self.assertEqual(self.gate.action(), RUN)
        self.gate.update(_state(mode='SHADOW', state='LAND',
                                decision='VB_LAND'))
        # SHADOW 只观测，不能改变任务行为。
        self.assertEqual(self.gate.action(), RUN)

    def test_armed_hold_pauses_and_recovers(self):
        self.gate.update(_state())
        self.assertEqual(self.gate.action(), RUN)
        self.gate.update(_state(state='DEGRADED', decision='HOLD',
                                reason='PLANNER_LOST'))
        self.assertEqual(self.gate.action(), PAUSE)
        self.gate.update(_state())
        self.assertEqual(self.gate.action(), RUN)

    def test_terminal_land_return_aborts_route_even_if_state_stale(self):
        for state in ('LAND', 'RETURN', 'LANDED'):
            gate = TaskSafetyGate(clock=self.clock)
            gate.update(_state(state=state, decision='VB_LAND'))
            self.assertEqual(gate.action(), ABORT_ROUTE)
            self.clock.now += 100.0
            # 终端状态不能因状态话题短暂过期而恢复执行航线。
            self.assertEqual(gate.action(), ABORT_ROUTE)

    def test_armed_state_stale_pauses_but_mission_resumes(self):
        self.gate.update(_state())
        self.clock.now += 1.1
        self.assertEqual(self.gate.action(), PAUSE)
        self.gate.update(_state())
        self.assertEqual(self.gate.action(), RUN)

    def test_bad_message_does_not_change_last_state(self):
        self.gate.update(_state())
        msg = types.SimpleNamespace(data='not-json')
        self.assertFalse(self.gate.on_message(msg))
        self.assertEqual(self.gate.action(), RUN)


class _Lock:
    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False


class TestPlannerGoalEventFilter(unittest.TestCase):
    def _manager(self):
        # 不执行 PerformActionManager.__init__，只测试纯过滤逻辑。
        from perform_action_manager import PerformActionManager
        manager = object.__new__(PerformActionManager)
        manager._lock = _Lock()
        manager._planner_unreach_t = None
        manager._planner_obstacle_t = None
        manager.attempt_id = 'attempt-1'
        manager._current_target_xyz = (2.35, -22.90, 1.68)
        manager._current_goal_stamp_ns = 123456789
        return manager

    def test_stale_target_event_is_ignored(self):
        manager = self._manager()
        stale = {
            'event': 'GOAL_UNREACHABLE', 'source': 'planner',
            'reason': 'OBSTACLE', 'target': '5.63,11.85,1.01',
        }
        self.assertFalse(manager._event_matches_current_goal(stale))
        manager._on_mission_event(types.SimpleNamespace(
            data=__import__('json').dumps(stale)))
        self.assertIsNone(manager._planner_obstacle_t)

    def test_same_coordinate_but_stale_stamp_rejected(self):
        manager = self._manager()
        stale = {
            'event': 'GOAL_UNREACHABLE', 'source': 'planner',
            'reason': 'PLAN_FAILED', 'target': '2.35,-22.90,1.68',
            'goal_stamp_ns': 999,
        }
        self.assertFalse(manager._event_matches_current_goal(stale))

    def test_current_and_legacy_target_event_accepted(self):
        manager = self._manager()
        current = {
            'event': 'GOAL_UNREACHABLE', 'source': 'planner',
            'reason': 'OBSTACLE', 'target': '2.36,-22.89,1.68',
            'goal_stamp_ns': 123456789,
        }
        self.assertTrue(manager._event_matches_current_goal(current))
        legacy = {'event': 'GOAL_UNREACHABLE', 'source': 'planner',
                  'reason': 'OBSTACLE'}
        self.assertTrue(manager._event_matches_current_goal(legacy))


class _PositionSubscriber:
    def __init__(self):
        self._last_pcl_pose_mono = None
        self.pos = {'x': 1.0, 'y': 2.0, 'z': 3.0, 'd': 0.0}

    def get_position(self):
        return self.pos.copy()


class TestPositionFreshness(unittest.TestCase):
    def test_never_received_and_stale_cache_are_unknown(self):
        from task_dispatcher.ros2_topic_subscriber import Ros2TopicSubscriber
        sub = _PositionSubscriber()
        self.assertIsNone(Ros2TopicSubscriber.get_position_if_fresh(sub, 0.5))
        sub._last_pcl_pose_mono = time.monotonic()
        self.assertEqual(
            Ros2TopicSubscriber.get_position_if_fresh(sub, 0.5)['x'], 1.0)
        sub._last_pcl_pose_mono = time.monotonic() - 2.0
        self.assertIsNone(Ros2TopicSubscriber.get_position_if_fresh(sub, 0.5))


if __name__ == '__main__':
    unittest.main()
