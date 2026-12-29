#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""巡航/导航任务管理器（port of cruise_uav_task_manager，去除机库/MQTT/算法/录像）。

流程（对齐 uav_service uav 模式）：
  上报 STARTED → 切位置模式 → 启动 ego_planner.service →
  逐航点执行（/goal_pose_3d，含 HOVER 暂停停靠、不可达降级）→
  完成后原点降落（/goal_pose_3d 发布原点目标，等待 SZD 慢降 + comms 落地监护上锁）→
  停 ego_planner → 上报 COMPLETED

失效降级（对齐编排侧规则）：
- 同一航点不可达重试 >= WAYPOINT_MAX_RETRY → 跳过该航点，consec += 1
- 连续不同航点不可达 >= WAYPOINT_CONSEC_LIMIT → 终止任务并触发直线返航
- 其他移动失败：已起飞则返航，否则直接取消

任务 JSON（App TASK:EXEC 下发，坐标为 ENU 米）：
    {"taskId": "...", "points": [{"x":1.0,"y":2.0,"z":30.0,"d":0.0}, ...]}
兼容 uav_service 格式 {"cruises": [{"pos": {...}}]}
"""

import logging
import subprocess
import threading
import time

from .config import (WAYPOINT_CONSEC_LIMIT, WAYPOINT_MAX_RETRY,
                     UNIT_EGO_PLANNER)
from .goal_executor import GOAL_UNREACHABLE, STOPPED
from .pcd_archive import PcdArchiver
from .task_event import TaskEvent

logger = logging.getLogger('robot_app_service.cruise_manager')


class CruiseManager:
    """巡航任务编排（单任务运行）。"""

    def __init__(self, node, flight_command, telemetry, goal_executor,
                 task_event_publisher, instant_controller=None):
        self.node = node
        self.fc = flight_command
        self.telemetry = telemetry
        self.executor = goal_executor
        self.events = task_event_publisher
        self.instant = instant_controller  # set_instant() 注入，用于返航
        # 任务结束点云归档（/map_save 落盘 → data/pcd/{yyyy-MM}/{yyyy-MM-dd}）
        self.pcd_archiver = PcdArchiver(node)

        self._lock = threading.Lock()
        self.current_task_id = None
        self.is_executing = False
        self.task_paused = False
        self._task_thread = None
        self._stop_requested = False
        # 已到达航点（HOVER 暂停停靠时保留现场）
        self.visited_waypoints = []

    def set_instant(self, instant_controller):
        self.instant = instant_controller

    # ------------------------------------------------------------ 状态查询/控制（供即时指令调用）
    def is_running(self) -> bool:
        with self._lock:
            return self.is_executing and self.current_task_id is not None

    def is_paused_with_task(self) -> bool:
        with self._lock:
            return self.task_paused and self.is_executing

    @property
    def paused_task_id(self):
        with self._lock:
            return self.current_task_id if (self.task_paused and self.is_executing) else None

    def mark_paused(self):
        with self._lock:
            self.task_paused = True

    def mark_resumed(self):
        with self._lock:
            self.task_paused = False

    def abort(self, reason: str):
        """中止当前任务（即时指令接管）。返回被中止的 taskId 或 None。"""
        with self._lock:
            if not (self.is_executing and self.current_task_id):
                return None
            task_id = self.current_task_id
            self._stop_requested = True
            self.task_paused = False
            self.is_executing = False
            self.current_task_id = None
        self.executor.set_stop_action(True)
        self.events.publish(task_id, TaskEvent.CANCELED, message=reason)
        logger.warning(f'任务 {task_id} 已中止: {reason}')
        return task_id

    def wait_stopped(self, timeout: float):
        thread = self._task_thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout)
            if thread.is_alive():
                logger.error(f'旧任务线程 {timeout}s 内未退出（存在双目标发布风险）')

    # ------------------------------------------------------------ 入口
    def execute(self, task_id: str, task_data: dict):
        """启动巡航任务（解析任务 JSON 后起线程执行）。"""
        waypoints = self._parse_waypoints(task_data)
        if not waypoints:
            self.events.publish(task_id, TaskEvent.ABORTED, message='任务无有效航点')
            return False
        with self._lock:
            if self.is_executing:
                self.events.publish(task_id, TaskEvent.REJECTED,
                                    message=f'已有任务 {self.current_task_id} 在执行')
                return False
            self.current_task_id = task_id
            self.is_executing = True
            self._stop_requested = False
            self.task_paused = False
            self.visited_waypoints = []
            self._task_thread = threading.Thread(
                target=self._run, args=(task_id, waypoints), daemon=True)
            self._task_thread.start()
        return True

    def stop(self, task_id: str = None):
        """App/ESTOP 请求停止当前任务。"""
        aborted = self.abort('App 请求停止任务')
        if aborted is not None:
            # 与 task_dispatcher 一致：停任务时发 /stop_planning 停止轨迹发送
            self.fc.publish_stop_planning()
        elif task_id:
            self.events.publish(task_id, TaskEvent.CANCELED, message='无在执行任务')
        return aborted

    # ------------------------------------------------------------ 解析
    @staticmethod
    def _parse_waypoints(task_data: dict):
        """兼容两种格式：App {points:[{x,y,z,height}]} 与 uav_service {cruises:[{pos}]}。"""
        wps = []
        if not isinstance(task_data, dict):
            return wps
        for p in task_data.get('points', []) or []:
            if not isinstance(p, dict):
                continue
            wps.append({
                'x': float(p.get('x', 0.0)),
                'y': float(p.get('y', 0.0)),
                'z': float(p.get('z', p.get('height', 0.0)) or 0.0),
                'd': float(p.get('d', 0.0) or 0.0),
            })
        for c in task_data.get('cruises', []) or []:
            pos = c.get('pos') if isinstance(c, dict) else None
            if isinstance(pos, dict):
                wps.append({
                    'x': float(pos.get('x', 0.0)),
                    'y': float(pos.get('y', 0.0)),
                    'z': float(pos.get('z', 0.0)),
                    'd': float(pos.get('d', 0.0) or 0.0),
                })
        return wps

    # ------------------------------------------------------------ 执行体
    def _run(self, task_id: str, waypoints: list):
        try:
            self.events.publish(task_id, TaskEvent.STARTED, progress=0,
                                message='任务已开始，正在启动导航服务 ego_planner…')
            self.executor.set_stop_action(False)

            # 切位置模式（与 uav_service _execute_task_thread 一致）
            self.fc.engage_position_mode()

            # 启动导航服务
            logger.info('启动ego_planner.service服务...')
            self.events.publish(task_id, TaskEvent.IN_PROGRESS, progress=0,
                                message='正在启动导航服务 ego_planner…')
            subprocess.run(['sudo', 'systemctl', 'start', UNIT_EGO_PLANNER], timeout=260)
            logger.info('启动ego_planner.service服务操作完成')
            self.events.publish(task_id, TaskEvent.IN_PROGRESS, progress=0,
                                message='导航服务已就绪，开始前往航点')

            same_point_retry = 0
            consec_goals = 0
            total = len(waypoints)

            for idx, pos in enumerate(waypoints):
                skipped = False
                while True:
                    # HOVER 暂停停靠门：停在当前航点等 CONTINUE
                    if self.task_paused:
                        logger.info(f'任务{task_id}已在第{idx + 1}个航点暂停，等待 CONTINUE 续航')
                        while self.task_paused and self.is_executing:
                            time.sleep(0.5)
                        if not self.is_executing or self.current_task_id != task_id:
                            logger.info(f'暂停任务{task_id}已被终止或替换，航线执行结束')
                            return
                        logger.info(f'收到续航指令，任务{task_id}继续第{idx + 1}个航点')
                        continue

                    if self._stop_requested or not self.is_executing \
                            or self.current_task_id != task_id:
                        logger.info(f'任务{task_id}已被平台指令中止或替换，退出航线执行')
                        return

                    result = self.executor.walk_to_pos_3d(pos, task_id=task_id)
                    if result.get('success', False):
                        same_point_retry = 0
                        consec_goals = 0
                        with self._lock:
                            self.visited_waypoints.append(pos)
                        break

                    msg = result.get('message', '')
                    if msg.startswith(GOAL_UNREACHABLE):
                        same_point_retry += 1
                        logger.warning(f'[航点失效] task={task_id} 航点{idx + 1}不可达, '
                                       f'同点重试={same_point_retry}/{WAYPOINT_MAX_RETRY}, '
                                       f'连续跨点失败={consec_goals}/{WAYPOINT_CONSEC_LIMIT}')
                        if same_point_retry >= WAYPOINT_MAX_RETRY:
                            same_point_retry = 0
                            consec_goals += 1
                            if consec_goals >= WAYPOINT_CONSEC_LIMIT:
                                # 连续多点不可达 → 终止任务并返航
                                self.events.publish(
                                    task_id, TaskEvent.ABORTED, progress=self._progress(idx, total),
                                    message=f'连续 {consec_goals} 个航点不可达，转入返航')
                                self._abort_and_return_home(task_id)
                                return
                            logger.warning(f'航点{idx + 1}已达重试上限，跳过该航点')
                            skipped = True
                            break
                        # 未达上限继续重试同一航点
                        continue

                    # STOPPED：即时指令接管时收尾已由其完成，静默退出
                    if msg.startswith(STOPPED):
                        if self.task_paused:
                            continue  # 回到停靠门逻辑
                        if not self.is_executing or self.current_task_id != task_id:
                            logger.info(f'任务{task_id}已被即时指令接管，退出航线执行')
                            return
                        # 其他停止来源：按失败收尾
                        logger.error(f'移动动作执行失败，按失败收尾处理: {msg}')
                        self.events.publish(
                            task_id, TaskEvent.ABORTED, progress=self._progress(idx, total),
                            message=f'移动失败，已转入返航/取消: {msg}')
                        self._abort_and_return_home(task_id)
                        return

                    # 其他失败（非不可达）：与连续多点不可达同一套收尾
                    logger.error(f'移动动作执行失败，按失败收尾处理: {msg}')
                    self.events.publish(
                        task_id, TaskEvent.ABORTED, progress=self._progress(idx, total),
                        message=f'移动失败，已转入返航/取消: {msg}')
                    self._abort_and_return_home(task_id)
                    return

                if skipped:
                    self.events.publish(
                        task_id, TaskEvent.IN_PROGRESS, progress=self._progress(idx, total),
                        message=f'第{idx + 1}个航点不可达，已跳过')
                    continue

                progress = self._progress(idx + 1, total)
                self.events.publish(
                    task_id, TaskEvent.IN_PROGRESS, progress=progress,
                    message=f'已完成第{idx + 1}/{total}个航点')
                logger.info(f'任务{task_id} 完成【第{idx + 1}/{total}个航点】')

            # 全部航点完成 → 原生降落收尾
            self._land_after_task(task_id)
            logger.info(f'执行巡航任务task_id={task_id}, 任务已完成')

            # 任务结束归档点云：/map_save 落盘后复制到 data/pcd/{yyyy-MM}/{yyyy-MM-dd}/
            # 只复制不启停 build_map_drone；失败不改变任务状态，仅随事件回传原因
            cloud_path, cloud_msg = self.pcd_archiver.save_and_archive(task_id)
            if cloud_path:
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message='任务已完成', cloudPath=cloud_path)
            else:
                logger.warning(f'任务{task_id}点云归档失败: {cloud_msg}')
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message=f'任务已完成（{cloud_msg}）',
                                    cloudError=cloud_msg)

        except Exception as e:
            logger.exception(f'下发巡航任务到无人机时出错: {str(e)}')
            self.events.publish(task_id, TaskEvent.ABORTED, message=str(e))
        finally:
            self._stop_ego_planner_service()
            # 仅当仍是本任务时才清状态，避免误清新任务的执行态
            with self._lock:
                if self.current_task_id == task_id:
                    self.is_executing = False
                    self.current_task_id = None
                    self.task_paused = False

    # ------------------------------------------------------------ 收尾
    def _land_after_task(self, task_id: str):
        """任务完成降落（对齐 task_dispatcher exec_land_command）。

        持续向 /goal_pose_3d 发布 map 原点 (0,0,0) 目标，由 ego_planner/traj_server
        收敛到原点并触发 SZD 慢速定点降落，等待 comms 完成触地监护与上锁。
        不直接发 /stop_planning / NAV_LAND，避免打断 SZD 造成落点偏移与快速下降。
        """
        logger.info('任务航点完成，开始原点降落流程（持续发布原点目标）')
        last_log_t = 0.0
        while self.is_executing:
            if self.telemetry.is_disarmed():
                logger.info('检测到已停桨，任务收尾降落完成并已上锁')
                self.events.publish(task_id, TaskEvent.LANDED, message='已降落上锁')
                return
            # 与停止置位互斥，避免停止瞬间再补发原点目标导致 comms 重新接受目标
            if not self.executor.publish_goal_if_running(
                    self.fc.make_goal_pose(0.0, 0.0, 0.0, 0.0)):
                logger.info('降落收尾收到停止指令，停止发布原点目标')
                return
            now = time.time()
            if now - last_log_t >= 5.0:
                last_log_t = now
                logger.info(f'等待原点慢速降落与上锁，当前位置: {self.telemetry.get_position()}')
            time.sleep(0.5)

    def _abort_and_return_home(self, task_id: str):
        """任务失败收尾：终止自身后，已起飞则触发直线返航，未起飞直接结束。"""
        with self._lock:
            was_airborne = self.telemetry.is_airborne()
            self.is_executing = False
            self.current_task_id = None
        self.executor.set_stop_action(True)
        if not was_airborne:
            logger.info('未起飞，失败收尾结束（不返航）')
            return
        if self.instant is not None:
            # 自身已置为非执行态，即时指令可接管；返航结果由即时指令上报
            self.instant.process('RTL', action_id=f'{task_id}_return')
        else:
            self.fc.publish_stop_planning()
            self.fc.land_native()

    def _stop_ego_planner_service(self):
        logger.info('停止ego_planner.service服务...')
        try:
            subprocess.Popen(['sudo', 'systemctl', 'stop', UNIT_EGO_PLANNER])
        except Exception as e:
            logger.error(f'停止 ego_planner 失败: {e}')
        logger.info('停止ego_planner.service服务操作完成')

    @staticmethod
    def _progress(done: int, total: int) -> int:
        if total <= 0:
            return 0
        return int(done * 100 / total)