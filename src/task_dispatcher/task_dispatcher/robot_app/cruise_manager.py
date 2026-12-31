#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""巡航/导航任务管理器（port of cruise_uav_task_manager，去除机库/MQTT/算法/录像）。

流程（对齐 uav_service uav 模式）：
  上报 STARTED → 切位置模式 → 启动 ego_planner.service（已运行则复用，仅允许 disarm 状态启动）→
  逐航点执行（/goal_pose_3d，含 HOVER 暂停停靠、不可达降级）→
  完成后原点降落（/goal_pose_3d 发布原点目标，等待 SZD 慢降 + comms 落地监护上锁）→
  地面加锁时保存点云并退出导航；空中终止/换任务则保持导航运行、不保存点云

失效降级（对齐编排侧规则）：
- 同一航点不可达重试 >= WAYPOINT_MAX_RETRY → 跳过该航点，consec += 1
- 连续不同航点不可达 >= WAYPOINT_CONSEC_LIMIT → 终止任务并触发直线返航
- 其他移动失败：已起飞则返航，否则直接取消

任务 JSON（App TASK:EXEC 下发，坐标为 ENU 米）：
    {"taskId": "...", "points": [{"x":1.0,"y":2.0,"z":30.0,"d":0.0}, ...]}
兼容 uav_service 格式 {"cruises": [{"pos": {...}}]}
"""

import logging
import math
import os
import shutil
import subprocess
import threading
import time

from .config import (WAYPOINT_CONSEC_LIMIT, WAYPOINT_MAX_RETRY,
                     UNIT_EGO_PLANNER)
from .goal_executor import GOAL_UNREACHABLE, STOPPED
from .pcd_archive import PcdArchiver
from .systemd_utils import unit_state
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
        """兼容三种格式：Web 航线 schema {waypoints:[{x,y,z,d,speed,key,endActions}]}、
        App {points:[{x,y,z,d,speed,key,endActions}]} 与 uav_service {cruises:[{pos, endActions}]}，
        并统一解析 defaultSpeed / speed / key / endActions，按 uav_route.schema.json 语义保留。
        """
        wps = []
        if not isinstance(task_data, dict):
            return wps

        # 唯一航线 schema（uav_route.schema.json）根字段校验：schema/version/frame/count
        schema = task_data.get('schema')
        if schema is not None and schema != 'uav.route':
            logger.error(f'未知航线 schema={schema}，拒绝执行')
            return wps
        version = task_data.get('version')
        if version is not None:
            try:
                ver_ok = int(version) == 1
            except (TypeError, ValueError):
                ver_ok = False
            if not ver_ok:
                logger.error(f'不支持的航线 schema version={version}，拒绝执行')
                return wps
        frame = task_data.get('frame')
        if frame is not None and frame != 'map':
            logger.error(f'不支持的航线坐标系 frame={frame}（仅支持 map），拒绝执行')
            return wps

        raw_waypoints = task_data.get('waypoints')
        if isinstance(raw_waypoints, list) and task_data.get('count') is not None:
            try:
                declared = int(task_data.get('count'))
            except (TypeError, ValueError):
                declared = -1
            if declared != len(raw_waypoints):
                logger.error(f"航线 count={task_data.get('count')} 与实际航点数 "
                             f"{len(raw_waypoints)} 不一致，拒绝执行")
                return wps

        default_speed = None
        raw_default = task_data.get('defaultSpeed')
        if raw_default is not None:
            try:
                v = float(raw_default)
                if math.isfinite(v) and v > 0:
                    default_speed = v
            except (TypeError, ValueError):
                pass

        def _speed_of(raw):
            if raw is None:
                return default_speed
            try:
                v = float(raw)
                if math.isfinite(v) and v > 0:
                    return v
            except (TypeError, ValueError):
                pass
            return default_speed

        def _actions_of(raw):
            if not isinstance(raw, list):
                return []
            return [dict(a) for a in raw if isinstance(a, dict)]

        raw_points = raw_waypoints if isinstance(raw_waypoints, list) else (
            task_data.get('points', []) or [])
        for p in raw_points:
            if not isinstance(p, dict):
                continue
            wps.append({
                'x': float(p.get('x', 0.0)),
                'y': float(p.get('y', 0.0)),
                'z': float(p.get('z', p.get('height', 0.0)) or 0.0),
                'd': float(p.get('d', 0.0) or 0.0),
                'speed': _speed_of(p.get('speed')),
                'key': bool(p.get('key', False)),
                'endActions': _actions_of(p.get('endActions')),
            })
        for c in task_data.get('cruises', []) or []:
            pos = c.get('pos') if isinstance(c, dict) else None
            if isinstance(pos, dict):
                wps.append({
                    'x': float(pos.get('x', 0.0)),
                    'y': float(pos.get('y', 0.0)),
                    'z': float(pos.get('z', 0.0)),
                    'd': float(pos.get('d', 0.0) or 0.0),
                    'speed': _speed_of(pos.get('speed', c.get('speed'))),
                    'key': bool(pos.get('key', c.get('key', False))),
                    'endActions': _actions_of(c.get('endActions')
                                              if isinstance(c.get('endActions'), list)
                                              else pos.get('endActions')),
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

            # 启动导航服务（后台轮询并每秒上报启动进度，避免长时间无反馈后突然起飞）
            self.events.publish(task_id, TaskEvent.IN_PROGRESS, progress=0,
                                message='正在启动导航服务 ego_planner…')
            if not self._start_ego_planner_service(task_id):
                return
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

                    # 逐航点速度：前往该航点前经 /goal_vel_max 调速（Web 格式 speed）
                    if pos.get('speed'):
                        self.fc.set_speed(pos['speed'])

                    result = self.executor.walk_to_pos_3d(pos, task_id=task_id)
                    if result.get('success', False):
                        same_point_retry = 0
                        consec_goals = 0
                        with self._lock:
                            self.visited_waypoints.append(pos)
                        if pos.get('key'):
                            logger.info(f'任务{task_id} 到达关键点(key=true) 第{idx + 1}个航点')
                        if not self._run_end_actions(task_id, idx, total, pos):
                            return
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

            # 全部航点完成 → 原生降落收尾；只有落地并上锁后才保存点云并退出导航。
            # 空中被终止/换任务时保持导航运行、不保存（保存会清空 Super-LIO 实时地图，
            # 使定位失效，导致后续换任务或返航不可用）。
            landed = self._land_after_task(task_id)
            if not landed:
                logger.info(f'任务{task_id}空中结束，保持导航运行、不保存点云，等待后续任务或返航')
                return
            if not self.telemetry.is_disarmed():
                logger.warning(f'任务{task_id}结束但未在地面加锁，保持导航运行、不保存点云')
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message='任务已完成（未在地面加锁，点云未保存，导航保持运行）')
                return
            logger.info(f'执行巡航任务task_id={task_id}, 任务已完成并落地加锁')

            # 地面加锁后才归档点云：/map_save 会清空 Super-LIO 实时配准地图并使定位失效，
            # 这是设计行为；保存归档后随即退出导航服务，需要导航时重新启动
            cloud_path, cloud_msg = self.pcd_archiver.save_and_archive(task_id)
            if cloud_path:
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message='任务已完成', cloudPath=cloud_path)
            else:
                logger.warning(f'任务{task_id}点云归档失败: {cloud_msg}')
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message=f'任务已完成（{cloud_msg}）',
                                    cloudError=cloud_msg)
            # 任务完成并已上锁后关闭导航服务，避免任务结束后仍显示/占用导航服务
            self._stop_ego_after_task()

        except Exception as e:
            logger.exception(f'下发巡航任务到无人机时出错: {str(e)}')
            self.events.publish(task_id, TaskEvent.ABORTED, message=str(e))
        finally:
            # 仅当仍是本任务时才清状态，避免误清新任务的执行态
            owns_task = False
            with self._lock:
                if self.current_task_id == task_id:
                    owns_task = True
                    self.is_executing = False
                    self.current_task_id = None
                    self.task_paused = False
            # 地面加锁结束（起飞前取消/异常）时关闭导航；空中结束保持导航运行
            if owns_task and self.telemetry.is_disarmed():
                self._stop_ego_after_task()

    # ------------------------------------------------------------ 收尾
    def _stop_ego_after_task(self):
        """任务完成上锁后关闭导航服务；失败只记日志，不影响任务完成状态。"""
        try:
            if not self.telemetry.is_disarmed():
                logger.warning('任务结束但无人机未上锁，跳过关闭导航服务')
                return
            if unit_state(UNIT_EGO_PLANNER) != 'active':
                return
            rc = subprocess.run(['sudo', 'systemctl', 'stop', UNIT_EGO_PLANNER],
                                timeout=20).returncode
            if rc == 0:
                logger.info('任务结束已关闭导航服务 ego_planner')
            else:
                logger.warning(f'任务结束关闭导航服务失败（systemctl exit={rc}）')
        except Exception as e:
            logger.warning(f'任务结束关闭导航服务异常: {e}')
        try:
            self.node.publish_service_state()
        except Exception:
            pass

    def _land_after_task(self, task_id: str) -> bool:
        """任务完成降落并等待上锁；返回 True 表示已落地加锁，False 表示空中被终止。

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
                return True
            # 与停止置位互斥，避免停止瞬间再补发原点目标导致 comms 重新接受目标
            if not self.executor.publish_goal_if_running(
                    self.fc.make_goal_pose(0.0, 0.0, 0.0, 0.0)):
                logger.info('降落收尾收到停止指令，保持导航运行并停止发布原点目标')
                return False
            now = time.time()
            if now - last_log_t >= 5.0:
                last_log_t = now
                logger.info(f'等待原点慢速降落与上锁，当前位置: {self.telemetry.get_position()}')
            time.sleep(0.5)
        return False

    def _abort_and_return_home(self, task_id: str):
        """任务失败收尾：终止自身后，已起飞则触发直线返航，未起飞直接结束。"""
        with self._lock:
            was_airborne = self.telemetry.is_airborne()
            self.is_executing = False
            self.current_task_id = None
        self.executor.set_stop_action(True)
        if not was_airborne:
            logger.info('未起飞，失败收尾结束（不返航）')
            # 地面加锁时退出导航；空中失败/终止保持导航运行，便于换任务或返航
            if self.telemetry.is_disarmed():
                self._stop_ego_after_task()
            return
        if self.instant is not None:
            # 自身已置为非执行态，即时指令可接管；返航结果由即时指令上报
            self.instant.process('RTL', action_id=f'{task_id}_return')
        else:
            self.fc.publish_stop_planning()
            self.fc.land_native()

    # ------------------------------------------------------------ 到达动作
    def _run_end_actions(self, task_id: str, idx: int, total: int, pos: dict) -> bool:
        """执行航点到达动作（Web 格式 endActions：stay/snap）。

        返回 False 表示任务已被停止/中止，调用方应直接退出执行体。
        单个动作失败按 Web 约定的 onFailed=skip 跳过并继续后续动作；
        暂停时提前结束剩余动作，由下一航点进入暂停停靠门等待 CONTINUE。
        """
        actions = pos.get('endActions') or []
        for act in actions:
            if self._stop_requested or not self.is_executing \
                    or self.current_task_id != task_id:
                return False
            if self.task_paused:
                return True
            if not isinstance(act, dict):
                continue
            name = str(act.get('actName') or '').strip().lower()
            argv = act.get('argv') if isinstance(act.get('argv'), dict) else {}
            if not name:
                continue
            progress = self._progress(idx, total)
            if name == 'stay':
                try:
                    duration_ms = float(argv.get('duration', 0) or 0)
                except (TypeError, ValueError):
                    duration_ms = 0.0
                if not math.isfinite(duration_ms) or duration_ms <= 0:
                    logger.warning(f'第{idx + 1}个航点 stay 动作 duration 无效({argv.get("duration")})，跳过')
                    continue
                logger.info(f'第{idx + 1}个航点执行 stay：悬停 {duration_ms / 1000.0:.1f}s')
                self.events.publish(
                    task_id, TaskEvent.IN_PROGRESS, progress=progress,
                    message=f'第{idx + 1}个航点到达，悬停等待 {duration_ms / 1000.0:.1f}s')
                # 持续重发当前航点目标保持定点悬停，同时响应停止/暂停
                hold_pose = self.fc.make_goal_pose(
                    pos['x'], pos['y'], pos['z'], pos.get('d', 0.0))
                deadline = time.time() + duration_ms / 1000.0
                while time.time() < deadline:
                    if self._stop_requested or not self.is_executing \
                            or self.current_task_id != task_id:
                        return False
                    if self.task_paused:
                        return True
                    if not self.executor.publish_goal_if_running(hold_pose):
                        if self.task_paused:
                            return True
                        return False
                    time.sleep(0.5)
            elif name in ('snap', 'rtspsnap'):
                logger.info(f'第{idx + 1}个航点执行 snap 抓拍')
                path = self._capture_snapshot(task_id, idx)
                if path:
                    self.events.publish(
                        task_id, TaskEvent.IN_PROGRESS, progress=progress,
                        message=f'第{idx + 1}个航点抓拍完成: {path}', snapshotPath=path)
                else:
                    # Web 规划页生成 onFailed=skip：抓拍失败不中断任务
                    logger.warning(f'第{idx + 1}个航点 snap 抓拍失败，按 skip 跳过')
                    self.events.publish(
                        task_id, TaskEvent.IN_PROGRESS, progress=progress,
                        message=f'第{idx + 1}个航点抓拍失败，已按 skip 跳过')
            else:
                logger.warning(f'第{idx + 1}个航点到达动作 {name} 不在 Web schema(stay/snap) 内，按 skip 跳过')
                self.events.publish(
                    task_id, TaskEvent.IN_PROGRESS, progress=progress,
                    message=f'不支持的到达动作 {name}，已跳过')
        return True

    @staticmethod
    def _snapshot_rtsp_url() -> str:
        url = (os.environ.get('SIM_CAMERA01_URL')
               or os.environ.get('CAMERA01_URL') or '').strip()
        if url:
            return url
        try:
            from task_dispatcher import config as td_config
            if not getattr(td_config, 'ENABLE_VIDEO', True):
                return ''
            return str(getattr(td_config, 'CAMERA01_URL', '') or '').strip()
        except Exception:
            return ''

    def _capture_snapshot(self, task_id: str, idx: int):
        """snap 到达动作：从当前相机 RTSP 抓拍一帧保存到本地，失败返回 None。"""
        url = self._snapshot_rtsp_url()
        if not url:
            logger.warning('snap 抓拍失败：未配置相机 RTSP URL（CAMERA01_URL/SIM_CAMERA01_URL）')
            return None
        out_dir = os.path.expanduser('~/slam_data/rtsp')
        try:
            os.makedirs(out_dir, exist_ok=True)
        except Exception as exc:
            logger.warning(f'snap 创建抓拍目录失败: {exc}')
            return None
        safe_task = ''.join(ch if ch.isalnum() or ch in '-_' else '_' for ch in str(task_id or 'task'))
        path = os.path.join(out_dir, f'snap_{safe_task}_{idx + 1}_{time.strftime("%Y%m%d_%H%M%S")}.jpg')
        # 优先 OpenCV（在线真机环境已带）；不可用时退回 ffmpeg 单帧抓拍
        try:
            import cv2  # type: ignore
            cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
            frame = None
            if cap.isOpened():
                for _ in range(8):
                    ok, img = cap.read()
                    if ok and img is not None:
                        frame = img
                        break
                cap.release()
            if frame is not None:
                if cv2.imwrite(path, frame) and os.path.getsize(path) > 0:
                    logger.info(f'snap 抓拍成功(cv2): {path}')
                    return path
        except Exception as exc:
            logger.debug(f'snap cv2 抓拍不可用，尝试 ffmpeg: {exc}')
        ffmpeg = shutil.which('ffmpeg')
        if ffmpeg:
            try:
                proc = subprocess.run(
                    [ffmpeg, '-hide_banner', '-loglevel', 'error', '-y',
                     '-rtsp_transport', 'tcp', '-i', url,
                     '-frames:v', '1', '-q:v', '2', path],
                    timeout=10, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                if proc.returncode == 0 and os.path.exists(path) and os.path.getsize(path) > 0:
                    logger.info(f'snap 抓拍成功(ffmpeg): {path}')
                    return path
                logger.warning(f'snap ffmpeg 抓拍失败 rc={proc.returncode}: '
                               f'{proc.stderr.decode("utf-8", "ignore")[:200]}')
            except Exception as exc:
                logger.warning(f'snap ffmpeg 抓拍异常: {exc}')
        try:
            if os.path.exists(path):
                os.remove(path)
        except Exception:
            pass
        return None

    def _start_ego_planner_service(self, task_id: str) -> bool:
        """启动 ego_planner 并等待话题/定位真正就绪，期间每秒上报启动进度。

        返回 False 表示启动期间任务被终止/替换；超时或 systemctl 失败抛异常。
        """
        logger.info('检查ego_planner.service服务...')
        start_t = time.monotonic()
        last_report = -1
        last_reason = ''
        need_start = unit_state(UNIT_EGO_PLANNER) != 'active'
        if need_start:
            # 仅首次启动需要地面加锁；导航已在运行时允许空中直接复用，便于换任务/返航
            if not self.telemetry.is_disarmed():
                raise RuntimeError('仅允许在未解锁(disarm)状态下启动导航服务，请先上锁后再执行任务')
            proc = subprocess.Popen(['sudo', 'systemctl', 'start', UNIT_EGO_PLANNER])
            while proc.poll() is None:
                if self._stop_requested or not self.is_executing \
                        or self.current_task_id != task_id:
                    logger.info(f'任务{task_id}在启动导航服务阶段被终止，停止等待')
                    return False
                elapsed = int(time.monotonic() - start_t)
                if elapsed > 260:
                    proc.kill()
                    raise RuntimeError('启动导航服务 ego_planner 超时（260s）')
                if elapsed != last_report:
                    last_report = elapsed
                    self.events.publish(
                        task_id, TaskEvent.IN_PROGRESS, progress=0,
                        message=f'正在启动导航服务 ego_planner… 已等待 {elapsed}s')
                time.sleep(0.2)
            rc = proc.returncode
            if rc != 0:
                raise RuntimeError(f'启动导航服务 ego_planner 失败（systemctl exit={rc}）')
            logger.info(f'启动ego_planner.service服务操作完成，耗时 {time.monotonic() - start_t:.1f}s')
        # systemd active 不代表规划器/定位可用：等待轨迹发布者、目标订阅者与定位话题就绪
        while True:
            if self._stop_requested or not self.is_executing \
                    or self.current_task_id != task_id:
                logger.info(f'任务{task_id}在等待导航就绪阶段被终止，停止等待')
                return False
            reason = self.node.ego_planner_not_ready_reason()
            if not reason:
                break
            elapsed = int(time.monotonic() - start_t)
            if elapsed > 260:
                raise RuntimeError(f'导航服务未就绪（260s）：{reason}')
            if elapsed != last_report or reason != last_reason:
                last_report = elapsed
                last_reason = reason
                suffix = '' if reason == '服务未启动' else f'（{reason}）'
                self.events.publish(
                    task_id, TaskEvent.IN_PROGRESS, progress=0,
                    message=f'正在启动导航服务 ego_planner… 已等待 {elapsed}s{suffix}')
            time.sleep(0.3)
        if need_start:
            logger.info(f'导航服务已就绪，耗时 {time.monotonic() - start_t:.1f}s')
        else:
            logger.info('ego_planner.service 已运行且话题/定位就绪，直接复用')
            self.events.publish(task_id, TaskEvent.IN_PROGRESS, progress=0,
                                message='导航服务已运行，开始前往航点')
        return True

    @staticmethod
    def _progress(done: int, total: int) -> int:
        if total <= 0:
            return 0
        return int(done * 100 / total)