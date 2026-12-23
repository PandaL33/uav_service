#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""建图任务管理器（port of point_cloud_manager._processing_uav_task，手动飞模式）。

流程：
  启动 build_map_drone.service（fast_lio 采集）→ 等待人工遥控解锁起飞
  → 飞行采集 → 等待人工降落 → 调 /map_save 落盘 → 停止采集服务
  → 解析并经 /robot_app/pcd_map 分块发布给 App → 上报 COMPLETED

无文件服务器上传（uav_service 的上传/持久化逻辑不迁移）。
"""

import logging
import os
import subprocess
import threading
import time

from std_srvs.srv import Trigger

from .config import (BUILD_MAP_START_DELAY, MAP_SAVE_TIMEOUT, PCD_FILE_PATH,
                     UNIT_BUILD_MAP)
from .task_event import TaskEvent

logger = logging.getLogger('robot_app_service.mapping_manager')


class MappingManager:
    """建图任务（单任务运行，手动起飞/手动降落）。"""

    def __init__(self, node, telemetry, task_event_publisher, pcd_publisher,
                 map_manager=None):
        self.node = node
        self.telemetry = telemetry
        self.events = task_event_publisher
        self.pcd_publisher = pcd_publisher
        self.map_manager = map_manager
        self.map_name = None

        # 点云保存服务客户端（只创建一次，避免 WaitSet 溢出，与 uav_service 一致）
        self.map_save_client = node.create_client(Trigger, '/map_save')

        self._lock = threading.Lock()
        self.is_executing = False
        self.current_task_id = None
        self._stop_requested = False

    # ------------------------------------------------------------ 状态
    def is_running(self) -> bool:
        with self._lock:
            return self.is_executing

    def stop(self, task_id: str = None):
        """中止建图（停止采集服务并复位状态）。"""
        with self._lock:
            if not self.is_executing:
                if task_id:
                    self.events.publish(task_id, TaskEvent.CANCELED, message='无在建图任务')
                return None
            task_id = task_id or self.current_task_id
            self._stop_requested = True
        logger.warning(f'建图任务 {task_id} 已请求中止')
        return task_id

    # ------------------------------------------------------------ 入口
    def start(self, task_id: str, map_name: str = None) -> bool:
        with self._lock:
            if self.is_executing:
                self.events.publish(task_id, TaskEvent.REJECTED,
                                    message=f'已有建图任务 {self.current_task_id} 在执行')
                return False
            self.is_executing = True
            self.current_task_id = task_id
            self.map_name = (map_name or '').strip() or None
            self._stop_requested = False
            threading.Thread(target=self._run, args=(task_id,), daemon=True).start()
        return True

    # ------------------------------------------------------------ 执行体
    def _run(self, task_id: str):
        try:
            self.events.publish(task_id, TaskEvent.STARTED, message='建图任务已开始，等待起飞')

            # 1. 启动点云采集服务
            logger.info('启动build_map_drone.service服务...')
            subprocess.run(['sudo', 'systemctl', 'start', UNIT_BUILD_MAP], timeout=30)
            logger.info('启动build_map_drone.service服务操作完成')
            time.sleep(BUILD_MAP_START_DELAY)

            # 2. 等待人工遥控解锁起飞
            logger.info('等待无人机解锁并起飞...')
            wait_start = time.time()
            last_log = wait_start
            while not self._stop_requested:
                takeoff_time, arming_state = \
                    self.telemetry.get_takeoff_time_and_arming_state()
                if takeoff_time > 0 and arming_state == 2:
                    break
                if time.time() - last_log >= 10.0:
                    logger.info(f'等待无人机解锁并起飞（已等待 {int(time.time() - wait_start)}s，'
                                f'arming={arming_state}，起飞标记={int(takeoff_time)}）')
                    last_log = time.time()
                time.sleep(1.0)
            if self._stop_requested:
                self._abort_cleanup(task_id, '建图任务已被中止（起飞前）')
                return
            logger.info('检测到无人机已起飞，进入采集阶段')
            self.events.publish(task_id, TaskEvent.IN_PROGRESS,
                                message='飞行采集中，完成后请降落')

            # 3. 等待人工降落（arming=1 且 takeoff_time 归零）
            logger.info('等待无人机降落...')
            wait_start = time.time()
            last_log = wait_start
            while not self._stop_requested:
                takeoff_time, arming_state = \
                    self.telemetry.get_takeoff_time_and_arming_state()
                if takeoff_time == 0 and arming_state == 1:
                    break
                if time.time() - last_log >= 10.0:
                    logger.info(f'等待无人机降落（已等待 {int(time.time() - wait_start)}s，'
                                f'arming={arming_state}，起飞标记={int(takeoff_time)}）')
                    last_log = time.time()
                time.sleep(1.0)
            if self._stop_requested:
                self._abort_cleanup(task_id, '建图任务已被中止（飞行中）')
                return
            logger.info('无人机已经降落，开始处理点云')

            # 4. 调 /map_save 保存点云（停止采集服务前先落盘）
            saved = self._call_map_save()

            # 5. 停止采集服务
            logger.info('停止build_map_drone.service服务...')
            subprocess.Popen(['sudo', 'systemctl', 'stop', UNIT_BUILD_MAP])
            logger.info('停止build_map_drone.service服务操作完成')

            if not saved:
                self.events.publish(task_id, TaskEvent.ABORTED,
                                    message='点云保存失败（/map_save 不可用或超时）')
                return

            # 6. 点云处理：降采样 → 裁剪 → 压缩点云落盘并复制为默认点云
            if self.map_manager is None:
                self.events.publish(task_id, TaskEvent.ABORTED,
                                    message='地图管理器未初始化，无法处理点云')
                return
            self.events.publish(task_id, TaskEvent.IN_PROGRESS,
                                message='点云处理中')
            try:
                ok, proc_msg, raster_pts = self.map_manager.process_map_data()
            except Exception as e:
                ok, proc_msg, raster_pts = False, str(e), None
                logger.exception('点云处理异常')
            if not ok:
                self.events.publish(task_id, TaskEvent.ABORTED,
                                    message='点云处理失败：' + proc_msg)
                return

            # 7. 发布处理后的默认点云给 App
            if not os.path.exists(PCD_FILE_PATH):
                self.events.publish(task_id, TaskEvent.ABORTED,
                                    message=f'点云文件不存在: {PCD_FILE_PATH}')
                return

            self.events.publish(task_id, TaskEvent.IN_PROGRESS,
                                message='点云发布中')
            point_count = self.pcd_publisher.publish_pcd_map(PCD_FILE_PATH)
            if point_count <= 0:
                self.events.publish(task_id, TaskEvent.ABORTED,
                                    message='点云为空或发布失败')
                return

            # 8. 归档地图（pcd + 栅格 jpg + map.json 元信息），失败不改变建图完成状态
            record = None
            map_msg = ''
            if self.map_manager is not None:
                try:
                    record, map_msg = self.map_manager.save_map(
                        name=self.map_name, raster_points=raster_pts)
                except Exception as e:
                    record = None
                    map_msg = str(e)
                    logger.error(f'地图归档异常: {e}')
            if record:
                logger.info(f'建图任务task_id={task_id}完成，发布 {point_count} 点，'
                            f'地图 {record["name"]} 已归档')
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message=f'建图完成，共 {point_count} 点，'
                                            f'地图 {record["name"]}',
                                    pointCount=point_count)
            else:
                logger.warning(f'建图任务task_id={task_id}完成，'
                               f'但地图归档失败: {map_msg}')
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message=f'建图完成，共 {point_count} 点'
                                            f'（地图归档失败：{map_msg}）',
                                    pointCount=point_count)

        except Exception as e:
            logger.exception(f'建图任务执行异常: {str(e)}')
            self.events.publish(task_id, TaskEvent.ABORTED, message=str(e))
            try:
                subprocess.Popen(['sudo', 'systemctl', 'stop', UNIT_BUILD_MAP])
            except Exception:
                pass
        finally:
            with self._lock:
                self.is_executing = False
                self.current_task_id = None

    # ------------------------------------------------------------ 工具
    def _abort_cleanup(self, task_id: str, message: str):
        try:
            subprocess.Popen(['sudo', 'systemctl', 'stop', UNIT_BUILD_MAP])
        except Exception:
            pass
        self.events.publish(task_id, TaskEvent.CANCELED, message=message)
        logger.warning(message)

    def _call_map_save(self) -> bool:
        """调用 /map_save（任务线程中轮询 future，主线程 executor 处理响应）。"""
        if not self.map_save_client.wait_for_service(timeout_sec=5.0):
            logger.error('点云保存服务 /map_save 不可用')
            return False
        future = self.map_save_client.call_async(Trigger.Request())
        deadline = time.time() + MAP_SAVE_TIMEOUT
        while not future.done() and time.time() < deadline:
            time.sleep(0.1)
        if not future.done():
            logger.error(f'点云保存服务调用超时（{MAP_SAVE_TIMEOUT}s）')
            return False
        result = future.result()
        if result is not None and result.success:
            logger.info('点云保存成功')
            return True
        logger.error(f'点云保存失败: {result.message if result else "无响应"}')
        return False