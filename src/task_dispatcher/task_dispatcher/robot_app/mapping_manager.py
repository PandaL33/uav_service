#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""建图任务管理器（port of point_cloud_manager._processing_uav_task，手动飞模式）。

流程：
  启动 build_map_drone.service（fast_lio 采集）→ 等待人工遥控解锁起飞
  → 飞行采集 → 等待人工降落 → 调 /map_save 落盘 → 停止采集服务
  → 解析并经 /robot_app/pcd_map 分块发布给 App → 上报 COMPLETED

无文件服务器上传（uav_service 的上传/持久化逻辑不迁移）。
"""

import json
import logging
import os
import shutil
import subprocess
import threading
import time

from std_srvs.srv import Trigger

from .config import (BUILD_MAP_ARCHIVE_DIR, BUILD_MAP_FRAGMENT_DIR,
                     BUILD_MAP_START_DELAY, MAP_PCD_COMPRESS_PATH,
                     MAP_PCD_RAW_PATH, MAP_SAVE_TIMEOUT, PCD_FILE_PATH,
                     UNIT_BUILD_MAP)
from .offline_build_map import get_store
from .task_event import TaskEvent

logger = logging.getLogger('robot_app_service.mapping_manager')


class MappingManager:
    """建图任务（单任务运行，手动起飞/手动降落）。"""

    def __init__(self, node, telemetry, task_event_publisher, pcd_publisher,
                 map_manager=None, on_finished=None):
        self.node = node
        self.telemetry = telemetry
        self.events = task_event_publisher
        self.pcd_publisher = pcd_publisher
        self.map_manager = map_manager
        self.on_finished = on_finished
        self.map_name = None

        # 点云保存服务客户端（只创建一次，避免 WaitSet 溢出，与 uav_service 一致）
        self.map_save_client = node.create_client(Trigger, '/map_save')

        self._lock = threading.Lock()
        self.is_executing = False
        self.current_task_id = None
        self._stop_requested = False
        self._stop_should_save = True

    # ------------------------------------------------------------ 状态
    def is_running(self) -> bool:
        with self._lock:
            return self.is_executing

    def stop(self, task_id: str = None, save: bool = True):
        """结束/中止建图：save=True（App 点终止）按完成处理并保存有名称的地图；
        save=False（急停/服务退出）直接中止不保存。"""
        with self._lock:
            if not self.is_executing:
                if task_id:
                    self.events.publish(task_id, TaskEvent.CANCELED, message='无在建图任务')
                return None
            task_id = task_id or self.current_task_id
            self._stop_requested = True
            self._stop_should_save = save
        logger.warning(f'建图任务 {task_id} 已请求{"结束并保存" if save else "中止"}')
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
            self._stop_should_save = True
            try:
                get_store().mark_executing(task_id)
            except Exception as e:
                logger.warning(f'登记平台建图任务执行状态失败: {e}')
            threading.Thread(target=self._run, args=(task_id,), daemon=True).start()
        return True

    # ------------------------------------------------------------ 执行体
    def _run(self, task_id: str):
        try:
            self.events.publish(task_id, TaskEvent.STARTED,
                                message='建图任务已开始，正在启动建图服务…')

            # 1. 启动点云采集服务（互斥服务停止/雷达待机可能较久，超时与 systemd_utils 对齐）
            logger.info('启动build_map_drone.service服务...')
            try:
                subprocess.run(['sudo', 'systemctl', 'start', UNIT_BUILD_MAP], timeout=260)
            except Exception as e:
                logger.warning(f'启动 build_map_drone 异常: {e}')
            logger.info('启动build_map_drone.service服务操作完成')
            time.sleep(BUILD_MAP_START_DELAY)
            self.events.publish(task_id, TaskEvent.IN_PROGRESS,
                                message='采集中，完成后请点击终止保存')

            # 2. 建图不要求起飞：手持或飞行采集均可，点终止或飞行降落后结束
            logger.info('建图采集中（不要求起飞，可手持建图；等待终止或降落）...')
            wait_start = time.time()
            last_log = wait_start
            took_off = False
            while not self._stop_requested:
                takeoff_time, arming_state = \
                    self.telemetry.get_takeoff_time_and_arming_state()
                if takeoff_time > 0:
                    took_off = True
                # 仅当检测到本轮确实起飞过，再以“已降落”作为自动结束条件
                if took_off and takeoff_time == 0 and arming_state == 1:
                    logger.info('检测到无人机已降落，结束采集')
                    break
                if time.time() - last_log >= 10.0:
                    logger.info(f'建图采集中（已持续 {int(time.time() - wait_start)}s，'
                                f'arming={arming_state}，起飞标记={int(takeoff_time)}，'
                                f'点击终止即保存）')
                    last_log = time.time()
                time.sleep(1.0)

            def stop_collect_service(wait=False):
                logger.info('停止build_map_drone.service服务...')
                # ExecStop 不再自动 /map_save，仅做收尾与终止节点；需要保存时由本流程显式调用
                if wait:
                    try:
                        subprocess.run(['sudo', 'systemctl', 'stop', UNIT_BUILD_MAP],
                                       timeout=90)
                    except Exception as e:
                        logger.warning(f'停止build_map_drone.service异常: {e}')
                        try:
                            subprocess.Popen(['sudo', 'systemctl', 'stop', UNIT_BUILD_MAP])
                        except Exception:
                            pass
                else:
                    subprocess.Popen(['sudo', 'systemctl', 'stop', UNIT_BUILD_MAP])
                logger.info('停止build_map_drone.service服务操作完成')

            # 急停/服务退出等非用户终止：直接中止，不保存
            if self._stop_requested and not self._stop_should_save:
                self._abort_cleanup(task_id, '建图任务已中止')
                return

            # 保存点云会清空 Super-LIO 实时配准地图并使定位失效：空中点终止时先继续采集，
            # 等待落地加锁后再保存并停止服务，避免空中丢定位/丢建图数据
            if (self._stop_requested and self._stop_should_save and self.map_name
                    and not self.telemetry.is_disarmed()):
                logger.warning(f'建图任务 {task_id} 在空中请求保存，等待落地加锁后再保存')
                self.events.publish(task_id, TaskEvent.IN_PROGRESS,
                                    message='空中不保存地图，等待降落后上锁再保存…')
                while not self.telemetry.is_disarmed():
                    if not self._stop_should_save:
                        break
                    time.sleep(1.0)
                if not self._stop_should_save:
                    self._abort_cleanup(task_id, '建图任务已中止（未保存）')
                    return
                self.events.publish(task_id, TaskEvent.IN_PROGRESS,
                                    message='已落地加锁，开始保存地图')

            # 未填写地图名称：当做测试，不落盘、不归档、不发布到地图管理
            if not self.map_name:
                logger.info(f'建图任务 {task_id} 未填写地图名称，按测试处理（不保存）')
                stop_collect_service(wait=True)
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message='建图测试完成（未填写地图名称，不保存地图）',
                                    pointCount=0)
                return

            # 3. 显式调用 /map_save 保存点云（此时采集服务仍在运行；先删旧文件避免误判旧数据）
            try:
                if os.path.exists(MAP_PCD_RAW_PATH):
                    os.remove(MAP_PCD_RAW_PATH)
            except OSError as e:
                logger.warning(f'清理旧原始点云失败: {e}')
            saved = self._call_map_save()
            if not saved:
                stop_collect_service(wait=True)
                self.events.publish(task_id, TaskEvent.ABORTED,
                                    message='点云保存失败（/map_save 不可用或超时）')
                return
            # 等待 /map_save 把 test.pcd 完整写盘后，再停止采集服务
            if not self._wait_pcd_ready(MAP_PCD_RAW_PATH):
                logger.warning(f'点云文件未检测到稳定落盘: {MAP_PCD_RAW_PATH}')

            # 4. 同步停止采集服务（ExecStop 不保存，不会覆盖刚写完的点云）
            stop_collect_service(wait=True)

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

            # 6.1 另存建图产物（原始 PCD 分片 + compress 降采样点云）到任务关联目录
            arch_ok, arch_msg = self._archive_build_map(task_id)
            if not arch_ok:
                logger.warning(f'建图任务task_id={task_id}产物另存失败: {arch_msg}')

            # 6.2 平台下发的建图任务：登记本地完成，等待联网后按 resume_build_map 流程上传
            store = get_store()
            is_platform_task = store.is_platform_task(task_id)
            if is_platform_task:
                try:
                    store.mark_completed(task_id, map_name=self.map_name)
                except Exception as e:
                    logger.warning(f'登记平台建图任务完成状态失败: {e}')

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
            upload_note = '，点云已本地保存，联网后自动上传平台' if is_platform_task else ''
            if record:
                logger.info(f'建图任务task_id={task_id}完成，发布 {point_count} 点，'
                            f'地图 {record["name"]} 已归档')
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message=f'建图完成，共 {point_count} 点，'
                                            f'地图 {record["name"]}{upload_note}',
                                    pointCount=point_count)
            else:
                logger.warning(f'建图任务task_id={task_id}完成，'
                               f'但地图归档失败: {map_msg}')
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message=f'建图完成，共 {point_count} 点'
                                            f'（地图归档失败：{map_msg}）{upload_note}',
                                    pointCount=point_count)

        except Exception as e:
            logger.exception(f'建图任务执行异常: {str(e)}')
            self.events.publish(task_id, TaskEvent.ABORTED, message=str(e))
            try:
                subprocess.Popen(['sudo', 'systemctl', 'stop', UNIT_BUILD_MAP])
            except Exception:
                pass
        finally:
            try:
                store = get_store()
                if store.is_platform_task(task_id):
                    rec = store.get_task(task_id)
                    if rec and rec.get('status') == 'executing':
                        store.mark_aborted(
                            task_id,
                            '建图任务已中止' if self._stop_requested else '建图任务未完成')
            except Exception:
                pass
            with self._lock:
                self.is_executing = False
                self.current_task_id = None
            # 每次建图结束（完成/中止/异常）都清空累计实时点云，避免下一轮混入上一轮数据
            if self.on_finished is not None:
                try:
                    self.on_finished()
                except Exception as e:
                    logger.warning(f'建图结束清空实时点云缓存失败: {e}')

    # ------------------------------------------------------------ 工具
    def _archive_build_map(self, task_id: str):
        """另存建图产物到 <BUILD_MAP_ARCHIVE_DIR>/<task_id>/。

        复制 Super-LIO 的原始 PCD 分片目录（PCD/）和 compress 降采样点云
        （compress.pcd），并写 meta.json 记录任务/地图关联信息。
        原始分片会被下次建图清理，因此建图完成后立即调用。返回 (是否成功, 提示)。
        """
        dest = os.path.join(BUILD_MAP_ARCHIVE_DIR, task_id)
        try:
            os.makedirs(dest, exist_ok=True)

            # 1) 原始 PCD 分片（scans_*.pcd / filtered_scans_*.pcd / 同名 .txt 等）
            frag_count = 0
            frag_dir = BUILD_MAP_FRAGMENT_DIR
            if os.path.isdir(frag_dir):
                dst_frag = os.path.join(dest, 'PCD')
                # 重新建图时先清空旧分片目录，避免混入上一轮分片
                if os.path.isdir(dst_frag):
                    shutil.rmtree(dst_frag, ignore_errors=True)
                os.makedirs(dst_frag, exist_ok=True)
                for name in sorted(os.listdir(frag_dir)):
                    src = os.path.join(frag_dir, name)
                    if os.path.isfile(src):
                        shutil.copy2(src, os.path.join(dst_frag, name))
                        frag_count += 1
                logger.info(f'建图任务{task_id}PCD 分片已另存: {dst_frag}（{frag_count} 个文件）')
            else:
                logger.warning(f'PCD 分片目录不存在，跳过分片另存: {frag_dir}')

            # 2) compress 降采样点云
            compress_dst = os.path.join(dest, 'compress.pcd')
            compress_size = 0
            if os.path.isfile(MAP_PCD_COMPRESS_PATH):
                shutil.copy2(MAP_PCD_COMPRESS_PATH, compress_dst)
                compress_size = os.path.getsize(compress_dst)
                logger.info(f'建图任务{task_id}compress 点云已另存: {compress_dst}'
                            f'（{compress_size} 字节）')
            else:
                logger.warning(f'compress 点云不存在，跳过另存: {MAP_PCD_COMPRESS_PATH}')

            # 3) 任务/地图关联信息
            meta = {
                'task_id': task_id,
                'map_name': self.map_name or '',
                'created': time.strftime('%Y-%m-%d %H:%M:%S'),
                'fragment_dir_src': frag_dir,
                'fragment_count': frag_count,
                'compress_src': MAP_PCD_COMPRESS_PATH,
                'compress_path': compress_dst,
                'compress_size': compress_size,
            }
            with open(os.path.join(dest, 'meta.json'), 'w', encoding='utf-8') as f:
                json.dump(meta, f, ensure_ascii=False, indent=2)

            if frag_count == 0 and compress_size == 0:
                return False, f'未找到可分片的 PCD 或 compress 点云: {dest}'
            return True, dest
        except Exception as e:
            logger.exception(f'建图产物另存异常: {e}')
            return False, str(e)

    def _abort_cleanup(self, task_id: str, message: str):
        try:
            subprocess.Popen(['sudo', 'systemctl', 'stop', UNIT_BUILD_MAP])
        except Exception:
            pass
        self.events.publish(task_id, TaskEvent.CANCELED, message=message)
        logger.warning(message)

    def _wait_pcd_ready(self, path: str, timeout: float = 30.0) -> bool:
        """等待 /map_save 落盘文件写完：大小连续两次采样不变且大于最小有效大小。"""
        deadline = time.time() + timeout
        last_size = -1
        stable_checks = 0
        while time.time() < deadline:
            try:
                size = os.path.getsize(path) if os.path.isfile(path) else -1
            except OSError:
                size = -1
            if size > 64 and size == last_size:
                stable_checks += 1
                if stable_checks >= 2:
                    logger.info(f'点云文件已稳定落盘: {path}（{size} 字节）')
                    return True
            else:
                stable_checks = 0
                last_size = size
            time.sleep(0.5)
        return False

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