#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""平台数据桥：把 task_dispatcher 的平台通道数据同步给 robot_app（App 离线数据源）。

职责：
- 平台下发 SetCruiseTask 时，把平台任务转换为 App 可直接加载/执行的任务格式，
  持久化到 App 任务库（<TASKS_DATA_DIR>/<点云MD5>/tasks.json），App 端 TASKS:LOAD 即可看到；
- 平台巡检任务执行前下载/切换点云地图后，把当前 3dmap.pcd 归档到 App 地图库
  （<MAP_DATA_DIR>/<md5>/ 与 map.json），App 端 MAP:LIST 即可看到；
- 维护平台任务目录（<MAP_DATA_DIR>/platform_tasks.json），按 mapFileId 过滤；
- 权限/冲突守卫：平台任务执行期间拒绝 App 的起飞/任务/建图类指令，始终放行
  ESTOP / 停止类安全指令；平台执行任务前可抢占停止 App 侧巡航/建图。
"""

import hashlib
import json
import logging
import os
import threading
import time
from pathlib import Path

from . import config

logger = logging.getLogger('task_dispatcher.platform_bridge')

# 平台任务目录（按 mapFileId 索引，跨地图保存平台下发过的任务）
PLATFORM_TASKS_CATALOG = os.path.join(config.MAP_DATA_DIR, 'platform_tasks.json')

# 始终放行的安全类指令前缀
_SAFETY_KINDS = ('ESTOP',)
# 平台任务执行期间禁止的 App 指令大类（避免与平台任务抢占飞控）
_CONFLICT_KINDS = ('UAV', 'MODE', 'POWER', 'TASK', 'NAV', 'MAP', 'UAVCOMMAND')


def _file_md5(path):
    p = Path(path)
    if not p.exists():
        return None
    h = hashlib.md5()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


class PlatformBridge:
    """平台 <-> robot_app 数据与权限桥。"""

    def __init__(self):
        self._lock = threading.Lock()
        self.app_node = None
        self._platform_busy_provider = None

    # ------------------------------------------------------------ 挂接
    def attach_app_node(self, app_node):
        self.app_node = app_node

    def set_platform_busy_provider(self, provider):
        """provider() -> bool：task_dispatcher 是否正在执行平台任务。"""
        self._platform_busy_provider = provider

    def platform_busy(self) -> bool:
        try:
            return bool(self._platform_busy_provider()) if self._platform_busy_provider else False
        except Exception:
            return False

    # ------------------------------------------------------------ 平台任务同步
    def _read_catalog(self):
        try:
            with open(PLATFORM_TASKS_CATALOG, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if isinstance(data, dict):
                return data
            if isinstance(data, list):
                return {str(t.get('taskId')): t for t in data
                        if isinstance(t, dict) and t.get('taskId')}
        except FileNotFoundError:
            return {}
        except Exception as e:
            logger.warning(f'读取平台任务目录失败（按空处理）: {e}')
        return {}

    def _write_catalog(self, catalog):
        try:
            os.makedirs(os.path.dirname(PLATFORM_TASKS_CATALOG), exist_ok=True)
            tmp = PLATFORM_TASKS_CATALOG + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(catalog, f, ensure_ascii=False, indent=2)
            os.replace(tmp, PLATFORM_TASKS_CATALOG)
        except Exception as e:
            logger.error(f'写入平台任务目录失败: {e}')

    @staticmethod
    def _platform_to_app_task(body):
        """平台 body -> App 任务 dict（兼容 App 的 points 与 cruises 两种格式）。"""
        task_id = str(body.get('taskId', ''))
        points = []
        for c in body.get('cruises', []) or []:
            if not isinstance(c, dict):
                continue
            pos = c.get('pos') if isinstance(c.get('pos'), dict) else c
            points.append({
                'x': float(pos.get('x', 0.0) or 0.0),
                'y': float(pos.get('y', 0.0) or 0.0),
                'z': float(pos.get('z', 0.0) or 0.0),
                'd': float(pos.get('d', 0.0) or 0.0),
            })
        return {
            'id': task_id,
            'taskId': task_id,
            'name': body.get('taskName') or task_id,
            'taskName': body.get('taskName') or task_id,
            'points': points,
            'cruises': body.get('cruises', []) or [],
            'mapFileId': body.get('mapFileId', ''),
            'mapFileUri': body.get('mapFileUri', ''),
            'mapName': body.get('mapName', ''),
            'source': 'platform',
            'platform': True,
            'saved_ts': int(time.time() * 1000),
        }

    def on_platform_cruise_task(self, body):
        """平台 SetCruiseTask：写入平台任务目录，并同步到当前地图的 App 任务列表。"""
        if not isinstance(body, dict):
            return None
        task_id = str(body.get('taskId', '') or '')
        if not task_id:
            return None
        app_task = self._platform_to_app_task(body)
        with self._lock:
            catalog = self._read_catalog()
            catalog[task_id] = {
                'taskId': task_id,
                'mapFileId': body.get('mapFileId', ''),
                'mapFileUri': body.get('mapFileUri', ''),
                'mapName': body.get('mapName', ''),
                'taskName': body.get('taskName', ''),
                'app_task': app_task,
                'updated_ts': int(time.time() * 1000),
            }
            self._write_catalog(catalog)
            self._sync_tasks_to_current_map_locked(catalog)
        logger.info(f'平台任务已同步到 App 任务库: {task_id} ({app_task["name"]}, '
                    f'{len(app_task["points"])} 航点)')
        return app_task

    def _current_map_md5(self):
        return _file_md5(config.PCD_FILE_PATH)

    def _sync_tasks_to_current_map_locked(self, catalog):
        """把平台任务目录中匹配当前地图（或未指定地图）的任务投影到 App tasks.json。"""
        md5 = self._current_map_md5()
        if not md5:
            return 0
        path = Path(config.TASKS_DATA_DIR) / md5 / 'tasks.json'
        # 保留本地任务（source != platform），替换平台任务为最新目录内容
        local_tasks = []
        if path.exists():
            try:
                data = json.loads(path.read_text(encoding='utf-8'))
                if isinstance(data, list):
                    local_tasks = [t for t in data
                                   if isinstance(t, dict) and t.get('source') != 'platform']
            except Exception:
                local_tasks = []
        platform_tasks = []
        for tid, rec in catalog.items():
            app_task = rec.get('app_task') or {}
            t = dict(app_task)
            t['map_md5'] = md5
            platform_tasks.append(t)
        merged = platform_tasks + local_tasks
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = str(path) + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(merged, f, ensure_ascii=False)
        os.replace(tmp, path)
        return len(platform_tasks)

    def sync_platform_tasks(self):
        """把平台任务目录重新同步到当前地图任务列表，返回任务数量。"""
        with self._lock:
            catalog = self._read_catalog()
            return self._sync_tasks_to_current_map_locked(catalog)

    def list_platform_tasks(self):
        with self._lock:
            catalog = self._read_catalog()
        return [rec.get('app_task') for rec in catalog.values() if rec.get('app_task')]

    # ------------------------------------------------------------ 平台地图归档
    def on_platform_map_updated(self, map_file_id, map_file_uri=None, map_name=None):
        """平台任务下载并切换 3dmap.pcd 后，把当前地图归档到 App 地图库。"""
        md5 = self._current_map_md5()
        if not md5:
            return None
        try:
            if self.app_node is not None and getattr(self.app_node, 'map_manager', None) is not None:
                record, msg = self.app_node.map_manager.save_map(name=map_name or map_file_id)
                if record:
                    logger.info(f'平台地图已归档到 App 地图库: {record.get("name")} md5={md5}')
                    # 归档后把平台任务投影到该地图
                    self.sync_platform_tasks()
                    return record
                logger.warning(f'平台地图归档失败: {msg}')
            else:
                logger.warning('App 节点尚未就绪，跳过平台地图归档')
        except Exception as e:
            logger.error(f'平台地图归档异常: {e}')
        return None

    def list_platform_maps(self):
        if self.app_node is not None and getattr(self.app_node, 'map_manager', None) is not None:
            try:
                return self.app_node.map_manager.list_maps()
            except Exception as e:
                logger.warning(f'读取 App 地图列表失败: {e}')
        return []

    # ------------------------------------------------------------ 权限/冲突守卫
    def check_app_command(self, raw):
        """返回 (allowed, reason)。平台任务执行期间拒绝 App 的飞控/任务/建图指令，
        始终放行 ESTOP 与停止类指令。"""
        raw = (raw or '').strip()
        if not raw:
            return True, ''
        parts = raw.split(':')
        kind = parts[0].upper()
        if kind in _SAFETY_KINDS:
            return True, ''
        # 停止类指令始终放行
        if kind == 'TASK' and len(parts) > 1 and parts[1].upper() == 'STOP':
            return True, ''
        if kind == 'MAP' and len(parts) > 1 and parts[1].upper() == 'STOP':
            return True, ''
        if kind == 'FLIGHT':
            return True, ''
        if self.platform_busy() and kind in _CONFLICT_KINDS:
            return False, '平台任务执行中，App 指令被拒绝: ' + kind
        return True, ''

    def preempt_app(self, reason='平台任务执行'):
        """平台开始执行任务前，停止 App 侧的巡航/建图/指点飞行。"""
        node = self.app_node
        if node is None:
            return
        try:
            if getattr(node, 'cruise', None) is not None:
                node.cruise.stop()
        except Exception as e:
            logger.warning(f'抢占停止 App 巡航失败: {e}')
        try:
            if getattr(node, 'mapping', None) is not None:
                node.mapping.stop()
        except Exception as e:
            logger.warning(f'抢占停止 App 建图失败: {e}')
        try:
            if getattr(node, 'goal_executor', None) is not None:
                node.goal_executor.set_stop_action(True)
        except Exception as e:
            logger.warning(f'停止 App 航点执行失败: {e}')
        logger.info(f'平台任务已抢占 App 控制权: {reason}')

    def status(self):
        busy = self.platform_busy()
        return {
            'platform_busy': busy,
            'platform_task_count': len(self.list_platform_tasks()),
            'map_count': len(self.list_platform_maps()),
        }
