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
import math
import os
import threading
import time
from pathlib import Path

from . import config
from .offline_build_map import get_store
from .task_event import TaskEvent

logger = logging.getLogger('task_dispatcher.platform_bridge')

# 平台任务目录（按 mapFileId 索引，跨地图保存平台下发过的任务）
PLATFORM_TASKS_CATALOG = os.path.join(config.MAP_DATA_DIR, 'platform_tasks.json')
# App 端手动删除的平台任务记录（隐藏，避免 TASKS:LOAD 同步时重新出现；平台重新下发同 ID 时清除）
DELETED_PLATFORM_TASKS = os.path.join(config.MAP_DATA_DIR, 'platform_tasks_deleted.json')

# 与 App 端 RobotConfig.MAP_RANGE_M 保持一致：App 归一化坐标 0~1 对应 ENU [-80m, 80m]
APP_MAP_RANGE_M = 80.0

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
        # 点云 MD5 缓存：key=路径, value=((mtime_ns, size), md5)
        self._md5_cache = {}
        # 后台数据同步线程：App 侧数据落盘/地图归档不阻塞任务下发与执行
        self._bg_cv = threading.Condition(self._lock)
        self._bg_thread = None
        self._bg_sync_dirty = False
        self._bg_archive = None
        self._bg_stop = False
        # 平台离线建图任务存储/上传（BuildMap 任务号、点云归档、联网自动上传）
        self.build_store = get_store()
        self.build_store.set_status_callback(self._on_build_task_changed)

    def _on_build_task_changed(self, task_id=None):
        """离线建图任务状态变化（开始/完成/上传成功）后刷新 App 任务列表。"""
        try:
            self.sync_platform_tasks()
            msg = f'建图任务 {task_id} 状态已更新' if task_id else '建图任务状态已更新'
            self.notify_tasks_changed(msg)
        except Exception as e:
            logger.warning(f'同步离线建图任务状态失败: {e}')

    def on_platform_build_map_task(self, task_info):
        """平台下发 BuildMap：保存任务号/地图信息并同步到 App 任务列表。"""
        tid = str(task_info.get('task_id') or task_info.get('taskId') or '')
        with self._lock:
            deleted = self._read_deleted_locked()
            if tid in deleted:
                deleted.discard(tid)
                self._write_deleted_locked(deleted)
        existing = self.build_store.get_task(tid)
        if existing:
            rec = existing
        else:
            rec = self.build_store.save_received_task(task_info)
        self.sync_platform_tasks()
        self.notify_tasks_changed(f'收到平台建图任务 {rec.get("task_id", "")}')
        logger.info(f'平台建图任务已存储并同步到 App: {rec.get("task_id")} '
                    f'({rec.get("map_name")})')
        return rec

    @staticmethod
    def _offline_build_task_to_app(rec, md5):
        """把离线建图任务记录转换为 App TaskItem JSON（task_kind=buildmap）。"""
        task_id = str(rec.get('task_id', ''))
        map_name = rec.get('map_name') or ('地图_' + task_id)
        st = rec.get('status', 'pending')
        up = rec.get('upload_status', '')
        if st == 'uploaded' or up == 'uploaded':
            status = '已完成'
        elif st == 'executing':
            status = '执行中'
        else:
            # pending / completed / aborted：统一等待选择本地地图上传
            status = '待上传'
        return {
            'id': task_id,
            'taskId': task_id,
            'name': map_name,
            'taskName': map_name,
            'type': '平台建图',
            'area': map_name,
            'map': map_name,
            'device': '平台',
            'status': status,
            'scheme': '平台下发·本地地图上传',
            'map_md5': rec.get('map_md5', ''),
            'assigned_map_name': rec.get('assigned_map_name', ''),
            'lastRun': '—',
            'nextRun': '—',
            'creator': '平台',
            'createdAt': rec.get('received_time') or time.strftime('%Y-%m-%d %H:%M:%S'),
            'points': [],
            'source': 'platform',
            'platform': True,
            'task_kind': 'buildmap',
            'upload_status': up,
            'upload_error': rec.get('upload_error', ''),
            'received_at': rec.get('received_at', 0),
        }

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

    def _read_deleted_locked(self):
        try:
            with open(DELETED_PLATFORM_TASKS, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if isinstance(data, list):
                return {str(x) for x in data if x}
        except FileNotFoundError:
            pass
        except Exception as e:
            logger.warning(f'读取已删除平台任务记录失败: {e}')
        return set()

    def _write_deleted_locked(self, deleted):
        try:
            os.makedirs(os.path.dirname(DELETED_PLATFORM_TASKS), exist_ok=True)
            tmp = DELETED_PLATFORM_TASKS + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(sorted(deleted), f, ensure_ascii=False, indent=2)
            os.replace(tmp, DELETED_PLATFORM_TASKS)
        except Exception as e:
            logger.error(f'写入已删除平台任务记录失败: {e}')

    def delete_platform_task(self, task_id):
        """App 删除平台下发任务：加入隐藏记录并从任务目录移除，后续 LOAD 不再恢复。"""
        tid = str(task_id or '').strip()
        if not tid:
            return False
        with self._lock:
            deleted = self._read_deleted_locked()
            deleted.add(tid)
            self._write_deleted_locked(deleted)
            catalog = self._read_catalog()
            if tid in catalog:
                target = catalog.get(tid)
                target_ident = None
                if isinstance(target, dict):
                    target_ident = self._task_identity(
                        self._upgrade_app_task(target.get('app_task') or {}))
                del catalog[tid]
                if target_ident is not None:
                    for old_id, old_rec in list(catalog.items()):
                        if not isinstance(old_rec, dict):
                            continue
                        old_task = self._upgrade_app_task(old_rec.get('app_task') or {})
                        if self._task_identity(old_task) == target_ident:
                            catalog.pop(old_id, None)
                self._write_catalog(catalog)
            self._sync_tasks_to_current_map_locked(catalog)
        logger.info(f'App 已删除平台下发任务: {tid}')
        return True

    @staticmethod
    def _normalize_deg(d):
        while d > 180.0:
            d -= 360.0
        while d < -180.0:
            d += 360.0
        return d

    @classmethod
    def _extract_yaw_deg(cls, pos):
        """从平台航点 pos 提取 ENU 航向角并转为度（d/yaw/heading 为弧度）；缺失返回 None。"""
        for key in ('d', 'yaw', 'heading', 'w'):
            if key not in pos or pos.get(key) is None:
                continue
            try:
                v = float(pos.get(key))
            except (TypeError, ValueError):
                continue
            if math.isfinite(v):
                return cls._normalize_deg(math.degrees(v))
        return None

    @classmethod
    def _fill_auto_yaw(cls, points):
        """未提供航向的航点按航线几何补方向（首点 0°，其余指向前一航点→本航点）。"""
        for i, p in enumerate(points):
            if p.get('w') is not None:
                continue
            if i == 0:
                p['w'] = 0.0
            else:
                prev = points[i - 1]
                dx = (float(p.get('x', 0.0)) - float(prev.get('x', 0.0))) * 2.0 * APP_MAP_RANGE_M
                dy = (float(p.get('y', 0.0)) - float(prev.get('y', 0.0))) * 2.0 * APP_MAP_RANGE_M
                if abs(dx) > 1e-6 or abs(dy) > 1e-6:
                    p['w'] = round(cls._normalize_deg(math.degrees(math.atan2(dy, dx))), 3)
                else:
                    p['w'] = float(prev.get('w', 0.0) or 0.0)

    @staticmethod
    def _route_extras(pos, container=None):
        """提取航线格式扩展字段 speed/key/endActions（与 uav_route.schema.json 一致）。"""
        c = container if isinstance(container, dict) else {}
        extras = {}
        for holder in (pos, c):
            if not isinstance(holder, dict) or 'speed' not in holder:
                continue
            raw_spd = holder.get('speed')
            if raw_spd is None:
                continue
            try:
                v = float(raw_spd)
                if math.isfinite(v) and v > 0:
                    extras['speed'] = v
                    break
            except (TypeError, ValueError):
                pass
        key_val = c.get('key', False)
        if isinstance(pos, dict) and 'key' in pos:
            key_val = pos.get('key', False)
        extras['key'] = bool(key_val)
        ea = c.get('endActions') if isinstance(c.get('endActions'), list) else None
        if ea is None and isinstance(pos, dict) and isinstance(pos.get('endActions'), list):
            ea = pos.get('endActions')
        if isinstance(ea, list) and ea:
            extras['endActions'] = ea
        return extras

    @staticmethod
    def _platform_to_app_task(body):
        """平台 body -> App 任务 dict。

        平台 cruises[].pos 为 ENU 米坐标，App TaskItem 用 0~1 归一化坐标显示/回放，
        这里按 App 同一映射（±80m -> 0~1）转换；同时补齐 App 任务详情页字段与
        source=platform 标记（App 据此识别平台只读任务），并保留 speed/key/endActions。
        """
        task_id = str(body.get('taskId', ''))
        points = []
        for i, c in enumerate(body.get('cruises', []) or []):
            if not isinstance(c, dict):
                continue
            pos = c.get('pos') if isinstance(c.get('pos'), dict) else c
            ex = float(pos.get('x', 0.0) or 0.0)
            ey = float(pos.get('y', 0.0) or 0.0)
            ez = float(pos.get('z', 0.0) or 0.0)
            yaw = PlatformBridge._extract_yaw_deg(pos)
            pt = {
                'name': f'航点{i + 1}',
                'done': False,
                'x': round(ex / (2.0 * APP_MAP_RANGE_M) + 0.5, 6),
                'y': round(ey / (2.0 * APP_MAP_RANGE_M) + 0.5, 6),
                'height': ez,
                # 保留平台下发的航向角 d（弧度 -> 度），缺失时随后按航线几何补算
                'w': yaw,
            }
            pt.update(PlatformBridge._route_extras(pos, c))
            points.append(pt)
        PlatformBridge._fill_auto_yaw(points)
        map_name = body.get('mapName') or ''
        now = time.strftime('%Y-%m-%d %H:%M:%S')
        task = {
            'id': task_id,
            'taskId': task_id,
            'name': body.get('taskName') or task_id,
            'taskName': body.get('taskName') or task_id,
            'type': '平台任务',
            'area': map_name or '平台地图',
            'map': map_name,
            'device': body.get('sn') or body.get('deviceSn') or '平台',
            'status': '待执行',
            'scheme': '平台下发',
            'lastRun': '—',
            'nextRun': '—',
            'creator': '平台',
            'createdAt': now,
            'points': points,
            'cruises': body.get('cruises', []) or [],
            'mapFileId': body.get('mapFileId', ''),
            'mapFileUri': body.get('mapFileUri', ''),
            'mapName': map_name,
            'source': 'platform',
            'platform': True,
            'saved_ts': int(time.time() * 1000),
        }
        ds = body.get('defaultSpeed')
        try:
            if ds is not None and math.isfinite(float(ds)) and float(ds) > 0:
                task['defaultSpeed'] = float(ds)
        except (TypeError, ValueError):
            pass
        return task

    @classmethod
    def _task_content_signature(cls, task):
        """任务内容签名：用于平台重复下发/重连补发时的去重（忽略 taskId/下发时间）。"""
        t = task or {}
        ds = t.get('defaultSpeed', 2.0)
        try:
            ds = round(float(ds), 3) if float(ds) > 0 else 2.0
        except (TypeError, ValueError):
            ds = 2.0
        pts = []
        for p in (t.get('points') or []):
            if not isinstance(p, dict):
                continue
            ea = p.get('endActions')
            if not isinstance(ea, list):
                ea = []
            pts.append([
                round(float(p.get('x', 0.0) or 0.0), 6),
                round(float(p.get('y', 0.0) or 0.0), 6),
                round(float(p.get('height', p.get('z', 0.0)) or 0.0), 3),
                round(float(p.get('w', p.get('d', 0.0)) or 0.0), 3),
                round(float(p.get('speed', ds) or ds), 3),
                bool(p.get('key', False)),
                ea,
            ])
        key = {
            'kind': t.get('task_kind') or ('buildmap' if t.get('buildMap') else 'cruise'),
            'name': str(t.get('name') or t.get('taskName') or '').strip(),
            'map': str(t.get('map') or t.get('mapName') or '').strip(),
            'mapFileId': str(t.get('mapFileId') or '').strip(),
            'defaultSpeed': ds,
            'points': pts,
        }
        return json.dumps(key, ensure_ascii=False, sort_keys=True, separators=(',', ':'))

    @classmethod
    def _task_identity(cls, task):
        """平台任务身份：按类型+任务名+地图判定同一任务（忽略 taskId/内容）。

        平台重复下发同一任务时可能生成新 taskId，且航线内容随 schema 升级或微调
        会与旧记录签名不同，仅凭内容签名会残留多条；按身份合并更新到原有条目。
        """
        t = task or {}
        kind = str(t.get('task_kind') or ('buildmap' if t.get('buildMap') else 'cruise')).strip()
        name = str(t.get('name') or t.get('taskName') or '').strip()
        map_name = str(t.get('map') or t.get('mapName') or '').strip()
        map_fid = str(t.get('mapFileId') or '').strip()
        if not name and not map_name:
            return json.dumps([kind, map_fid], ensure_ascii=False, separators=(',', ':'))
        return json.dumps([kind, name, map_name], ensure_ascii=False, separators=(',', ':'))

    @classmethod
    def _upgrade_app_task(cls, task):
        """兼容升级旧版平台任务投影：旧格式 points 为 ENU 米 {x,y,z,d}，补齐 App 字段。"""
        t = dict(task or {})
        t.setdefault('source', 'platform')
        t.setdefault('platform', True)
        if not t.get('type'):
            t['type'] = '平台任务'
        if not t.get('scheme'):
            t['scheme'] = '平台下发'
        if not t.get('creator'):
            t['creator'] = '平台'
        if not t.get('createdAt'):
            t['createdAt'] = time.strftime('%Y-%m-%d %H:%M:%S')
        if not t.get('area'):
            t['area'] = t.get('mapName') or '平台地图'
        if not t.get('map'):
            t['map'] = t.get('mapName', '')
        if not t.get('device'):
            t['device'] = '平台'
        if not t.get('status'):
            t['status'] = '待执行'
        pts_in = t.get('points') or []
        if pts_in and all(isinstance(p, dict) and 'height' not in p
                          and ('z' in p or 'd' in p or 'x' in p) for p in pts_in):
            pts = []
            for i, p in enumerate(pts_in):
                ex = float(p.get('x', 0.0) or 0.0)
                ey = float(p.get('y', 0.0) or 0.0)
                ez = float(p.get('z', 0.0) or 0.0)
                yaw = PlatformBridge._extract_yaw_deg(p)
                pt = {
                    'name': f'航点{i + 1}',
                    'done': False,
                    'x': round(ex / (2.0 * APP_MAP_RANGE_M) + 0.5, 6),
                    'y': round(ey / (2.0 * APP_MAP_RANGE_M) + 0.5, 6),
                    'height': ez,
                    'w': yaw,
                }
                pt.update(PlatformBridge._route_extras(p))
                pts.append(pt)
            PlatformBridge._fill_auto_yaw(pts)
            t['points'] = pts
        else:
            # 修复旧版投影：points 已归一化但 w/speed/key/endActions 缺失时用原始 cruises 反补
            pts = t.get('points') or []
            cruises = t.get('cruises') or []
            if pts and cruises:
                changed = False
                for i, p in enumerate(pts):
                    if i >= len(cruises) or not isinstance(p, dict):
                        continue
                    c = cruises[i]
                    pos = c.get('pos') if isinstance(c, dict) and isinstance(c.get('pos'), dict) else c
                    if not isinstance(pos, dict):
                        continue
                    yaw = PlatformBridge._extract_yaw_deg(pos)
                    if yaw is not None and abs(float(p.get('w', 0.0) or 0.0) - yaw) > 1e-3:
                        p['w'] = round(yaw, 3)
                        changed = True
                    extras = PlatformBridge._route_extras(pos, c)
                    if 'speed' in extras and 'speed' not in p:
                        p['speed'] = extras['speed']
                        changed = True
                    if 'key' not in p:
                        p['key'] = bool(extras.get('key', False))
                        changed = True
                    if 'endActions' in extras and 'endActions' not in p:
                        p['endActions'] = extras['endActions']
                        changed = True
                if changed:
                    t['points'] = pts
        return t

    # ------------------------------------------------------------ App 事件通知
    def publish_task_event(self, task_id, event, progress=0, message='', **extra):
        """把平台任务事件同步到 App 的 /robot_app/task_event（App 节点未挂接时跳过）。"""
        node = self.app_node
        events = getattr(node, 'events', None) if node is not None else None
        if events is None:
            return
        try:
            events.publish(task_id, event, progress=progress, message=message, **extra)
        except Exception as e:
            logger.warning(f'向 App 发布任务事件失败 {event}/{task_id}: {e}')

    def notify_tasks_changed(self, message='任务列表已更新'):
        """通知 App 重新加载机载任务列表（平台任务下发/同步完成后调用）。"""
        self.publish_task_event('', TaskEvent.TASKS_CHANGED, message=message)

    def on_platform_cruise_task(self, body):
        """平台 SetCruiseTask：写入平台任务目录，并同步到当前地图的 App 任务列表。"""
        if not isinstance(body, dict):
            return None
        task_id = str(body.get('taskId', '') or '')
        if not task_id:
            return None
        app_task = self._platform_to_app_task(body)
        with self._lock:
            deleted = self._read_deleted_locked()
            if task_id in deleted:
                deleted.discard(task_id)
                self._write_deleted_locked(deleted)
            catalog = self._read_catalog()
            sig = self._task_content_signature(app_task)
            ident = self._task_identity(app_task)
            # 平台重发同一任务（可能换 taskId 或内容微调）：按身份合并更新到原有条目
            for old_id, old_rec in list(catalog.items()):
                if str(old_id) == task_id or not isinstance(old_rec, dict):
                    continue
                old_app = self._upgrade_app_task(old_rec.get('app_task') or {})
                if (self._task_content_signature(old_app) == sig
                        or self._task_identity(old_app) == ident):
                    catalog.pop(old_id, None)
                    logger.info(f'平台任务合并：{task_id} 更新原有条目 {old_id}')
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
            self._schedule_sync_locked()
        logger.info(f'平台任务已接收并排队同步到 App 任务库: {task_id} ({app_task["name"]}, '
                    f'{len(app_task["points"])} 航点)')
        return app_task

    def _ensure_worker_locked(self):
        if self._bg_thread is not None and self._bg_thread.is_alive():
            return
        self._bg_stop = False
        self._bg_thread = threading.Thread(
            target=self._bg_loop, daemon=True, name='platform-bridge-sync')
        self._bg_thread.start()

    def _schedule_sync_locked(self):
        self._ensure_worker_locked()
        self._bg_sync_dirty = True
        self._bg_cv.notify()

    def _schedule_archive_locked(self, map_file_id, map_name):
        self._ensure_worker_locked()
        self._bg_archive = (map_file_id, map_name)
        self._bg_cv.notify()

    def _bg_loop(self):
        while True:
            with self._bg_cv:
                while (not self._bg_sync_dirty and self._bg_archive is None
                       and not self._bg_stop):
                    self._bg_cv.wait()
                if self._bg_stop:
                    return
                sync_dirty = self._bg_sync_dirty
                archive = self._bg_archive
                self._bg_sync_dirty = False
                self._bg_archive = None
            if archive is not None:
                try:
                    self._archive_map(*archive)
                except Exception as e:
                    logger.warning(f'后台归档平台地图异常: {e}')
                continue
            if sync_dirty:
                try:
                    self.sync_platform_tasks()
                except Exception as e:
                    logger.warning(f'后台同步平台任务异常: {e}')
                else:
                    # tasks.json 已落盘后再通知 App 重新加载，避免 App 读到旧文件
                    self.notify_tasks_changed()

    def close(self):
        with self._bg_cv:
            self._bg_stop = True
            self._bg_cv.notify_all()

    def _current_map_md5(self):
        path = str(config.PCD_FILE_PATH)
        try:
            st = os.stat(path)
        except OSError:
            return None
        key = (st.st_mtime_ns, st.st_size)
        with self._lock:
            cached = self._md5_cache.get(path)
        if cached is not None and cached[0] == key:
            return cached[1]
        md5 = _file_md5(path)
        if md5:
            with self._lock:
                self._md5_cache[path] = (key, md5)
        return md5

    def _resolve_task_map_md5(self, rec):
        """解析平台任务关联地图的归档 MD5（用于 App 任务详情按任务加载对应点云）。

        优先匹配 map.json 中的 map_file_id / md5；其次把 mapFileId 对应的原始地图 PCD
        （slam_data/3d_map/<mapFileId>.pcd）内容 MD5 与归档 MD5 对齐；最后按地图名称匹配。
        """
        app_task = rec.get('app_task') or {}
        fid = str(rec.get('mapFileId') or app_task.get('mapFileId') or '').strip()
        name = str(rec.get('mapName') or app_task.get('mapName')
                   or app_task.get('map') or app_task.get('area') or '').strip()
        records = []
        try:
            with open(config.MAP_JSON_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if isinstance(data, list):
                records = [m for m in data if isinstance(m, dict)]
        except Exception:
            records = []
        archived = {str(m.get('md5', '')).lower() for m in records if m.get('md5')}
        if fid:
            for m in records:
                if fid in (str(m.get('md5', '')), str(m.get('map_file_id', '')),
                           str(m.get('mapFileId', ''))):
                    if m.get('md5'):
                        return m['md5']
            # 仅当原始 pcd 对应的 md5 仍在已归档地图库中才认作可用地图，
            # 地图被删后不能再把任务回退到其他/当前地图
            raw = os.path.join(os.path.dirname(config.PCD_FILE_PATH), fid + '.pcd')
            if os.path.isfile(raw):
                md5 = _file_md5(raw)
                if md5 and md5.lower() in archived:
                    return md5
        if name:
            for m in records:
                if str(m.get('name', '')).strip() == name and m.get('md5'):
                    return m['md5']
        return None

    def _sync_tasks_to_current_map_locked(self, catalog, md5=None):
        """把平台任务目录中匹配当前地图（或未指定地图）的任务投影到 App tasks.json。"""
        if md5 is None:
            md5 = _file_md5(config.PCD_FILE_PATH)
        if not md5:
            return 0
        path = Path(config.TASKS_DATA_DIR) / md5 / 'tasks.json'
        # 保留本地任务（source != platform），替换平台任务为最新目录内容
        local_tasks = []
        if path.exists():
            try:
                data = json.loads(path.read_text(encoding='utf-8'))
                if isinstance(data, list):
                    local_tasks = []
                    local_ids = set()
                    for t in data:
                        if not isinstance(t, dict) or t.get('source') == 'platform':
                            continue
                        tid = str(t.get('id') or '').strip()
                        if tid and tid in local_ids:
                            continue
                        if tid:
                            local_ids.add(tid)
                        local_tasks.append(t)
            except Exception:
                local_tasks = []
        platform_tasks = []
        platform_ids = set()
        platform_sigs = set()
        platform_idents = set()
        deleted_ids = self._read_deleted_locked()
        # 同一身份（类型+名称+地图）存在多条历史记录时只保留最新下发的一条
        newest_by_ident = {}
        for tid, rec in catalog.items():
            if not isinstance(rec, dict):
                continue
            rec_task = self._upgrade_app_task(rec.get('app_task') or {})
            ident = self._task_identity(rec_task)
            try:
                rec_ts = int(rec.get('updated_ts') or rec_task.get('saved_ts') or 0)
            except (TypeError, ValueError):
                rec_ts = 0
            prev = newest_by_ident.get(ident)
            if prev is None or rec_ts > prev[1]:
                newest_by_ident[ident] = (str(tid), rec_ts)
        for tid, rec in catalog.items():
            tid = str(tid)
            if tid in deleted_ids:
                continue
            if not isinstance(rec, dict):
                continue
            app_task = rec.get('app_task') or {}
            t = self._upgrade_app_task(app_task)
            ident = self._task_identity(t)
            if newest_by_ident.get(ident, (tid, 0))[0] != tid:
                continue
            # 同一内容平台重复下发/历史遗留不同 taskId：列表中只保留一条
            sig = self._task_content_signature(t)
            if sig in platform_sigs:
                continue
            # 每个任务记录自身关联地图 MD5，App 查看详情时按任务加载对应点云地图；
            # 明确关联的地图已从本地地图库删除时隐藏该任务，不能回退成当前地图导致加载错图
            resolved = self._resolve_task_map_md5(rec)
            if not resolved:
                fid = str(rec.get('mapFileId') or app_task.get('mapFileId') or '').strip()
                mname = str(rec.get('mapName') or app_task.get('mapName')
                            or app_task.get('map') or app_task.get('area') or '').strip()
                if fid or mname:
                    logger.info(f'平台任务 {tid} 关联地图已删除/未归档，跳过显示')
                    continue
                resolved = md5
            t['map_md5'] = resolved
            platform_sigs.add(sig)
            platform_idents.add(ident)
            platform_ids.add(str(t.get('id') or tid))
            platform_tasks.append(t)
        # 平台离线建图任务（BuildMap）同步到 App 任务列表
        try:
            for rec in self.build_store.list_tasks(include_local=False):
                if rec.get('source') == 'platform':
                    if str(rec.get('task_id', '')) in deleted_ids:
                        continue
                    bt = self._offline_build_task_to_app(rec, md5)
                    bsig = self._task_content_signature(bt)
                    if bsig in platform_sigs or self._task_identity(bt) in platform_idents:
                        continue
                    platform_sigs.add(bsig)
                    platform_idents.add(self._task_identity(bt))
                    platform_ids.add(str(bt.get('id') or ''))
                    platform_tasks.append(bt)
        except Exception as e:
            logger.warning(f'同步离线建图任务到 App 失败: {e}')
        local_tasks = [t for t in local_tasks
                       if str(t.get('id') or '').strip() not in platform_ids]
        merged = platform_tasks + local_tasks
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = str(path) + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(merged, f, ensure_ascii=False)
        os.replace(tmp, path)
        return len(platform_tasks)

    def sync_platform_tasks(self):
        """把平台任务目录重新同步到当前地图任务列表，返回任务数量。"""
        # 大点云 MD5 计算放在锁外，避免阻塞平台任务接收回调
        md5 = self._current_map_md5()
        with self._lock:
            catalog = self._read_catalog()
            return self._sync_tasks_to_current_map_locked(catalog, md5=md5)

    def purge_tasks_for_map(self, md5):
        """地图删除后立即清理所有 tasks.json 中引用该地图的任务，避免任务列表残留并加载错图。"""
        target = str(md5 or '').strip().lower()
        if not target:
            return 0
        removed = 0
        with self._lock:
            for path in Path(config.TASKS_DATA_DIR).glob('*/tasks.json'):
                try:
                    data = json.loads(path.read_text(encoding='utf-8'))
                except Exception:
                    continue
                if not isinstance(data, list):
                    continue
                rest = [t for t in data
                        if not (isinstance(t, dict) and str(t.get('map_md5', '')).lower() == target)]
                if len(rest) == len(data):
                    continue
                removed += len(data) - len(rest)
                try:
                    if rest:
                        tmp = str(path) + '.tmp'
                        with open(tmp, 'w', encoding='utf-8') as f:
                            json.dump(rest, f, ensure_ascii=False)
                        os.replace(tmp, path)
                    else:
                        path.unlink()
                except Exception as e:
                    logger.warning(f'清理已删地图任务失败 {path}: {e}')
        if removed:
            logger.info(f'已清理 {removed} 个关联已删地图 {target[:8]} 的残留任务')
        return removed

    def list_platform_tasks(self):
        with self._lock:
            catalog = self._read_catalog()
        return [rec.get('app_task') for rec in catalog.values() if rec.get('app_task')]

    # ------------------------------------------------------------ 平台地图归档
    def on_platform_map_updated(self, map_file_id, map_file_uri=None, map_name=None):
        """平台任务下载并切换 3dmap.pcd 后，把当前地图归档到 App 地图库。

        归档涉及栅格化/点云拷贝等重操作，统一放到后台线程执行，不阻塞任务启动。
        """
        with self._lock:
            self._schedule_archive_locked(map_file_id, map_name or map_file_id)
        logger.info(f'平台地图归档已排队: id={map_file_id} name={map_name or map_file_id}')
        return None

    def _archive_map(self, map_file_id, map_name):
        md5 = self._current_map_md5()
        if not md5:
            return None
        try:
            if self.app_node is not None and getattr(self.app_node, 'map_manager', None) is not None:
                record, msg = self.app_node.map_manager.save_map(
                    name=map_name or map_file_id, map_file_id=map_file_id)
                if record:
                    logger.info(f'平台地图已归档到 App 地图库: {record.get("name")} md5={md5}')
                    # 归档后把平台任务投影到该地图，并通知 App 刷新
                    self.sync_platform_tasks()
                    self.notify_tasks_changed()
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
