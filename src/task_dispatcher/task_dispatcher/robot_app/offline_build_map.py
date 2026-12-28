#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""平台离线建图任务存储与联网后自动上传。

目录结构：<BUILD_MAP_ARCHIVE_DIR>/<task_id>/
  task.json        平台任务号/地图信息/执行与上传状态
  meta.json        建图归档元信息（MappingManager 写入）
  compress.pcd     建图完成后另存的降采样点云
  PCD/             Super-LIO 原始分片
  map.png          上传前按 resume_build_map 方式生成的栅格图

平台下发 BuildMap 时只落盘任务信息并同步到 App；App 在离线环境执行建图，
完成后仅本地保存；后台线程检测到 MQTT/文件服务器在线后，复用
resume_build_map.py 的 build_png_and_pcd / upload_file / publish_build_map
流程上传地图并上报 BuildMap 200。
"""

import hashlib
import json
import logging
import os
import re
import shutil
import socket
import threading
import time
import uuid
from types import SimpleNamespace
from urllib.parse import urlparse

from . import config

logger = logging.getLogger('robot_app_service.offline_build_map')

_SAFE_ID_RE = re.compile(r'^[A-Za-z0-9_.-]{1,96}$')


def safe_task_id(task_id):
    tid = str(task_id or '').strip()
    if not tid:
        return 'buildmap_' + time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:8]
    if not _SAFE_ID_RE.match(tid):
        return re.sub(r'[^A-Za-z0-9_.-]', '_', tid)[:96]
    return tid


class OfflineBuildMapStore:
    """平台建图任务元信息 + 点云归档 + 联网自动上传。"""

    def __init__(self, root=None):
        self.root = root or config.BUILD_MAP_ARCHIVE_DIR
        self._lock = threading.Lock()
        self._status_callback = None
        self._upload_cfg = None
        self._upload_thread = None
        self._upload_stop = False
        self._wake = threading.Event()
        self._in_progress = set()

    # ------------------------------------------------------------ 基础
    def _task_dir(self, task_id):
        return os.path.join(self.root, safe_task_id(task_id))

    def _task_file(self, task_id):
        return os.path.join(self._task_dir(task_id), 'task.json')

    def set_status_callback(self, callback):
        self._status_callback = callback

    def _notify_status(self, task_id=None):
        cb = self._status_callback
        if cb is None:
            return
        try:
            cb(task_id)
        except Exception as e:
            logger.warning(f'建图任务状态回调失败: {e}')

    def _read_task(self, path):
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            return data if isinstance(data, dict) else None
        except Exception:
            return None

    def _write_task(self, task):
        d = self._task_dir(task.get('task_id', ''))
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, 'task.json')
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(task, f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)

    @staticmethod
    def _dir_size(path):
        total = 0
        try:
            for dirpath, _dirnames, filenames in os.walk(path):
                for name in filenames:
                    try:
                        total += os.path.getsize(os.path.join(dirpath, name))
                    except OSError:
                        pass
        except OSError:
            pass
        return total

    # ------------------------------------------------------------ 任务存储
    def save_received_task(self, task_info):
        """平台下发 BuildMap：保存任务号/地图信息，状态 pending（待 App 离线执行）。"""
        task_id = safe_task_id(task_info.get('task_id') or task_info.get('taskId'))
        now = time.time()
        task = {
            'task_id': task_id,
            'platform_task_id': str(task_info.get('task_id') or task_info.get('taskId') or task_id),
            'source': 'platform',
            'map_name': task_info.get('map_name') or task_info.get('mapName') or ('地图_' + task_id),
            'map_type': task_info.get('map_type') or task_info.get('mapType') or 'occupancy_grid',
            'resolution': task_info.get('resolution', 0.05),
            'upload_info': task_info.get('upload_info', task_info.get('uploadInfo')),
            'is_upload_pic': bool(task_info.get('is_upload_pic')),
            'received_at': task_info.get('start_time', now),
            'received_time': time.strftime('%Y-%m-%d %H:%M:%S'),
            'status': 'pending',
            'upload_status': 'pending_upload',
            'upload_error': '',
        }
        old = self.get_task(task_id)
        if old:
            # 平台重发同一任务号：保留已执行/已上传状态与归档信息
            task.update({k: old[k] for k in ('status', 'upload_status', 'upload_error',
                                             'started_at', 'completed_at', 'uploaded_at',
                                             'file_id', 'pcd_file_id', 'map_meta',
                                             'map_md5', 'assigned_map_name', 'assigned_at')
                         if k in old})
        self._write_task(task)
        return task

    def get_task(self, task_id):
        path = self._task_file(task_id)
        if os.path.isfile(path):
            return self._read_task(path)
        return None

    def is_platform_task(self, task_id):
        rec = self.get_task(task_id)
        return bool(rec and rec.get('source') == 'platform')

    def update_task(self, task_id, notify=True, **fields):
        rec = self.get_task(task_id)
        if rec is None:
            return None
        rec.update(fields)
        self._write_task(rec)
        if notify:
            self._notify_status(task_id)
        return rec

    def list_tasks(self, include_local=True):
        entries = []
        if not os.path.isdir(self.root):
            return entries
        for name in sorted(os.listdir(self.root)):
            d = os.path.join(self.root, name)
            if not os.path.isdir(d):
                continue
            rec = self._read_task(os.path.join(d, 'task.json'))
            if rec is None:
                # 本地建图产物或旧数据：仍列出以便手动清理
                if not include_local:
                    continue
                meta = self._read_task(os.path.join(d, 'meta.json')) or {}
                rec = {
                    'task_id': meta.get('task_id') or name,
                    'map_name': meta.get('map_name') or name,
                    'source': 'local',
                    'status': 'completed',
                    'upload_status': 'not_upload',
                    'received_time': meta.get('created', ''),
                }
            elif not include_local and rec.get('source') != 'platform':
                continue
            rec['_dir'] = d
            rec['_size_bytes'] = self._dir_size(d)
            entries.append(rec)
        entries.sort(key=lambda r: r.get('received_at', 0), reverse=True)
        return entries

    def list_entries(self):
        """给 App 清理页使用的精简列表（不含内部字段）。"""
        out = []
        for r in self.list_tasks(include_local=True):
            out.append({
                'task_id': r.get('task_id', ''),
                'map_name': r.get('map_name', ''),
                'source': r.get('source', 'local'),
                'status': r.get('status', ''),
                'upload_status': r.get('upload_status', ''),
                'received_time': r.get('received_time', ''),
                'size_bytes': r.get('_size_bytes', 0),
                'upload_error': r.get('upload_error', ''),
            })
        return out

    def delete_task(self, task_id):
        """删除一个已存建图任务目录（点云分片、压缩点云、栅格图与任务信息）。返回释放字节数。"""
        target = os.path.abspath(self._task_dir(task_id))
        root_abs = os.path.abspath(self.root)
        if target == root_abs or not target.startswith(root_abs + os.sep):
            return 0
        if not os.path.isdir(target):
            return 0
        freed = self._dir_size(target)
        with self._lock:
            shutil.rmtree(target, ignore_errors=True)
        logger.info(f'已清理建图存储 {target}，释放 {freed} 字节')
        return freed

    def delete_archives_for_map(self, md5v):
        """删除与指定地图关联的建图产物目录（compress.pcd 内容 MD5 与地图一致）。

        返回 (删除目录数, 释放字节数)。
        """
        target = str(md5v or '').strip().lower()
        if not target or not os.path.isdir(self.root):
            return 0, 0
        count = 0
        freed = 0
        for name in list(os.listdir(self.root)):
            d = os.path.join(self.root, name)
            if not os.path.isdir(d):
                continue
            task_path = os.path.join(d, 'task.json')
            rec = self._read_task(task_path) if os.path.isfile(task_path) else None
            if rec is not None and str(rec.get('map_md5', '')).lower() == target:
                # 新流程：任务绑定的本地地图已删，未上传的任务退回待上传并解绑
                if rec.get('upload_status') != 'uploaded':
                    rec.update({'status': 'pending', 'upload_status': 'pending_upload',
                                'upload_error': '绑定地图已删除', 'map_md5': '',
                                'assigned_map_name': '', 'completed_at': None})
                    self._write_task(rec)
                continue
            pcd = os.path.join(d, 'compress.pcd')
            if not os.path.isfile(pcd) or self._file_md5(pcd) != target:
                continue
            size = self._dir_size(d)
            freed += size
            with self._lock:
                shutil.rmtree(d, ignore_errors=True)
            count += 1
            logger.info(f'地图删除联动清理建图产物 {d}，释放 {size} 字节')
        return count, freed

    @staticmethod
    def _file_md5(path):
        try:
            h = hashlib.md5()
            with open(path, 'rb') as f:
                for chunk in iter(lambda: f.read(1024 * 1024), b''):
                    h.update(chunk)
            return h.hexdigest()
        except OSError:
            return ''

    def clean_all(self):
        """手动清理全部已存建图点云数据，返回 (删除任务数, 释放字节数)。"""
        count = 0
        freed = 0
        if not os.path.isdir(self.root):
            return 0, 0
        for name in list(os.listdir(self.root)):
            d = os.path.join(self.root, name)
            if not os.path.isdir(d):
                continue
            freed += self._dir_size(d)
            with self._lock:
                shutil.rmtree(d, ignore_errors=True)
            count += 1
        logger.info(f'已清理全部建图存储: {count} 个任务，释放 {freed} 字节')
        return count, freed

    # ------------------------------------------------------------ 执行完成登记
    def mark_executing(self, task_id):
        if self.is_platform_task(task_id):
            # 重新建图：清掉上一轮上传产物和栅格图信息，确保完成后重新生成并覆盖平台同任务号地图
            task_dir = self._task_dir(task_id)
            for name in ('map.png', 'compress.pcd'):
                try:
                    p = os.path.join(task_dir, name)
                    if os.path.isfile(p):
                        os.remove(p)
                except OSError as e:
                    logger.warning(f'清理旧建图产物失败 {name}: {e}')
            try:
                shutil.rmtree(os.path.join(task_dir, 'PCD'), ignore_errors=True)
            except Exception:
                pass
            self.update_task(task_id, status='executing', started_at=time.time(),
                             upload_status='pending_upload', upload_error='',
                             completed_at=None, uploaded_at=None,
                             file_id='', pcd_file_id='', map_meta=None,
                             compress_path='')

    def assign_map(self, task_id, md5, map_name=''):
        """把某个本地已归档地图绑定到平台建图任务并触发上传。

        同一张本地地图可绑定到多个任务号；任务仅记录 map_md5，不改动本地地图。
        """
        tid = str(task_id or '').strip()
        target = str(md5 or '').strip().lower()
        rec = self.get_task(tid) if tid else None
        if rec is None or rec.get('source') != 'platform':
            return False, '未找到平台建图任务: ' + tid
        if rec.get('status') == 'executing':
            return False, '该任务正在建图中，无法绑定本地地图: ' + tid
        task_dir = self._task_dir(tid)
        for name in ('map.png',):
            try:
                p = os.path.join(task_dir, name)
                if os.path.isfile(p):
                    os.remove(p)
            except OSError as e:
                logger.warning(f'清理旧上传产物失败 {name}: {e}')
        self.update_task(
            tid, status='completed', upload_status='pending_upload',
            upload_error='', map_md5=target,
            assigned_map_name=map_name or '', assigned_at=time.time(),
            completed_at=time.time(), uploaded_at=None,
            file_id='', pcd_file_id='', map_meta=None, compress_path='')
        self._wake.set()
        logger.info(f'平台建图任务 {tid} 已绑定本地地图 {map_name or ""}（{target}），等待上传')
        return True, f'已绑定本地地图 {map_name or target}，联网后自动上传平台'

    def request_upload(self, task_id):
        """手动触发某个已完成平台建图任务的上传检查（联网后由后台上传线程执行）。"""
        tid = str(task_id or '').strip()
        rec = self.get_task(tid) if tid else None
        if rec is None or rec.get('source') != 'platform':
            return False, '未找到平台建图任务: ' + tid
        if rec.get('status') != 'completed':
            return False, '任务尚未完成建图，无法上传: ' + tid
        if rec.get('upload_status') == 'uploaded':
            return False, '任务已上传平台: ' + tid
        self._wake.set()
        logger.info(f'已触发离线建图任务上传检查: {tid}')
        return True, '已触发上传检查：' + tid + '（联网且文件服务器可达时自动上传）'

    def mark_completed(self, task_id, map_name=None):
        """平台建图任务执行完成：登记本地归档，等待联网后上传。"""
        rec = self.get_task(task_id)
        if rec is None or rec.get('source') != 'platform':
            return False
        fields = {
            'status': 'completed',
            'upload_status': 'pending_upload',
            'upload_error': '',
            'completed_at': time.time(),
        }
        if map_name:
            fields['map_name'] = map_name
        comp = os.path.join(self._task_dir(task_id), 'compress.pcd')
        if os.path.isfile(comp):
            fields['compress_path'] = comp
        self.update_task(task_id, **fields)
        self._wake.set()
        logger.info(f'平台建图任务 {task_id} 已本地保存，等待联网后上传平台')
        return True

    def mark_aborted(self, task_id, reason=''):
        if self.is_platform_task(task_id):
            self.update_task(task_id, status='aborted', upload_status='not_upload',
                             upload_error=reason or '建图任务异常中止')

    # ------------------------------------------------------------ 自动上传
    def configure_upload(self, cfg):
        """注入 task_dispatcher 的 MQTT/服务器参数并启动后台上传线程。"""
        self._upload_cfg = dict(cfg or {})
        self._upload_stop = False
        if self._upload_thread is None or not self._upload_thread.is_alive():
            self._upload_thread = threading.Thread(
                target=self._upload_loop, daemon=True, name='offline-buildmap-upload')
            self._upload_thread.start()
            logger.info('离线建图自动上传线程已启动')
        self._wake.set()

    @staticmethod
    def _server_reachable(server_url, timeout=2.0):
        try:
            u = urlparse(server_url)
            host = u.hostname
            port = u.port or (443 if u.scheme == 'https' else 80)
            if not host:
                return False
            with socket.create_connection((host, port), timeout=timeout):
                return True
        except Exception:
            return False

    def _upload_loop(self):
        time.sleep(3)
        while not self._upload_stop:
            try:
                self._poll_pending_uploads()
            except Exception as e:
                logger.warning(f'离线建图上传轮询异常: {e}')
            self._wake.wait(timeout=12)
            self._wake.clear()

    def _poll_pending_uploads(self):
        cfg = self._upload_cfg
        if not cfg:
            return
        is_online = cfg.get('is_online')
        if callable(is_online):
            try:
                if not is_online():
                    return
            except Exception:
                return
        for rec in self.list_tasks(include_local=False):
            if rec.get('source') != 'platform':
                continue
            if rec.get('status') != 'completed' or rec.get('upload_status') == 'uploaded':
                continue
            tid = rec.get('task_id', '')
            if not tid or tid in self._in_progress:
                continue
            self._in_progress.add(tid)
            try:
                if self._upload_task(tid, rec):
                    self._wake.set()
            finally:
                self._in_progress.discard(tid)

    def _build_upload_args(self, cfg):
        try:
            from .. import resume_build_map as rb
            defaults = rb.load_endpoint_defaults()
        except Exception:
            rb = None
            defaults = {
                'mqtt_broker': 'localhost', 'mqtt_port': 1883,
                'mqtt_username': '', 'mqtt_password': '',
                'mqtt_response_topic': '/robot/up', 'mqtt_topic': '',
                'robot_sn': 'UAV00001', 'server_url': 'https://192.168.200.131:8075',
                'version': '1.1',
            }
        sn = cfg.get('robot_sn') or defaults.get('robot_sn') or 'UAV00001'
        broker = cfg.get('mqtt_broker') or defaults.get('mqtt_broker') or 'localhost'
        port = int(cfg.get('mqtt_port') or defaults.get('mqtt_port') or 1883)
        username = cfg.get('mqtt_username') or defaults.get('mqtt_username') or ''
        password = cfg.get('mqtt_password') or defaults.get('mqtt_password') or ''
        response_topic = (cfg.get('mqtt_response_topic')
                          or defaults.get('mqtt_response_topic') or '/robot/up')
        down_topic = cfg.get('mqtt_topic') or defaults.get('mqtt_topic') or f'/UAV/{sn}/dn'
        version = cfg.get('version') or defaults.get('version') or '1.1'
        server_url = str(cfg.get('server_url') or defaults.get('server_url')
                         or 'https://192.168.200.131:8075').rstrip('/')
        args = SimpleNamespace(
            broker=broker, port=port, username=username, password=password,
            response_topic=response_topic, down_topic=down_topic, sn=sn,
            version=version, server_url=server_url,
        )
        return rb, args

    def _upload_task(self, task_id, rec):
        """按 resume_build_map 流程：生成栅格图 → 上传 png/pcd → 上报 BuildMap 200。"""
        cfg = self._upload_cfg or {}
        rb, args = self._build_upload_args(cfg)
        if rb is None:
            logger.warning('resume_build_map 模块不可用，跳过离线建图上传')
            return False
        if not self._server_reachable(args.server_url):
            logger.debug(f'文件服务器不可达，稍后重试: {args.server_url}')
            return False
        task_dir = self._task_dir(task_id)
        assigned_md5 = str(rec.get('map_md5') or '').strip().lower()
        if assigned_md5:
            # 新流程：直接上传绑定的本地归档地图点云
            pcd_path = os.path.join(config.MAP_DATA_DIR, assigned_md5, assigned_md5 + '.pcd')
        else:
            pcd_path = rec.get('compress_path') or os.path.join(task_dir, 'compress.pcd')
        if not os.path.isfile(pcd_path):
            # 兜底找任务目录下任意 pcd
            found = None
            for dirpath, _dn, filenames in os.walk(task_dir):
                for name in filenames:
                    if name.lower().endswith('.pcd'):
                        found = os.path.join(dirpath, name)
                        break
                if found:
                    break
            pcd_path = found or ''
        if not pcd_path or not os.path.isfile(pcd_path):
            self.update_task(task_id, upload_status='pending_upload',
                             upload_error='本地点云文件不存在')
            return False
        image_path = os.path.join(task_dir, 'map.png')
        try:
            logger.info(f'开始上传离线建图任务 {task_id}，点云: {pcd_path}')
            map_meta = rec.get('map_meta') or {}
            if not map_meta or not os.path.isfile(image_path):
                col, row, width_m, height_m = rb.build_png_and_pcd(pcd_path, image_path)
                map_meta = {
                    'mapWidth': width_m, 'mapHeight': height_m,
                    'originPoint': {'x': col, 'y': row, 'z': 0.0, 'w': 0.0},
                }
                self.update_task(task_id, notify=False, map_meta=map_meta)
            auth = rb.AuthManager(args.server_url)
            token = auth.get_upload_token()
            if not token:
                raise RuntimeError('获取上传 token 失败')
            upload_base = f'{args.server_url}/file/file/upload/{token}'
            ts = int(time.time() * 1000)
            file_id = rb.upload_file(upload_base, image_path,
                                     f'map_image_{ts}.jpg', 'image/jpeg', 10)
            if not file_id:
                raise RuntimeError('地图图片上传失败')
            pcd_file_id = rb.upload_file(upload_base, pcd_path,
                                         f'point_cloud_{ts}.pcd',
                                         'application/octet-stream', 300)
            if not pcd_file_id:
                raise RuntimeError('点云文件上传失败')
            body = {
                'taskId': task_id,
                'estimatedTime': 0,
                'message': '地图构建完成',
                'progress': 100,
                'fileId': file_id,
                'pcdFileId': pcd_file_id,
                'picBase64': '',
                'marks': [],
                'mapWidth': map_meta.get('mapWidth', 0),
                'mapHeight': map_meta.get('mapHeight', 0),
                'originPoint': map_meta.get('originPoint', {'x': 0, 'y': 0, 'z': 0, 'w': 0}),
            }
            overhead = len(json.dumps({
                'sn': args.sn, 'ver': args.version, 'seq': '0' * 32,
                'type': 1, 'ts': 0, 'cmd': 'BuildMap', 'status': 200,
                'error': 'ok', 'body': body,
            }, ensure_ascii=False))
            body['picBase64'], _note = rb.encode_map_image(image_path, overhead)
            rb.publish_build_map(args, body)
            self.update_task(task_id, status='uploaded', upload_status='uploaded',
                             uploaded_at=time.time(), file_id=file_id,
                             pcd_file_id=pcd_file_id, upload_error='')
            logger.info(f'离线建图任务 {task_id} 已上传平台并上报 BuildMap 200')
            return True
        except Exception as e:
            logger.warning(f'离线建图任务 {task_id} 上传失败（稍后重试）: {e}')
            self.update_task(task_id, upload_status='pending_upload',
                             upload_error=str(e))
            return False


_STORE = None


def get_store():
    global _STORE
    if _STORE is None:
        _STORE = OfflineBuildMapStore()
    return _STORE
