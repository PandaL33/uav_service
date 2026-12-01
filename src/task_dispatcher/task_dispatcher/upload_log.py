#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
上报内容落盘（排查用）

ENABLE_UPLOAD_LOG=True 时，把 /pcl_pose 原始位姿与 MQTT 上报 payload 追加写入
UPLOAD_LOG_DIR 下按启动时间命名的 log 文件，用于排查平台坐标跳变。
默认关闭，关闭时 log_upload 直接返回，不产生任何文件。
"""

import json
import os
import threading
import time

from .config import ENABLE_UPLOAD_LOG, UPLOAD_LOG_DIR, UPLOAD_LOG_PREFIX

_lock = threading.Lock()
_path = None


def log_upload(tag: str, payload):
    """把一条记录追加到本次进程的唯一日志文件；未开启时不做任何事。"""
    global _path
    if not ENABLE_UPLOAD_LOG:
        return
    try:
        if isinstance(payload, str):
            text = payload
        else:
            text = json.dumps(payload, ensure_ascii=False)
        now = time.time()
        ts = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(now))
        line = f'{ts}.{int(now * 1000) % 1000:03d} [{tag}] {text}\n'
        with _lock:
            if _path is None:
                name = f'{UPLOAD_LOG_PREFIX}_{time.strftime("%Y%m%d_%H%M%S", time.localtime(now))}.log'
                _path = os.path.join(UPLOAD_LOG_DIR, name)
            with open(_path, 'a', encoding='utf-8') as f:
                f.write(line)
    except Exception:
        # 排查日志不能影响正常上报
        pass
