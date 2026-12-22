#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""采集数据目录扫描（纯函数，便于离线测试）。

目录结构：{root}/{yyyy-MM}/{yyyy-MM-dd}/*.pcd
- scan_tree(root)：返回按月/日倒序的目录树（仅统计含 .pcd 的目录）
- list_files(root, date)：返回点云文件列表（按修改时间倒序；date 为空扫描全部）
"""

import re
import time
from pathlib import Path

MONTH_RE = r'\d{4}-\d{2}'
DATE_RE = r'\d{4}-\d{2}-\d{2}'


def pcd_files(dir_path):
    """目录内全部 .pcd 文件（不可读时返回空列表）。"""
    try:
        return sorted((f for f in Path(dir_path).iterdir()
                       if f.is_file() and f.suffix.lower() == '.pcd'),
                      key=lambda f: f.name)
    except OSError:
        return []


def scan_tree(root):
    """扫描 {root}/{yyyy-MM}/{yyyy-MM-dd}，返回月份/日期倒序的目录树。"""
    root = Path(root)
    if not root.is_dir():
        return []
    months = []
    try:
        month_dirs = list(root.iterdir())
    except OSError:
        return []
    for mdir in month_dirs:
        if not mdir.is_dir() or not re.fullmatch(MONTH_RE, mdir.name):
            continue
        days = []
        try:
            day_dirs = list(mdir.iterdir())
        except OSError:
            continue
        for ddir in day_dirs:
            if not ddir.is_dir() or not re.fullmatch(DATE_RE, ddir.name):
                continue
            count = len(pcd_files(ddir))
            if count > 0:
                days.append({'date': ddir.name, 'count': count})
        if not days:
            continue
        days.sort(key=lambda d: d['date'], reverse=True)
        months.append({'month': mdir.name,
                       'count': sum(d['count'] for d in days),
                       'days': days})
    months.sort(key=lambda m: m['month'], reverse=True)
    return months


def list_files(root, date=None):
    """列出点云文件（date 为空扫描全部日期目录），按修改时间倒序。"""
    root = Path(root)
    if not root.is_dir():
        return []
    dirs = []
    try:
        if date:
            dirs = [root / date[:7] / date]
        else:
            for mdir in root.iterdir():
                if not mdir.is_dir():
                    continue
                try:
                    dirs.extend(d for d in mdir.iterdir() if d.is_dir())
                except OSError:
                    continue
    except OSError:
        return []
    items = []
    for ddir in dirs:
        if not ddir.is_dir():
            continue
        for f in pcd_files(ddir):
            try:
                st = f.stat()
            except OSError:
                continue
            items.append({
                'id': f'{ddir.name}/{f.name}',
                'name': f.name,
                'date': ddir.name,
                'month': ddir.name[:7],
                'size': st.st_size,
                'mtime': time.strftime('%Y-%m-%d %H:%M:%S',
                                       time.localtime(st.st_mtime)),
                'ts': int(st.st_mtime * 1000),
                'path': str(f),
            })
    items.sort(key=lambda i: i['ts'], reverse=True)
    return items