#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""systemd 服务管理工具（迁移自 robot_app_bridge）。"""

import logging
import subprocess

logger = logging.getLogger('robot_app_service.systemd')

# 启停/重启可能因互斥服务（ego_planner 与 build_map_drone 的 Conflicts=）
# 的 ExecStop/ExecStopPost（雷达待机、TimeoutStopSec=30）阻塞较久，给足时间
SYSTEMCTL_ACTION_TIMEOUT = 260


def systemctl(action: str, unit: str):
    """执行 systemctl 操作，返回 (success, message)。"""
    commands = [
        ['sudo', '-n', 'systemctl', action, unit],
        ['systemctl', action, unit],
    ]
    last_error = 'systemctl 执行失败'
    for cmd in commands:
        try:
            t = SYSTEMCTL_ACTION_TIMEOUT if action in ('start', 'stop', 'restart') else 8
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=t)
            if proc.returncode == 0:
                return True, 'systemctl %s %s 成功' % (action, unit)
            last_error = (proc.stderr or proc.stdout or '').strip() or last_error
        except FileNotFoundError:
            return False, '未找到 systemctl'
        except subprocess.TimeoutExpired:
            last_error = 'systemctl 执行超时'
        except Exception as exc:
            last_error = str(exc)
    return False, last_error


def unit_state(unit: str) -> str:
    """返回 systemctl is-active 的原始状态字符串（active/activating/...）。

    systemctl is-active 对非 active 状态返回非零码但 stdout 仍给出状态，
    这是有效应答，不要因此回退 sudo（is-active 查询无需 root，
    否则每 2s 的状态发布会产生大量 sudo pam 日志）。
    """
    try:
        proc = subprocess.run(['systemctl', 'is-active', unit],
                              capture_output=True, text=True, timeout=3)
        return (proc.stdout or '').strip() or 'unknown'
    except Exception:
        return 'unknown'


def state_code(unit: str) -> int:
    """服务状态码：0 已停止 1 运行中 2 启动中 3 停止中。"""
    st = unit_state(unit)
    if st == 'active':
        return 1
    if st in ('activating', 'reloading', 'refreshing'):
        return 2
    if st == 'deactivating':
        return 3
    return 0


def is_active(unit: str) -> bool:
    """查询服务单元是否运行中。"""
    return unit_state(unit) == 'active'
