#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""systemd 服务管理工具（迁移自 robot_app_bridge）。"""

import logging
import subprocess

logger = logging.getLogger('robot_app_service.systemd')


def systemctl(action: str, unit: str):
    """执行 systemctl 操作，返回 (success, message)。"""
    commands = [
        ['sudo', '-n', 'systemctl', action, unit],
        ['systemctl', action, unit],
    ]
    last_error = 'systemctl 执行失败'
    for cmd in commands:
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=8)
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


def is_active(unit: str) -> bool:
    """查询服务单元是否运行中。

    systemctl is-active 对非 active 状态返回非零码但 stdout 仍给出状态，
    这是有效应答，不要因此回退 sudo（is-active 查询无需 root，
    否则每 2s 的状态发布会产生大量 sudo pam 日志）。
    """
    try:
        proc = subprocess.run(['systemctl', 'is-active', unit],
                              capture_output=True, text=True, timeout=3)
        return proc.stdout.strip() == 'active'
    except Exception:
        return False