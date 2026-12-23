#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""任务点云归档：巡航任务结束后保存并复制点云文件。

流程：
  1) 尽力调用 /map_save，让建图节点把当前点云落盘到 config.PCD_FILE_PATH
     （服务不存在/超时不影响后续：已有落盘文件时直接归档旧文件）；
  2) 复制到 PCD_ARCHIVE_DIR/<md5(3dmap.pcd)>/pcd/{yyyy-MM}/{yyyy-MM-dd}/point_cloud_<时间戳>.pcd。

失败只记日志并返回原因，不改变任务完成状态（对齐原型：执行记录标「点云采集失败」）。
"""

import logging
import os
import shutil
import time

from std_srvs.srv import Trigger

import hashlib

from .config import (MAP_SAVE_TIMEOUT, PCD_ARCHIVE_DIR, PCD_ARCHIVE_NAME_FMT,
                     PCD_ARCHIVE_SUBDIR_FMT, PCD_FILE_PATH)

logger = logging.getLogger('robot_app_service.pcd_archive')


class PcdArchiver:
    """任务结束点云归档器（复用 /map_save 落盘 + 按日期目录复制）。"""

    def __init__(self, node):
        self.node = node
        # 与 MappingManager 一致：只创建一次客户端，避免 WaitSet 溢出
        self.map_save_client = node.create_client(Trigger, '/map_save')

    # ------------------------------------------------------------ 对外入口
    def save_and_archive(self, task_id: str = ''):
        """保存并归档点云。返回 (归档路径 or None, 提示信息)。"""
        saved = self._call_map_save()
        if not saved:
            logger.warning(f'任务{task_id}点云保存跳过（/map_save 不可用或超时），按已有文件归档')

        src = PCD_FILE_PATH
        if not os.path.isfile(src):
            msg = f'点云文件不存在: {src}'
            logger.error(f'任务{task_id}点云归档失败: {msg}')
            return None, msg

        try:
            size = os.path.getsize(src)
        except OSError as e:
            msg = f'点云文件不可读: {e}'
            logger.error(f'任务{task_id}点云归档失败: {msg}')
            return None, msg
        if size <= 0:
            msg = f'点云文件为空: {src}'
            logger.error(f'任务{task_id}点云归档失败: {msg}')
            return None, msg

        try:
            dst = self._archive_path()
            if not dst:
                msg = f'点云 MD5 计算失败: {src}'
                logger.error(f'任务{task_id}点云归档失败: {msg}')
                return None, msg
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copy2(src, dst)
        except Exception as e:  # 磁盘满、权限不足等
            msg = f'点云归档失败: {e}'
            logger.exception(f'任务{task_id}{msg}')
            return None, msg

        logger.info(f'任务{task_id}点云已归档: {dst}（{size} 字节）')
        return dst, f'点云已归档: {dst}'

    # ------------------------------------------------------------ 内部
    def _archive_path(self) -> str:
        """按 <基目录>/<md5(3dmap.pcd)>/pcd/{yyyy-MM}/{yyyy-MM-dd}/point_cloud_<时间戳>.pcd 生成目标路径。"""
        md5 = self._pcd_md5()
        if not md5:
            return ''
        now = time.localtime()
        sub_dir = time.strftime(PCD_ARCHIVE_SUBDIR_FMT, now)
        file_name = time.strftime(PCD_ARCHIVE_NAME_FMT, now)
        root = os.path.join(PCD_ARCHIVE_DIR, md5, 'pcd')
        path = os.path.join(root, sub_dir, file_name)
        # 同一秒内重复归档时追加序号，避免覆盖已有文件
        if os.path.exists(path):
            base, ext = os.path.splitext(file_name)
            for i in range(2, 100):
                candidate = os.path.join(root, sub_dir, f'{base}_{i}{ext}')
                if not os.path.exists(candidate):
                    return candidate
        return path

    @staticmethod
    def _pcd_md5() -> str:
        """计算机载点云地图 3dmap.pcd 的 MD5（归档子目录名）。"""
        h = hashlib.md5()
        with open(PCD_FILE_PATH, 'rb') as f:
            for chunk in iter(lambda: f.read(1024 * 1024), b''):
                h.update(chunk)
        return h.hexdigest()

    def _call_map_save(self) -> bool:
        """调用 /map_save（任务线程轮询 future，主线程 executor 处理响应）。"""
        try:
            if not self.map_save_client.wait_for_service(timeout_sec=5.0):
                logger.warning('点云保存服务 /map_save 不可用，跳过保存步骤')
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
        except Exception as e:
            logger.exception(f'点云保存调用异常: {e}')
            return False
