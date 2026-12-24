#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地图管理器（仿照 uav_service point_cloud_manager.py 的建图产物处理）。

建图完成后归档：
  1) 计算 3dmap.pcd 内容 MD5，创建 <MAP_DATA_DIR>/<md5>/ 目录；
  2) 复制点云为 <MAP_DATA_DIR>/<md5>/<md5>.pcd；
  3) 生成栅格地图 <MAP_DATA_DIR>/<md5>/<md5>.jpg（点云俯视投影灰度图，
     参考 point_cloud_manager.pcd_to_raster；numpy/PIL 不可用或点云为空时，
     回退把建图链路栅格截图 map.png 转 jpg 归档）；
  4) 地图元信息写入 <MAP_JSON_PATH>（数组，支持多地图，按 md5 去重覆盖）。

MAP:LIST 读取 map.json 返回地图列表（按创建时间倒序）。
"""

import hashlib
import json
import logging
import os
import shutil
import threading
import time

from .config import (MAP_DATA_DIR, MAP_JPG_CELL, MAP_JPG_MAX_PIXELS,
                     MAP_JSON_PATH, MAP_PCD_COMPRESS_PATH, MAP_PCD_RAW_PATH,
                     MAP_PNG_PATH, PCD_FILE_PATH)
from .pcd_publisher import PcdPublisher
from .point_cloud_crop import PointCloudCrop

logger = logging.getLogger('robot_app_service.map_manager')


class MapManager:
    """建图产物归档与地图元信息维护。"""

    def __init__(self):
        self._json_lock = threading.Lock()

    # ------------------------------------------------------------ 归档
    def process_map_data(self):
        """建图点云处理（仿 uav_service process_point_cloud_data 的点云处理部分）。

        流程：读取 /map_save 落盘的原始点云 (MAP_PCD_RAW_PATH)
        → fast_downsample（体素 0.25m）
        → point_cloud_crop.preprocess（投影滤波骨架 + 包围盒裁剪）
        → 压缩点云保存到 MAP_PCD_COMPRESS_PATH，并复制为默认点云 PCD_FILE_PATH
        → auto_crop_pointcloud(x=0, y=0, z=0.35) 得到栅格图用点云（去顶 35%）

        返回 (True, 提示, 栅格用点数组 ndarray) / (False, 原因, None)。
        """
        try:
            import open3d as o3d
            import numpy as np
        except ImportError as e:
            return False, f'open3d/numpy 不可用: {e}', None
        if not os.path.isfile(MAP_PCD_RAW_PATH):
            return False, f'点云文件不存在: {MAP_PCD_RAW_PATH}', None
        pcd = o3d.io.read_point_cloud(MAP_PCD_RAW_PATH)
        if pcd.is_empty():
            return False, '点云读取后为空', None

        # 1. 体素降采样（与 uav_service fast_downsample 一致）
        logger.info(f'点云数据压缩(采样-滤波): {len(pcd.points)} 点')
        pcd = pcd.voxel_down_sample(0.25)
        logger.info(f'下采样后点数: {len(pcd.points)}')

        # 2. 投影滤波 + 包围盒裁剪
        logger.info('裁减点云数据')
        crop = PointCloudCrop()
        pcd = crop.preprocess(pcd)
        if pcd.is_empty():
            return False, '点云裁剪后为空', None

        # 3. 保存压缩点云并复制为默认点云
        try:
            os.makedirs(os.path.dirname(MAP_PCD_COMPRESS_PATH), exist_ok=True)
            o3d.io.write_point_cloud(MAP_PCD_COMPRESS_PATH, pcd)
            os.makedirs(os.path.dirname(PCD_FILE_PATH), exist_ok=True)
            shutil.copyfile(MAP_PCD_COMPRESS_PATH, PCD_FILE_PATH)
        except Exception as e:
            logger.exception('压缩点云保存失败')
            return False, f'压缩点云保存失败: {e}', None
        logger.info(f'压缩点云已保存: {MAP_PCD_COMPRESS_PATH}，'
                    f'并复制为默认点云: {PCD_FILE_PATH}')

        # 4. 去顶裁剪后作为栅格图点源（与 uav_service pcd_to_raster 输入一致）
        raster = crop.auto_crop_pointcloud(pcd, x_ratio=0.0, y_ratio=0.0, z_ratio=0.35)
        if raster.is_empty():
            logger.warning('去顶裁剪后点云为空，栅格图使用未裁剪点云')
            raster = pcd
        return True, '点云处理完成', np.asarray(raster.points)

    def save_map(self, name=None, raster_points=None, map_file_id=None):
        """建图完成后归档点云与栅格图并写入 map.json。

        name: 地图名称（App 发起建图时可指定），缺省为 地图_<时间戳>。
        map_file_id: 平台地图文件 ID（可选，用于任务按地图关联）。
        返回 (地图记录 dict or None, 提示信息)。失败不抛异常，仅记录日志。
        """
        src = PCD_FILE_PATH
        if not os.path.isfile(src):
            return None, f'点云文件不存在: {src}'
        try:
            size = os.path.getsize(src)
        except OSError as e:
            return None, f'点云文件不可读: {e}'
        if size <= 0:
            return None, f'点云文件为空: {src}'

        md5 = self._file_md5(src)
        if not md5:
            return None, f'点云 MD5 计算失败: {src}'
        map_dir = os.path.join(MAP_DATA_DIR, md5)
        try:
            os.makedirs(map_dir, exist_ok=True)
            pcd_path = os.path.join(map_dir, md5 + '.pcd')
            shutil.copy2(src, pcd_path)
        except Exception as e:  # 磁盘满、权限不足等
            logger.exception(f'点云归档失败: {e}')
            return None, f'点云归档失败: {e}'

        jpg_path = os.path.join(map_dir, md5 + '.jpg')
        ok, col_radar, row_radar = self._pcd_to_raster(src, jpg_path,
                                                       radar_point=(0, 0, 0),
                                                       points=raster_points)
        if ok:
            origin = {'x': 0.0, 'y': 0.0, 'z': 0.0,
                      'col': round(col_radar, 2), 'row': round(row_radar, 2)}
        else:
            origin = None
            self._png_to_jpg(MAP_PNG_PATH, jpg_path)
        jpg_ok = os.path.isfile(jpg_path)

        record = {
            'md5': md5,
            'name': name or ('地图_' + time.strftime('%Y%m%d_%H%M%S')),
            'created': time.strftime('%Y-%m-%d %H:%M:%S'),
            'created_ts': int(time.time() * 1000),
            'pcd_size': os.path.getsize(pcd_path),
            'jpg_size': os.path.getsize(jpg_path) if jpg_ok else 0,
            'pcd_path': pcd_path,
            'jpg_path': jpg_path if jpg_ok else '',
            # 原点信息：ENU 原点 (0,0,0) 在栅格图中的像素坐标
            # col 从左到右、row 从下到上（与 uav_service pcd_to_raster 返回值一致）
            'origin': origin,
        }
        if map_file_id:
            record['map_file_id'] = str(map_file_id)
        if not self._upsert_record(record):
            return None, '地图元信息写入失败（map.json）'
        logger.info(f'地图已归档: {record["name"]} md5={md5} '
                    f'pcd={record["pcd_size"]}B jpg={record["jpg_size"]}B')
        return record, '地图已归档: ' + pcd_path

    # ------------------------------------------------------------ 查询
    def list_maps(self):
        """返回地图列表（按创建时间倒序）；map.json 不存在/损坏时返回空列表。"""
        return sorted(self._read_json(),
                      key=lambda r: r.get('created_ts', 0), reverse=True)

    def get_map(self, md5):
        """按 md5 查找地图记录，未找到返回 None。"""
        for r in self._read_json():
            if isinstance(r, dict) and r.get('md5') == md5:
                return r
        return None

    def set_default(self, md5):
        """标记默认地图（清除其他记录的 default 标记）。返回 (是否成功, 消息)。"""
        with self._json_lock:
            records = [r for r in self._read_json() if isinstance(r, dict)]
            found = False
            for r in records:
                if r.get('md5') == md5:
                    r['default'] = True
                    found = True
                else:
                    r.pop('default', None)
            if not found:
                return False, '未找到地图: ' + md5
            try:
                tmp = MAP_JSON_PATH + '.tmp'
                with open(tmp, 'w', encoding='utf-8') as f:
                    json.dump(records, f, ensure_ascii=False, indent=2)
                os.replace(tmp, MAP_JSON_PATH)
                return True, ''
            except Exception as e:
                logger.error(f'map.json 写入失败: {e}')
                return False, 'map.json 写入失败: ' + str(e)

    def delete_map(self, md5):
        """删除地图归档：移除 map.json 条目并删除 <MAP_DATA_DIR>/<md5>/ 整个文件夹。

        文件夹内含该地图的点云、栅格图及按点云组织的任务/航点文件，一并删除。
        返回 (是否成功, 消息)。
        """
        with self._json_lock:
            records = [r for r in self._read_json() if isinstance(r, dict)]
            remain = [r for r in records if r.get('md5') != md5]
            if len(remain) == len(records):
                return False, '未找到地图: ' + md5
            try:
                tmp = MAP_JSON_PATH + '.tmp'
                with open(tmp, 'w', encoding='utf-8') as f:
                    json.dump(remain, f, ensure_ascii=False, indent=2)
                os.replace(tmp, MAP_JSON_PATH)
            except Exception as e:
                logger.error(f'map.json 写入失败: {e}')
                return False, 'map.json 写入失败: ' + str(e)
        map_dir = os.path.join(MAP_DATA_DIR, md5)
        if os.path.isdir(map_dir):
            shutil.rmtree(map_dir, ignore_errors=True)
            if os.path.isdir(map_dir):
                logger.warning(f'地图文件夹删除失败: {map_dir}')
        return True, ''

    # ------------------------------------------------------------ 栅格图
    def _pcd_to_raster(self, pcd_path, output_img, cell_size=None,
                       x_range=None, y_range=None, radar_point=(0, 0, 0),
                       contrast_percentile=None, equalize=True, gamma=None,
                       points=None):
        """点云俯视投影栅格化并输出图像（仿照 uav_service point_cloud_manager.pcd_to_raster）。

        points 传入时直接使用该点数组（process_map_data 裁剪后的点云），
        否则从 pcd_path 文件加载（体素 0.25m 降采样控制参与栅格化的点数）。

        支持对比度增强与异常坐标过滤，内存安全（栅格像素超限自动放大 cell）。
        同时在图上标注 ENU 原点位置（红色圆点）。

        返回 (True/False, col_radar, row_radar)：
        雷达原点在图像中的像素坐标，col 从左到右、row 从下到上。
        """
        try:
            import numpy as np
            from PIL import Image, ImageOps
        except ImportError as e:
            logger.warning(f'numpy/PIL 不可用，跳过点云栅格图生成: {e}')
            return False, 0.0, 0.0
        try:
            if points is not None:
                arr = np.asarray(points, dtype=np.float64)
            else:
                pts, _, _ = PcdPublisher._load_pcd(pcd_path, cell=0.25,
                                                   max_points=800000)
                if not pts:
                    logger.warning('点云读取为空，跳过栅格图生成')
                    return False, 0.0, 0.0
                arr = np.asarray(pts, dtype=np.float64)
            x, y, z = arr[:, 0], arr[:, 1], arr[:, 2]

            # 1.1 过滤异常坐标，防噪点导致投影范围爆炸（对齐 pcd_to_raster）
            max_coord = 10000.0
            valid = (np.abs(x) < max_coord) & (np.abs(y) < max_coord) & \
                    (np.abs(z) < max_coord)
            if not np.all(valid):
                logger.warning(f'剔除 {int(np.sum(~valid))} 个异常坐标点'
                               f'（超出 {max_coord}m）')
                x, y, z = x[valid], y[valid], z[valid]
            if x.size == 0:
                logger.warning('点云坐标全部异常，跳过栅格图生成')
                return False, 0.0, 0.0

            # 2. 确定投影范围（留 1% 边距，范围过小时扩为 ±1m 防除零）
            if x_range is None:
                x_min, x_max = float(x.min()), float(x.max())
                if x_max - x_min < 1e-6:
                    x_min -= 1.0
                    x_max += 1.0
                else:
                    margin = (x_max - x_min) * 0.01
                    x_min -= margin
                    x_max += margin
            else:
                x_min, x_max = x_range
            if y_range is None:
                y_min, y_max = float(y.min()), float(y.max())
                if y_max - y_min < 1e-6:
                    y_min -= 1.0
                    y_max += 1.0
                else:
                    margin = (y_max - y_min) * 0.01
                    y_min -= margin
                    y_max += margin
            else:
                y_min, y_max = y_range

            cell = cell_size or MAP_JPG_CELL
            n_cols = max(int(np.ceil((x_max - x_min) / cell)), 1)
            n_rows = max(int(np.ceil((y_max - y_min) / cell)), 1)
            # 2.1 栅格像素超限时自动放大 cell，防内存溢出（对齐 pcd_to_raster）
            if n_cols * n_rows > MAP_JPG_MAX_PIXELS:
                cell *= float(np.sqrt(n_cols * n_rows / MAP_JPG_MAX_PIXELS))
                n_cols = max(int(np.ceil((x_max - x_min) / cell)), 1)
                n_rows = max(int(np.ceil((y_max - y_min) / cell)), 1)
            logger.info(f'投影范围 X [{x_min:.3f}, {x_max:.3f}] '
                        f'Y [{y_min:.3f}, {y_max:.3f}]，'
                        f'栅格 {n_cols}x{n_rows}px（cell={cell:.4f}m）')

            # 4. 栅格索引与有效点过滤
            cols = np.floor((x - x_min) / cell).astype(np.int64)
            rows = np.floor((y - y_min) / cell).astype(np.int64)
            ok = (cols >= 0) & (cols < n_cols) & (rows >= 0) & (rows < n_rows)
            cols, rows, z = cols[ok], rows[ok], z[ok]
            if z.size == 0:
                logger.warning('没有点在投影范围内')
                return False, 0.0, 0.0

            # 5. 聚合平均高度；行翻转使数组索引 0 对应图像顶部
            flat = rows * n_cols + cols
            z_sum = np.bincount(flat, weights=z, minlength=n_rows * n_cols)
            cnt = np.bincount(flat, minlength=n_rows * n_cols)
            avg = np.zeros((n_rows, n_cols))
            mask = cnt.reshape(n_rows, n_cols) > 0
            avg[mask] = z_sum.reshape(n_rows, n_cols)[mask] / \
                cnt.reshape(n_rows, n_cols)[mask]
            grid = np.flipud(avg)
            mask = np.flipud(mask)

            # 6. 灰度映射（支持百分比裁剪对比度增强）
            vals = grid[mask]
            if vals.size == 0:
                return False, 0.0, 0.0
            gray = np.full((n_rows, n_cols), 128, dtype=np.uint8)
            if contrast_percentile is not None:
                z_low = np.percentile(vals, contrast_percentile)
                z_high = np.percentile(vals, 100 - contrast_percentile)
                if z_high - z_low > 1e-6:
                    g = np.zeros((n_rows, n_cols), dtype=np.float64)
                    g[mask] = 255.0 * (grid[mask] - z_low) / (z_high - z_low)
                    gray = np.clip(g, 0, 255).astype(np.uint8)
            elif float(vals.max()) - float(vals.min()) > 1e-6:
                z_min, z_max = float(vals.min()), float(vals.max())
                g = np.zeros((n_rows, n_cols), dtype=np.float64)
                g[mask] = 255.0 * (grid[mask] - z_min) / (z_max - z_min)
                gray = np.clip(g, 0, 255).astype(np.uint8)

            # 7. 直方图均衡化；8. 伽马校正（可选，默认不启用）
            if equalize:
                gray = np.array(ImageOps.equalize(Image.fromarray(gray, 'L')))
            if gamma is not None:
                gf = gray.astype(np.float32) / 255.0
                gray = (np.power(gf, 1.0 / gamma) * 255).astype(np.uint8)

            img = Image.fromarray(gray, 'L')

            # 9. 计算 ENU 原点 (0,0,0) 的图像像素坐标并标注红点
            #    row 自下而上（与 pcd_to_raster 返回值一致），图像行号需翻转
            rx, ry, rz = radar_point
            col_radar = (rx - x_min) / cell
            row_radar = (ry - y_min) / cell  # 从下到上
            try:
                from PIL import ImageDraw
                draw = ImageDraw.Draw(img)
                px, py = col_radar, n_rows - 1 - row_radar  # 图像行自上而下
                r = max(min(n_rows, n_cols) // 100, 2)
                inside = 0 <= px < n_cols and 0 <= py < n_rows
                if inside:
                    draw.ellipse([px - r, py - r, px + r, py + r],
                                 outline=255, width=max(r // 2, 1))
                    draw.ellipse([px - 1, py - 1, px + 1, py + 1], fill=255)
                logger.info(f'原点 ({rx}, {ry}, {rz}) 图像坐标: col={col_radar:.2f} '
                            f'row={row_radar:.2f}（自下而上），'
                            f'{"图内" if inside else "图外（未标注）"}')
            except Exception as e:
                logger.warning(f'原点标注绘制失败: {e}')

            img.save(output_img, 'JPEG')
            logger.info(f'栅格地图已生成: {output_img}')
            return True, col_radar, row_radar
        except Exception as e:
            logger.error(f'点云栅格图生成失败: {e}')
            return False, 0.0, 0.0

    @staticmethod
    def _png_to_jpg(png_path, out_path):
        """回退：把建图链路栅格截图 map.png 转 jpg 归档。"""
        if not os.path.isfile(png_path):
            logger.warning(f'栅格截图不存在，未生成 jpg: {png_path}')
            return False
        try:
            from PIL import Image
            Image.open(png_path).convert('RGB').save(out_path, 'JPEG')
            logger.info(f'栅格图已由 map.png 转档: {out_path}')
            return True
        except Exception as e:
            logger.warning(f'map.png 转 jpg 失败: {e}')
            return False

    # ------------------------------------------------------------ 元信息
    def _read_json(self):
        try:
            with open(MAP_JSON_PATH, 'r', encoding='utf-8') as f:
                data = json.load(f)
            return data if isinstance(data, list) else []
        except FileNotFoundError:
            return []
        except Exception as e:
            logger.warning(f'map.json 读取失败（按空列表处理）: {e}')
            return []

    def _upsert_record(self, record):
        """按 md5 去重写入地图记录（临时文件 + os.replace 原子写）。"""
        with self._json_lock:
            try:
                maps = [m for m in self._read_json()
                        if isinstance(m, dict) and m.get('md5') != record['md5']]
                maps.append(record)
                tmp = MAP_JSON_PATH + '.tmp'
                with open(tmp, 'w', encoding='utf-8') as f:
                    json.dump(maps, f, ensure_ascii=False, indent=2)
                os.replace(tmp, MAP_JSON_PATH)
                return True
            except Exception as e:
                logger.error(f'map.json 写入失败: {e}')
                return False

    # ------------------------------------------------------------ 工具
    @staticmethod
    def _file_md5(path):
        """按 1MB 分块计算文件 MD5。"""
        h = hashlib.md5()
        try:
            with open(path, 'rb') as f:
                for chunk in iter(lambda: f.read(1024 * 1024), b''):
                    h.update(chunk)
        except OSError as e:
            logger.error(f'文件读取失败 {path}: {e}')
            return ''
        return h.hexdigest()
