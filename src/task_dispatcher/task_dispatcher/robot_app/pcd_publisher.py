#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""数据链路模块（迁移自 robot_app_bridge）。

- /pcl_pose → /robot_app/pcl_pose 转发（RELIABLE + TRANSIENT_LOCAL, d=1）
- 机载 PCD 点云 → /robot_app/pcd_map 分块发布（RELIABLE + TRANSIENT_LOCAL, d=128）
  纯 Python 解析 ascii/binary PCD + 体素降采样，不依赖 open3d（RK3588 友好）

分块协议（与 App 端一致）：
    {"t": "meta", "n": 总点数, "c": 总块数, "cp": 每块点数}
    {"t": "c", "i": 块序号, "p": [x,y,z, ...]}
"""

import base64
import json
import logging
import math
import struct
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .config import (CLOUD_FILE_MAX_POINTS, CLOUD_FILE_VOXEL_CELL,
                     PCD_CHUNK_POINTS, PCD_MAX_POINTS, PCD_VOXEL_CELL,
                     MAP_IMG_JPEG_QUALITY, MAP_IMG_MAX_SIDE,
                     PLAN_PATH_SAMPLE, PLAN_PATH_SRC_TOPIC)

logger = logging.getLogger('robot_app_service.pcd_publisher')

TOPIC_PCL_POSE = '/robot_app/pcl_pose'
TOPIC_PCD_MAP = '/robot_app/pcd_map'
TOPIC_CLOUD_FILE = '/robot_app/cloud_file'
TOPIC_MAP_IMG = '/robot_app/map_img'
TOPIC_PLAN_PATH = '/robot_app/plan_path'


class PcdPublisher:
    """定位转发 + 点云分块发布。"""

    def __init__(self, node):
        self.node = node
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pcl_pose_pub = node.create_publisher(String, TOPIC_PCL_POSE, qos)
        # /pcl_pose 由 Px4Telemetry 统一订阅，这里只注册转发回调，避免同节点重复订阅
        self.node.telemetry.add_pcl_pose_listener(self._pcl_pose_cb)

        # TRANSIENT_LOCAL depth=4：仅保留最近一次发布的 3~4 块。
        # depth 过大时 DDS 缓存会累积全部历史发布（128 条 ≈ 数十 MB），
        # App 断线重连后 rosbridge 会把整段缓存冲刷给客户端，WiFi 链路
        # 被大流量占满 → ping 超时 → 反复断连重连的死循环
        map_qos = QoSProfile(
            depth=4,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pcd_map_pub = node.create_publisher(String, TOPIC_PCD_MAP, map_qos)

        # 点云详情按需下发（RELIABLE + VOLATILE）：App 请求 CLOUD:FILE:GET 后分块发布
        cloud_qos = QoSProfile(
            depth=PCD_CHUNK_POINTS + 4,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.cloud_file_pub = node.create_publisher(String, TOPIC_CLOUD_FILE, cloud_qos)
        self._cloud_file_lock = threading.Lock()
        self._cloud_file_publishing = False
        self._cloud_file_gen = 0

        # 地图栅格图按需下发（RELIABLE + VOLATILE，单帧 base64 JSON，MAP:IMG:<md5> 触发）
        map_img_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.map_img_pub = node.create_publisher(String, TOPIC_MAP_IMG, map_img_qos)

        # 规划轨迹（ego_planner /planning/bspline → 采样 JSON /robot_app/plan_path）
        self.plan_path_pub = node.create_publisher(String, TOPIC_PLAN_PATH, 10)
        self._last_plan_pub_ts = 0.0
        self._plan_bspline_sub = None
        try:
            from traj_utils.msg import Bspline
        except Exception as exc:
            logger.warning(f'未找到 traj_utils/Bspline，规划轨迹叠加不可用: {exc}')
        else:
            self._plan_bspline_sub = node.create_subscription(
                Bspline, PLAN_PATH_SRC_TOPIC, self._plan_bspline_cb, 10)

    @staticmethod
    def _sample_bspline(pos_pts, knots, order, samples=PLAN_PATH_SAMPLE):
        """对均匀三次 B 样条（knots 为完整节点向量）做 de Boor 采样，返回 [(x,y,z), ...]。"""
        n = len(pos_pts)
        if n == 0:
            return []
        if n == 1:
            return [(float(pos_pts[0].x), float(pos_pts[0].y), float(pos_pts[0].z))]
        try:
            p = int(order)
            if p < 1 or not knots or len(knots) < n + p + 1:
                raise ValueError('knots length mismatch')
            u0 = float(knots[p])
            u1 = float(knots[n])
            if u1 <= u0:
                raise ValueError('knots range invalid')
            ctrl = [(float(pt.x), float(pt.y), float(pt.z)) for pt in pos_pts]

            def eval_at(u):
                k = p
                for i in range(p, n):
                    if knots[i] <= u < knots[i + 1] or i == n - 1:
                        k = i
                        break
                d = [list(ctrl[j]) for j in range(k - p, k + 1)]
                for r in range(1, p + 1):
                    for j in range(p, r - 1, -1):
                        i = k - p + j
                        denom = float(knots[i + p + 1 - r]) - float(knots[i])
                        a = 0.0 if abs(denom) < 1e-12 else (u - float(knots[i])) / denom
                        for axis in (0, 1, 2):
                            d[j][axis] = (1.0 - a) * d[j - 1][axis] + a * d[j][axis]
                return d[p]

            out = []
            for s in range(samples):
                u = u0 + (u1 - u0) * s / max(1, samples - 1)
                out.append(eval_at(u))
            return out
        except Exception:
            # 参数异常时退化为控制点折线，保证 App 至少能看到规划走向
            return [(float(pt.x), float(pt.y), float(pt.z)) for pt in pos_pts]

    def _plan_bspline_cb(self, msg):
        try:
            pts = self._sample_bspline(msg.pos_pts, msg.knots, msg.order, PLAN_PATH_SAMPLE)
            if len(pts) < 2:
                return
            now = time.time()
            if now - self._last_plan_pub_ts < 0.1:
                return
            self._last_plan_pub_ts = now
            payload = {
                'id': int(getattr(msg, 'traj_id', 0)),
                'n': len(pts),
                'p': [[round(float(x), 4), round(float(y), 4), round(float(z), 4)]
                      for x, y, z in pts],
            }
            self.plan_path_pub.publish(String(data=json.dumps(payload, separators=(',', ':'))))
        except Exception as exc:
            logger.debug(f'规划轨迹转发失败: {exc}')

    # ------------------------------------------------------------ 定位转发
    def _pcl_pose_cb(self, msg: PoseWithCovarianceStamped):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        payload = json.dumps({
            'x': float(pose.position.x),
            'y': float(pose.position.y),
            'z': float(pose.position.z),
            'yaw_deg': round(math.degrees(yaw), 3),
        })
        self.pcl_pose_pub.publish(String(data=payload))

    # ------------------------------------------------------------ 点云发布
    def begin_cloud_file_request(self) -> int:
        """登记一次新的点云详情请求并返回序号；此前的请求（含正在下发的）随即失效。"""
        with self._cloud_file_lock:
            self._cloud_file_gen += 1
            return self._cloud_file_gen

    def publish_pcd_file(self, path, chunk_pts=PCD_CHUNK_POINTS,
                         cell=CLOUD_FILE_VOXEL_CELL,
                         max_points=CLOUD_FILE_MAX_POINTS,
                         token=None) -> int:
        """按需下发归档点云文件（1.5m 体素降采样），协议与 publish_pcd_map 一致。

        token 为 begin_cloud_file_request 返回的序号：一旦有更新的请求，本轮下发立即中止。
        返回：>0 发布点数；-1 已有下发任务占用；0 失败/为空/被新请求取代。阻塞，任务线程调用。
        """
        with self._cloud_file_lock:
            if self._cloud_file_publishing:
                self.node.get_logger().warning(f'点云下发进行中，忽略请求: {path}')
                return -1
            self._cloud_file_publishing = True
            if token is None:
                token = self._cloud_file_gen
        try:
            try:
                pts, raw_n, cell_eff = self._load_pcd(path, cell, max_points)
            except Exception as e:
                self.node.get_logger().error(f'点云加载失败 {path}: {e}')
                return 0
            n = len(pts)
            if n == 0:
                self.node.get_logger().error(f'点云为空: {path}')
                return 0
            self.node.get_logger().info(
                f'点云详情降采样完成: 原始 {raw_n} 点 -> {n} 点（体素 {cell_eff:.2f}m）')

            if token != self._cloud_file_gen:
                self.node.get_logger().info(f'点云下发已被新请求取代，放弃: {path}')
                return 0
            chunks = (n + chunk_pts - 1) // chunk_pts
            self.cloud_file_pub.publish(String(data=json.dumps(
                {'t': 'meta', 'n': n, 'c': chunks, 'cp': chunk_pts})))
            for ci in range(chunks):
                if token != self._cloud_file_gen:
                    self.node.get_logger().info(
                        f'点云下发被新请求取代，中止: {path}（已发 {ci}/{chunks} 块）')
                    return 0
                part = pts[ci * chunk_pts:(ci + 1) * chunk_pts]
                flat = [round(v, 2) for p in part for v in p]
                self.cloud_file_pub.publish(
                    String(data=json.dumps({'t': 'c', 'i': ci, 'p': flat})))
                time.sleep(0.05)  # 块间限速，App 端按收到的块数展示进度
            self.node.get_logger().info(
                f'点云详情已下发: {chunks} 块 / {n} 点 -> {TOPIC_CLOUD_FILE}')
            return n
        finally:
            self._cloud_file_publishing = False

    def publish_pcd_map(self, path, chunk_pts=PCD_CHUNK_POINTS,
                        max_points=PCD_MAX_POINTS, cell=PCD_VOXEL_CELL) -> int:
        """解析 PCD 文件并分块发布，返回发布点数（失败/为空返回 0）。阻塞，任务线程调用。"""
        try:
            pts, raw_n, cell_eff = self._load_pcd(path, cell, max_points)
        except Exception as e:
            self.node.get_logger().error(f'点云加载失败 {path}: {e}')
            return 0
        n = len(pts)
        if n == 0:
            self.node.get_logger().error(f'点云为空: {path}')
            return 0
        self.node.get_logger().info(
            f'点云降采样完成: 原始 {raw_n} 点 -> {n} 点（体素 {cell_eff:.2f}m）')

        chunks = (n + chunk_pts - 1) // chunk_pts
        self.pcd_map_pub.publish(String(data=json.dumps(
            {'t': 'meta', 'n': n, 'c': chunks, 'cp': chunk_pts})))
        for ci in range(chunks):
            part = pts[ci * chunk_pts:(ci + 1) * chunk_pts]
            flat = [round(v, 2) for p in part for v in p]
            self.pcd_map_pub.publish(String(data=json.dumps({'t': 'c', 'i': ci, 'p': flat})))
            time.sleep(0.1)  # 块间限速，避免大包突发挤占 WiFi 链路导致遥测饿死
        self.node.get_logger().info(f'点云已发布: {chunks} 块 / {n} 点 -> {TOPIC_PCD_MAP}')
        return n

    def publish_map_image(self, md5, path):
        """下发地图栅格图 jpg（base64 单帧 JSON：{"md5":..., "data":...}）。

        下发前压缩（降低分辨率 + 重新编码），减少传输体积；原始文件不动。
        """
        data = None
        try:
            from PIL import Image
            import io
            with Image.open(path) as img:
                img = img.convert('L')
                w, h = img.size
                long_side = max(w, h)
                if long_side > MAP_IMG_MAX_SIDE:
                    scale = MAP_IMG_MAX_SIDE / float(long_side)
                    img = img.resize((max(int(w * scale), 1),
                                      max(int(h * scale), 1)),
                                     Image.LANCZOS)
                buf = io.BytesIO()
                img.save(buf, format='JPEG', quality=MAP_IMG_JPEG_QUALITY,
                         optimize=True)
                data = buf.getvalue()
        except Exception as e:
            self.node.get_logger().warning(
                f'栅格图压缩失败（改用原图下发）: {e}')
        if data is None:
            try:
                with open(path, 'rb') as f:
                    data = f.read()
            except OSError as e:
                self.node.get_logger().error(f'栅格图读取失败 {path}: {e}')
                return
        if not data:
            self.node.get_logger().error(f'栅格图为空: {path}')
            return
        b64 = base64.b64encode(data).decode('ascii')
        self.map_img_pub.publish(String(data=json.dumps({'md5': md5, 'data': b64})))
        self.node.get_logger().info(f'栅格地图已下发: {md5}（压缩后 {len(data)} 字节）')

    @staticmethod
    def _load_pcd(path, cell=0.30, max_points=240000):
        """纯 Python 解析 PCD（ascii/binary），按体素格去重降采样。"""
        with open(path, 'rb') as f:
            data = f.read()
        header = {}
        off = 0
        while True:
            eol = data.find(b'\n', off)
            line = data[off:eol].decode('ascii', 'ignore').strip()
            off = eol + 1
            if line.startswith('#') or not line:
                continue
            parts = line.split()
            header[parts[0].upper()] = parts[1:]
            if parts[0].upper() == 'DATA':
                break
        fields = header.get('FIELDS', [])
        xi = fields.index('x')
        yi = fields.index('y')
        zi = fields.index('z')
        n = int(header['POINTS'][0])
        fmt = header['DATA'][0].lower()
        pts = []
        if fmt == 'ascii':
            body = data[off:].decode('ascii', 'ignore').split()
            stride = len(fields)
            for i in range(n):
                b = i * stride
                pts.append((float(body[b + xi]), float(body[b + yi]),
                            float(body[b + zi])))
        elif fmt == 'binary':
            sizes = [int(s) for s in header.get('SIZE', [])]
            if any(s != 4 for s in sizes):
                raise ValueError('binary 仅支持 SIZE=4 字段')
            item = struct.Struct('<' + 'f' * len(sizes))
            for i in range(n):
                vals = item.unpack_from(data, off + i * item.size)
                pts.append((vals[xi], vals[yi], vals[zi]))
        else:
            raise ValueError(f'不支持的 DATA 格式: {fmt}（支持 ascii/binary）')
        # 体素格去重降采样；超出上限时逐步放大体素重新网格化，保证输出点数受控
        def grid(cell_size):
            seen = {}
            for p in pts:
                k = (int(p[0] / cell_size), int(p[1] / cell_size),
                     int(p[2] / cell_size))
                if k not in seen:
                    seen[k] = p
            return seen

        cell_eff = cell
        seen = grid(cell_eff)
        while len(seen) > max_points:
            cell_eff *= 1.5
            seen = grid(cell_eff)
        return list(seen.values()), len(pts), cell_eff
