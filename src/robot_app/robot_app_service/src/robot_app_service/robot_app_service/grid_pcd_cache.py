#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""已采点云缓存与转发（RK3588 机载）。

- 订阅 /grid_map/occupancy_inflate/web_processed（sensor_msgs/PointCloud2，
  采集链路处理后的已采点云），解析 xyz 字段并**逐帧累积**成整幅已采点云
  （采集链路按增量发布，每帧只有几个到几百个新增点，只看最后一帧会只剩 1~2 点）
- 收到 App 的 CLOUD:GET 指令时，按 /robot_app/pcd_map 相同分块协议发布到
  /robot_app/grid_pcd（RELIABLE + VOLATILE, d=128）

分块协议（与 pcd_map 一致，见 docs/robot_app_uav_service_通信协议.md）：
    {"t": "meta", "n": 总点数, "c": 总块数, "cp": 每块点数}
    {"t": "c", "i": 块序号, "p": [x,y,z, ...]}

排障（CLOUD:GET 返回「暂无已采点云数据」时）：
- 同时以 BEST_EFFORT 与 TRANSIENT_LOCAL 两种 QoS 订阅：后者兼容「只发一次」的
  latched 发布端（如 grid_map 处理完只发一帧）；
- 点云类型由 config.GRID_PCD_SRC_TYPE 决定：同一节点内同一主题名只能存在一种
  消息类型，混用会让 rcl 直接报 incompatible type 并使节点启动失败；
- diagnose() 汇总发布者数量、实际类型、已收消息数、最后错误、相似主题，
  便于区分「主题名/类型不符」「QoS 不兼容」「点的值全为 NaN」等问题。
"""

import json
import logging
import math
import struct
import threading
import time

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud, PointCloud2
from std_msgs.msg import String

from .config import (GRID_PCD_SRC_TOPIC, GRID_PCD_SRC_TYPE, PCD_CHUNK_POINTS,
                     PCD_MAX_POINTS, PCD_VOXEL_CELL)

logger = logging.getLogger('robot_app_service.grid_pcd_cache')

TOPIC_GRID_PCD_SRC = GRID_PCD_SRC_TOPIC
TOPIC_GRID_PCD = '/robot_app/grid_pcd'

# sensor_msgs/PointField datatype -> (字节数, struct 格式)
_DATATYPE_SIZE = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
_STRUCT_FMT = {1: 'b', 2: 'B', 3: 'h', 4: 'H', 5: 'i', 6: 'I', 7: 'f', 8: 'd'}

# 采集链路在同一个主题上会发布两种形态的帧：
#  - 大帧（整幅点云，单帧可达数万点）：解析限频，丢掉中间帧不影响最终结果；
#  - 小帧（每帧只带本帧新增点，几到几百点）：必须逐帧解析并累积，
#    否则缓存里只剩最后一帧的几个点（App 会显示「已采点云：1 点」）。
_BIG_FRAME_POINTS = 20000
_PARSE_MIN_INTERVAL = 2.0


class GridPcdCache:
    """已采点云（PointCloud2）缓存与按需分块发布。"""

    def __init__(self, node, chunk_pts=PCD_CHUNK_POINTS, max_points=PCD_MAX_POINTS,
                 cell=PCD_VOXEL_CELL):
        self.node = node
        self.chunk_pts = chunk_pts
        self.max_points = max_points
        self.cell = cell
        self._lock = threading.Lock()
        self._voxels = {}         # 累计已采点云：体素键 -> 代表点 (x, y, z)
        self._eff_cell = cell     # 当前生效体素（点数超上限时自动放大）
        self._last_parse = 0.0
        self._parse_skipped = 0   # 大帧限频丢弃的帧数（仅用于诊断）
        self._log_seq = 0
        self._publishing = False  # 防止并发发布导致块序交错
        self._have_data = threading.Event()

        # 诊断信息
        self._msg_count = 0
        self._last_msg_ts = 0.0
        self._last_raw_n = 0
        self._last_error = ''
        self._last_warn = 0.0

        # 订阅采集链路已采点云。
        # 注意：同一节点内同一主题名只允许一种消息类型，否则 rcl 会直接报
        #   create_subscription() called for existing topic name ... with
        #   incompatible type ... invalid allocator
        # 并让节点在 __init__ 阶段崩溃（/robot_app/command 服务随之消失，
        # App 侧只看到 "Service /robot_app/command does not exist"）。
        # 因此类型由 config.GRID_PCD_SRC_TYPE 决定，PointCloud2 / PointCloud 二选一。
        sub_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        if GRID_PCD_SRC_TYPE == 'PointCloud':
            node.create_subscription(PointCloud, TOPIC_GRID_PCD_SRC,
                                     self._cloud_cb_legacy, sub_qos)
            node.get_logger().info(
                f'已采点云订阅 {TOPIC_GRID_PCD_SRC}（sensor_msgs/PointCloud）')
        else:
            # BEST_EFFORT 可同时匹配 RELIABLE/BEST_EFFORT 发布端
            node.create_subscription(PointCloud2, TOPIC_GRID_PCD_SRC,
                                     self._cloud_cb, sub_qos)
            # 兜底：latched 发布端（TRANSIENT_LOCAL，只发一帧或启动前已发过）用同 QoS 接收历史帧
            latched_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            node.create_subscription(PointCloud2, TOPIC_GRID_PCD_SRC,
                                     self._cloud_cb, latched_qos)
            node.get_logger().info(
                f'已采点云订阅 {TOPIC_GRID_PCD_SRC}（sensor_msgs/PointCloud2）')

        # 按需发布：VOLATILE（每帧都是 CLOUD:GET 触发的新数据，无需缓存历史）
        pub_qos = QoSProfile(depth=128, reliability=ReliabilityPolicy.RELIABLE)
        self.grid_pcd_pub = node.create_publisher(String, TOPIC_GRID_PCD, pub_qos)

    # ------------------------------------------------------------ 采集链路
    def _cloud_cb(self, msg: PointCloud2):
        self._msg_count += 1
        self._last_msg_ts = time.monotonic()
        if self._msg_count == 1:
            self.node.get_logger().info(
                f'已采点云首次收到消息: {msg.width}x{msg.height}, '
                f'point_step={msg.point_step}, row_step={msg.row_step}, '
                f'fields={[f.name for f in msg.fields]}, data={len(msg.data)}B')

        if max(0, msg.width) * max(1, msg.height) > _BIG_FRAME_POINTS:
            now = time.monotonic()
            if now - self._last_parse < _PARSE_MIN_INTERVAL:
                self._parse_skipped += 1
                return
            self._last_parse = now
        try:
            pts, raw_n = self._parse_xyz(msg)
        except Exception as e:
            self._last_error = f'解析失败: {e}'
            self._log_warn(self._last_error)
            return
        self._accept_points(pts, raw_n)

    def _cloud_cb_legacy(self, msg: PointCloud):
        """兼容 sensor_msgs/PointCloud（points 为 Point32 数组）。"""
        self._msg_count += 1
        self._last_msg_ts = time.monotonic()
        if len(msg.points) > _BIG_FRAME_POINTS:
            now = time.monotonic()
            if now - self._last_parse < _PARSE_MIN_INTERVAL:
                self._parse_skipped += 1
                return
            self._last_parse = now
        pts = [(p.x, p.y, p.z) for p in msg.points
               if math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)]
        self._accept_points(pts, len(msg.points))

    def _accept_points(self, pts, raw_n):
        """把一帧点云并入累计缓存（体素去重），增量帧不会被后一帧覆盖。"""
        self._last_raw_n = raw_n
        if not pts:
            # 增量发布链路常见空帧（本帧无新增点），不能因此清掉已有数据
            if not self._voxels:
                self._last_error = f'无有效点（原始 {raw_n} 点，可能全为 NaN/Inf 或 data 为空）'
                self._log_warn(self._last_error)
            return
        with self._lock:
            added = self._merge(pts)
            total = len(self._voxels)
        self._last_error = ''
        self._have_data.set()
        self._log_seq += 1
        if self._log_seq % 20 == 1:
            self.node.get_logger().info(
                f'已采点云已缓存: 本帧原始 {raw_n} 点 / 新增 {added} 点 -> '
                f'累计 {total} 点 -> {TOPIC_GRID_PCD_SRC}')

    def _merge(self, pts):
        """按生效体素并入累计点云；超过上限时放大体素重新网格化。"""
        added = 0
        cell = self._eff_cell
        for p in pts:
            k = (int(p[0] / cell), int(p[1] / cell), int(p[2] / cell))
            if k not in self._voxels:
                self._voxels[k] = p
                added += 1
        while len(self._voxels) > self.max_points:
            cell = self._eff_cell = self._eff_cell * 1.5
            merged = {}
            for p in self._voxels.values():
                k = (int(p[0] / cell), int(p[1] / cell), int(p[2] / cell))
                merged.setdefault(k, p)
            self._voxels = merged
            self.node.get_logger().info(
                f'已采点云超上限 {self.max_points}，体素放大到 {cell:.2f}m '
                f'-> {len(self._voxels)} 点')
        return added

    def _log_warn(self, text):
        """同一原因最多 30s 打一次，避免高频帧刷屏。"""
        now = time.monotonic()
        if now - self._last_warn < 30.0:
            return
        self._last_warn = now
        self.node.get_logger().warning(f'已采点云{text} ({TOPIC_GRID_PCD_SRC})')

    @staticmethod
    def _parse_xyz(msg: PointCloud2):
        """纯 Python 解析 PointCloud2 的 x/y/z 字段（跳过 NaN/Inf 点）。"""
        fields = {f.name: f for f in msg.fields}
        for name in ('x', 'y', 'z'):
            if name not in fields:
                raise ValueError(f'PointCloud2 缺少字段 {name}')
        for name in ('x', 'y', 'z'):
            if fields[name].datatype not in _STRUCT_FMT:
                raise ValueError(f'字段 {name} datatype 不支持: {fields[name].datatype}')
        offs = {n: fields[n].offset for n in ('x', 'y', 'z')}
        prefix = '>' if msg.is_bigendian else '<'
        fmts = {n: prefix + _STRUCT_FMT[fields[n].datatype] for n in ('x', 'y', 'z')}
        step = msg.point_step
        if step <= 0:
            raise ValueError(f'point_step 非法: {step}')
        data = bytes(msg.data)
        w = max(0, msg.width)
        h = max(1, msg.height)
        row_step = msg.row_step if msg.row_step > 0 else step * w
        pts = []
        n = w * h
        for r in range(h):
            row_base = r * row_step
            if row_base + step > len(data):
                break
            for c in range(w):
                base = row_base + c * step
                if base + step > len(data):
                    break
                x = struct.unpack_from(fmts['x'], data, base + offs['x'])[0]
                y = struct.unpack_from(fmts['y'], data, base + offs['y'])[0]
                z = struct.unpack_from(fmts['z'], data, base + offs['z'])[0]
                if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                    pts.append((x, y, z))
        return pts, n

    # ------------------------------------------------------------ App 取数
    def has_data(self):
        with self._lock:
            return len(self._voxels) > 0

    def clear(self):
        """清空累计已采点云（新一次建图任务开始时调用）。"""
        with self._lock:
            self._voxels = {}
            self._eff_cell = self.cell
        self._parse_skipped = 0
        self._log_seq = 0
        self._have_data.clear()
        self.node.get_logger().info('已采点云缓存已清空')

    def publisher_count(self):
        try:
            return self.node.count_publishers(TOPIC_GRID_PCD_SRC)
        except Exception:
            return -1

    def wait_for_data(self, timeout=2.0):
        """等待首帧有效点云（已缓存则立即返回 True）。"""
        if self.has_data():
            return True
        return self._have_data.wait(timeout) and self.has_data()

    def stats(self):
        """订阅与缓存状态（用于 CLOUD:GET 失败时的诊断输出）。"""
        types = []
        similar = []
        try:
            for name, tps in self.node.get_topic_names_and_types():
                if name == TOPIC_GRID_PCD_SRC:
                    types = list(tps)
                elif 'web_processed' in name or 'occupancy_inflate' in name:
                    similar.append(name)
        except Exception:
            pass
        with self._lock:
            cached = len(self._voxels)
        return {
            'topic': TOPIC_GRID_PCD_SRC,
            'publishers': self.publisher_count(),
            'types': types,
            'similar': similar,
            'messages': self._msg_count,
            'skippedFrames': self._parse_skipped,
            'effCell': round(self._eff_cell, 2),
            'lastMsgAge': (round(time.monotonic() - self._last_msg_ts, 1)
                           if self._last_msg_ts else None),
            'rawPoints': self._last_raw_n,
            'cached': cached,
            'error': self._last_error,
        }

    def diagnose(self):
        """把 stats() 翻译成一句可读原因。"""
        st = self.stats()
        pubs = st['publishers']
        if pubs == 0:
            hint = ('未发现该主题的发布者：确认采集链路已启动、主题名一致，'
                    '且 ROS_DOMAIN_ID / RMW_IMPLEMENTATION / ROS_LOCALHOST_ONLY 与采集节点相同')
            if st['similar']:
                hint += '；发现相似主题 ' + ', '.join(st['similar'][:2])
            return hint
        expected = ('sensor_msgs/msg/PointCloud'
                    if GRID_PCD_SRC_TYPE == 'PointCloud'
                    else 'sensor_msgs/msg/PointCloud2')
        other = ('sensor_msgs/msg/PointCloud2'
                 if GRID_PCD_SRC_TYPE == 'PointCloud'
                 else 'sensor_msgs/msg/PointCloud')
        if st['types'] and expected not in st['types']:
            if other in st['types']:
                return (f'主题类型为 {"/".join(st["types"])}，与订阅类型 {expected} 不一致；'
                        f'请在 config.py 把 GRID_PCD_SRC_TYPE 改为 '
                        f'"{other.rsplit("/", 1)[-1]}" 后重启服务')
            return f'主题类型为 {"/".join(st["types"])}，不是 {expected}'
        if st['messages'] == 0:
            return f'已发现 {pubs} 个发布者但未收到消息（QoS 不兼容或当前未发布）'
        if st['error']:
            return st['error']
        if st['cached'] == 0:
            return f'已收到 {st["messages"]} 条消息但无有效点（原始 {st["rawPoints"]} 点）'
        return f'缓存 {st["cached"]} 点'

    def publish_cached(self) -> int:
        """按需发布缓存的已采点云到 /robot_app/grid_pcd，返回发布点数（无数据返回 0）。"""
        with self._lock:
            if self._publishing:
                return -1  # 上一轮发布未结束，忽略重复请求
            pts = list(self._voxels.values())
            self._publishing = True
        try:
            n = len(pts)
            if n == 0:
                return 0
            chunks = (n + self.chunk_pts - 1) // self.chunk_pts
            self.grid_pcd_pub.publish(String(data=json.dumps(
                {'t': 'meta', 'n': n, 'c': chunks, 'cp': self.chunk_pts})))
            for ci in range(chunks):
                part = pts[ci * self.chunk_pts:(ci + 1) * self.chunk_pts]
                flat = [round(v, 2) for p in part for v in p]
                self.grid_pcd_pub.publish(
                    String(data=json.dumps({'t': 'c', 'i': ci, 'p': flat})))
                time.sleep(0.05)  # 块间限速，避免突发挤占 WiFi 链路
            self.node.get_logger().info(
                f'已采点云已发布: {chunks} 块 / {n} 点 -> {TOPIC_GRID_PCD}')
            return n
        finally:
            with self._lock:
                self._publishing = False
