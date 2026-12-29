#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仿真雷达点云桥：Gazebo 下视雷达 /livox_down/lidar -> map 系 /lio/cloud_world。

真机的 /lio/cloud_world 由 Super-LIO 发布，仿真 demo 不启动 Super-LIO，
只有 Gazebo 桥出的 /livox_down/lidar（sensor_msgs/PointCloud2，雷达系）。
本节点把每帧点云按 TF（tf_publisher 发布的 map->...->雷达 真值变换）转到 map 系，
再按真机话题名 /lio/cloud_world 发布，后续 web_pointcloud_bridge -> 
/lio/cloud_world/web_processed 以及 App / robot_app 均无需改动。

用法（通常由 launch/online_sim_control.launch.py 拉起）：
    python3 sim_lidar_cloud_bridge.py --src-topic /livox_down/lidar \
        --dst-topic /lio/cloud_world --target-frame map
"""

import argparse
import logging
import math
import os
import sys
import time

import numpy as np

logger = logging.getLogger('sim_lidar_cloud_bridge')


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description='仿真雷达 /livox_down/lidar -> map 系 /lio/cloud_world 桥')
    parser.add_argument('--src-topic', default='/livox_down/lidar',
                        help='Gazebo 雷达点云话题（sensor_msgs/PointCloud2）')
    parser.add_argument('--dst-topic', default='/lio/cloud_world',
                        help='对外的累积点云话题名（与真机 Super-LIO 输出一致）')
    parser.add_argument('--target-frame', default='map',
                        help='输出点云坐标系（与真机 /lio/cloud_world 一致用 map）')
    parser.add_argument('--frame-prefix', default='',
                        help='可选雷达 frame_id 命名空间前缀（如 x500_depth_0/），查找 TF 失败时兜底')
    parser.add_argument('--min-range', type=float, default=0.6,
                        help='过滤雷达到自身过近的假点距离(m)；gz gpu_lidar 边界会钳制到 min(r=0.45)')
    parser.add_argument('--use-sim-time', default='true', choices=['true', 'false'],
                        help='是否跟随 Gazebo 仿真时钟（仿真必须 true）')
    return parser.parse_args()


def _cloud_xyz(msg):
    """从 PointCloud2 解析 Nx3 的 xyz（兼容字段偏移与 row_step 行对齐）。"""
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields for k in ('x', 'y', 'z')):
        raise ValueError(f'点云缺少 x/y/z 字段: {[f.name for f in msg.fields]}')
    big = bool(msg.is_bigendian)
    endian = '>' if big else '<'
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [endian + 'f4'] * 3,
        'offsets': [fields['x'].offset, fields['y'].offset, fields['z'].offset],
        'itemsize': msg.point_step,
    })
    width, height = int(msg.width), max(1, int(msg.height))
    raw = memoryview(msg.data)
    if width <= 0:
        return np.empty((0, 3), dtype=np.float64)
    if height == 1 or msg.row_step == width * msg.point_step:
        arr = np.frombuffer(raw, dtype=dtype, count=width * height)
    else:
        rows = []
        for r in range(height):
            start = r * msg.row_step
            end = start + width * msg.point_step
            rows.append(np.frombuffer(raw[start:end], dtype=dtype, count=width))
        arr = np.concatenate(rows) if rows else np.empty(0, dtype=dtype)
    pts = np.stack([arr['x'], arr['y'], arr['z']], axis=1).astype(np.float64, copy=False)
    return pts


def _quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return None
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def main() -> int:
    args = parse_args()
    logging.basicConfig(
        level=logging.INFO,
        format='[%(asctime)s] [%(name)s] [%(levelname)s] [%(filename)s:%(lineno)d] %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S',
    )

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2, PointField
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    use_sim_time = args.use_sim_time.lower() == 'true'
    node = Node('sim_lidar_cloud_bridge',
                parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)])
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    pub = node.create_publisher(
        PointCloud2, args.dst_topic,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    sub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

    prefix = args.frame_prefix.strip().lstrip('/')
    if prefix and not prefix.endswith('/'):
        prefix += '/'
    stats = {'pub': 0, 'skip': 0, 'first_frame': None, 'last_log': 0.0, 'last_warn': 0.0}

    def lookup(frame_id):
        """返回 target <- source 的最新 TF；单线程执行器里不阻塞等待，避免卡住 TF 回调。"""
        candidates = [frame_id]
        if prefix and not frame_id.startswith(prefix):
            candidates.append(prefix + frame_id)
        last_exc = None
        for frame in candidates:
            try:
                return tf_buffer.lookup_transform(args.target_frame, frame, Time())
            except Exception as exc:  # tf2_ros.TransformException
                last_exc = exc
        raise last_exc if last_exc else RuntimeError('lookup_transform failed')

    def on_cloud(msg: PointCloud2):
        src_frame = (msg.header.frame_id or '').strip().lstrip('/')
        if not src_frame:
            now = time.time()
            if now - stats['last_warn'] >= 5.0:
                stats['last_warn'] = now
                logger.warning('收到 %s 但 header.frame_id 为空，跳过', args.src_topic)
            return
        if stats['first_frame'] is None:
            stats['first_frame'] = src_frame
            logger.info('首次收到 %s: frame_id=%s width=%d height=%d fields=%s',
                        args.src_topic, src_frame, msg.width, msg.height,
                        [f.name for f in msg.fields])
        try:
            tf = lookup(src_frame)
        except Exception as exc:
            stats['skip'] += 1
            now = time.time()
            if now - stats['last_warn'] >= 5.0:
                stats['last_warn'] = now
                logger.warning('TF %s -> %s 暂不可用(%s)，跳过第 %d 帧；'
                               '请确认 tf_publisher 已启动且雷达 frame_id 匹配',
                               src_frame, args.target_frame, exc, stats['skip'])
            return
        try:
            pts = _cloud_xyz(msg)
        except Exception as exc:
            now = time.time()
            if now - stats['last_warn'] >= 5.0:
                stats['last_warn'] = now
                logger.warning('解析 %s 失败: %s', args.src_topic, exc)
            return
        if len(pts) == 0:
            return
        finite = np.isfinite(pts).all(axis=1)
        pts = pts[finite]
        if args.min_range > 0.0 and len(pts):
            r2 = np.einsum('ij,ij->i', pts, pts)
            pts = pts[r2 >= args.min_range * args.min_range]
        if len(pts) == 0:
            return

        q = tf.transform.rotation
        rot = _quat_to_matrix(q.x, q.y, q.z, q.w)
        if rot is None:
            return
        tr = tf.transform.translation
        world = pts @ rot.T
        world += np.array([tr.x, tr.y, tr.z], dtype=np.float64)

        out = PointCloud2()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = args.target_frame
        out.height = 1
        out.width = int(world.shape[0])
        out.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        out.is_bigendian = False
        out.point_step = 12
        out.row_step = out.point_step * out.width
        out.is_dense = True
        out.data = world.astype('<f4', copy=False).tobytes()
        pub.publish(out)
        stats['pub'] += 1
        now = time.time()
        if stats['pub'] == 1 or now - stats['last_log'] >= 60.0:
            stats['last_log'] = now
            logger.info('已转发 %d 帧 %s -> %s（map系 %d 点，最新源 frame=%s）',
                        stats['pub'], args.src_topic, args.dst_topic,
                        out.width, src_frame)

    node.create_subscription(PointCloud2, args.src_topic, on_cloud, sub_qos)
    logger.info('雷达点云桥: %s -> %s (target=%s, prefix=%s, use_sim_time=%s)',
                args.src_topic, args.dst_topic, args.target_frame,
                prefix or '(无)', use_sim_time)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
