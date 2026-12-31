#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PX4 遥测订阅模块。

订阅 PX4 uORB 话题与 /pcl_pose，向任务线程提供：
- arming_state / takeoff_time（起降状态机判据，与 uav_service ros2_topic_subscriber 一致）
- 当前位置 (x, y, z, d)：优先 /pcl_pose（SLAM 定位），未收到时回退 PX4 vehicle_local_position
"""

import copy
import json
import logging
import time

import rclpy
import math
import threading

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import BatteryStatus
from px4_msgs.msg import FailsafeFlags
from px4_msgs.msg import VehicleGlobalPosition
from px4_msgs.msg import VehicleLocalPosition
from px4_msgs.msg import VehicleStatus
from rclpy.qos_event import PublisherEventCallbacks
from std_msgs.msg import String as StringMsg

logger = logging.getLogger('robot_app_service.px4_telemetry')

# PX4 遥测使用 BEST_EFFORT + VOLATILE（与 uav_service / App 端一致）
PX4_QOS_DEPTH = 10


class Px4Telemetry:
    """PX4 与 SLAM 遥测缓存（线程安全，供任务线程轮询）。"""

    def __init__(self, node):
        self.node = node
        self._lock = threading.Lock()

        # ARMING_STATE_DISARMED = 1；ARMING_STATE_ARMED = 2
        self._arming_state = None
        self._takeoff_time = 0
        self._vehicle_status = None
        self._local_yaw = 0.0

        # 位置：导航模式 /pcl_pose 优先，建图模式 /lio/odom 优先，PX4 本地位置兜底
        self._position = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'd': 0.0}
        self._pcl_pose_seen = False
        self._pcl_last_t = 0.0
        self._odom = None
        self._odom_last_t = 0.0
        # 建图服务（build_map_drone）运行/启动中：建图模式直接使用 /lio/odom
        self._mapping_mode = False
        self._local_pos = None
        self._pcl_pose_listeners = []

        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        px4_qos = QoSProfile(
            depth=PX4_QOS_DEPTH,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        # /pcl_pose 与 uav_service 订阅参数一致：RELIABLE + TRANSIENT_LOCAL, d=1
        pcl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.node.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status', self._vehicle_status_cb, px4_qos)
        self.node.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._local_pos_cb, px4_qos)
        self.node.create_subscription(
            PoseWithCovarianceStamped, '/pcl_pose', self._pcl_pose_cb, pcl_qos)
        # 建图模式（build_map_drone）无 /pcl_pose，直接使用 Super-LIO /lio/odom
        self.node.create_subscription(
            Odometry, '/lio/odom', self._lio_odom_cb, px4_qos)

        # App 遥测转发：聚合 JSON @10Hz（App 不直连 PX4 消息，与飞控版本解耦）
        # 独立节点 + 独立执行器线程：点云等大流量 DDS 传输阻塞主执行器时，遥测发布不受影响
        self._pub_node = rclpy.create_node('robot_app_telemetry_pub')
        self._telemetry_pub = self._pub_node.create_publisher(
            StringMsg, '/robot_app/telemetry', 10,
            event_callbacks=PublisherEventCallbacks(use_default_callbacks=False))
        self._battery = None
        self._global_pos = None
        self._failsafe_flags = None
        self.node.create_subscription(
            BatteryStatus, '/fmu/out/battery_status', self._battery_cb, px4_qos)
        self.node.create_subscription(
            VehicleGlobalPosition, '/fmu/out/vehicle_global_position',
            self._global_pos_cb, px4_qos)
        self.node.create_subscription(
            FailsafeFlags, '/fmu/out/failsafe_flags', self._failsafe_flags_cb, px4_qos)
        self._pub_node.create_timer(0.1, self._publish_telemetry)
        self._pub_seq = 0
        self._pub_exec = rclpy.executors.SingleThreadedExecutor()
        self._pub_exec.add_node(self._pub_node)
        self._pub_thread = threading.Thread(
            target=self._pub_exec.spin, name='telemetry-pub', daemon=True)
        self._pub_thread.start()
        logger.info('PX4 遥测订阅已建立，遥测转发 /robot_app/telemetry @10Hz（独立执行器线程）')

    # ------------------------------------------------------------ 回调
    def _vehicle_status_cb(self, msg: VehicleStatus):
        with self._lock:
            self._vehicle_status = msg
            self._takeoff_time = msg.takeoff_time
            self._arming_state = msg.arming_state

    def _local_pos_cb(self, msg: VehicleLocalPosition):
        with self._lock:
            self._local_pos = msg
            try:
                heading = float(msg.heading)
                if math.isfinite(heading):
                    self._local_yaw = heading
            except (TypeError, ValueError):
                pass

    def add_pcl_pose_listener(self, callback):
        """注册 /pcl_pose 附加监听（数据只订阅一次，供多个模块复用）。"""
        self._pcl_pose_listeners.append(callback)

    def _pcl_pose_cb(self, msg: PoseWithCovarianceStamped):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._pcl_pose_seen = True
            self._pcl_last_t = time.monotonic()
            self._position['x'] = float(pose.position.x)
            self._position['y'] = float(pose.position.y)
            self._position['z'] = float(pose.position.z)
            self._position['d'] = float(yaw)
            listeners = list(self._pcl_pose_listeners)
        for callback in listeners:
            try:
                callback(msg)
            except Exception as e:
                logger.warning(f'/pcl_pose 监听回调失败: {e}')

    def _lio_odom_cb(self, msg: Odometry):
        with self._lock:
            self._odom = msg
            self._odom_last_t = time.monotonic()

    def set_mapping_mode(self, mapping: bool):
        """由服务状态刷新：建图服务运行/启动中时定位源切到 /lio/odom。"""
        with self._lock:
            self._mapping_mode = bool(mapping)

    def has_fresh_pcl(self, max_age: float = 3.0) -> bool:
        with self._lock:
            return self._pcl_pose_seen and (time.monotonic() - self._pcl_last_t) <= max_age

    def has_fresh_odom(self, max_age: float = 3.0) -> bool:
        with self._lock:
            return self._odom is not None and (time.monotonic() - self._odom_last_t) <= max_age

    def has_fresh_localization(self, max_age: float = 5.0) -> bool:
        """导航模式依赖 /pcl_pose 新鲜度；建图模式依赖 /lio/odom。"""
        with self._lock:
            mapping = self._mapping_mode
        if mapping:
            return self.has_fresh_odom(max_age)
        return self.has_fresh_pcl(max_age)

    def _battery_cb(self, msg: BatteryStatus):
        with self._lock:
            self._battery = msg

    def _global_pos_cb(self, msg: VehicleGlobalPosition):
        with self._lock:
            self._global_pos = msg

    def _failsafe_flags_cb(self, msg: FailsafeFlags):
        with self._lock:
            self._failsafe_flags = msg

    def _publish_telemetry(self):
        """聚合遥测为 JSON 发布，供 App 端解析（10Hz 定时）。"""
        now = time.monotonic()
        with self._lock:
            vs = self._vehicle_status
            lp = self._local_pos
            gp = self._global_pos
            bat = self._battery
            ff = self._failsafe_flags
            pcl_seen = self._pcl_pose_seen and (now - self._pcl_last_t) <= 3.0
            pos = dict(self._position)
            odom = self._odom
            odom_fresh = odom is not None and (now - self._odom_last_t) <= 3.0
            mapping = self._mapping_mode
            yaw_local = self._local_yaw

        def num(v):
            try:
                f = float(v)
                return f if not math.isnan(f) and not math.isinf(f) else 0.0
            except (TypeError, ValueError):
                return 0.0

        # 定位来源：建图模式只用 /lio/odom（避免误用上一轮导航残留的 /pcl_pose）；
        # 导航模式优先新鲜 /pcl_pose，最后回退 PX4 本地位置
        odom_pose = odom.pose.pose if odom is not None else None
        odom_pos = odom_pose.position if odom_pose is not None else None
        if mapping:
            use_odom = odom_fresh
            use_pcl = False
        else:
            use_pcl = pcl_seen
            use_odom = not use_pcl and odom_fresh
        if use_pcl:
            px, py = num(pos['x']), num(pos['y'])
            hdg = num(pos['d'])
            src = 'pcl_pose'
        elif use_odom and odom_pos is not None:
            px, py = num(odom_pos.x), num(odom_pos.y)
            oq = odom_pose.orientation
            oyaw = math.atan2(2.0 * (oq.w * oq.z + oq.x * oq.y),
                              1.0 - 2.0 * (oq.y * oq.y + oq.z * oq.z))
            hdg = num(oyaw)
            src = 'lio_odom'
        else:
            px = num(lp.x) if lp is not None else 0.0
            py = num(lp.y) if lp is not None else 0.0
            hdg = num(yaw_local)
            src = 'px4_local' if lp is not None else 'none'

        # current_filtered_a 在部分 px4_msgs 版本缺失/改名时回退 current_a
        cur = num(getattr(bat, 'current_filtered_a', bat.current_a)) if bat is not None else 0.0
        payload = {
            'arming': int(vs.arming_state) if vs is not None else 1,
            'nav': int(vs.nav_state) if vs is not None else 0,
            'fs': bool(vs.failsafe) if vs is not None else False,
            'lat': num(gp.lat) if gp is not None else 0.0,
            'lon': num(gp.lon) if gp is not None else 0.0,
            'x': px,
            'y': py,
            # NED z（向下为正），App 端取 -z 为相对高度；pcl/odom z 由各自话题转发
            'z': num(lp.z) if lp is not None else 0.0,
            'vx': num(lp.vx) if lp is not None else 0.0,
            'vy': num(lp.vy) if lp is not None else 0.0,
            'hdg': hdg,
            'pos_source': src,
            'bat': num(bat.remaining) if bat is not None else -1.0,
            'chg': bool(bat is not None and cur > 0.0),
        }
        if ff is not None and vs is not None:
            # px4_msgs 2.x 已去掉 primary_ 前缀（如 geofence_breached），全部防御式访问
            def flag(name):
                return bool(getattr(ff, name, 0))
            payload['fs'] = bool(vs.failsafe
                                 or flag('primary_geofence_breached')
                                 or flag('geofence_breached')
                                 or flag('mission_failure')
                                 or flag('fd_critical_failure')
                                 or flag('battery_warning'))
        try:
            m = StringMsg()
            m.data = json.dumps(payload)
            self._telemetry_pub.publish(m)
            self._pub_seq += 1
            if self._pub_seq % 100 == 1:  # 约10秒一条心跳日志：App链路中断时用于核对机载发布是否持续
                px4_ok = '正常' if vs is not None else '无数据'
                self.node.get_logger().info(
                    f'遥测发布心跳 seq={self._pub_seq} arming={payload["arming"]} '
                    f'x={payload["x"]:.2f} y={payload["y"]:.2f} z={payload["z"]:.2f} '
                    f'bat={payload["bat"]:.0f}% 位置源={src} PX4状态={px4_ok}')
        except Exception as e:
            logger.warning(f'遥测发布失败: {e}')

    # ------------------------------------------------------------ 查询接口
    def get_vehicle_status(self):
        with self._lock:
            return copy.deepcopy(self._vehicle_status)

    def get_takeoff_time_and_arming_state(self):
        with self._lock:
            return self._takeoff_time, self._arming_state

    def is_airborne(self) -> bool:
        """已解锁且起飞过（与 uav_service 起飞判据一致）。"""
        takeoff_time, arming = self.get_takeoff_time_and_arming_state()
        return takeoff_time > 0 and arming == VehicleStatus.ARMING_STATE_ARMED

    def is_disarmed(self) -> bool:
        _, arming = self.get_takeoff_time_and_arming_state()
        return arming == VehicleStatus.ARMING_STATE_DISARMED

    def get_position(self):
        """当前位置：建图模式优先 /lio/odom，导航模式优先新鲜 /pcl_pose，回退 PX4 本地位置。"""
        now = time.monotonic()
        with self._lock:
            if self._mapping_mode:
                if self._odom is not None and (now - self._odom_last_t) <= 3.0:
                    odom = self._odom
                    p = odom.pose.pose.position
                    q = odom.pose.pose.orientation
                    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                    return {'x': float(p.x), 'y': float(p.y),
                            'z': float(p.z), 'd': float(yaw)}
            elif self._pcl_pose_seen and (now - self._pcl_last_t) <= 3.0:
                return dict(self._position)
            if self._local_pos is not None:
                return {
                    'x': float(self._local_pos.x),
                    'y': float(self._local_pos.y),
                    'z': float(self._local_pos.z),
                    'd': float(self._local_yaw),
                }
            return dict(self._position)
