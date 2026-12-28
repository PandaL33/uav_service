#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""robot_app_service 主节点（RK3588 机载）。

职责（替代 robot_app_bridge + uav_service task_dispatcher 的 App 链路）：
- /robot_app/command 服务（robot_app_interfaces/srv/RobotCommand，TYPE:payload 格式）
- 组装 PX4 遥测 / 飞控命令 / 航点执行 / 巡航任务 / 建图任务 / 点云发布 各模块
- 周期发布 /robot_app/service_state

指令协议（沿用并扩展 robot_app_bridge 协议）：
  UAV:<payload>                       原样转发 /uav_command（TAKEOFF/GOTO 等由底层节点执行）
  SERVICE:<unit>:<start|stop|restart|status>
  ALGO:<algo_name>:<start|stop>       可选依赖 multi_algo_interfaces
  MISSION:pause|resume|stop           悬停暂停 / 续航 / 停止任务（start 请用 TASK:EXEC）
  POWER:on|off
  MODE:manual|auto                    转发 /uav_command
  TASKS:SAVE:<json> / TASKS:DEL:<id> / TASKS:LOAD   任务列表持久化 / 删除 / 读取，
                                      数据源 <TASKS_DATA_DIR>/<点云MD5>/tasks.json（每张点云地图一份任务数组）
  ESTOP                               急停：ESTOP -> /uav_command + 停任务 + 停规划
  FLIGHT:<rtl|hover|land|continue>    即时飞控指令
  MAP:START[:<地图名称>]|MAP:STOP|MAP:STATUS  建图任务
  MAP:LIST                            地图列表查询（map.json 元信息，JSON 数组）
  MAP:IMG:<md5>                       下发地图栅格图 jpg（base64 单帧 /robot_app/map_img）
  TASK:EXEC:<json>                    执行巡航任务（points 为 ENU 米坐标）
  TASK:STOP                           停止巡航任务
  TASK:SAVE:<json>                    现场建任务保存：任务 JSON 写入 <TASKS_DATA_DIR>/<点云MD5>/task.json
  WAYPT:ADD:<x>:<y>[:<z>]             添加航点（ENU 米）到点云对应航点列表，存 <WAYPOINT_DATA_DIR>/<点云MD5>/<点云MD5>.json
  WAYPT:PRESETS                       获取返航预设点列表（JSON）
  CLOUDS:DAYS                         采集数据日期树（扫描 <PCD_ARCHIVE_DIR>/<点云MD5>/pcd/{yyyy-MM}/{yyyy-MM-dd}）
  CLOUDS:LIST[:yyyy-MM-dd]            采集数据点云列表（文件名/大小/时间，缺省为全部）
  CLOUD:GET                           获取累计已采点云（/lio/cloud_world/web_processed 逐帧累积），分块发布到 /robot_app/grid_pcd
  CLOUD:FILE:GET:<日期/文件名>         下发归档点云文件 1.5m 体素降采样数据，分块发布到 /robot_app/cloud_file
  CLOUD:DEL:<日期/文件名>              删除机载归档点云文件（删除后自动清理空的日/月目录）
  NAV:GOTO:x,y,z[,d]                  手动指点飞行：启动 ego_planner.service 并向 /goal_pose_3d
                                      持续推送目标点（复用 GoalExecutor），到达后停规划交回
                                      控制权并停止 ego_planner，结果经 /robot_app/task_event 上报
"""

import hashlib
import json
import logging
import os
import re
import subprocess
import threading
import time

from pathlib import Path

from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos_event import PublisherEventCallbacks, SubscriptionEventCallbacks
from std_msgs.msg import String

from robot_app_interfaces.srv import RobotCommand

try:
    from multi_algo_interfaces.srv import AlgoControl
except ImportError:  # 未安装算法接口包时仅禁用 ALGO:* 指令
    AlgoControl = None

try:
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
except ImportError:  # rcl_interfaces 缺失时禁用避障参数热更新
    Parameter = ParameterType = ParameterValue = SetParameters = None

from . import config
from . import cloud_catalog
from .cruise_manager import CruiseManager
from .flight_command import FlightCommand
from .goal_executor import GoalExecutor
from .grid_pcd_cache import GridPcdCache
from .instant_flight import InstantFlightController
from .map_manager import MapManager
from .mapping_manager import MappingManager
from .pcd_publisher import PcdPublisher
from .px4_telemetry import Px4Telemetry
from .systemd_utils import state_code, systemctl, unit_state
from .task_event import TaskEvent, TaskEventPublisher


def disable_default_qos_event_callbacks(node):
    """去掉 rclpy 给每个发布/订阅默认注册的 QoS 事件处理器。

    这些处理器只用于打印“对端 QoS 不兼容”告警，却会让 executor 每轮都多遍历
    一批 QoSEventHandler waitable；调用方显式传入 event_callbacks 时保持原样。
    """
    def wrap(method_name, factory):
        original = getattr(node, method_name)

        def wrapper(*args, **kwargs):
            if kwargs.get('event_callbacks') is None:
                kwargs['event_callbacks'] = factory()
            return original(*args, **kwargs)

        setattr(node, method_name, wrapper)

    wrap('create_subscription',
         lambda: SubscriptionEventCallbacks(use_default_callbacks=False))
    wrap('create_publisher',
         lambda: PublisherEventCallbacks(use_default_callbacks=False))


class RobotAppServiceNode(Node):

    def __init__(self, platform_bridge=None):
        super().__init__('robot_app_service')
        # 必须在任何发布/订阅创建之前关闭默认 QoS 事件回调
        disable_default_qos_event_callbacks(self)
        # 平台桥（合入 task_dispatcher 后由主节点注入；独立运行时为 None）
        self.platform_bridge = platform_bridge

        # ---------------- 模块组装 ----------------
        self.telemetry = Px4Telemetry(self)
        self.events = TaskEventPublisher(self)
        self.fc = FlightCommand(self)
        self.goal_executor = GoalExecutor(self, self.fc, self.telemetry, self.events)
        self.cruise = CruiseManager(self, self.fc, self.telemetry, self.goal_executor,
                                    self.events)
        self.instant = InstantFlightController(
            self, self.fc, self.telemetry, self.goal_executor, self.events, self.cruise)
        self.cruise.set_instant(self.instant)
        self.pcd = PcdPublisher(self)
        self.map_manager = MapManager()
        self.grid_pcd = GridPcdCache(self)
        self.mapping = MappingManager(self, self.telemetry, self.events, self.pcd,
                                      self.map_manager,
                                      on_finished=self.grid_pcd.clear)

        # 启动后若机载已有历史点云地图则发布一次（TRANSIENT_LOCAL 保证 App 晚连接也能收全）
        threading.Thread(target=self._startup_publish_pcd, daemon=True).start()

        # ---------------- App 链路 ----------------
        self.uav_command_pub = self.create_publisher(String, '/uav_command', 10)
        self.state_pub = self.create_publisher(String, '/robot_app/service_state', 10)

        self.algo_client = None
        if AlgoControl is not None:
            self.algo_client = self.create_client(AlgoControl, '/algo_control')

        # 避障半径热更新客户端（ego_planner 节点标准参数服务）
        self.avoid_param_client = None
        if SetParameters is not None:
            self.avoid_param_client = self.create_client(
                SetParameters, config.PLANNER_SET_PARAMS_SERVICE)

        cb_group = ReentrantCallbackGroup()
        self.service = self.create_service(
            RobotCommand, '/robot_app/command', self.handle_command,
            callback_group=cb_group)
        self.timer = self.create_timer(2.0, self.publish_service_state)

        self.get_logger().info('robot_app_service 已启动，等待遥控器指令')

    # ================================================================ 命令接入
    def handle_command(self, request, response):
        raw = (request.command or '').strip()
        self.get_logger().info(f'收到遥控器指令: {raw}')
        if not raw:
            response.success = False
            response.message = '空指令'
            return response

        parts = raw.split(':')
        kind = parts[0].upper()
        # 权限/冲突守卫：平台任务执行期间拒绝 App 的飞控/任务/建图类指令
        if self.platform_bridge is not None:
            allowed, reason = self.platform_bridge.check_app_command(raw)
            if not allowed:
                self.get_logger().warning(f'App 指令被拒绝: {raw} -> {reason}')
                response.success = False
                response.message = reason
                return response
        try:
            if kind == 'PLATFORM':
                response.success, response.message = self._handle_platform(parts)
            elif kind == 'UAV':
                payload = raw[len('UAV:'):]
                if payload.strip().upper() == 'PCD_REFRESH':
                    self._request_pcd_refresh()
                    response.success = True
                    response.message = '已请求重发点云地图'
                else:
                    self.uav_command_pub.publish(String(data=payload))
                    response.success = True
                    response.message = '已转发 /uav_command: ' + payload
            elif kind == 'POWER':
                response.success, response.message = self._handle_power(parts)
            elif kind == 'SERVICE':
                response.success, response.message = self._handle_service(parts)
            elif kind == 'MODE':
                response.success, response.message = self._handle_mode(parts)
            elif kind == 'TASKS':
                response.success, response.message = self._handle_tasks(parts, raw)
            elif kind == 'FLIGHT':
                response.success, response.message = self._handle_flight(parts)
            elif kind == 'MAP':
                response.success, response.message = self._handle_map(parts, raw)
            elif kind == 'BUILD':
                response.success, response.message = self._handle_build_store(parts)
            elif kind == 'TASK':
                response.success, response.message = self._handle_task(parts, raw)
            elif kind == 'WAYPT':
                response.success, response.message = self._handle_waypoint(parts)
            elif kind == 'CLOUDS':
                response.success, response.message = self._handle_clouds(parts)
            elif kind == 'CLOUD':
                response.success, response.message = self._handle_cloud_get(parts)
            elif kind == 'NAV':
                response.success, response.message = self._handle_nav_goto(parts, raw)
            elif kind == 'ESTOP':
                response.success, response.message = self._handle_estop()
            elif kind == 'AVOID':
                response.success, response.message = self._handle_avoid(parts)
            else:
                response.success = False
                response.message = '未知指令类型: ' + kind
        except Exception as exc:  # 服务必须保证不中断
            self.get_logger().error(f'处理指令失败 {raw}: {exc}')
            response.success = False
            response.message = str(exc)
        return response

    # ------------------------------------------------------------ 平台数据同步
    def _handle_platform(self, parts):
        """PLATFORM:<SYNC|TASKS|STATUS>：查看/刷新由 task_dispatcher 从平台同步的数据。"""
        if self.platform_bridge is None:
            return False, '平台桥未启用（未合入 task_dispatcher）'
        action = parts[1].upper() if len(parts) > 1 else 'STATUS'
        if action == 'SYNC':
            n = self.platform_bridge.sync_platform_tasks()
            st = self.platform_bridge.status()
            st['synced_tasks'] = n
            return True, json.dumps(st, ensure_ascii=False)
        if action == 'TASKS':
            return True, json.dumps(self.platform_bridge.list_platform_tasks(),
                                    ensure_ascii=False)
        if action == 'MAPS':
            return True, json.dumps(self.platform_bridge.list_platform_maps(),
                                    ensure_ascii=False)
        if action == 'STATUS':
            return True, json.dumps(self.platform_bridge.status(), ensure_ascii=False)
        return False, '未知 PLATFORM 指令: ' + action

    # ------------------------------------------------------------ 避障距离配置
    def _push_avoid_inflation(self, radius):
        """调用 ego_planner 参数服务热更新 grid_map 膨胀半径。

        返回 (状态, 说明)：updated / unavailable / unsupported / timeout / failed。
        """
        if self.avoid_param_client is None:
            return 'unsupported', '未安装 rcl_interfaces'
        if not self.avoid_param_client.service_is_ready():
            if not self.avoid_param_client.wait_for_service(timeout_sec=0.3):
                return 'unavailable', '规划节点未运行'
        request = SetParameters.Request()
        request.parameters = [Parameter(
            name=config.PLANNER_INFLATION_PARAM,
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                 double_value=float(radius)))]
        future = self.avoid_param_client.call_async(request)
        deadline = time.time() + 1.5
        while not future.done() and time.time() < deadline:
            time.sleep(0.02)
        if not future.done():
            return 'timeout', '参数服务调用超时'
        try:
            result = future.result()
        except Exception as exc:
            return 'failed', str(exc)
        if result is None:
            return 'failed', '参数服务无响应'
        if result.results and result.results[0].successful:
            return 'updated', ''
        reason = result.results[0].reason if result.results else '规划节点拒绝参数'
        return 'failed', reason or '规划节点拒绝参数'

    def _handle_avoid(self, parts):
        """AVOID:GET / AVOID:SET:<米>：读取/保存避障半径，并热更新规划器膨胀半径。"""
        action = parts[1].upper() if len(parts) > 1 else 'GET'
        if action == 'GET':
            r = config.AVOID_RADIUS_DEFAULT
            try:
                with open(config.AVOID_CONFIG_PATH, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                r = float(data.get('radius', r))
                r = max(config.AVOID_RADIUS_MIN, min(config.AVOID_RADIUS_MAX, r))
            except Exception:
                pass
            return True, json.dumps({
                'radius': round(r, 2),
                'min': config.AVOID_RADIUS_MIN,
                'max': config.AVOID_RADIUS_MAX,
                'default': config.AVOID_RADIUS_DEFAULT,
                'applies': 'hot_update',
                'hot_update': True,
            }, ensure_ascii=False)
        if action == 'SET':
            if len(parts) < 3:
                return False, '用法: AVOID:SET:<米>'
            try:
                r = float(parts[2])
            except ValueError:
                return False, '避障距离格式错误: ' + parts[2]
            if not (config.AVOID_RADIUS_MIN <= r <= config.AVOID_RADIUS_MAX):
                return False, (f'避障距离超出范围 {config.AVOID_RADIUS_MIN}~'
                               f'{config.AVOID_RADIUS_MAX}m: {r}')
            r = round(r, 2)
            try:
                parent = os.path.dirname(config.AVOID_CONFIG_PATH)
                if parent:
                    os.makedirs(parent, exist_ok=True)
                tmp = config.AVOID_CONFIG_PATH + '.tmp'
                with open(tmp, 'w', encoding='utf-8') as f:
                    json.dump({'radius': r, 'updated': time.time()}, f)
                os.replace(tmp, config.AVOID_CONFIG_PATH)
            except Exception as exc:
                return False, '保存避障配置失败: ' + str(exc)
            label = '0.00m（关闭避障膨胀）' if r <= 0.0 else f'{r:.2f}m'
            hot_state, hot_msg = self._push_avoid_inflation(r)
            if hot_state == 'updated':
                return True, f'避障距离已设为 {label}，热更新已生效'
            if hot_state == 'unavailable':
                return True, (f'避障距离已设为 {label}，规划服务未运行，'
                              '将在下次启动规划服务时生效')
            if hot_state == 'unsupported':
                return True, f'避障距离已设为 {label}，将在下次启动规划服务时生效'
            return False, (f'避障距离已保存为 {label}，但热更新失败'
                           f'（{hot_msg}），将在下次启动规划服务时生效')
        return False, '未知 AVOID 指令: ' + action

    # ------------------------------------------------------------ 航点存储
    def _handle_waypoint(self, parts):
        action = parts[1].upper() if len(parts) > 1 else ''

        if action == 'PRESETS':
            # 预设返航点（机载固定配置，App 端不可删除，标记 preset=True）
            presets = [dict(p, preset=True) for p in config.RTL_PRESET_POINTS]
            md5 = self._pcd_md5()
            if md5:
                path = self._waypoint_path(md5)
                self._migrate_legacy_waypoints(path)
                if path.exists():
                    try:
                        data = json.loads(path.read_text(encoding='utf-8'))
                        saved = data.get('waypoints')
                        if isinstance(saved, list):
                            saved = sorted([w for w in saved if isinstance(w, dict)],
                                           key=lambda w: w.get('ts', 0))
                            for i, w in enumerate(saved, 1):
                                presets.append({'name': f'A{i}',
                                                'x': float(w.get('x', 0.0)),
                                                'y': float(w.get('y', 0.0)),
                                                'z': float(w.get('z', 30.0))})
                    except Exception as exc:
                        self.get_logger().warning(f'读取已标注航点失败: {exc}')
            presets_json = json.dumps(presets, ensure_ascii=False)
            self.get_logger().info(f'返回已标注航点列表: {presets_json}')
            return True, presets_json
        if action == 'DEL':
            # WAYPT:DEL:<序号>：删除第 n 个已标注航点（按 ts 升序，与 App 端 A1..An 对应）
            if len(parts) < 3:
                return False, '格式应为 WAYPT:DEL:<序号>'
            try:
                idx = int(parts[2])
            except ValueError:
                return False, '序号解析失败'
            if idx < 1:
                return False, '序号应从 1 开始'
            md5 = self._pcd_md5()
            if not md5:
                return False, '点云文件不存在: ' + config.PCD_FILE_PATH
            path = self._waypoint_path(md5)
            self._migrate_legacy_waypoints(path)
            if not path.exists():
                return False, '无已标注航点'
            try:
                data = json.loads(path.read_text(encoding='utf-8'))
            except Exception as exc:
                return False, f'读取航点文件失败: {exc}'
            wps = data.get('waypoints')
            if not isinstance(wps, list):
                wps = []
            wps = sorted([w for w in wps if isinstance(w, dict)],
                         key=lambda w: w.get('ts', 0))
            if idx > len(wps):
                return False, f'序号超出范围（当前共 {len(wps)} 个）'
            removed = wps.pop(idx - 1)
            data['waypoints'] = wps
            data['updated_ts'] = int(time.time() * 1000)
            path.write_text(json.dumps(data, ensure_ascii=False, indent=2),
                            encoding='utf-8')
            self.get_logger().info(
                f'航点已删除: A{idx} ({removed.get("x", 0):.2f}, '
                f'{removed.get("y", 0):.2f})，剩余 {len(wps)} 个')
            return True, f'已删除航点 A{idx}，剩余 {len(wps)} 个'
        if len(parts) < 4 or action != 'ADD':
            return False, '格式应为 WAYPT:ADD:<x>:<y>[:<z>]、WAYPT:DEL:<序号> 或 WAYPT:PRESETS'
        try:
            x, y = float(parts[2]), float(parts[3])
            z = float(parts[4]) if len(parts) > 4 and parts[4] else 30.0
        except ValueError:
            return False, '航点坐标解析失败'
        md5 = self._pcd_md5()
        if not md5:
            return False, '点云文件不存在: ' + config.PCD_FILE_PATH
        path = self._waypoint_path(md5)
        self._migrate_legacy_waypoints(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        data = {'map_md5': md5, 'waypoints': []}
        if path.exists():
            try:
                data = json.loads(path.read_text(encoding='utf-8'))
            except Exception:
                pass  # 文件损坏时重建
        wps = data.get('waypoints')
        if not isinstance(wps, list):
            wps = []
        wps.append({'x': x, 'y': y, 'z': z, 'ts': int(time.time() * 1000)})
        data['waypoints'] = wps
        data['updated_ts'] = int(time.time() * 1000)
        path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
        self.get_logger().info(f'航点已添加: ({x:.2f}, {y:.2f}, {z:.1f}) -> {path} 共{len(wps)}个')
        return True, f'航点已添加 ({x:.2f},{y:.2f},{z:.1f})，当前共{len(wps)}个'

    def _pcd_md5(self):
        p = Path(config.PCD_FILE_PATH)
        if not p.exists():
            return None
        h = hashlib.md5()
        with p.open('rb') as f:
            for chunk in iter(lambda: f.read(1024 * 1024), b''):
                h.update(chunk)
        return h.hexdigest()

    def _waypoint_path(self, md5):
        """已标注航点文件：/home/cat/robot_app_data/<点云MD5>/<点云MD5>.json"""
        return Path(config.WAYPOINT_DATA_DIR) / md5 / (md5 + '.json')

    def _archive_dir(self):
        """采集数据归档目录：<PCD_ARCHIVE_DIR>/<点云MD5>/pcd；点云不存在时返回 None。"""
        md5 = self._pcd_md5()
        return None if not md5 else Path(config.PCD_ARCHIVE_DIR) / md5 / 'pcd'

    def _migrate_legacy_waypoints(self, path):
        """一次性迁移：旧版航点文件（<旧data目录>/<md5>.json）搬到新版子目录结构"""
        if path.exists():
            return
        legacy = Path('/home/cat/robot_app_service/data') / (path.stem + '.json')
        if not legacy.exists():
            return
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(legacy.read_text(encoding='utf-8'), encoding='utf-8')
            self.get_logger().info(f'已迁移历史航点文件 {legacy} -> {path}')
        except Exception as exc:
            self.get_logger().warning(f'迁移历史航点失败: {exc}')
    # ------------------------------------------------------------ 采集数据（点云目录）
    def _handle_clouds(self, parts):
        """采集数据页数据源：日期树与点云文件列表（直接扫描归档目录）。"""
        action = parts[1].upper() if len(parts) > 1 else 'DAYS'
        date = parts[2].strip() if len(parts) > 2 else ''
        if action == 'DAYS':
            root = self._archive_dir()
            months = cloud_catalog.scan_tree(str(root)) if root else []
            payload = {
                'root': str(root) if root else '',
                'total': sum(m['count'] for m in months),
                'tree': months,
            }
            self.get_logger().info(
                f'采集数据日期树: {payload["total"]} 个点云 / {len(months)} 个月')
            return True, json.dumps(payload, ensure_ascii=False)
        if action == 'LIST':
            if date and not re.fullmatch(r'\d{4}-\d{2}-\d{2}', date):
                return False, '日期格式应为 yyyy-MM-dd'
            root = self._archive_dir()
            files = cloud_catalog.list_files(str(root), date or None) if root else []
            self.get_logger().info(f'采集数据列表({date or "全部"}): {len(files)} 个文件')
            return True, json.dumps(files, ensure_ascii=False)
        return False, '格式应为 CLOUDS:DAYS 或 CLOUDS:LIST[:yyyy-MM-dd]'

    # ------------------------------------------------------------ 已采点云（grid_map）
    def _handle_cloud_get(self, parts):
        """CLOUD:GET：把累计已采点云分块发布到 /robot_app/grid_pcd。
        CLOUD:FILE:GET:<日期/文件名>：把归档点云文件按 1.5m 体素降采样分块发布到 /robot_app/cloud_file。"""
        if len(parts) >= 3 and parts[1].upper() == 'FILE':
            return self._handle_cloud_file(parts)
        if len(parts) >= 2 and parts[1].upper() == 'DEL':
            return self._handle_cloud_del(parts)
        if len(parts) < 2 or parts[1].upper() != 'GET':
            return False, '格式应为 CLOUD:GET'
        # 非阻塞：没有缓存立即返回，由 App 下次定时刷新再取。
        # 不能在此阻塞等待（原 wait_for_data(2.0) 会占住单线程 executor，
        # 连续 CLOUD:GET 时导致 MAP:LIST / MAP:START / MAP:STATUS 等指令排队超时）。
        if not self.grid_pcd.has_data():
            reason = self.grid_pcd.diagnose()
            now = time.monotonic()
            if now - getattr(self, '_last_cloud_get_warn', 0.0) > 5.0:
                self._last_cloud_get_warn = now
                self.get_logger().warning(
                    f'已采点云请求失败: {reason} | {self.grid_pcd.stats()}')
            return False, '暂无已采点云数据：' + reason
        threading.Thread(target=self._publish_grid_pcd, daemon=True).start()
        return True, f'已请求发布已采点云（累计 {self.grid_pcd.stats()["cached"]} 点）'

    def _publish_grid_pcd(self):
        try:
            self.grid_pcd.publish_cached()
        except Exception as e:
            self.get_logger().error(f'已采点云发布失败: {e}')

    def _resolve_archive_file(self, rel):
        """解析归档点云文件相对路径，返回 (path, err)。

        归档目录为 月/日 两级（<yyyy-MM>/<yyyy-MM-dd>），App 端 id 仅有 日/文件名，
        首段为 yyyy-MM-dd 时自动补月目录（rel 已带月目录时保持不变）；
        含防目录穿越校验，非法/不存在时 err 非空。
        """
        root = self._archive_dir()
        if not root:
            return None, '点云归档目录不可用（3dmap.pcd 不存在）'
        cand = root / rel
        if not cand.is_file() and len(rel) >= 10 and rel[4] == '-' and rel[7] == '-':
            cand = root / rel[:7] / rel
        path = cand.resolve()
        try:
            path.relative_to(root.resolve())  # 防目录穿越
        except ValueError:
            return None, '非法路径: ' + rel
        if path.suffix.lower() != '.pcd' or not path.is_file():
            return None, '点云文件不存在: ' + rel
        return path, ''

    def _handle_cloud_file(self, parts):
        """CLOUD:FILE:GET:<日期/文件名>：下发归档点云文件的 1.5m 体素降采样数据。"""
        rel = ':'.join(parts[3:]).strip().strip('/') if len(parts) > 3 else ''
        if not rel:
            return False, '格式应为 CLOUD:FILE:GET:<日期目录/文件名>'
        path, err = self._resolve_archive_file(rel)
        if err:
            return False, err
        threading.Thread(target=self._publish_cloud_file, args=(str(path),), daemon=True).start()
        return True, '开始下发点云文件: ' + rel

    def _handle_cloud_del(self, parts):
        """CLOUD:DEL:<日期/文件名>：删除机载归档点云文件，并清理删除后变空的日/月目录。"""
        rel = ':'.join(parts[2:]).strip().strip('/') if len(parts) > 2 else ''
        if not rel:
            return False, '格式应为 CLOUD:DEL:<日期目录/文件名>'
        path, err = self._resolve_archive_file(rel)
        if err:
            return False, err
        try:
            path.unlink()
            # 日/月目录空了就一并移除（rmdir 仅空目录成功，失败即停）
            for d in (path.parent, path.parent.parent):
                try:
                    d.rmdir()
                except OSError:
                    break
        except Exception as e:
            self.get_logger().error(f'点云文件删除失败 {path}: {e}')
            return False, '删除失败: ' + str(e)
        self.get_logger().info(f'点云文件已删除: {path}')
        return True, '已删除: ' + rel

    def _publish_cloud_file(self, path):
        try:
            n = self.pcd.publish_pcd_file(path)
            if n == -1:
                self.get_logger().warning('上一轮点云文件下发未结束，忽略本次请求')
            elif n == 0:
                self.get_logger().warning('点云文件下发失败或为空: ' + path)
        except Exception as e:
            self.get_logger().error(f'点云文件发布失败: {e}')

    # ------------------------------------------------------------ 服务/电源
    def _unit_busy(self, unit):
        """systemd 单元是否处于运行中/启动中。"""
        try:
            return state_code(unit) in (1, 2)
        except Exception:
            return False

    def _build_map_busy(self):
        """建图任务线程或 build_map_drone.service 任一在忙即视为建图占用中。"""
        return self.mapping.is_running() or self._unit_busy(config.UNIT_BUILD_MAP)

    def _handle_service(self, parts):
        if len(parts) < 3:
            return False, '格式应为 SERVICE:<unit>:<start|stop|restart|status>'
        unit, action = parts[1], parts[2].lower()
        if action == 'status':
            state = unit_state(unit)
            if state == 'active':
                return True, '运行中'
            if state in ('activating', 'reloading', 'refreshing'):
                return True, '启动中'
            if state == 'deactivating':
                return True, '停止中'
            return True, '已停止'
        if action not in ('start', 'stop', 'restart'):
            return False, '未知 SERVICE 操作: ' + action

        # 保护原有 ego_planner / build_map_drone 流程：两服务互斥（systemd Conflicts=），
        # App 不能直接 systemctl 启一方把另一方（可能正在飞行/采集中）杀掉；
        # 建图启停统一走建图任务流程（含 /map_save 保存点云）。
        if unit == config.UNIT_EGO_PLANNER:
            if action == 'start':
                if self._build_map_busy():
                    return False, '建图服务/建图任务运行中，无法启动导航服务（两者互斥，会中断建图）'
                if self._unit_busy(unit):
                    return True, '导航服务已在运行'
            else:
                if self.cruise.is_running() or self.cruise.is_executing \
                        or not self.telemetry.is_disarmed():
                    return False, '飞行中（未上锁），无法停止/重启导航服务'
                if action == 'restart' and self._build_map_busy():
                    return False, '建图服务/建图任务运行中，无法重启导航服务'
        elif unit == config.UNIT_BUILD_MAP:
            if action == 'start':
                if self.cruise.is_running() or self.cruise.is_executing:
                    return False, '任务执行中，无法启动建图服务（两者互斥，会中断导航）'
                if self._unit_busy(config.UNIT_EGO_PLANNER):
                    return False, '导航服务运行中，无法启动建图服务（两者互斥）'
                if self.mapping.is_running():
                    return True, '建图任务已在执行'
                task_id = f'map_{int(time.time())}'
                if self.mapping.start(task_id, None):
                    self.grid_pcd.clear()
                    return True, f'建图任务 {task_id} 已开始（完成后点击终止保存）'
                return False, '建图任务未受理（已有任务在执行）'
            else:
                if self.mapping.is_running():
                    if action == 'stop':
                        aborted = self.mapping.stop()
                        return True, f'已结束建图任务 {aborted}，正在处理并保存'
                    return False, '建图任务执行中，无法重启建图服务'
                if action == 'stop' and self._unit_busy(unit):
                    return False, '建图服务由外部流程启动，请在 地图→终止建图 中保存并停止，避免丢失点云'
        elif unit == config.UNIT_AGENT and action in ('stop', 'restart'):
            # microxrce-agent 承载 PX4 uXRCE-DDS 通信，飞行/任务中停止会丢控制与遥测
            if self.cruise.is_running() or self.cruise.is_executing \
                    or not self.telemetry.is_disarmed():
                return False, '飞行/任务中，无法停止或重启定位与飞控通信服务'

        # 启停可能耗时较久（互斥服务停止、雷达待机等）：后台执行并立即返回，
        # 进度由 /robot_app/service_state 状态码（2 启动中 / 3 停止中）持续上报
        threading.Thread(target=self._run_service_action,
                         args=(action, unit), daemon=True).start()
        word = {'start': '启动', 'stop': '停止', 'restart': '重启'}[action]
        return True, '正在%s %s…' % (word, unit)

    def _run_service_action(self, action, unit):
        ok, msg = systemctl(action, unit)
        if ok:
            self.get_logger().info(msg)
        else:
            self.get_logger().error(f'SERVICE:{unit}:{action} 失败: {msg}')
        self.publish_service_state()

    def _handle_power(self, parts):
        if len(parts) < 2 or parts[1].lower() not in ('on', 'off'):
            return False, '格式应为 POWER:<on|off>'
        action = 'start' if parts[1].lower() == 'on' else 'stop'
        results = []
        for unit in config.SERVICE_UNITS:
            ok, msg = systemctl(action, unit)
            results.append('%s:%s' % (unit, 'ok' if ok else msg))
        return True, '; '.join(results)

    def _handle_algo(self, parts):
        if len(parts) < 3:
            return False, '格式应为 ALGO:<algo_name>:<start|stop>'
        if self.algo_client is None:
            return False, '未安装 multi_algo_interfaces，无法调用 /algo_control'
        algo_name, action = parts[1], parts[2].lower()
        if not self.algo_client.wait_for_service(timeout_sec=1.0):
            return False, '/algo_control 服务不可用'
        request = AlgoControl.Request()
        request.algo_name = algo_name
        request.action = action
        future = self.algo_client.call_async(request)
        deadline = time.time() + 2.0
        while not future.done() and time.time() < deadline:
            time.sleep(0.05)
        if not future.done():
            return False, '/algo_control 调用超时'
        result = future.result()
        return bool(result.success), result.message

    # ------------------------------------------------------------ 任务/飞控
    def _handle_mission(self, parts):
        if len(parts) < 2:
            return False, '格式应为 MISSION:<pause|resume|stop>（start 请用 TASK:EXEC）'
        action = parts[1].lower()
        if action == 'start':
            return False, 'MISSION:start 已废弃，请使用 TASK:EXEC:<json> 下发任务'
        if action == 'pause':
            result = self.instant.process('HOVER', action_id='mission_pause')
        elif action == 'resume':
            result = self.instant.process('CONTINUE', action_id='mission_resume')
        elif action == 'stop':
            aborted = self.cruise.stop()
            result = {'accepted': aborted is not None,
                      'reason': '已停止' if aborted is not None else '无在执行任务'}
        else:
            return False, '未知 MISSION 指令: ' + action
        return result['accepted'], result['reason']

    # ------------------------------------------------------------ 手动指点飞行
    def _handle_nav_goto(self, parts, raw):
        """NAV:GOTO:x,y,z[,d]：手动指点飞行（x/y/z 为 ENU 米坐标，d 为偏航角）。

        与巡航任务执行同链路：切位置模式 → 启动 ego_planner.service →
        GoalExecutor 向 /goal_pose_3d 持续推送目标点并判定到达/受阻 →
        停规划交回控制权 → 停止 ego_planner。异步线程执行，结果经
        /robot_app/task_event 上报（taskId=manual_goto）。"""
        if len(parts) < 2 or parts[1].upper() != 'GOTO':
            return False, '未知 NAV 指令'
        if self.cruise.is_executing:
            return False, '任务执行中，暂不接受指点飞行'
        if self.mapping.is_running() or self._unit_busy(config.UNIT_BUILD_MAP):
            return False, '建图服务/建图任务运行中，暂不接受指点飞行（两者互斥）'
        payload = raw.split(':', 2)[2] if raw.count(':') >= 2 else ''
        try:
            coords = [float(v.strip()) for v in payload.split(',') if v.strip()]
        except ValueError:
            return False, 'GOTO 参数应为 x,y,z[,d] 逗号分隔数值'
        if len(coords) < 3:
            return False, 'GOTO 参数应为 x,y,z[,d]'
        pos = {'x': coords[0], 'y': coords[1], 'z': abs(coords[2]),
               'd': coords[3] if len(coords) > 3 else 0.0}
        threading.Thread(target=self._run_manual_goto, args=(pos,), daemon=True).start()
        return True, '指点飞行已受理：({:.1f}, {:.1f}, {:.1f})'.format(
            pos['x'], pos['y'], pos['z'])

    def _run_manual_goto(self, pos):
        """指点飞行执行体（任务线程）：与 cruise_manager._run 同样的启停流程。"""
        task_id = 'manual_goto'
        log = self.get_logger()
        ego_owned = False
        try:
            if self._build_map_busy():
                self.events.publish(task_id, TaskEvent.ABORTED,
                                    message='建图服务/建图任务运行中，指点飞行取消（两者互斥）')
                return
            log.info('启动ego_planner.service服务...')
            if state_code(config.UNIT_EGO_PLANNER) in (1, 2):
                log.info('ego_planner 已在运行（原有流程），沿用不重启')
            else:
                ego_owned = True
                subprocess.run(['sudo', 'systemctl', 'start', config.UNIT_EGO_PLANNER],
                               timeout=260)
            self.fc.engage_position_mode()
            self.goal_executor.set_stop_action(False)
            result = self.goal_executor.walk_to_pos_3d(pos, task_id=task_id)
            if result.get('success', False):
                self.events.publish(task_id, TaskEvent.COMPLETED, progress=100,
                                    message='指点飞行已到达目标点')
                log.info('指点飞行已到达: ({x}, {y}, {z})'.format(**pos))
            else:
                msg = result.get('message', '未知原因')
                self.events.publish(task_id, TaskEvent.ABORTED,
                                    message='指点飞行失败: ' + msg)
                log.warning('指点飞行失败: ' + msg)
        except Exception as exc:
            log.error('指点飞行执行异常: ' + str(exc))
            self.events.publish(task_id, TaskEvent.ABORTED,
                                message='指点飞行异常: ' + str(exc))
        finally:
            # 未落地上锁时保留 ego_planner/comms（可能正由即时指令 LAND/RTL 接管），
            # 也不发 /stop_planning 抢 SZD；仅落地后才停本次启动的导航服务
            if self.telemetry.is_disarmed():
                self.fc.publish_stop_planning()
                if ego_owned:
                    try:
                        subprocess.Popen(['sudo', 'systemctl', 'stop', config.UNIT_EGO_PLANNER])
                    except Exception:
                        pass
            else:
                log.info('指点飞行结束但未上锁（或已由即时指令接管），保留 ego_planner/comms 运行')

    def _handle_flight(self, parts):
        if len(parts) < 2:
            return False, '格式应为 FLIGHT:<rtl|hover|land|continue>'
        result = self.instant.process(parts[1], action_id=f'flight_{int(time.time())}')
        return result['accepted'], result['reason']

    def _handle_task(self, parts, raw):
        sub = parts[1].upper() if len(parts) > 1 else ''
        if sub == 'EXEC':
            payload = raw.split(':', 2)[2] if raw.count(':') >= 2 else ''
            try:
                task_data = json.loads(payload) if payload else {}
            except json.JSONDecodeError as e:
                return False, f'任务 JSON 解析失败: {e}'
            if self._build_map_busy():
                return False, '建图服务/建图任务运行中，无法执行导航任务（两者互斥，会中断建图）'
            task_id = str(task_data.get('taskId') or f'task_{int(time.time())}')
            ok = self.cruise.execute(task_id, task_data)
            return (True, f'任务 {task_id} 已开始执行') if ok else \
                (False, f'任务 {task_id} 未受理（无航点或已有任务在执行）')
        if sub == 'STOP':
            aborted = self.cruise.stop()
            return (True, f'已停止任务 {aborted}') if aborted else \
                (False, '无在执行任务')
        if sub == 'SAVE':
            return self._handle_task_save(raw)
        return False, '未知 TASK 指令: ' + sub

    # ------------------------------------------------------------ 现场建任务保存
    def _handle_task_save(self, raw):
        """TASK:SAVE:<json>：任务 JSON 按点云 MD5 存入 <TASKS_DATA_DIR>/<md5>/task.json（覆盖为最新任务）。"""
        payload = raw.split(':', 2)[2] if raw.count(':') >= 2 else ''
        try:
            task_data = json.loads(payload) if payload else {}
        except json.JSONDecodeError as e:
            return False, f'任务 JSON 解析失败: {e}'
        md5 = self._pcd_md5()
        if not md5:
            return False, '点云文件不存在: ' + config.PCD_FILE_PATH
        task_data['map_md5'] = md5
        task_data['saved_ts'] = int(time.time() * 1000)
        path = self._task_file_path(md5)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(task_data, ensure_ascii=False, indent=2),
                        encoding='utf-8')
        self.get_logger().info(f'现场建任务已保存: {path} '
                               f'({len(task_data.get("points", []))} 个航点)')
        return True, f'已保存 {path}'

    def _handle_build_store(self, parts):
        """BUILD:STORE:<LIST|UPLOAD:<task_id>|DEL:<task_id>|CLEAN>：查看离线建图任务/触发上传/清理。"""
        from .offline_build_map import get_store
        store = get_store()
        if len(parts) < 3 or parts[1].upper() != 'STORE':
            return False, '格式应为 BUILD:STORE:LIST / BUILD:STORE:UPLOAD:<task_id> / BUILD:STORE:DEL:<task_id> / BUILD:STORE:CLEAN'
        action = parts[2].upper()
        if action == 'LIST':
            entries = store.list_entries()
            return True, json.dumps(entries, ensure_ascii=False)
        if action == 'ASSIGN':
            # BUILD:STORE:ASSIGN:<task_id>:<map_md5>：平台建图任务绑定本地已建地图并上传
            rest = ':'.join(parts[3:]).strip() if len(parts) > 3 else ''
            task_id, _, md5v = rest.rpartition(':')
            task_id = task_id.strip()
            md5v = md5v.strip().lower()
            if not task_id or not re.fullmatch(r'[0-9a-f]{32}', md5v):
                return False, '格式应为 BUILD:STORE:ASSIGN:<建图任务号>:<32位地图md5>'
            record, err = self._get_map_record(md5v)
            if err:
                return False, err
            ok, msg = store.assign_map(task_id, md5v, record.get('name', ''))
            if not ok:
                return False, msg
            if self.platform_bridge is not None:
                try:
                    self.platform_bridge.sync_platform_tasks()
                    self.platform_bridge.notify_tasks_changed(
                        message=f'建图任务 {task_id} 已绑定本地地图并等待上传')
                except Exception as e:
                    self.get_logger().warning(f'绑定本地地图后同步任务列表失败: {e}')
            return True, msg
        if action == 'UPLOAD':
            task_id = ':'.join(parts[3:]).strip() if len(parts) > 3 else ''
            if not task_id:
                return False, '格式应为 BUILD:STORE:UPLOAD:<建图任务号>'
            return store.request_upload(task_id)
        if action == 'DEL':
            task_id = ':'.join(parts[3:]).strip() if len(parts) > 3 else ''
            if not task_id:
                return False, '格式应为 BUILD:STORE:DEL:<建图任务号>'
            freed = store.delete_task(task_id)
            if freed <= 0:
                return False, '未找到或已清理该建图任务: ' + task_id
            self._notify_build_store_changed()
            return True, f'已清理 {task_id}，释放 {freed / 1048576.0:.2f} MB'
        if action == 'CLEAN':
            count, freed = store.clean_all()
            self._notify_build_store_changed()
            return True, f'已清理 {count} 个建图任务，释放 {freed / 1048576.0:.2f} MB'
        return False, '格式应为 BUILD:STORE:LIST / BUILD:STORE:DEL:<task_id> / BUILD:STORE:CLEAN'

    def _notify_build_store_changed(self):
        """清理建图点云后同步 App 任务列表（移除已清理任务/刷新状态）。"""
        if self.platform_bridge is None:
            return
        try:
            self.platform_bridge.sync_platform_tasks()
            self.platform_bridge.notify_tasks_changed('建图点云存储已清理')
        except Exception as exc:
            self.get_logger().warning(f'清理后同步任务列表失败: {exc}')

    def _handle_map(self, parts, raw=None):
        sub = parts[1].upper() if len(parts) > 1 else ''
        if sub in ('START', 'EXEC'):
            # 不抢占原有导航流程：ego_planner / 任务执行中启动 build_map_drone
            # 会因 systemd Conflicts= 直接终止导航（飞行中=掉机）
            if self.cruise.is_running() or self.cruise.is_executing \
                    or self._unit_busy(config.UNIT_EGO_PLANNER):
                return False, '导航服务/任务运行中，无法开始建图（ego_planner 与 build_map_drone 互斥，请先结束导航）'
        if sub == 'START':
            name = ''
            if raw is not None and raw.count(':') >= 2:
                name = raw.split(':', 2)[2].strip()
            task_id = f'map_{int(time.time())}'
            ok = self.mapping.start(task_id, name or None)
            if ok:
                # 新一次采集任务从空缓存开始，避免「已采点云」混入上一次建图的数据
                self.grid_pcd.clear()
            return (True, f'建图任务 {task_id} 已开始（完成后点击终止保存）') if ok else \
                (False, '建图任务未受理（已有任务在执行）')
        if sub == 'STOP':
            aborted = self.mapping.stop()
            return (True, f'已结束建图任务 {aborted}，正在处理并保存') if aborted else \
                (False, '无在建图任务')
        if sub == 'EXEC':
            # MAP:EXEC:<task_id>：离线执行平台下发的建图任务（任务号与地图信息已存储）
            task_id = raw.split(':', 2)[2].strip() if raw is not None and raw.count(':') >= 2 else ''
            if not task_id:
                return False, '格式应为 MAP:EXEC:<建图任务号>'
            from .offline_build_map import get_store
            rec = get_store().get_task(task_id)
            if rec is None or rec.get('source') != 'platform':
                return False, '未找到平台建图任务: ' + task_id
            ok = self.mapping.start(rec.get('task_id'), rec.get('map_name'))
            if ok:
                self.grid_pcd.clear()
                return True, f"平台建图任务 {rec.get('task_id')} 已开始（离线执行，完成后点击终止保存）"
            return False, '建图任务未受理（已有任务在执行）'
        if sub == 'STATUS':
            return True, '建图任务执行中' if self.mapping.is_running() else '空闲'
        if sub == 'LIST':
            try:
                maps = self.map_manager.list_maps()
            except Exception as e:
                return False, '地图列表读取失败: ' + str(e)
            # 标注当前默认/生效地图（首页点云即来自默认点云文件 PCD_FILE_PATH）
            cur_md5 = self._pcd_md5()
            for m in maps:
                if isinstance(m, dict):
                    m['active'] = bool(cur_md5 and m.get('md5') == cur_md5)
            self.get_logger().info(f'返回地图列表: {len(maps)} 张')
            return True, json.dumps(maps, ensure_ascii=False)
        if sub == 'SELECT':
            return self._handle_map_select(':'.join(parts[2:]).strip())
        if sub == 'IMG':
            return self._handle_map_img(parts)
        if sub == 'FILE' and len(parts) > 2 and parts[2].upper() == 'GET':
            return self._handle_map_file_get(':'.join(parts[3:]).strip())
        if sub == 'SET' and len(parts) > 2 and parts[2].upper() == 'DEFAULT':
            return self._handle_map_set_default(':'.join(parts[3:]).strip())
        if sub == 'DEL':
            return self._handle_map_del(':'.join(parts[2:]).strip())
        return False, '未知 MAP 指令: ' + sub

    def _get_map_record(self, md5v):
        if not re.fullmatch(r'[0-9a-f]{32}', md5v.lower()):
            return None, '格式应为 32位md5'
        record = self.map_manager.get_map(md5v.lower()) if self.map_manager else None
        if record is None:
            return None, '未找到地图: ' + md5v
        path = record.get('pcd_path', '')
        if not path or not os.path.isfile(path):
            return None, '地图点云文件不存在: ' + (path or md5v)
        return record, ''

    def _handle_map_file_get(self, md5v):
        """MAP:FILE:GET:<md5>：下发归档地图点云的 1.5m 体素降采样数据到 /robot_app/cloud_file。"""
        record, err = self._get_map_record(md5v)
        if err:
            return False, err
        threading.Thread(target=self._publish_cloud_file,
                         args=(record['pcd_path'],), daemon=True).start()
        return True, '开始下发地图点云: ' + record.get('name', md5v)

    def _handle_map_select(self, md5v):
        """MAP:SELECT:<md5>：切换当前地图（覆盖默认点云文件、标记默认并立即下发 /robot_app/pcd_map）。"""
        import shutil
        record, err = self._get_map_record(md5v.strip().lower())
        if err:
            return False, err
        try:
            os.makedirs(os.path.dirname(config.PCD_FILE_PATH), exist_ok=True)
            shutil.copyfile(record['pcd_path'], config.PCD_FILE_PATH)
        except Exception as e:
            self.get_logger().error(f'切换地图点云覆盖失败: {e}')
            return False, '切换地图失败: ' + str(e)
        ok, msg = self.map_manager.set_default(record['md5'])
        if not ok:
            return False, msg
        threading.Thread(target=self.pcd.publish_pcd_map,
                         args=(config.PCD_FILE_PATH,), daemon=True).start()
        self.get_logger().info(f'当前地图已切换为 {record.get("name", md5v)}（{record["md5"]}）')
        return True, '已切换地图: ' + record.get('name', md5v)

    def _handle_map_set_default(self, md5v):
        """MAP:SET:DEFAULT:<md5>：归档地图 pcd 覆盖默认点云文件，并在 map.json 标记 default。"""
        import shutil
        record, err = self._get_map_record(md5v)
        if err:
            return False, err
        try:
            os.makedirs(os.path.dirname(config.PCD_FILE_PATH), exist_ok=True)
            shutil.copyfile(record['pcd_path'], config.PCD_FILE_PATH)
        except Exception as e:
            self.get_logger().error(f'默认点云文件覆盖失败: {e}')
            return False, '默认点云覆盖失败: ' + str(e)
        ok, msg = self.map_manager.set_default(record['md5'])
        if not ok:
            return False, msg
        self.get_logger().info(f'默认地图已切换为 {record.get("name", md5v)}（{record["md5"]}）')
        return True, '已设为默认地图: ' + record.get('name', md5v)

    def _handle_map_del(self, md5v):
        """MAP:DEL:<md5>：删除地图归档（map.json 条目 + <MAP_DATA_DIR>/<md5>/ 整个文件夹）。"""
        md5v = md5v.strip().lower()
        if not re.fullmatch(r'[0-9a-f]{32}', md5v):
            return False, '格式应为 MAP:DEL:<32位md5>'
        record = self.map_manager.get_map(md5v) if self.map_manager else None
        if record is None:
            return False, '未找到地图: ' + md5v
        cur_md5 = self._pcd_md5()
        ok, msg = self.map_manager.delete_map(md5v)
        if not ok:
            return False, msg
        switch_note = ''
        if cur_md5 == md5v:
            # 删除的是当前默认地图：回退到剩余地图首张，或清空默认点云
            remain = self.map_manager.list_maps()
            if remain:
                next_rec = remain[0]
                try:
                    import shutil
                    if os.path.isfile(next_rec.get('pcd_path', '')):
                        os.makedirs(os.path.dirname(config.PCD_FILE_PATH), exist_ok=True)
                        shutil.copyfile(next_rec['pcd_path'], config.PCD_FILE_PATH)
                        self.map_manager.set_default(next_rec['md5'])
                        threading.Thread(target=self.pcd.publish_pcd_map,
                                         args=(config.PCD_FILE_PATH,), daemon=True).start()
                        switch_note = f'，首页地图已切换为: {next_rec.get("name", next_rec["md5"])}'
                except Exception as e:
                    self.get_logger().warning(f'删除当前地图后切换默认地图失败: {e}')
            else:
                try:
                    if os.path.isfile(config.PCD_FILE_PATH):
                        os.remove(config.PCD_FILE_PATH)
                    switch_note = '，已清空默认点云'
                except Exception as e:
                    self.get_logger().warning(f'删除当前地图后清理默认点云失败: {e}')
        # 一并清理 /robot_app_data/buildmap/ 下与该地图关联的建图产物目录
        try:
            from .offline_build_map import get_store
            n_del, freed = get_store().delete_archives_for_map(md5v)
            if n_del:
                switch_note += f'，已清理建图产物 {n_del} 项'
                self.get_logger().info(
                    f'地图删除联动清理 buildmap 目录 {n_del} 个，释放 {freed} 字节')
        except Exception as e:
            self.get_logger().warning(f'地图删除联动清理 buildmap 失败: {e}')
        self.get_logger().info(f'地图已删除: {record.get("name", md5v)}（{md5v}）{switch_note}')
        # 立即清理关联该地图的任务并通知 App 刷新任务列表，避免残留任务加载错地图
        if self.platform_bridge is not None:
            try:
                self.platform_bridge.purge_tasks_for_map(md5v)
                self.platform_bridge.sync_platform_tasks()
                self.platform_bridge.notify_tasks_changed(message='地图已删除，任务列表已刷新')
            except Exception as e:
                self.get_logger().warning(f'地图删除后同步任务列表失败: {e}')
        return True, '已删除地图: ' + record.get('name', md5v) + switch_note

    def _handle_map_img(self, parts):
        """MAP:IMG:<md5>：下发地图栅格图 jpg（base64 单帧 JSON 到 /robot_app/map_img）。"""
        md5v = parts[2].strip().lower() if len(parts) > 2 else ''
        if not re.fullmatch(r'[0-9a-f]{32}', md5v):
            return False, '格式应为 MAP:IMG:<32位md5>'
        path = Path(config.MAP_DATA_DIR) / md5v / (md5v + '.jpg')
        if not path.is_file():
            return False, '栅格地图不存在: ' + str(path)
        threading.Thread(target=self.pcd.publish_map_image,
                         args=(md5v, str(path)), daemon=True).start()
        return True, '开始下发栅格地图: ' + md5v

    def _handle_estop(self):
        self.uav_command_pub.publish(String(data='ESTOP'))
        self.cruise.stop()
        self.mapping.stop(save=False)
        self.fc.publish_stop_planning()
        self.events.publish('estop', TaskEvent.CANCELED, message='急停触发')
        return True, '已发送急停并终止任务'

    # ------------------------------------------------------------ 任务持久化
    def _task_file_path(self, md5):
        """执行用任务文件：<TASKS_DATA_DIR>/<点云MD5>/task.json（单任务对象，
        由 TASK:SAVE 写入、执行侧读取，格式不变）"""
        return Path(config.TASKS_DATA_DIR) / md5 / 'task.json'

    def _task_list_path(self, md5):
        """任务列表数据源文件：<TASKS_DATA_DIR>/<点云MD5>/tasks.json（每张点云地图一份任务数组）"""
        return Path(config.TASKS_DATA_DIR) / md5 / 'tasks.json'

    @staticmethod
    def _load_task_list(path):
        """读取任务数组；兼容旧版单任务对象格式（自动包装为数组）。"""
        if not path.exists():
            return []
        try:
            data = json.loads(path.read_text(encoding='utf-8'))
        except Exception:
            return []
        if isinstance(data, list):
            return [t for t in data if isinstance(t, dict)]
        if isinstance(data, dict) and data:
            return [data]
        return []

    def _handle_tasks(self, parts, raw):
        """任务列表持久化（数据源 <TASKS_DATA_DIR>/<点云MD5>/tasks.json，任务数组，支持多任务）：
        TASKS:SAVE:<json> 按 id 追加/替换（不覆盖其他任务）；TASKS:DEL:<id> 删除指定任务
        （若与执行用 task.json 同 id 则一并删除）；TASKS:LOAD 返回任务数组。"""
        sub = parts[1].upper() if len(parts) > 1 else ''
        if sub == 'SAVE':
            payload = raw.split(':', 2)[2] if raw.count(':') >= 2 else ''
            data = json.loads(payload) if payload else {}
            md5 = self._pcd_md5()
            if not md5:
                return False, '点云文件不存在: ' + config.PCD_FILE_PATH
            data['map_md5'] = md5
            path = self._task_list_path(md5)
            tasks = self._load_task_list(path)
            tid = str(data.get('id', ''))
            existing = next((t for t in tasks if str(t.get('id')) == tid), None)
            if (data.get('source') == 'platform' or data.get('platform') is True
                    or (existing and existing.get('source') == 'platform')):
                return False, '平台下发任务由平台管理，App 仅查看状态，不能修改'
            tasks = [t for t in tasks if str(t.get('id')) != tid]
            tasks.insert(0, data)
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = str(path) + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(tasks, f, ensure_ascii=False)
            os.replace(tmp, path)
            return True, '已保存任务 %s（共 %d 个）-> %s' % (data.get('id'), len(tasks), path)
        if sub == 'DEL':
            tid = raw.split(':', 2)[2].strip() if raw.count(':') >= 2 else ''
            if not tid:
                return False, '缺少任务 ID'
            md5 = self._pcd_md5()
            if not md5:
                return False, '点云文件不存在: ' + config.PCD_FILE_PATH
            path = self._task_list_path(md5)
            tasks = self._load_task_list(path)
            target = next((t for t in tasks if str(t.get('id')) == tid), None)
            if target and (target.get('source') == 'platform' or target.get('platform') is True):
                if self.platform_bridge is not None and self.platform_bridge.delete_platform_task(tid):
                    return True, '已删除平台下发任务 %s' % tid
                return False, '平台下发任务删除失败: ' + tid
            rest = [t for t in tasks if str(t.get('id')) != tid]
            if len(rest) == len(tasks):
                return False, '任务不存在: ' + tid
            if rest:
                tmp = str(path) + '.tmp'
                with open(tmp, 'w', encoding='utf-8') as f:
                    json.dump(rest, f, ensure_ascii=False)
                os.replace(tmp, path)
            elif path.exists():
                os.remove(path)
            # 被删任务恰为执行用 task.json 时同步删除，避免已删任务仍可被执行
            exec_path = self._task_file_path(md5)
            if exec_path.exists():
                try:
                    data = json.loads(exec_path.read_text(encoding='utf-8'))
                    if isinstance(data, dict) and str(data.get('id')) == tid:
                        exec_path.unlink()
                except Exception:
                    pass
            return True, '已删除任务 %s' % tid
        if sub == 'LOAD':
            # 合并前先刷新平台任务，保证 App 能加载到最新平台下发任务
            if self.platform_bridge is not None:
                try:
                    self.platform_bridge.sync_platform_tasks()
                except Exception as exc:
                    self.get_logger().warning(f'同步平台任务失败: {exc}')
            md5 = self._pcd_md5()
            if md5:
                path = self._task_list_path(md5)
                tasks = self._load_task_list(path)
                if tasks:
                    return True, json.dumps(tasks, ensure_ascii=False)
            return True, '[]'
        return False, '未知TASKS指令: ' + sub


    def _handle_mode(self, parts):
        if len(parts) < 2:
            return False, '格式应为 MODE:<manual|auto>'
        mode = parts[1].lower()
        self.uav_command_pub.publish(String(data='MODE:' + mode.upper()))
        return True, '已转发模式切换: ' + mode

    # ================================================================ 状态发布
    def _request_pcd_refresh(self):
        """App 打开点云图层时请求重发点云（2 秒防抖）。"""
        import time

        now = time.monotonic()
        last = getattr(self, "_pcd_refresh_ts", 0.0)
        if now - last < 2.0:
            return
        self._pcd_refresh_ts = now
        threading.Thread(target=self._startup_publish_pcd, daemon=True).start()

    def _startup_publish_pcd(self):
        """启动后发布机载历史点云地图（存在时），供 App 点云页加载。"""
        time.sleep(5.0)  # 等待 DDS 发现与订阅匹配
        if not os.path.exists(config.PCD_FILE_PATH):
            self.get_logger().warning(f'历史点云地图不存在: {config.PCD_FILE_PATH}')
            return
        try:
            n = self.pcd.publish_pcd_map(config.PCD_FILE_PATH)
            self.get_logger().info(f'已发布历史点云地图: {n} 点')
        except Exception as e:
            self.get_logger().error(f'启动发布点云失败: {e}')

    def publish_service_state(self):
        items = []
        for unit in config.SERVICE_UNITS:
            items.append('%s=%d' % (unit, state_code(unit)))
        self.state_pub.publish(String(data=';'.join(items)))


def main(args=None):
    # 配置标准库 logging（模块内 getLogger 的 INFO 级日志默认无 handler 会被丢弃）
    logging.basicConfig(
        level=logging.INFO,
        format='[%(asctime)s] [%(name)s] [%(levelname)s] %(message)s')
    import rclpy
    rclpy.init(args=args)
    node = RobotAppServiceNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
