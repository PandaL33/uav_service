#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""robot_app_service 全局配置（RK3588 机载）。

现场部署只需修改本文件。
"""
from pathlib import Path

# ---------------- systemd 服务单元 ----------------
UNIT_CAM = 'cam_control'          # 图传服务：实时画面推流
UNIT_AGENT = 'microxrce-agent'    # PX4 uXRCE-DDS 代理：实时位置与航向
UNIT_EGO_PLANNER = 'ego_planner'  # 导航服务：ego_planner 规划与轨迹
UNIT_BUILD_MAP = 'build_map_drone'  # 采集服务：点云采集与落盘
SERVICE_UNITS = [UNIT_CAM, UNIT_AGENT, UNIT_EGO_PLANNER, UNIT_BUILD_MAP]
# 仿真环境标记：仿真下 ego_planner 由 demo launch 常驻启动，不会关闭；
# 状态上报固定为运行中并附带 sim=1，禁止启停，指点飞行/任务直接复用
SIM_MODE = False

# ---------------- 路径 ----------------
# 机载点云地图（fast_lio/build_map_drone 落盘产物）
PCD_FILE_PATH = '/home/cat/slam_data/3d_map/3dmap.pcd'
# 建图 /map_save 落盘的原始点云
MAP_PCD_RAW_PATH = '/home/cat/slam_data/pcd/test.pcd'
# 原始点云经降采样+裁剪后的压缩点云（并复制为 PCD_FILE_PATH 作为默认点云）
MAP_PCD_COMPRESS_PATH = '/home/cat/slam_data/pcd/test_compress.pcd'
# 建图栅格截图输出（可选展示用）
MAP_PNG_PATH = '/home/cat/slam_data/map.png'
# [历史保留] 旧版任务列表持久化文件；任务列表数据源已迁移至 <TASKS_DATA_DIR>/<点云MD5>/task.json
TASKS_FILE = '/home/cat/robot_app_data/tasks.json'
# ---------------- 航点存储 ----------------
# 航点列表 JSON 存储（按点云文件 MD5 建子目录）：<WAYPOINT_DATA_DIR>/<点云MD5>/<点云MD5>.json
# 例如 /home/cat/robot_app_data/<md5(3dmap.pcd)>/<md5(3dmap.pcd)>.json（点云源文件 /home/cat/slam_data/3d_map/3dmap.pcd）
WAYPOINT_DATA_DIR = '/home/cat/robot_app_data'
# ---------------- 现场建任务存储 ----------------
# 现场「仅保存/立即执行」任务 JSON：/<TASKS_DATA_DIR>/<点云MD5>/task.json
# （执行用单任务文件，每次保存覆盖为最新任务；任务列表数据源为同目录 tasks.json 数组）
TASKS_DATA_DIR = '/home/cat/robot_app_data'
# ---------------- 返航预设点（App「已标注航点」下拉数据源） ----------------
# ENU 米坐标，z 为高度；App 通过 WAYPT:PRESETS 指令获取本列表
RTL_PRESET_POINTS = [
    {'name': '停机坪', 'x': 0.0, 'y': 0.0, 'z': 1.0, 'yaw': 0.0},
]

# ---------------- 航点执行参数 ----------------
ARRIVAL_DIST = 0.4            # 到达阈值（米，3D 距离）
STALL_SAMPLE_INTERVAL = 2.0   # 停滞采样周期（秒）
STALL_TIME_LIMIT = 10.0       # 累计停滞无推进判定不可达（秒）
WAYPOINT_MAX_RETRY = 3        # 同一航点不可达重试上限，超过跳过该航点
WAYPOINT_CONSEC_LIMIT = 3     # 连续不同航点不可达上限，超过触发返航

# ---------------- 起降参数 ----------------
LAND_TIMEOUT = 60.0           # 降落/返航落地确认超时（秒），超时补发上锁

# ---------------- 建图参数 ----------------
BUILD_MAP_START_DELAY = 5.0   # 启动采集服务后的稳定等待（秒）
MAP_SAVE_TIMEOUT = 60.0       # /map_save 服务调用超时（秒）

# ---------------- 建图任务产物另存 ----------------
# 建图完成后把 Super-LIO 原始 PCD 分片（scans_*.pcd / filtered_scans_*.pcd / 同名 txt）
# 和 compress 降采样点云另存到 <BUILD_MAP_ARCHIVE_DIR>/<task_id>/，便于后续提取：
#   <task_id>/PCD/            原始分片
#   <task_id>/compress.pcd    降采样+裁剪后的压缩点云（MAP_PCD_COMPRESS_PATH 副本）
#   <task_id>/meta.json       任务/地图关联信息
# 原始分片会在下次建图启动时被采集节点清理，必须在建图完成后立即复制。
BUILD_MAP_ARCHIVE_DIR = '/home/cat/robot_app_data/buildmap'
# Super-LIO 采集落盘的 PCD 分片目录（对应 lio.map.save_map_dir + '/PCD'）
BUILD_MAP_FRAGMENT_DIR = '/home/cat/slam_data/pcd/PCD'

# ---------------- 地图管理 ----------------
# 建图完成后地图归档：<MAP_DATA_DIR>/<点云MD5>/<点云MD5>.pcd 与 <点云MD5>.jpg
MAP_DATA_DIR = '/home/cat/robot_app_data'
# 地图元信息 JSON（多地图数组）：地图名称/创建时间/文件大小/pcd与栅格图文件路径
MAP_JSON_PATH = '/home/cat/robot_app_data/map.json'
MAP_JPG_CELL = 0.05              # 栅格图分辨率（米/像素）
MAP_JPG_MAX_PIXELS = 25_000_000  # 栅格像素上限，超出自动放大 cell 防内存溢出
MAP_IMG_MAX_SIDE = 1200          # 下发栅格图的最长边像素（压缩下发用，原文件不动）
MAP_IMG_JPEG_QUALITY = 70        # 下发栅格图的 JPEG 质量

# ---------------- 任务点云归档 ----------------
# 巡航任务结束后把点云复制到 PCD_ARCHIVE_DIR/<md5(3dmap.pcd)>/pcd/{yyyy-MM}/{yyyy-MM-dd}/point_cloud_<时间戳>.pcd
# （PCD_ARCHIVE_DIR 为归档基目录，<md5> 按归档时刻 /home/cat/slam_data/3d_map/3dmap.pcd 实时计算）
PCD_ARCHIVE_DIR = '/home/cat/robot_app_data'
PCD_ARCHIVE_SUBDIR_FMT = '%Y-%m/%Y-%m-%d'          # 一级月目录 / 二级日目录
PCD_ARCHIVE_NAME_FMT = 'point_cloud_%Y%m%d_%H%M%S.pcd'  # 文件名（时间戳）

# ---------------- 点云发布参数（与 App 端协议一致） ----------------
PCD_CHUNK_POINTS = 2000       # 每块点数
PCD_MAX_POINTS = 240000       # 发布点数上限
PCD_VOXEL_CELL = 1.00         # 体素降采样尺寸（米），输出点数过多时会自动放大
CLOUD_FILE_VOXEL_CELL = 1.00  # 点云详情下发体素降采样尺寸（米）
CLOUD_FILE_MAX_POINTS = 100000  # 点云详情下发点数上限

# ---------------- 避障距离配置 ----------------
# App「AVOID:GET」读取 PX4 原生避障参数 CP_DIST（-1 表示关闭，显示为 0）；
# App「AVOID:SET:<米>」写入 PX4 CP_DIST（经 USB MAVLink，与建图启停脚本一致），
# 同时兼容保留 avoidance.json（ego_planner_launch.py 启动时注入膨胀半径）。
AVOID_CONFIG_PATH = '/home/cat/robot_app_data/avoidance.json'
AVOID_RADIUS_DEFAULT = 0.0
AVOID_RADIUS_MIN = 0.0
AVOID_RADIUS_MAX = 5.0
# PX4 参数读写助手（--get NAME 只读；NAME VALUE 写入并回读确认）
PX4_PARAM_SCRIPT = '/home/cat/git/xtd2_ws/rkdrone_launch/scripts/px4_param_set.py'
PX4_AVOID_PARAM = 'CP_DIST'
AVOID_PX4_READ_TIMEOUT = 12.0
AVOID_PX4_CACHE_TTL = 3.0
# 规划器节点参数热更新（与 rkdrone_launch/launch/ego_planner_launch.py 一致）
PLANNER_SET_PARAMS_SERVICE = '/ego_planner_node/set_parameters'
PLANNER_INFLATION_PARAM = 'grid_map/obstacles_inflation'

# ---------------- 规划轨迹叠加 ----------------
# 后端订阅 ego_planner 的 B 样条轨迹并采样为简化 JSON 发布，供 App 叠加显示
PLAN_PATH_SRC_TOPIC = '/planning/bspline'
PLAN_PATH_TOPIC = '/robot_app/plan_path'
PLAN_PATH_SAMPLE = 60

# ---------------- 已采点云数据源 ----------------
# App「已采点云 / 实时点云」的数据源：web_pointcloud_bridge（web_service）默认订阅
# /lio/cloud_world 并转换发布到 /lio/cloud_world/web_processed。
# 主题名与采集链路不一致时改这里（robot_app_service 需与采集节点处于同一 DDS 环境：
# ROS_DOMAIN_ID / RMW_IMPLEMENTATION / ROS_LOCALHOST_ONLY 一致）。
GRID_PCD_SRC_TOPIC = '/lio/cloud_world/web_processed'
# 实时/已采点云累积体素（独立于地图发布用的 PCD_VOXEL_CELL=1.5m）：
# web_pointcloud_bridge 已按 0.5m 体素去重增量发布，这里用更细的 0.1m 只做
# 防重复保护，不再二次抽稀；上限沿用 PCD_MAX_POINTS，超限才自动放大。
GRID_PCD_VOXEL_CELL = 0.10
# 该主题的消息类型：'PointCloud2'（grid_map 默认）或 'PointCloud'（老式）。
# 二者只能选其一——同一节点内同一主题名混用两种类型会让 rcl 报
# incompatible type 并导致节点启动失败（服务 /robot_app/command 消失）。
GRID_PCD_SRC_TYPE = 'PointCloud2'
