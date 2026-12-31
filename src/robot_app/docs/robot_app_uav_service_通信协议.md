# robot_app 与 robot_app_service 通信协议文档

| 项目 | 内容 |
|---|---|
| 文档版本 | v3.6 |
| 日期 | 2026-12-03 |
| 适用范围 | MK15 遥控器 App（com.robotapp.uav）↔ RK3588 机载任务服务（robot_app_service） |
| 通信中间件 | **rosbridge_suite**（rosbridge_server，WebSocket 默认端口 9090，rosbridge v2 协议 JSON） |
| 变更说明 | v2.0 的 ROS2-Mobile-Android（rcljava/DDS 直连）已废弃：App 端改用 OkHttp WebSocket 收发 rosbridge JSON，机载端在 `robot_app_service.launch.py` 中随服务启动 `rosbridge_server`；ROS 层的话题名、消息类型、指令协议与 v2.0 完全一致，服务端节点无需改动。v1.0 的 `robot_app_bridge` + `uav_service/task_dispatcher` 链路维持废弃状态 |
| v3.1 变更 | 现场建任务界面改用点云地图取点（左侧与点云页共用 /robot_app/pcd_map 数据，去除库区/厂区/粮仓标注与无人机位置标记；航点编辑方式：点选航点明细行后用左下角 −/+ 按钮以 0.1m 步进微调 X/Y/Z）；新增 `TASK:SAVE` 指令：任务 JSON 按点云 MD5 存入机载 data 目录（见 4.6） |
| v3.2 变更 | 巡航任务结束后点云归档到 `/home/cat/robot_app_data/<md5(3dmap.pcd)>/pcd/{yyyy-MM}/{yyyy-MM-dd}/point_cloud_<时间戳>.pcd`，COMPLETED 事件带 `cloudPath`/`cloudError`（见 4.4、5.2）；新增 `CLOUDS:DAYS` / `CLOUDS:LIST` 采集数据目录查询，App 采集数据页去除内置演示数据，日期树与点云列表完全由机载 `data/pcd` 目录生成（见 4.7） |
| v3.3 变更 | robot_app_service 新增订阅 `/grid_map/occupancy_inflate/web_processed`（sensor_msgs/PointCloud2）缓存已采点云；新增 `CLOUD:GET` 指令按 pcd_map 同款分块协议发布到 `/robot_app/grid_pcd`（见 4.8、6.3）；App 任务详情「已采点云」页签去除预设假数据标注，点击页签实时向机载请求并渲染真实已采点云 |
| v3.4 变更 | 已采点云订阅增强：同时以 VOLATILE / TRANSIENT_LOCAL 两种 QoS 及 `sensor_msgs/PointCloud` 旧类型订阅，修复「主题有数据但服务端收不到」；`CLOUD:GET` 未缓存时等待首帧 2s，失败返回可读诊断（发布者数量/类型/已收消息数/最后错误/相似主题，见 4.8） |
| v3.5 变更 | 地图管理功能上线：建图流程升级（降落→`/map_save` 落盘→停采集→**点云处理**（体素降采样+投影滤波裁剪，压缩点云存 `/home/cat/slam_data/pcd/test_compress.pcd` 并复制为默认点云 `3dmap.pcd`）→发布→归档，见 4.5）；新增 `MAP:FILE:GET:<md5>`（地图点云下发，见 4.5.3）与 `MAP:SET:DEFAULT:<md5>`（设为默认地图，见 4.5.4）；`MAP:IMG` 下发前压缩（见 4.5.2）；新增 `WAYPT:ADD` / `WAYPT:DEL:<序号>` / `WAYPT:PRESETS` 航点指令（见 4.9）；新增 `/robot_app/map_img` 话题（见 3）；机载日志接入标准库 logging（INFO 级可见） |
| v3.6 变更 | 地图详情操作升级：新增 `MAP:DEL:<md5>` 删除地图指令（移除 map.json 条目并删除 `<MAP_DATA_DIR>/<md5>/` 整个文件夹——点云、栅格图及该地图的任务/航点数据一并删除，见 4.5.5）；App 地图详情栏「查看详情」按钮改名「详情」，并新增「删除」按钮（白底卡片确认弹窗后下发，成功后清空详情栏并刷新列表） |

## 1. 通信架构

```
┌─ MK15 遥控器（Android 9） ────────┐          ┌──────── RK3588 机载（192.168.144.x）────────┐
│ robot_app (com.robotapp.uav)      │          │ rosbridge_server（rosbridge_websocket）      │
│  RosBridgeUavRos2Client (OkHttp)  │   WS     │   ▲ WebSocket(JSON) ws://0.0.0.0:9090        │
│   ├ advertise/publish  /uav_command│ ◄─────► │   │ DDS 转换                                  │
│   ├ subscribe          遥测/事件等 │ rosbridge│ robot_app_service（ROS2 Python 节点）        │
│   └ call_service       /robot_app/command     │  ├ 命令接入 /robot_app/command + /uav_command │
│                                    │  v2 JSON │  ├ 建图管理器 / 巡航管理器 / 即时飞控指令     │
│  （无 rcljava / DDS / 原生库依赖）  │          │  ├ PX4（/fmu/in+out）、ego_planner、fast_lio │
└────────────────────────────────────┘          │  └ 底层指令节点（消费 /uav_command，原有）    │
                                                 └─────────────────────────────────────────────┘
```

- **传输层**：遥控器与机载通过 WebSocket 明文连接（`ws://192.168.144.x:9090`），App 发送/接收的都是 rosbridge v2 协议 JSON；App 不参与 DDS 发现，无需 FastDDS profile、无需 rcljava jar 与 204 个原生 `.so`。
- **rosbridge 职责**：`rosbridge_server` 与 robot_app_service 同处 DDS 域，负责 WebSocket JSON ↔ DDS 消息的双向转换；ROS 层话题/服务契约（见 3、4、5 章）不变。
- **机载服务**：robot_app_service 聚合 PX4 遥测与 SLAM 定位（统一转换为 std_msgs/String + JSON），并承担任务执行（建图/巡航/返航/悬停/降落）。
- **底层指令**：`/uav_command` 的 TAKEOFF/GOTO 等仍由机载原有底层节点执行；robot_app_service 只做转发与任务编排，不重复实现。
- **在线判定**：App 依据 WebSocket 连接状态 + 遥测新鲜度（8s 超时，连续两次判定）回调 `onConnectionChanged`，驱动顶栏「在线/链路中断」芯片；WebSocket 断开后按 1s→5s 退避自动重连，重连成功后重新 advertise/subscribe。
- **演示模式**：`RobotConfig.USE_MOCK_CLIENT = true` 时使用 `MockUavRos2Client` 本地模拟，无需机载环境。

## 2. rosbridge 接入层（App ↔ rosbridge_server）

App 连接成功（`onOpen`）后依次发送注册帧；本工程使用的 op 一览：

| op | 方向 | 用途 |
|---|---|---|
| `advertise` | App → bridge | 注册发布端（`/uav_command`、`/mission_event`，std_msgs/String） |
| `publish` | App → bridge | 发布消息 |
| `subscribe` | App → bridge | 订阅机载 → App 的全部数据主题（可带 `qos` 字段） |
| `call_service` | App → bridge | 调用 `/robot_app/command` |
| `service_response` | bridge → App | 服务应答 |
| `publish` | bridge → App | 下行数据（遥测/事件/点云等） |
| `status` | bridge → App | 状态提示（仅日志） |

### 2.1 发布端注册与发布（App → 机载）

```json
{"op": "advertise", "topic": "/uav_command", "type": "std_msgs/String"}
{"op": "publish",   "topic": "/uav_command", "msg": {"data": "TAKEOFF:30"}}
```

### 2.2 订阅（机载 → App）

`qos` 字段与 robot_app_service 发布端 QoS 对应（`reliability`/`durability`/`depth`）：

```json
{"op": "subscribe", "topic": "/robot_app/pcd_map", "type": "std_msgs/String",
 "qos": {"reliability": "reliable", "durability": "transient_local", "depth": 128}}
```

> **版本要求**：`qos` 字段需 rosbridge v2.1.0 及以上（ros2 分支 PR #1150）；旧版本会忽略该字段并自动探测匹配 QoS（reliability 取所有发布端最差、durability 在全部发布端为 TRANSIENT_LOCAL 时取 TRANSIENT_LOCAL，见 PR #1023）。TRANSIENT_LOCAL 的历史缓存由 **rosbridge 端的 DDS 订阅**承接：App 晚连接/重连时仍能收全点云与最后事件；若 rosbridge 版本过旧导致未收到，App 会在连接建立 3s 内未收到点云 meta 时自动发送 `UAV:PCD_REFRESH` 兜底（见 5.2）。

### 2.3 服务调用（App → 机载）

```json
{"op": "call_service", "id": "call_1", "service": "/robot_app/command",
 "type": "robot_app_interfaces/RobotCommand",
 "args": {"command": "TASK:EXEC:{\"taskId\":\"t1\",\"points\":[{\"x\":12.5,\"y\":-3.2,\"z\":30.0,\"d\":0.0}]}"}}
```

应答（`values` 即 srv 的 `success/message` 字段）：

```json
{"op": "service_response", "id": "call_1", "service": "/robot_app/command",
 "result": true, "values": {"success": true, "message": "任务 t1 已开始执行"}}
```

超时 5s（App 侧），断链时未应答的调用立即以失败回调。

## 3. 话题与服务清单（ROS 层，经 rosbridge 透传）

| 名称 | 消息类型 | 方向 | 发布端 QoS | 载荷 |
|---|---|---|---|---|
| `/robot_app/telemetry` | std_msgs/String | robot_app_service → App | RELIABLE + VOLATILE, d=10（10Hz） | JSON，见 5.3 |
| `/robot_app/pcl_pose` | std_msgs/String | robot_app_service → App | RELIABLE + TRANSIENT_LOCAL, d=1 | JSON，见 5.1 |
| `/robot_app/pcd_map` | std_msgs/String | robot_app_service → App | RELIABLE + TRANSIENT_LOCAL, **d=128** | JSON 分块，见 5.2 |
| `/robot_app/grid_pcd` | std_msgs/String | robot_app_service → App | RELIABLE + VOLATILE, **d=128** | JSON 分块（协议同 5.2），见 6.3 |
| `/robot_app/cloud_file` | std_msgs/String | robot_app_service → App | RELIABLE + VOLATILE, d=128 | JSON 分块（协议同 5.2）；采集数据「查看详情」（`CLOUD:FILE:GET`）与地图「查看详情」（`MAP:FILE:GET`，见 4.5.3）的点云下发 |
| `/robot_app/map_img` | std_msgs/String | robot_app_service → App | RELIABLE + VOLATILE, d=1 | 单帧 JSON `{"md5":..., "data":<base64 jpg>}`，见 4.5.2 |
| `/uav_command` | std_msgs/String | App → 底层指令节点 | RELIABLE + VOLATILE, d=10 | 字符串指令，见 3.1 |
| `/robot_app/service_state` | std_msgs/String | robot_app_service → App | RELIABLE + VOLATILE, d=10 | 键值对，见 4.1 |
| `/robot_app/task_event` | std_msgs/String | robot_app_service → App | RELIABLE + TRANSIENT_LOCAL, d=10 | JSON 任务事件，见 4.2 |
| `/robot_app/command` | 自定义 srv（RobotCommand） | App → robot_app_service | 服务调用，超时 5s | `TYPE:payload`，见 3.2 |
| `/mission_event` | std_msgs/String | ego_planner → robot_app_service（仅机载内部观测） | RELIABLE, d=10 | planner 不可达上报，见 4.3 |
| `/algo_control` | multi_algo_interfaces/AlgoControl | robot_app_service → 算法服务 | 仅机载内部 | algo_name + action |
| `/fmu/out/*`、`/pcl_pose` | px4_msgs / geometry_msgs | PX4/SLAM → robot_app_service | BEST_EFFORT / TRANSIENT_LOCAL | 仅机载内部（App 不直连） |

> 注：v2.0 中 App 直连 `/fmu/out/*` 的 px4_msgs 原生消息已彻底废弃（机载聚合为 `/robot_app/telemetry` JSON 转发）。

## 4. 命令协议（App → 机载）

### 4.1 `/uav_command`（字符串指令，底层节点执行）

App 经 rosbridge `publish` 直接发布（简单、无响应），也可经 `UAV:` 前缀经服务转发。

| 指令 | 含义 |
|---|---|
| `TAKEOFF` / `TAKEOFF:30` | 一键起飞（可选高度） |
| `GOTO:x,y,z` | 指点飞行（PX4 局部坐标 + 高度） |
| `GPIO:1` | 机载 GPIO 控制 |
| `ESTOP` | 急停（底层执行；robot_app_service 收到 ESTOP 服务调用时还会终止任务） |
| `MODE:AUTO` / `MODE:MANUAL` | 模式切换 |

> 注：LAND / RTL / HOVER 的业务入口走 `/robot_app/command` 的 `FLIGHT:*` 与 `MAP:*`、`TASK:*` 指令（见 4.2），由 robot_app_service 编排执行，不依赖 `/uav_command`。

### 4.2 `/robot_app/command` 服务（`TYPE:payload` 格式）

App 经 rosbridge `call_service` 调用（见 2.3），服务内解析分发；响应 `{success: bool, message: string}`。

| 指令格式 | 处理逻辑 |
|---|---|
| `UAV:<payload>` | 原样转发到 `/uav_command`（底层节点执行）；`UAV:PCD_REFRESH` 触发机载重发点云地图 |
| `FLIGHT:<rtl\|hover\|land\|continue>` | 即时飞控指令：直线返航 / 悬停暂停 / 原生降落 / 续航（见 4.3） |
| `TASK:EXEC:<json>` | 执行巡航任务（JSON 见 4.4） |
| `TASK:STOP` | 停止当前巡航任务 |
| `TASK:SAVE:<json>` | 现场建任务「仅保存/立即执行」：任务 JSON 按点云 MD5 存入机载 `/home/cat/robot_app_data/<md5>/task.json`（见 4.6） |
| `MAP:START[:<名称>]` / `MAP:STOP` / `MAP:STATUS` / `MAP:LIST` / `MAP:IMG:<md5>` | 建图任务：启动采集→等人工起飞/降落→`/map_save` 落盘→停采集→点云处理→发布→归档地图（见 4.5）；`MAP:LIST` 查询地图列表（见 4.5.1）；`MAP:IMG:<md5>` 下发栅格图（压缩后下发，见 4.5.2） |
| `MAP:FILE:GET:<md5>` | 下发归档地图点云的 1.5m 体素降采样数据，分块发布到 `/robot_app/cloud_file`（地图管理「查看详情」，见 4.5.3） |
| `MAP:SET:DEFAULT:<md5>` | 把归档地图点云复制覆盖默认点云文件（`3dmap.pcd`），并在 map.json 标记 `default`（App「设为默认」按钮，成功后 App 自动发 `UAV:PCD_REFRESH` + `WAYPT:PRESETS`，见 4.5.4） |
| `MAP:DEL:<md5>` | 删除地图归档：移除 map.json 条目并删除 `<md5>.pcd`/`<md5>.jpg` 文件（App「删除」按钮，见 4.5.5） |
| `SERVICE:<unit>:<start\|stop\|restart\|status>` | systemd 管理机载服务单元；`status` 查询运行状态 |
| `ALGO:<algo_name>:<start\|stop>` | 调用 `/algo_control` 启停算法，等待超时 2s（未安装 multi_algo_interfaces 时拒绝） |
| `MISSION:<pause\|resume\|stop>` | `pause`→悬停暂停、`resume`→续航、`stop`→停止任务（兼容保留；`MISSION:start` 已废弃，请用 `TASK:EXEC`） |
| `AVOID:GET` / `AVOID:SET:<米>` | 避障距离以 PX4 原生 `CP_DIST` 为准：GET 经 USB MAVLink 读取，`<0` 折算为 0（关闭），读取失败返回 `source=px4_unavailable`；SET 校验 0~5m，写入并回读确认后兼容更新 `avoidance.json` 与 ego 膨胀半径（0 写入 `-1`） |
| `TASKS:SAVE:<json>` / `TASKS:DEL:<id>` / `TASKS:LOAD` | 任务列表机载持久化（数据源 `/home/cat/robot_app_data/<md5>/task.json`，每张点云地图一份最新任务）；`DEL` 删除当前地图任务 |
| `CLOUDS:DAYS` / `CLOUDS:LIST[:yyyy-MM-dd]` | 采集数据页数据源：扫描 `/home/cat/robot_app_data/<md5>/pcd` 目录返回日期树 / 点云文件列表（见 4.7） |
| `CLOUD:GET` | 将累计已采点云（`/grid_map/occupancy_inflate/web_processed` 逐帧累加）分块发布到 `/robot_app/grid_pcd`（见 4.8） |
| `WAYPT:ADD:<x>:<y>[:<z>]` / `WAYPT:DEL:<序号>` / `WAYPT:PRESETS` | 已标注航点管理（按点云 MD5 存储；DEL 按 ts 升序删除第 n 个已标注航点，PRESETS 返回含 `preset:true` 标记的固定返航点，见 4.9） |
| `POWER:<on\|off>` | 对全部服务单元（采集/图传/定位/导航）执行 start/stop |
| `MODE:<manual\|auto>` | 转发 `MODE:AUTO\|MANUAL` 到 `/uav_command` |
| `ESTOP` | 双动作：发布 `ESTOP` 到 `/uav_command`，并终止巡航/建图任务 + 停规划 |

### 4.3 `FLIGHT:*` 即时飞控指令语义

与原 uav_service cruise_uav_task_manager 行为一致：

| 指令 | 行为 |
|---|---|
| `FLIGHT:hover` | 发布 `/stop_planning` 停轨迹并清目标点；在飞任务置为「暂停悬停」（任务保留，等 continue），无任务则原地悬停 |
| `FLIGHT:continue` | 恢复目标点下发能力并解除任务暂停（不停规划，航线线程从当前航点续航） |
| `FLIGHT:land` | PX4 原生 `VEHICLE_CMD_NAV_LAND`，落地确认（上锁）超时 60s 后补发上锁命令 |
| `FLIGHT:rtl` | 直线返航：规划回原点悬停点 (0,0,1) → 到达后发 (0,0,0)，末段 SZD 安全区自动降落；受阻则迫降 + 上锁兜底 |

即时指令与任务互斥：RTL/LAND 接管会先中止当前巡航任务（上报 `CANCELED`）；HOVER 为任务暂停；同一时刻仅受理一条即时指令。

### 4.4 `TASK:EXEC` 巡航任务 JSON

```json
{
  "taskId": "task_1699999999",
  "points": [
    {"x": 12.5, "y": -3.2, "z": 30.0, "d": 0.0},
    {"x": 40.0, "y": 8.0,  "z": 30.0, "d": 1.57}
  ]
}
```

| 字段 | 含义 |
|---|---|
| `taskId` | 任务唯一 ID（缺省由服务端按时间戳生成） |
| `points[].x/y/z` | 航点 ENU 坐标（米），z 为高度 |
| `points[].d` | 偏航角（弧度），无要求填 0 |

App 侧由任务归一化坐标（0~1）转换：`x_m = (nx - 0.5) * 2 * MAP_RANGE_M`（MAP_RANGE_M=80），y 同理；`z` 取航点高度，App 新建航点默认 2.0m（`robot_config.json` 的 `defaultTaskHeightM`）。服务端兼容原 uav_service 格式 `{"cruises":[{"pos":{...}}]}`。

执行流程：上报 STARTED → 切位置模式 → 启动或复用 ego_planner → 逐航点 `/goal_pose_3d`（0.4m 到达阈值，10s 停滞判不可达）→ 同一航点重试 3 次后跳过、连续 3 个航点不可达则中止返航 → 全部完成后原生降落 → 等待地面加锁 → 点云归档 → 上报 COMPLETED → 退出导航。HOVER 暂停的任务停靠在当前航点。

任务/导航安全约束：

- 建图任务运行中拒绝 `TASK:EXEC`；巡航任务执行中拒绝 `MAP:START`。
- 仅首次启动导航需要地面加锁；导航已运行时允许空中复用，便于换任务或返航。
- 巡航任务只有在**地面加锁（disarm）**时才保存点云并退出 `ego_planner`；空中终止或换任务时保持导航运行、不保存点云（保存会清空 Super-LIO 实时配准地图并使定位失效）。
- `ego_planner` 与 `build_map_drone` 仅允许在地面加锁状态启停；空中禁止关闭或重启。

**任务结束点云归档**（`pcd_archive.py`，仅地面加锁时执行，不启动/停止 `build_map_drone`）：

1. 调用 `/map_save`，让建图节点把当前点云落盘到 `config.PCD_FILE_PATH`（服务不可用/超时则跳过，按已有文件归档）；
2. 将点云复制到 `config.PCD_ARCHIVE_DIR/{yyyy-MM}/{yyyy-MM-dd}/point_cloud_<yyyyMMdd_HHmmss>.pcd`，默认
   `/home/cat/robot_app_data/<md5(3dmap.pcd)>/pcd/2026-11/2026-11-19/point_cloud_20261119_102530.pcd`；
3. 归档成功时 COMPLETED 事件带 `cloudPath`，失败时带 `cloudError`（任务状态不受影响）。
   空中终止不执行归档，消息中说明“未在地面加锁，点云未保存，导航保持运行”。

### 4.5 `MAP:START[:<名称>]` 建图任务（手动飞模式）

流程：启动 `build_map_drone.service`（fast_lio 采集）→ 等待人工遥控解锁起飞（`takeoff_time>0` 且 arming=2，每 10s 输出等待日志）→ 人工飞行采集 → 等待人工降落（arming=1 且 `takeoff_time==0`，每 10s 输出等待日志）→ 调 `/map_save` 落盘 → 停采集服务 → **点云处理** → 解析 PCD（0.15m 体素降采样，上限 24 万点）→ 经 `/robot_app/pcd_map` 发布 → **地图归档** → 上报 COMPLETED。

`MAP:START` 在巡航任务执行中会被拒绝；`MAP:STOP` 若飞机仍在空中，会先保持采集并发布 IN_PROGRESS「空中不保存地图，等待降落后上锁再保存…」，落地加锁后再执行 `/map_save`、停止采集与后续处理；地面加锁时立即保存。建图服务同样只允许在地面加锁状态启停。

**点云处理**（`map_manager.process_map_data()`，仿 uav_service `point_cloud_manager.process_point_cloud_data` 的处理部分；失败上报 ABORTED）：

1. 读取 `/map_save` 落盘的原始点云 `config.MAP_PCD_RAW_PATH`（`/home/cat/slam_data/pcd/test.pcd`），为空则失败；
2. `fast_downsample`：体素 0.25m 降采样（`voxel_down_sample(0.25)`）；
3. `point_cloud_crop.preprocess`：三平面（xz/xy/yz）投影滤波提取密集骨架（grid 0.1m、每格 ≥10 点）→ 包围盒交集裁剪，去除外围噪点；
4. 处理后点云写入 `config.MAP_PCD_COMPRESS_PATH`（`/home/cat/slam_data/pcd/test_compress.pcd`），并复制为默认点云 `config.PCD_FILE_PATH`（`/home/cat/slam_data/3d_map/3dmap.pcd`）；后续发布与归档均基于该处理后点云；
5. `auto_crop_pointcloud(x=0, y=0, z=0.35)`（仅切顶部 35%）得到栅格图点源；裁剪后为空时回退未裁剪点云。

**地图归档**（`map_manager.save_map()`，失败不改变建图完成状态）：

1. 计算处理后默认点云 `config.PCD_FILE_PATH` 内容 MD5，创建 `/home/cat/robot_app_data/<md5>/` 目录；
2. 复制点云为 `<md5>/<md5>.pcd`；
3. 生成栅格地图 `<md5>/<md5>.jpg`：栅格点（去顶后）俯视投影平均高度灰度图（仿 uav_service `point_cloud_manager.pcd_to_raster`：0.05m/像素、异常坐标过滤、像素超限自动放大 cell、直方图均衡化；同时在图上以圆点标注 ENU 原点，并返回原点像素坐标；点源不可用时回退从文件加载，再回退把建图栅格截图 `/home/cat/slam_data/map.png` 转 jpg）；
4. 地图元信息写入 `/home/cat/robot_app_data/map.json`（JSON 数组，支持多地图，按 md5 去重覆盖）。

### 4.5.1 `MAP:LIST` 地图列表查询

响应 `message` 为地图元信息 JSON 数组（按创建时间倒序），字段：

| 字段 | 含义 |
|---|---|
| `md5` | 点云内容 MD5（地图目录名） |
| `name` | 地图名称（App 发起建图可指定，缺省 `地图_<yyyyMMdd_HHmmss>`） |
| `created` / `created_ts` | 创建时间（字符串 / 毫秒时间戳） |
| `pcd_size` / `jpg_size` | 点云 / 栅格图文件字节数（`jpg_size=0` 表示未生成栅格图） |
| `pcd_path` / `jpg_path` | 机载文件绝对路径（`jpg_path` 为空串表示未生成） |
| `origin` | 原点信息：`{x:0, y:0, z:0, col, row}`，ENU 原点 (0,0,0) 在栅格图中的像素坐标（col 从左到右、row 从下到上）；栅格图生成失败时无此字段 |
| `default` | 默认地图标记（仅当前默认地图有此字段且为 `true`；由 `MAP:SET:DEFAULT` 设置，切换时自动清除旧标记） |

`map.json` 不存在或损坏时返回 `[]`。

### 4.5.2 `MAP:IMG:<md5>` 栅格图下发

按 md5 读取 `<MAP_DATA_DIR>/<md5>/<md5>.jpg`，**下发前压缩**（最长边超过 `MAP_IMG_MAX_SIDE=1200px` 时按比例缩小（LANCZOS），再以 JPEG 质量 `MAP_IMG_JPEG_QUALITY=70` 重新编码；PIL 异常时回退原图下发，**原始文件不做任何修改**），base64 编码后以单帧 JSON `{"md5":..., "data":...}` 发布到 `/robot_app/map_img`（RELIABLE + VOLATILE, depth=1）。App 解码后渲染到地图详情栏；点击栅格图可全屏放大查看。

### 4.5.3 `MAP:FILE:GET:<md5>` 地图点云下发

按 md5 从 map.json 找到 `pcd_path`，按 1.5m 体素降采样（超 `PCD_MAX_POINTS` 上限自动放大体素）后分块发布到 `/robot_app/cloud_file`（分块协议与 6.2 相同）。App 地图管理「详情」按钮使用：覆盖层显示接收进度与点云渲染，与采集数据「查看详情」一致。

### 4.5.4 `MAP:SET:DEFAULT:<md5>` 设为默认地图

1. 校验 md5 在 map.json 中存在且 `pcd_path` 文件存在；
2. 复制归档点云覆盖默认点云文件 `config.PCD_FILE_PATH`（`/home/cat/slam_data/3d_map/3dmap.pcd`），目录不存在时自动创建；
3. map.json 中清除所有 `default` 标记后仅给该地图标记 `default: true`（原子写）；
4. 返回 `{success: true, message: "已设为默认地图: <名称>"}`。

App 收到成功响应后自动发送 `UAV:PCD_REFRESH`（点云地图按新默认点云刷新）与 `WAYPT:PRESETS`（已标注航点按点云 MD5 存储，需拉取新地图对应的航点列表）。

### 4.5.5 `MAP:DEL:<md5>` 删除地图

1. 校验 md5 在 map.json 中存在；
2. 原子写 map.json 移除该条目；
3. **删除整个地图文件夹** `<MAP_DATA_DIR>/<md5>/`（`shutil.rmtree`）——文件夹内该地图的点云（`<md5>.pcd`）、栅格图（`<md5>.jpg`）及按点云 MD5 组织的任务（task.json）与已标注航点数据一并删除；
4. 返回 `{success: true, message: "已删除地图: <名称>"}`。

App「删除」按钮点击后弹白底卡片确认弹窗（与地图管理页/任务列表风格一致，标题「删除地图」，提示点云、栅格图及地图文件夹将一并删除）；确认后下发 `MAP:DEL`，成功后清空地图详情栏并刷新地图列表。

### 4.6 `TASK:SAVE` 现场建任务持久化

App「现场建任务」界面左侧地图与点云页共用 `/robot_app/pcd_map` 点云数据：直接在点云上点击拾取航点（去除库区/厂区/粮仓示意标注、虚线框与无人机当前位置标记），右侧航点明细（名称 + X/Y/Z 坐标 + 删除）以列表展示。航点坐标编辑方式：**点选航点明细中的某一航点（行高亮、地图同步显示选中标记）后，左下角 X/Y/Z 三组 −/+ 按钮以 0.1m 步进微调**（支持长按连发；X/Y 为米制坐标，Z 为高度且限幅 NAV_HEIGHT_MIN~NAV_HEIGHT_MAX）。

- **「取消」**：关闭现场建任务界面，不保存。
- **「仅保存」/「立即执行」**：均先将任务信息推送 robot_app_service 落盘（App 同时仍会执行 `TASKS:SAVE` 同步任务列表）；「立即执行」落盘后继续下发 `TASK:EXEC` 按航点执行飞行任务（下发前 App 将归一化 x/y 转换为 ENU 米坐标，z 为航点高度，`TASK:EXEC` 流程见 4.4）。服务端 `TASK:SAVE` 处理逻辑：
  1. 解析 `TASK:SAVE:<json>` 中的任务 JSON；
  2. 计算机载点云地图 `config.PCD_FILE_PATH` 的 MD5（不存在时返回失败「点云文件不存在」）；
  3. 附加 `map_md5` 与 `saved_ts` 字段后，将任务 JSON 写入 data 目录（`config.TASKS_DATA_DIR`，与航点存储同目录），**文件名 = `task` + 点云 MD5**，如 `task3f5a...c2.json`；
  4. 响应 `{success: true, message: "已保存 <完整路径>"}`。
- 同名文件（同一点云地图再次保存）会被覆盖；文件内容为单个任务 JSON 对象（格式同 4.2 的 `TASKS:SAVE`，`points[].x/y` 为归一化坐标、`height` 为高度米，支持 0.1m 精度）。

### 4.7 `CLOUDS:*` 采集数据目录查询

采集数据管理页左侧日期树与右侧点云网格**不再使用 App 内置演示数据**，全部来自机载 `config.PCD_ARCHIVE_DIR`（基目录 `/home/cat/robot_app_data`，实际扫描 `<基目录>/<md5(3dmap.pcd)>/pcd`，即 4.4 任务结束归档目录）。目录结构固定为两层 `{yyyy-MM}/{yyyy-MM-dd}/*.pcd`。

**`CLOUDS:DAYS`** —— 日期树（按月/日倒序，仅统计含 `.pcd` 的目录）：

```json
{"root": "/home/cat/robot_app_data/<md5(3dmap.pcd)>/pcd",
 "total": 12,
 "tree": [
   {"month": "2026-11", "count": 9,
    "days": [{"date": "2026-11-19", "count": 5}, {"date": "2026-11-18", "count": 4}]},
   {"month": "2026-10", "count": 3, "days": [{"date": "2026-10-31", "count": 3}]}
 ]}
```

| 字段 | 含义 |
|---|---|
| `root` | 扫描根目录（绝对路径） |
| `total` | 全部 `.pcd` 文件数 |
| `tree[].month` | 月份目录名 `yyyy-MM` |
| `tree[].count` | 该月 `.pcd` 总数 |
| `tree[].days[].date` | 日期目录名 `yyyy-MM-dd` |
| `tree[].days[].count` | 该日 `.pcd` 数量 |

根目录不存在或无匹配目录时返回 `{"root": "...", "total": 0, "tree": []}`（`success=true`，App 显示空目录而非报错）。

**`CLOUDS:LIST[:yyyy-MM-dd]`** —— 点云文件列表（按修改时间倒序；缺省日期时扫描全部日期目录）：

```json
[{"id": "2026-11-19/point_cloud_20261119_102530.pcd",
  "name": "point_cloud_20261119_102530.pcd",
  "date": "2026-11-19", "month": "2026-11",
  "size": 18874368, "mtime": "2026-11-19 10:25:30",
  "ts": 1763519130000,
  "path": "/home/cat/robot_app_data/<md5(3dmap.pcd)>/pcd/2026-11/2026-11-19/point_cloud_20261119_102530.pcd"}]
```

- `size` 为字节数，App 侧换算为 KB/MB/GB 展示；
- `id` 由「日期目录/文件名」组成，作为 App 列表项唯一键；
- 参数格式非法（非 `yyyy-MM-dd`）时返回 `success=false` 与提示。

### 4.8 `CLOUD:GET` 已采点云获取

任务详情「已采点云」页签的数据源。robot_app_service 常驻订阅机载采集链路主题 `config.GRID_PCD_SRC_TOPIC`（默认 `/grid_map/occupancy_inflate/web_processed`），解析 x/y/z 字段并**逐帧累积**成整幅已采点云（采集链路按增量发布，每帧通常只有几个到几百个新增点；按 `PCD_VOXEL_CELL=1.5m` 体素去重，超过 `PCD_MAX_POINTS=24 万点` 时自动放大体素）。小帧逐帧解析，单帧超过 2 万点时解析限频 2s。`MAP:START` 会清空累积缓存。主题名或类型与采集链路不一致时改 `config.py` 中的 `GRID_PCD_SRC_TOPIC` / `GRID_PCD_SRC_TYPE`。

订阅方式（同一节点内同一主题名只允许一种消息类型，按 `GRID_PCD_SRC_TYPE` 二选一）：

| 配置值 | 类型 | QoS | 用途 |
|---|---|---|---|
| `PointCloud2`（默认） | `sensor_msgs/PointCloud2` | BEST_EFFORT, d=2 | 常规连续/增量发布 |
| `PointCloud2`（默认） | `sensor_msgs/PointCloud2` | RELIABLE + TRANSIENT_LOCAL, d=1 | latched 发布端：只发一帧/启动前已发过时补收历史帧 |
| `PointCloud` | `sensor_msgs/PointCloud`（旧式） | BEST_EFFORT, d=2 | 发布端类型为旧版 PointCloud 时切换 |

> 曾同时创建 `PointCloud2` 与 `PointCloud` 两个订阅，rcl 会直接报 `create_subscription() called for existing topic name ... with incompatible type` 并让节点启动失败（服务 `/robot_app/command` 随之消失），因此必须二选一。

App 打开「已采点云」页签时发送 `CLOUD:GET`（客户端 3s 防抖）；服务端若尚未缓存会先等待最多 2s 首帧，仍无数据时返回 `success=false` 并附带可读原因（App 显示提示而非报错）。有数据时把缓存点云按 6.2 相同的分块协议发布到 `/robot_app/grid_pcd`（块间限速 0.05s，上一轮发布未结束时会拒绝重复请求）。

`CLOUD:GET` 失败时的诊断口径（`grid_pcd_cache.diagnose()`）：

| 现象 | 返回原因 | 排查方向 |
|---|---|---|
| 未发现发布者 | `未发现该主题的发布者…` | 采集链路未启动、主题名/命名空间不符，或 `ROS_DOMAIN_ID` / `RMW_IMPLEMENTATION` / `ROS_LOCALHOST_ONLY` 与采集节点不同；若有相似主题会在提示中列出 |
| 有发布者但无消息 | `已发现 N 个发布者但未收到消息…` | QoS 不兼容（DDS 实现不同）或采集链路当前未发布 |
| 消息全为空点 | `无有效点（原始 N 点…）` | 点的 x/y/z 全为 NaN/Inf，或 `data` 为空 |
| 类型不符 | `主题类型为 X，与订阅类型 … 不一致；请在 config.py 把 GRID_PCD_SRC_TYPE 改为 …` | 按提示切换 `GRID_PCD_SRC_TYPE`（`PointCloud2` / `PointCloud`）后重新构建并重启 |
| 已缓存但点极少 | `缓存 N 点` 且 N 很小 | 采集链路只在有新增点时发小帧；服务端已逐帧累积，若仍偏少说明采集端本身还没走到/没发布更多点 |

```json
// /robot_app/grid_pcd 分块协议（与 /robot_app/pcd_map 完全一致）
{"t": "meta", "n": 128000, "c": 26, "cp": 5000}
{"t": "c",    "i": 0,      "p": [x1, y1, z1, x2, y2, z2, ...]}
```

### 4.9 `WAYPT:*` 已标注航点管理

已标注航点按**当前默认点云文件的 MD5** 存储：`/home/cat/robot_app_data/<点云MD5>/<点云MD5>.json`（`{"map_md5":..., "waypoints":[{"x":12.3,"y":-4.0,"z":3.0,"ts":<毫秒时间戳>}, ...]}`）。切换默认地图（`MAP:SET:DEFAULT`）后航点列表随新地图 MD5 变化，App 需重新拉取。

| 指令 | 处理逻辑 |
|---|---|
| `WAYPT:PRESETS` | 返回航点列表 JSON 数组：前段为机载固定返航预设点（`config.RTL_PRESET_POINTS`，**带 `preset: true` 标记，App 端不可删除**），后段为已标注航点（按 `ts` 升序编号 A1..An）。`message` 即 JSON 字符串，如 `[{"name":"停机坪","x":0.0,"y":0.0,"z":1.0,"preset":true}, {"name":"A1","x":13.4,"y":-4.0,"z":3.0}]` |
| `WAYPT:ADD:<x>:<y>[:<z>]` | 追加航点（ENU 米，z 缺省 30.0）到当前点云对应航点文件；返回当前总数 |
| `WAYPT:DEL:<序号>` | 删除第 n 个已标注航点（按 `ts` 升序，与 App 显示的 A1..An 对应，序号从 1 起）；持久化回航点文件并返回剩余数量。预设返航点不可删 |

App 端交互（地图→已标注航点）：点击航点框弹出可滑动列表弹窗，每行右侧带「删除」按钮（预设返航点无删除按钮）；删除已标注航点发 `WAYPT:DEL:<序号>`，成功后重新拉取 `WAYPT:PRESETS` 并同步点云地图航点渲染；本地临时点（未持久化）仅本地移除。

## 5. 状态与事件协议（机载 → App，均经 rosbridge `publish` 下发）

### 5.1 `/robot_app/service_state`（服务运行状态）

格式：分号分隔的键值对，值 `0`=已停止、`1`=运行中、`2`=启动中、`3`=停止中；每 2s 发布一次。

```
cam_control=1;microxrce-agent=1;ego_planner=0;build_map_drone=0
```

服务单元：采集 `build_map_drone`、图传 `cam_control`、定位 `microxrce-agent`、导航 `ego_planner`（原 `task_dispatcher` 单元已移除）。

`ego_planner` 运行状态按实际就绪条件判定：systemd active + `/planning/bspline` 有发布者 + `/goal_pose_3d` 有订阅者 + 定位数据新鲜（导航 `/pcl_pose`，建图 `/lio/odom`）；未全部满足时即使 systemd active 也上报 `2`（启动中）。

App 逐单元回调 `onServiceState(unit, code)`，按 `1/2/3` 驱动导航运行 / 启动中 / 停止中状态及服务开关 UI。

### 5.2 `/robot_app/task_event`（任务状态事件，替代原 MQTT 任务回执）

发布端 QoS：RELIABLE + TRANSIENT_LOCAL（d=10）；App 订阅时显式携带同参数 `qos`，经 rosbridge 端 TRANSIENT_LOCAL 订阅承接缓存，App 断线重连后仍可收到最后一条事件（rosbridge 版本过旧时靠后续事件自然覆盖，任务进度可由 `MAP:STATUS`/重发指令兜底）。

JSON 结构：

```json
{"taskId": "task_1699999999", "event": "IN_PROGRESS", "progress": 40,
 "message": "已完成第2/5个航点", "ts": 1699999999123, "command": "", ...扩展字段}
```

| 字段 | 含义 |
|---|---|
| `taskId` | 任务 ID；即时飞控指令为 `flight_<秒级时间戳>` 或指令 actionId |
| `event` | 事件名，见下表 |
| `progress` | 0-100（巡航任务按已完成航点数折算） |
| `message` | 人类可读描述 |
| `ts` | 服务端毫秒时间戳 |
| `command` | 即时指令类型（HOVER/LAND/RTL/CONTINUE），任务事件为空 |
| `pointCount` | 建图 COMPLETED 时的发布点数 |
| `cloudPath` | 巡航 COMPLETED 时的点云归档路径（`/home/cat/robot_app_data/<md5>/pcd/{yyyy-MM}/{yyyy-MM-dd}/point_cloud_<时间戳>.pcd`） |
| `cloudError` | 巡航点云归档失败原因（任务仍为完成） |
| `abortedTaskId` / `pausedTaskId` | 即时指令受理时被中止/暂停的任务 |

事件枚举：

| event | 含义 |
|---|---|
| `STARTED` | 任务已开始（建图=等待起飞） |
| `ACCEPTED` | 即时飞控指令已受理 |
| `IN_PROGRESS` | 任务进行中（巡航=航点进度；建图=飞行采集中/点云处理中） |
| `HOVER_PAUSED` / `HOVERING` | 任务暂停悬停 / 无任务原地悬停 |
| `RESUMED` | 任务已续航 |
| `LANDED` | 已降落上锁 |
| `RTL_DONE` | 返航完成（已回原点降落上锁） |
| `GOAL_UNREACHABLE` | 航点不可达（`message=STALLED` 为停滞判定；含 `goal` 字段） |
| `COMPLETED` | 任务完成（巡航=航点全部完成并降落；建图=点云已发布并归档地图，归档失败时在 message 中说明） |
| `ABORTED` | 任务异常终止（含失败原因；返航受阻迫降也走此事件） |
| `CANCELED` | 任务被取消（即时指令接管 / App 停止 / ESTOP） |
| `REJECTED` | 指令被拒绝（已有任务在执行等） |

### 5.3 PX4 遥测（`/robot_app/telemetry`，机载聚合 @10Hz）

robot_app_service 订阅 PX4 uORB 话题后聚合为单条 JSON（App 不接触 px4_msgs 类型，与飞控消息版本解耦）。下发帧为 rosbridge `publish`，消息即 `{"data": "<遥测JSON>"}`：

```json
{"arming": 2, "nav": 14, "fs": false, "chg": false, "bat": 0.82,
 "lat": 24.612154, "lon": 118.035902, "x": 12.3, "y": -4.5, "z": -30.0,
 "vx": 1.2, "vy": -0.4, "hdg": 0.74, "pos_source": "pcl_pose"}
```

| 字段 | 含义 |
|---|---|
| `arming` / `nav` / `fs` | PX4 解锁状态 / 导航状态 / 失控保护标志 |
| `chg` / `bat` | 充电标志 / 电池电量（0~1，优先 `current_filtered_a`，NaN 回退 `current_a`） |
| `x/y/z` | 定位位置（米）。建图模式取 `/lio/odom`；导航模式优先新鲜 `/pcl_pose`，否则回退 `/lio/odom` 或 PX4 局部位置；`z` 为 NED 下高度取负前的原值 |
| `vx/vy` | 速度（米/秒） |
| `hdg` | 航向（弧度） |
| `lat/lon` | 全局经纬度（度） |
| `pos_source` | 当前位置来源：`pcl_pose` / `lio_odom` / `px4_local` / `none` |

App 端按 `pos_source` 区分导航与建图定位源：建图服务运行（code 1/2）时使用 `/lio/odom`，导航模式使用 3s 内新鲜的 `/pcl_pose`，未就绪时显示未定位，不再把 (0,0) 当作有效位置。

### 5.4 `/mission_event`（ego_planner 上报，仅机载内部观测）

robot_app_service 订阅 planner 的不可达上报：`{"event":"GOAL_UNREACHABLE","source":"planner","reason":"OBSTACLE|PLAN_FAILED|REPLAN_FAILED", ...}`，2s 去重后用于航点到达判定。App 保留订阅（兼容），业务上不再依赖。

## 6. 特殊协议

### 6.1 `/robot_app/pcl_pose`（SLAM 定位转发，单帧 JSON）

```json
{"x": 12.34, "y": 5.67, "z": 30.2, "yaw_deg": 42.5}
```

robot_app_service 从 `/pcl_pose`（PoseWithCovarianceStamped）取 `pose.position` 与姿态四元数，手工计算 yaw（不依赖 tf 库）。发布端 QoS：RELIABLE + TRANSIENT_LOCAL；App 订阅 qos 对应（见 2.2），经 rosbridge 端订阅承接缓存，断线重连后可收到最后一帧。服务端自身位置判定同样优先 `/pcl_pose`，未收到时回退 PX4 `vehicle_local_position`。

### 6.2 `/robot_app/pcd_map`（点云地图分块协议）

数据源：机载 `/home/cat/slam_data/3d_map/3dmap.pcd`（支持 ascii/binary 格式），建图任务完成后自动发布，加载时按 0.15m 体素降采样，上限 24 万点。

```json
{"t": "meta", "n": 230000, "c": 46, "cp": 5000}
{"t": "c",    "i": 0,     "p": [x1, y1, z1, x2, y2, z2, ...]}
```

| 字段 | 含义 |
|---|---|
| `t` | 帧类型：`meta` 元数据 / `c` 数据块 |
| `n` | 总点数 |
| `c` | 总块数 |
| `cp` | 每块点数（5000） |
| `i` | 数据块序号（0 起） |
| `p` | 平铺坐标数组 `[x,y,z, ...]`，长度 = cp×3（末块可少） |

发布端 QoS：RELIABLE + TRANSIENT_LOCAL，**depth=128 ≥ 总块数**；App 订阅 qos 携带同参数（depth=128），经 rosbridge 端订阅承接缓存，App 晚加入/断线重连后收到全部块。App 按块拼装（去重），全部到齐后回调 `onPcdMapLoaded(xyz, count)` 渲染（高度渐变 Blue→Green→Yellow→Red）。

**兜底**：若 rosbridge 版本不支持 `qos` 字段导致收不到缓存历史，App 在 WebSocket 连接建立 3s 内未收到 `meta` 时自动调用 `UAV:PCD_REFRESH` 请求机载重发（服务端 2s、客户端 10s 防抖）；打开点云图层时也会主动请求重发。

### 6.3 `/robot_app/grid_pcd`（已采点云分块协议）

数据源：机载采集链路 `/grid_map/occupancy_inflate/web_processed`（`sensor_msgs/PointCloud2`）的 xyz 字段（跳过 NaN/Inf 点），**逐帧累积**（采集链路按增量发布，只取最新一帧会只剩 1~2 点），体素去重后由 `CLOUD:GET` 按需发布（分块帧格式见 4.8，与 6.2 相同）。

发布端 QoS：RELIABLE + VOLATILE，depth=128 ≥ 总块数；App 订阅 qos 同参数（reliable/volatile/depth=128）。App 按块拼装（去重），全部到齐后回调 `onGridPcdLoaded(xyz, count)` 渲染到详情页「已采点云」视图（包围盒归一化 + 高度渐变 Blue→Green→Yellow→Red，点数超出 2 万时绘制抽稀）。接收过程中经 `onGridPcdProgress(received, total)` 在页签上显示进度。

## 7. 可靠性设计要点

- **连接管理**：OkHttp WebSocket，`pingInterval=5s` 保活并及时探测半开连接；断开后按 1s→5s 退避自动重连，重连成功后重新 advertise/subscribe；手动重连（点击状态芯片）立即重建。
- **在线判定**：`WebSocket onOpen` 即置在线；遥测超时 8s（连续两次判定）置离线，避免 WiFi 抖动反复跳变。
- **任务互斥与接管**：即时指令与巡航任务互斥；RTL/LAND 接管前先停目标点发布并 `/stop_planning` 交回控制权，等旧任务线程退出后再执行，避免双目标点竞争。
- **异常兜底**：robot_app_service 对指令解析异常全捕获（`except`），保证服务不中断；降落/返航落地确认超时（60s）后补发上锁命令。
- **失效降级**：航点停滞 10s 判不可达；同点重试 3 次跳过；连续 3 点不可达中止任务转返航；返航受阻迫降（NAV_LAND）+ 上锁兜底。
- **断线恢复**：`/robot_app/pcl_pose`、`/robot_app/pcd_map`、`/robot_app/task_event` 均为 TRANSIENT_LOCAL，由 rosbridge 端订阅承接缓存，App 重连后可恢复最后状态/全量点云/最后任务事件；点云另有 `UAV:PCD_REFRESH` 主动重发兜底。
- **命令超时**：服务调用超时 5s（App 侧，断链时未应答调用立即失败回调）、算法控制等待 2s（服务端）、`/map_save` 等待 60s。

## 8. 部署与配置

| 项 | 说明 |
|---|---|
| rosbridge 安装 | `sudo apt install ros-humble-rosbridge-suite`（`deploy_rk3588.sh` 已内置检测安装）；建议使用带 `qos` 支持的版本（rosbridge v2.1.0+） |
| 启动 | `ros2 launch robot_app_service robot_app_service.launch.py`（systemd `robot_app_service.service` 已覆盖）；launch 同时拉起 robot_app_service_node 与 rosbridge_websocket |
| 端口 | WebSocket 默认 `9090`（launch 参数 `bridge_port` 可改），监听 `0.0.0.0`；机载防火墙需放行 TCP 9090 |
| App 配置 | `RobotConfig.BRIDGE_HOST`（机载 IP，默认 192.168.144.200）、`BRIDGE_PORT=9090`；明文 `ws://` 已由 `usesCleartextTraffic`/`network_security_config` 放行 |
| 服务调用类型 | `/robot_app/command` 的 `type` 固定为 `robot_app_interfaces/RobotCommand`（机载侧需已构建该接口包） |
| 升级机载服务 | `cd robot_app_service/scripts && bash deploy_rk3588.sh`，脚本在 `colcon build` 后会自动 `systemctl restart robot_app_service`；若 App 提示「未知指令类型: CLOUDS」说明机载仍运行旧版进程，仅 build 不 restart 不会生效 |
| ROS_DOMAIN_ID | 仅机载内部节点需要一致；App 已不参与 DDS |

## 9. 关键源码索引

| 模块 | 文件 |
|---|---|
| App 端 rosbridge 客户端（WebSocket/advertise/subscribe/call_service/JSON 解析） | `robot_app/app/src/main/java/com/robotapp/uav/ros2/RosBridgeUavRos2Client.java` |
| App 端客户端工厂（真实/Mock 选择） | `robot_app/app/src/main/java/com/robotapp/uav/ros2/Ros2Manager.java` |
| App 端配置（BRIDGE_HOST/BRIDGE_PORT/话题名） | `robot_app/app/src/main/java/com/robotapp/uav/RobotConfig.java` |
| App 端监听接口（含 onTaskEvent） | `robot_app/app/src/main/java/com/robotapp/uav/ros2/UavRos2Client.java` |
| 机载主节点（命令接入/组装，本版未改） | `robot_app_service/src/robot_app_service/robot_app_service/robot_app_service_node.py` |
| 机载 launch（robot_app_service_node + rosbridge_websocket:9090） | `robot_app_service/src/robot_app_service/launch/robot_app_service.launch.py` |
| 机载部署脚本（含 rosbridge_suite 安装） | `robot_app_service/scripts/deploy_rk3588.sh` |
| 机载任务事件发布 | `robot_app_service/src/robot_app_service/robot_app_service/task_event.py` |
| 机载即时飞控指令（RTL/HOVER/LAND/CONTINUE） | `robot_app_service/src/robot_app_service/robot_app_service/instant_flight.py` |
| 机载巡航任务管理器 | `robot_app_service/src/robot_app_service/robot_app_service/cruise_manager.py` |
| 机载任务点云归档（`<PCD_ARCHIVE_DIR>/<md5>/pcd/{yyyy-MM}/{yyyy-MM-dd}`） | `robot_app_service/src/robot_app_service/robot_app_service/pcd_archive.py` |
| 机载采集数据目录查询（`CLOUDS:*`） | `robot_app_service/src/robot_app_service/robot_app_service/robot_app_service_node.py`（`_handle_clouds`） |
| 已采点云缓存与转发（`/grid_map/occupancy_inflate/web_processed`、`CLOUD:GET`） | `robot_app_service/src/robot_app_service/robot_app_service/grid_pcd_cache.py`（订阅/缓存/分块发布）+ `robot_app_service_node.py`（`_handle_cloud_get`） |
| 已采点云主题可见性诊断脚本 | `robot_app_service/scripts/diag_grid_pcd.sh` |
| 机载建图任务管理器 | `robot_app_service/src/robot_app_service/robot_app_service/mapping_manager.py` |
| 机载地图归档与栅格图生成（`map.json`、`MAP:*` 数据面） | `robot_app_service/src/robot_app_service/robot_app_service/map_manager.py` |
| 机载点云裁剪（投影滤波/包围盒/比例收缩裁剪，移植自 uav_service） | `robot_app_service/src/robot_app_service/robot_app_service/point_cloud_crop.py` |
| 机载遥测聚合（/robot_app/telemetry @10Hz） | `robot_app_service/src/robot_app_service/robot_app_service/px4_telemetry.py` |
| 机载航点执行器（到达/不可达判定） | `robot_app_service/src/robot_app_service/robot_app_service/goal_executor.py` |
| 机载点云/定位数据链路 | `robot_app_service/src/robot_app_service/robot_app_service/pcd_publisher.py` |
| 接口定义（RobotCommand.srv） | `robot_app_service/src/robot_app_interfaces/srv/RobotCommand.srv` |
| 旧 rcljava 依赖（已废弃，可删除） | `robot_app/app/libs/`（见 `app/libs/README.md`） |
