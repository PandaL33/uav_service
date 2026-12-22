# 空地联合智慧巡检 · MK15 遥控器端

思翼 MK15 遥控器（Android 9，5.5 英寸 1920×1080）上的无人机地面站 App。通过
**rosbridge_suite**（WebSocket JSON，`ws://机载RK3588:9090`）与机载
`robot_app_service`（机载任务服务，仓库 `robot_app_service/`）交互：

- 订阅机载聚合遥测：`/robot_app/telemetry`（10Hz JSON）、`/robot_app/pcl_pose`
- 播放 RTSP 视频：`rtsp://192.168.144.25:8554/main.264`（H.265，Media3 ExoPlayer）
- 通过 `/uav_command` 发送飞行指令，通过 `/robot_app/command` 服务控制系统服务与任务
- 任务管理、执行详情（地图 / 实时画面 / 点云 / 日志）、采集数据管理
- 订阅 `/robot_app/task_event` 接收机载任务状态（建图 / 巡航 / 返航 / 悬停 / 降落）

App 端使用 OkHttp WebSocket + rosbridge v2 协议 JSON（advertise/publish/subscribe/
call_service），**不再依赖 rcljava / ROS2 原生库 / 消息 jar**。通信协议详见
`docs/robot_app_uav_service_通信协议.md`。

界面按原型 `https://ynv69t.csb.app/` 实现，设计基准 960×540dp（MK15 density 320）。

## 目录结构

```
robot_app/
├── app/                              # Android App
│   ├── src/main/java/...             # UI、模型、rosbridge 客户端、Mock 客户端、RTSP
│   └── src/main/res/                 # 布局、颜色、图标
└── README.md
```

`RobotCommand.srv` 接口包已迁至 `robot_app_service/src/robot_app_interfaces`
（随机载服务一起在 RK3588 上 colcon 构建）。

## 一、构建 App

环境：Android Studio（AGP 8.5.2）、**JDK 17**、Android SDK 34。

1. 用 Android Studio 打开 `robot_app` 目录。
2. `File → Settings → Build, Execution, Deployment → Build Tools → Gradle`
   将 **Gradle JDK** 设为 JDK 17（Windows 默认安装位置 `C:\Program Files\Java\jdk-17`）。
   也可在 `gradle.properties` 中取消注释并修改：
   ```properties
   org.gradle.java.home=C:/Program Files/Java/jdk-17
   ```
3. 同步后直接运行/打包。Gradle 使用 `gradle/wrapper/gradle-wrapper.properties`
   中配置的国内镜像；如无法访问可改回 `https://services.gradle.org/distributions/gradle-8.7-bin.zip`。

### 演示模式

`RobotConfig.USE_MOCK_CLIENT = true` 时使用 `MockUavRos2Client`：
本地模拟遥测、服务状态与任务事件，用于验证全部界面交互（无需机载环境）。

### 接入真实机载链路

1. RK3588 侧部署 `robot_app_service`（含 rosbridge_server，见其 `deploy_rk3588.sh`），
   确认 `ros2 launch robot_app_service robot_app_service.launch.py` 已启动 WebSocket（9090）。
2. 修改 `RobotConfig.java` 中的 `BRIDGE_HOST`（机载 IP）、RTSP 地址、话题名、
   robot_app_service 单元名以匹配现场。
3. App 编译无需任何 ROS2 依赖（WebSocket 客户端位于
   `src/main/java/com/robotapp/uav/ros2/RosBridgeUavRos2Client.java`）。


## 二、RK3588 侧机载服务

机载端由 `robot_app_service`（仓库根目录 `robot_app_service/`）提供服务，运行在
RK3588 上，直接对接 PX4、ego_planner 与 build_map_drone，并响应 App 的
`/robot_app/command` 请求、发布 `/robot_app/service_state`（格式 `unit=1;unit=0`）
与 `/robot_app/task_event`（任务状态 JSON）。

`robot_app_service` 仓库本身即 colcon 工作区（`src/` 下含 `robot_app_service` 与
`robot_app_interfaces` 两个包），默认部署到机载 `~/robot_app_service`：

```bash
# 机载 RK3588（ROS2 Humble）
cd robot_app_service/scripts && bash deploy_rk3588.sh
```

脚本会 `colcon build` 并自动重启 systemd 服务（只 build 不重启时旧进程仍运行旧代码，
例如 App 会提示「未知指令类型: CLOUDS」）。

建议以 systemd 方式常驻（部署脚本已注册）；ROS_DOMAIN_ID 需与
uXRCE-DDS Agent 一致，并确保遥控器与 RK3588 网络互通。

### 控制指令协议

App 调用 `/robot_app/command`，`command` 字段：

| 指令 | 说明 |
| --- | --- |
| `UAV:TAKEOFF[:30]` | 起飞，可选高度 |
| `UAV:GOTO:x,y,z` | 指点飞行（PX4 局部坐标 + 高度） |
| `UAV:GPIO:1` | 机载 GPIO 控制 |
| `FLIGHT:rtl\|hover\|land\|continue` | 返航 / 悬停 / 降落 / 续航 |
| `TASK:EXEC:<json>` | 执行巡航任务（points 为 ENU 米坐标） |
| `TASK:STOP` | 停止巡航任务 |
| `MAP:START\|STOP\|STATUS` | 建图任务（手动飞模式） |
| `SERVICE:<unit>:start\|stop\|restart\|status` | systemd 单元控制 |
| `ALGO:<name>:start\|stop` | 转发 `/algo_control` |
| `MISSION:pause\|resume\|stop` | 悬停暂停 / 续航 / 停止任务 |
| `TASKS:SAVE:<json>` / `TASKS:LOAD` | 任务 JSON 持久化 |
| `POWER:on\|off` | 整栈启动 / 停止 |
| `MODE:manual\|auto` | 模式切换（转发 `/uav_command`） |
| `ESTOP` | 急停并终止任务 |

服务单元映射：采集 `build_map_drone`、图传 `cam_control`、定位 `microxrce-agent`、
导航 `ego_planner`。

### 故障排查：rosbridge 报 `Address already in use`

日志形如：

```
[rosbridge_websocket]: Unable to start server: [Errno 98] Address already in use Retrying in 2.0s.
```

含义是**端口 9090 已被另一个进程占用**，本实例始终没绑定成功（服务状态仍显示 running，
但 App 连不上）。常见原因是上一次 `ros2 launch` 残留、或手工在终端里起过一份
`ros2 launch robot_app_service ...` 与 systemd 实例并存。

```bash
# 查看占用者（PID / 进程名）
sudo ss -ltnp 'sport = :9090'
ps -ef | grep -E "rosbridge_websocket|robot_app_service.launch" | grep -v grep

# 一键修复（停服务 → 清残留 → 重启 → 校验端口）
cd ~/robot_app_service && bash scripts/fix_rosbridge_port.sh
```

`systemd/robot_app_service.service` 已加 `ExecStartPre` 自动释放 9090、`TimeoutStopSec=15`
确保停止时整棵 launch 进程树被回收；更新后需 `sudo systemctl daemon-reload`。

## 三、设备与注意事项

- 界面按 **960×540dp** 设计基准（MK15 density 320，1dp=2px）：`MainActivity.attachBaseContext` 将 `densityDpi` 固定为 320、`fontScale=1`，布局与字号数值即 960×540dp 画布坐标；新增/修改 UI 时直接按 960×540 画布标注。
- MK15 为横屏，Activity 已锁定 `landscape` 并沉浸式全屏、常亮。
- RTSP 失败时保留占位画面并每 5 秒自动重连；H.265 解码依赖设备硬解能力。
- rosbridge WebSocket 为明文（`ws://`），已开启 `usesCleartextTraffic` 与
  `network_security_config` 放行；`BRIDGE_HOST` 需为机载 RK3588 的 IP。
- 遥控器与 RK3588 需在同一网段（192.168.144.x）；App 无 DDS 参与，
  ROS_DOMAIN_ID 只影响机载侧节点互通。
- 历史说明：旧版按运行目标提供 emulator/device 两个变体以打包 rcljava 原生库；
  迁移到 rosbridge 后已移除变体，`app/libs`（历史 rcljava jar）与 `src/main/jniLibs`
  已彻底删除，App 依赖仅剩 okhttp 与 androidx。