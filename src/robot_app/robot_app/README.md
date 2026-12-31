# 空地联合智慧巡检 · MK15 遥控器端

思翼 MK15 遥控器（Android 9，5.5 英寸 1920×1080）上的无人机地面站 App。通过
**rosbridge_suite**（WebSocket JSON，`ws://机载RK3588:9090`）与机载
`robot_app` 提供 App 侧的机载任务服务（已合入 `task_dispatcher`，随 `task_dispatcher.service` 启动）交互：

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

`RobotCommand.srv` 接口包位于 `uav_service/src/robot_app/robot_app_interfaces`
（随 `task_dispatcher` 一起在 RK3588 上 colcon 构建）。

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

### 构建产物命名（重要）

仓库根目录的 `robot_app_sim_YYYYMMDD.apk` 仅为历史沿用文件名，**不是 Mock 仿真客户端**：
其中 `useMockClient=false`，`robot_config.json` 使用真实机载 rosbridge / RTSP 地址，
`classes.dex` 与同源码 debug 包一致，可直接安装到真机遥控器。后续统一改名之前，以本文说明为准。

### 演示模式

`RobotConfig.USE_MOCK_CLIENT = true` 时使用 `MockUavRos2Client`：
本地模拟遥测、服务状态与任务事件，用于验证全部界面交互（无需机载环境）。

### 接入真实机载链路

1. RK3588 侧部署 `uav_service`（含 rosbridge_server），确认 `task_dispatcher.service`
   已启动并拉起 rosbridge WebSocket（9090）。
2. 修改 `RobotConfig.java` 中的 `BRIDGE_HOST`（机载 IP）、RTSP 地址、话题名等以匹配现场。
3. App 编译无需任何 ROS2 依赖（WebSocket 客户端位于
   `src/main/java/com/robotapp/uav/ros2/RosBridgeUavRos2Client.java`）。


## 二、RK3588 侧机载服务

机载端由 `task_dispatcher` 内的 App 节点（源码 `task_dispatcher/task_dispatcher/robot_app/`）
提供服务，运行在 RK3588 上，直接对接 PX4、ego_planner 与 build_map_drone，并响应 App 的
`/robot_app/command` 请求、发布 `/robot_app/service_state`（格式 `unit=0|1|2|3`，分别表示
已停止 / 运行中 / 启动中 / 停止中）与 `/robot_app/task_event`（任务状态 JSON）。

导航 `ego_planner` 的运行状态以实际就绪条件判定：systemd active + `/planning/bspline` 有发布者
+ `/goal_pose_3d` 有订阅者 + 定位数据新鲜（导航读 `/pcl_pose`，建图读 `/lio/odom`）；未全部满足时
状态码上报 `2`（启动中），App 按 `1/2/3` 显示运行中 / 启动中 / 停止中。

旧独立包 `robot_app_service` 已清理删除，不再是单独 colcon 包或 systemd 服务；接口包
`robot_app_interfaces` 保留在 `uav_service/src/robot_app/robot_app_interfaces`。部署与构建
使用仓库根目录 `scripts/deploy_services.sh`（可按需加 `--build-uav` 重新编译
`task_dispatcher ... robot_app_interfaces` 并重启 `task_dispatcher.service`）。

App 启动任务独立于平台：`TASK:EXEC:<json>` 仅经机载 `task_dispatcher` 执行，不依赖平台通道；
任务完成后仅由 `PcdArchiver` 本地归档到机载 `data/pcd`，不上传平台。采集数据页仅用于浏览、
预览、删除这些机载本地归档点云（状态显示“本地归档”）。

安全操作约束：

- 巡航任务仅在**地面加锁（disarm）**时调用 `/map_save` 归档点云并退出 `ego_planner`；
  空中终止/换任务保持导航运行、不保存点云（保存会清空 Super-LIO 实时配准地图并使定位失效）。
- 建图任务空中请求保存时，先保持采集，等待落地加锁后再保存地图并停止服务。
- 巡航与建图任务互斥：建图运行中拒绝 `TASK:EXEC`，巡航运行中拒绝 `MAP:START`。
- `ego_planner` 与 `build_map_drone` 仅允许在地面加锁状态启停；空中禁止关闭或重启。

建议以 systemd 方式常驻（`task_dispatcher.service`）；ROS_DOMAIN_ID 需与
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
| `AVOID:GET` / `AVOID:SET:<米>` | 读取/设置 PX4 原生避障距离 `CP_DIST`（0~5m，App 0.25m 步进；0=关闭写入 `-1`；GET 经 USB MAVLink 读取，`<0` 折算显示为 0，读取失败返回 `source=px4_unavailable`，不再伪造 1m；SET 回读确认后兼容更新 `avoidance.json`） |
| `ESTOP` | 急停并终止任务 |

服务单元映射：采集 `build_map_drone`、图传 `cam_control`、定位 `microxrce-agent`、
导航 `ego_planner`。

避障参数读写依赖 `rkdrone_launch/scripts/px4_param_set.py`（经 USB MAVLink `/dev/ttyACM0` 操作
`CP_DIST`）；机载需存在 `/home/cat/git/xtd2_ws/rkdrone_launch` 路径（若仓库位于
`XTDrone2_ego_planner/rkdrone_launch`，需为其建立软链）。

### 故障排查：rosbridge 报 `Address already in use`

日志形如：

```
[rosbridge_websocket]: Unable to start server: [Errno 98] Address already in use Retrying in 2.0s.
```

含义是**端口 9090 已被另一个进程占用**，本实例始终没绑定成功（服务状态仍显示 running，
但 App 连不上）。常见原因是上一次进程残留、或手工在终端里另起了一份 rosbridge 与
`task_dispatcher.service` 并存。

```bash
# 查看占用者（PID / 进程名）
sudo ss -ltnp 'sport = :9090'
ps -ef | grep -E "rosbridge_websocket|task_dispatcher" | grep -v grep

# 清理残留后重启服务
sudo fuser -k 9090/tcp 2>/dev/null || true
sudo pkill -f rosbridge_websocket 2>/dev/null || true
sudo systemctl restart task_dispatcher.service
```

`task_dispatcher.service` 已加 `ExecStartPre` 自动释放 9090、`TimeoutStopSec=15`
确保停止时整棵进程树被回收；更新后需 `sudo systemctl daemon-reload`。

## 三、设备与注意事项

- 界面按 **960×540dp** 设计基准（MK15 density 320，1dp=2px）：`MainActivity.attachBaseContext` 将 `densityDpi` 固定为 320、`fontScale=1`，布局与字号数值即 960×540dp 画布坐标；新增/修改 UI 时直接按 960×540 画布标注。
- MK15 为横屏，Activity 已锁定 `landscape` 并沉浸式全屏、常亮。
- RTSP 视频基于 Media3 ExoPlayer + LIVE555，强制 RTP over TCP，显式优先高通硬件 HEVC 解码器
  `OMX.qcom.video.decoder.hevc`；低延迟、看门狗与重连机制见下方「四、视频播放与低延迟参数」。
- rosbridge WebSocket 为明文（`ws://`），已开启 `usesCleartextTraffic` 与
  `network_security_config` 放行；`BRIDGE_HOST` 需为机载 RK3588 的 IP。
- 遥控器与 RK3588 需在同一网段（192.168.144.x）；App 无 DDS 参与，
  ROS_DOMAIN_ID 只影响机载侧节点互通。
- 历史说明：旧版按运行目标提供 emulator/device 两个变体以打包 rcljava 原生库；
  迁移到 rosbridge 后已移除变体，`app/libs`（历史 rcljava jar）与 `src/main/jniLibs`
  已彻底删除，App 依赖仅剩 okhttp 与 androidx。

## 四、视频播放与低延迟参数

实现位于 `app/src/main/java/com/robotapp/uav/video/RtspPlayer.java`，参数在
`RobotConfig.java` 与 `app/src/main/assets/robot_config.json`（同名配置以 json 为准）。

### 播放链路

1. 使用 **Media3 ExoPlayer** 拉取 `rtsp://192.168.144.25:8554/main.264`（HEVC 720p30，LIVE555）。
2. 通过 `DefaultRenderersFactory` + 自定义 `MediaCodecSelector` 显式优先
   `OMX.qcom.video.decoder.hevc`，开启软件解码兜底；日志 `解码器: ...` 可确认实际命中。
3. `RtspMediaSource.Factory` 开启 `setForceUseRtpTcp(true)`（`RTSP_FORCE_TCP`）避免 UDP 丢包花屏。
4. 启动缓冲：`DefaultLoadControl`，当前默认
   `bufferMinMs=60 / bufferMaxMs=2000 / bufferPlaybackMs=30 / bufferRebufferMs=60`。
5. 起播收到 `STATE_READY` 后执行一次 `shiftSampleTimestampsToFirst()`：反射读取 LIVE555
   `SampleQueue`，把已缓冲样本的 `timesUs`、`largestQueuedTimestampUs`、`sampleOffsetUs`
   整体减去首帧 PTS，消除 RTSP 握手/等关键帧造成的时间轴空洞（实测约 1 秒）。
6. 运行中 `latencyController` 每 `RTSP_LATENCY_CHECK_MS=33ms` 用
   `getBufferedPosition() - getCurrentPosition()` 作为积压 `lag`：
   - 仅当 `lag > RTSP_CATCHUP_TARGET_MS + 50`（80+50=130ms）且距上次追赶超过
     `RTSP_CATCHUP_INTERVAL_MS=1000ms` 时，调用 `shiftSamplesBy()` 前移样本时间戳；
   - 每次最多前移 `RTSP_CATCHUP_MAX_SHIFT_MS=100ms`，目标水位 `RTSP_CATCHUP_TARGET_MS=80ms`；
   - 不变速、不 seek、不 flush 解码器（该设备 MediaCodec 被 seek flush 后可能无输出，
     非 1x 倍速会闪屏，故均禁用）。
7. UI 不因缓冲/追帧隐藏 `PlayerView`，`videoPlaceholder` 始终 `GONE`，并设置
   `setKeepContentOnPlayerReset(true)`，避免露出背景底图造成闪烁。

### 看门狗与重连

- **缓冲看门狗**：`STATE_BUFFERING` 持续 8 秒触发 `resyncToLive()`（重建 RTSP 会话）；
  10 秒限频，避免高频重连把摄像头 LIVE555 服务打挂。
- **无帧看门狗**：帧回调记录 `lastFrameRenderMs`，每 1 秒检查；`STATE_READY` 且播放中
  超过 4 秒无新帧时，限频 10 秒后重连。
- **错误重连**：`onPlayerError` 后按指数退避（初始 2 秒，翻倍，上限 30 秒）重连，
  成功进入 `STATE_READY` 后重置退避。
- **摄像头 RTSP 服务保护**：LIVE555 被高频重连/异常会话打挂时 `8554` 会 `Connection refused`，
  需物理重启摄像头；排查可在遥控器 adb 内确认：
  ```bash
  ping -c 2 192.168.144.25
  toybox nc -w 3 192.168.144.25 8554 < /dev/null && echo PORT_OPEN || echo PORT_CLOSED
  ```

### 调试日志

```bash
adb connect 10.0.4.80:5555
adb -s 10.0.4.80:5555 logcat -c
adb -s 10.0.4.80:5555 shell am force-stop com.robotapp.uav
adb -s 10.0.4.80:5555 shell am start -n com.robotapp.uav/.MainActivity
adb -s 10.0.4.80:5555 logcat -d -s RtspPlayer
```

关键日志：`解码器`（是否硬件 HEVC）、`视频状态: lag=...`（积压）、`低频追赶`（追帧）、
`帧回调: late/drift/pts`、`播放状态`、`缓冲超时，重连 RTSP 恢复`、`无帧超时(...ms)，重连 RTSP 恢复`。

### 已知限制

- 延迟目标约 80~150ms；目标压到 1 帧（33ms）会因摄像头源约 50ms 的发送抖动导致频繁
  `STATE_BUFFERING`，实际不可达。
- 运行中追帧依赖反射修改 `SampleQueue` 时间戳，已通过“每秒最多 1 次、每次最多 100ms”限频限幅降低风险。
- 若后续需要接近 QGC 的 ~1 帧延迟与更高稳定性，建议改为自研 RTSP/RTP + MediaCodec 直解丢帧，
  或采用与 QGC 类似的 GStreamer 管线。