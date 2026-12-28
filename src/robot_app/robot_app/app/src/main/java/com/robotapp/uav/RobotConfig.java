package com.robotapp.uav;

import android.content.Context;
import android.util.Log;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;

/**
 * 全局配置：ROS2 话题/服务、RTSP 地址、robot_app_service 系统服务映射。
 * 现场部署参数从 assets/robot_config.json 读取，编译前修改该 JSON 即可，无需改 Java 代码。
 */
public final class RobotConfig {

    private static final String TAG = "RobotConfig";
    private static final String CONFIG_ASSET = "robot_config.json";

    private static boolean loaded = false;

    private RobotConfig() {
    }

    /* ---------------- ROS2（固定协议常量，不随部署变化） ---------------- */
    public static final String NODE_NAME = "robot_app_rc";

    /** PX4 机载 RK3588 上的 uXRCE-DDS 主题（uav_service 使用相同命名） */
    public static final String TOPIC_VEHICLE_STATUS = "/fmu/out/vehicle_status";
    public static final String TOPIC_BATTERY_STATUS = "/fmu/out/battery_status";
    public static final String TOPIC_VEHICLE_GLOBAL_POSITION = "/fmu/out/vehicle_global_position";
    public static final String TOPIC_VEHICLE_LOCAL_POSITION = "/fmu/out/vehicle_local_position";
    public static final String TOPIC_VEHICLE_ATTITUDE = "/fmu/out/vehicle_attitude";
    public static final String TOPIC_FAILSAFE_FLAGS = "/fmu/out/failsafe_flags";

    /** uav_service 的字符串指令话题（TAKEOFF / LAND / GOTO:x,y,z / OFFBOARD / GPIO:1） */
    public static final String TOPIC_UAV_COMMAND = "/uav_command";
    /** 任务事件（JSON 字符串） */
    public static final String TOPIC_MISSION_EVENT = "/mission_event";
    /** 新机载服务 robot_app_service 的任务状态上报话题（JSON：taskId/event/progress/message 等） */
    public static final String TOPIC_TASK_EVENT = "/robot_app/task_event";
    /** 规划器 B 样条轨迹采样点 JSON（后端从 /planning/bspline 转发） */
    public static final String TOPIC_PLAN_PATH = "/robot_app/plan_path";

    /** 机载服务 robot_app_service 提供的控制服务（srv: robot_app_interfaces/srv/RobotCommand） */
    public static final String SERVICE_ROBOT_COMMAND = "/robot_app/command";
    /** robot_app_service 周期发布的服务运行状态，格式 "unit=1;unit=0" */
    public static final String TOPIC_SERVICE_STATE = "/robot_app/service_state";
    /** 由 robot_app_service 从 /pcl_pose 转发的定位数据（JSON String: x/y/z/yaw_deg） */
    public static final String TOPIC_PCL_POSE = "/robot_app/pcl_pose";
    /** 由 robot_app_service 解析机载 3dmap.pcd 后分块发布的点云数据 */
    public static final String TOPIC_PCD_MAP = "/robot_app/pcd_map";
    /** 由 robot_app_service 缓存并按需分块发布的已采点云（兼容旧链路） */
    public static final String TOPIC_GRID_PCD = "/robot_app/grid_pcd";
    /** 机载实时点云增量流（App 直接订阅 sensor_msgs/PointCloud2，本地体素累积） */
    public static final String TOPIC_RAW_CLOUD = "/lio/cloud_world/web_processed";
    /** Super-LIO 里程计（nav_msgs/Odometry，与实时点云同 world 帧；建图模式无 /pcl_pose 时作位姿兜底） */
    public static final String TOPIC_LIO_ODOM = "/lio/odom";
    /** Super-LIO 定位健康状态（std_msgs/String：DRIFT 漂移 / GPS 依靠 GPS 恢复定位 / OK 正常） */
    public static final String TOPIC_LIO_STATUS = "/lio/localization_status";
    /** 点云详情：归档点云文件 1.5m 降采样分块下发主题（CLOUD:FILE:GET 按需请求） */
    public static final String TOPIC_CLOUD_FILE = "/robot_app/cloud_file";
    /** 地图栅格图按需下发主题（MAP:IMG:<md5> 触发，base64 单帧 JSON） */
    public static final String TOPIC_MAP_IMG = "/robot_app/map_img";

    /* ---------------- robot_app_service systemd 服务 ---------------- */
    public static final String UNIT_COLLECT = "build_map_drone";   // 采集服务：点云采集与落盘
    public static final String UNIT_VIDEO = "cam_control";         // 图传服务：实时画面推流
    public static final String UNIT_LOCATE = "microxrce-agent";    // 定位服务：实时位置与航向

    /** 机载聚合遥测 JSON（robot_app_service @10Hz，App 与 PX4 消息版本解耦） */
    public static final String TOPIC_TELEMETRY = "/robot_app/telemetry";

    /* ---------------- 以下为部署参数，默认值可被 assets/robot_config.json 覆盖 ---------------- */
    /* ---------------- RTSP ---------------- */
    public static String RTSP_URL = "rtsp://192.168.144.25:8554/main.264";
    public static String RTSP_CODEC = "h265";
    public static int RTSP_RETRY_MS = 5000;
    /** true 使用 RTP over TCP；UDP 在遥控器上会丢包花屏，必须用 TCP */
    public static boolean RTSP_FORCE_TCP = true;
    public static int RTSP_TIMEOUT_MS = 5000;
    /**
     * 低延迟缓冲参数（毫秒）。
     * min 只需保证起播；max 必须足够大，让 ExoPlayer 持续读 socket，
     * 否则加载被暂停后 TCP 接收缓冲会堆积出数秒延迟。
     */
    public static int RTSP_BUFFER_MIN_MS = 60;
    public static int RTSP_BUFFER_MAX_MS = 2000;
    public static int RTSP_BUFFER_PLAYBACK_MS = 30;
    public static int RTSP_BUFFER_REBUFFER_MS = 60;
    /** 延迟看门狗检查周期（毫秒） */
    public static int RTSP_LATENCY_CHECK_MS = 33;
    /** 低频追帧参数：每秒最多一次，每次最多前移 100ms */
    public static int RTSP_CATCHUP_INTERVAL_MS = 1000;
    public static int RTSP_CATCHUP_TARGET_MS = 80;
    public static int RTSP_CATCHUP_MAX_SHIFT_MS = 100;

    /** 目标缓冲（毫秒）：低于此值恢复正常 1x 速度 */
    public static int RTSP_LATENCY_TARGET_MS = 100;
    /** 超过此缓冲（毫秒）才开始柔和加速追帧，留死区避免速度频繁切换导致闪烁 */
    public static int RTSP_LATENCY_HIGH_MS = 250;
    /** 追帧最大倍速（仅隐藏画面追帧时使用，硬件解码器非 1x 播放会闪屏） */
    public static float RTSP_MAX_CATCHUP_SPEED = 2.0f;
    /** 缓冲超过此值（毫秒）进入隐藏加速追帧（兜底，正常由关键帧跳转控制） */
    public static int RTSP_CATCHUP_START_MS = 800;
    /** 缓冲降到此值（毫秒）以下结束追帧、恢复正常 1x 显示 */
    public static int RTSP_CATCHUP_STOP_MS = 80;
    /** 是否启用缓冲内关键帧跳转：跳到已缓冲的最新关键帧，丢帧追到直播边缘，不变速不闪屏 */
    public static boolean RTSP_KEYFRAME_JUMP_ENABLED = true;
    /** 摄像头 GOP 时长（毫秒），用于估算缓冲内关键帧位置 */
    public static int RTSP_GOP_MS = 2000;
    /** 关键帧跳转安全余量（毫秒），目标位置取关键帧前一点，确保落在缓冲内的关键帧上 */
    public static int RTSP_KEYFRAME_MARGIN_MS = 80;
    /** 缓冲超过此值（毫秒）且持续一段时间后，重连 RTSP 跳回直播（seek 在 LIVE555 上会卡死） */
    public static int RTSP_LATENCY_JUMP_MS = 2500;
    /** 触发重连跳回直播前需持续超阈值的时长（毫秒） */
    public static int RTSP_LATENCY_JUMP_HOLD_MS = 1500;

    /* ---------------- rosbridge（WebSocket） ---------------- */
    /** 机载 RK3588 的 IP：rosbridge_server 所在主机（WebSocket 明文传输，需互通） */
    public static String BRIDGE_HOST = "192.168.144.200";
    /** rosbridge_server 的 WebSocket 端口（默认 9090） */
    public static int BRIDGE_PORT = 9090;
    /** WebSocket 连接地址：ws://<BRIDGE_HOST>:<BRIDGE_PORT> */
    public static String WS_URL = "ws://" + BRIDGE_HOST + ":" + BRIDGE_PORT;
    /** 置为 true 时使用 MockUavRos2Client 演示（无 rosbridge 服务器也可走通界面） */
    public static boolean USE_MOCK_CLIENT = false;

    /* ---------------- 控制参数 ---------------- */
    public static float TAKEOFF_HEIGHT_M = 30.0f;
    /** 现场建任务新航点默认高度（米） */
    public static float DEFAULT_TASK_HEIGHT_M = 3.0f;
    /** 指点飞行高度范围（米），与原型一致 */
    public static int NAV_HEIGHT_MIN = 0;
    public static int NAV_HEIGHT_MAX = 200;

    /** 将 PX4 局部坐标 (x, y) 映射到地图 0~1 显示范围（±80m） */
    public static float MAP_RANGE_M = 80.0f;

    /* ---------------- 天地图卫星影像 ---------------- */
    /** 天地图浏览器端 tk 授权码 */
    public static String TIANDITU_TK = "4a98f44dcaf723cdccddb78f7c912aa3";
    /** 园区中心坐标（WGS84）：东经 118.035902，北纬 24.612154 */
    public static double MAP_ORIGIN_LON = 118.035902;
    public static double MAP_ORIGIN_LAT = 24.612154;

    /** 在 Application/Activity 启动时调用一次，从 assets/robot_config.json 加载部署参数 */
    public static synchronized void init(Context context) {
        if (loaded || context == null) return;
        loaded = true;
        try (InputStream is = context.getAssets().open(CONFIG_ASSET)) {
            ByteArrayOutputStream bos = new ByteArrayOutputStream();
            byte[] buf = new byte[1024];
            int n;
            while ((n = is.read(buf)) > 0) bos.write(buf, 0, n);
            applyJson(new JSONObject(new String(bos.toByteArray(), StandardCharsets.UTF_8)));
            Log.i(TAG, "已加载 " + CONFIG_ASSET + ": " + WS_URL + " / " + RTSP_URL);
        } catch (Throwable t) {
            Log.w(TAG, "加载 " + CONFIG_ASSET + " 失败，使用内置默认值", t);
        }
    }

    private static void applyJson(JSONObject root) {
        JSONObject bridge = root.optJSONObject("rosbridge");
        if (bridge != null) {
            BRIDGE_HOST = bridge.optString("host", BRIDGE_HOST);
            BRIDGE_PORT = bridge.optInt("port", BRIDGE_PORT);
        }
        WS_URL = "ws://" + BRIDGE_HOST + ":" + BRIDGE_PORT;
        USE_MOCK_CLIENT = root.optBoolean("useMockClient", USE_MOCK_CLIENT);

        JSONObject video = root.optJSONObject("video");
        if (video != null) {
            RTSP_URL = video.optString("rtspUrl", RTSP_URL);
            RTSP_CODEC = video.optString("codec", RTSP_CODEC);
            RTSP_FORCE_TCP = video.optBoolean("forceTcp", RTSP_FORCE_TCP);
            RTSP_TIMEOUT_MS = video.optInt("timeoutMs", RTSP_TIMEOUT_MS);
            RTSP_RETRY_MS = video.optInt("retryMs", RTSP_RETRY_MS);
            RTSP_BUFFER_MIN_MS = video.optInt("bufferMinMs", RTSP_BUFFER_MIN_MS);
            RTSP_BUFFER_MAX_MS = video.optInt("bufferMaxMs", RTSP_BUFFER_MAX_MS);
            RTSP_BUFFER_PLAYBACK_MS = video.optInt("bufferPlaybackMs", RTSP_BUFFER_PLAYBACK_MS);
            RTSP_BUFFER_REBUFFER_MS = video.optInt("bufferRebufferMs", RTSP_BUFFER_REBUFFER_MS);
            RTSP_LATENCY_CHECK_MS = video.optInt("latencyCheckMs", RTSP_LATENCY_CHECK_MS);
            RTSP_LATENCY_TARGET_MS = video.optInt("latencyTargetMs", RTSP_LATENCY_TARGET_MS);
            RTSP_LATENCY_HIGH_MS = video.optInt("latencyHighMs", RTSP_LATENCY_HIGH_MS);
            RTSP_MAX_CATCHUP_SPEED = (float) video.optDouble("maxCatchUpSpeed", RTSP_MAX_CATCHUP_SPEED);
            RTSP_CATCHUP_START_MS = video.optInt("catchupStartMs", RTSP_CATCHUP_START_MS);
            RTSP_CATCHUP_STOP_MS = video.optInt("catchupStopMs", RTSP_CATCHUP_STOP_MS);
            RTSP_KEYFRAME_JUMP_ENABLED = video.optBoolean("keyframeJumpEnabled", RTSP_KEYFRAME_JUMP_ENABLED);
            RTSP_GOP_MS = video.optInt("gopMs", RTSP_GOP_MS);
            RTSP_KEYFRAME_MARGIN_MS = video.optInt("keyframeMarginMs", RTSP_KEYFRAME_MARGIN_MS);
            RTSP_LATENCY_JUMP_MS = video.optInt("latencyJumpMs", RTSP_LATENCY_JUMP_MS);
            RTSP_LATENCY_JUMP_HOLD_MS = video.optInt("latencyJumpHoldMs", RTSP_LATENCY_JUMP_HOLD_MS);
        }

        JSONObject control = root.optJSONObject("control");
        if (control != null) {
            TAKEOFF_HEIGHT_M = (float) control.optDouble("takeoffHeightM", TAKEOFF_HEIGHT_M);
            DEFAULT_TASK_HEIGHT_M = (float) control.optDouble("defaultTaskHeightM", DEFAULT_TASK_HEIGHT_M);
            NAV_HEIGHT_MIN = control.optInt("navHeightMin", NAV_HEIGHT_MIN);
            NAV_HEIGHT_MAX = control.optInt("navHeightMax", NAV_HEIGHT_MAX);
        }

        JSONObject map = root.optJSONObject("map");
        if (map != null) {
            MAP_RANGE_M = (float) map.optDouble("rangeM", MAP_RANGE_M);
            MAP_ORIGIN_LON = map.optDouble("originLon", MAP_ORIGIN_LON);
            MAP_ORIGIN_LAT = map.optDouble("originLat", MAP_ORIGIN_LAT);
            TIANDITU_TK = map.optString("tiandituTk", TIANDITU_TK);
        }
    }
}
