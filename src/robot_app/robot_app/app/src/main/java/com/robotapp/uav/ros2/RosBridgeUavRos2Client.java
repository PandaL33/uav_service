package com.robotapp.uav.ros2;

import android.os.Handler;
import android.os.Looper;
import android.util.Log;

import com.robotapp.uav.RobotConfig;
import com.robotapp.uav.model.Telemetry;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

import okhttp3.OkHttpClient;
import okhttp3.Request;
import okhttp3.Response;
import okhttp3.WebSocket;
import okhttp3.WebSocketListener;

/**
 * 基于 rosbridge_suite（rosbridge_server）的客户端。
 *
 * <p>App 通过 WebSocket（默认 ws://机载IP:9090）以 rosbridge v2 协议 JSON 收发 ROS 消息：
 * advertise/publish 发布、subscribe 订阅、call_service 服务调用。不依赖 rcljava/DDS，
 * 也不再需要原生库与消息 jar。协议细节见 docs/robot_app_uav_service_通信协议.md。</p>
 */
public class RosBridgeUavRos2Client implements UavRos2Client {

    private static final String TAG = "RosBridgeUav";

    private static final long TELEMETRY_TIMEOUT_MS = 8000;
    /** 主题日志按主题限流，点云分块可达数十条/秒，避免刷屏 */
    private static final long TOPIC_LOG_INTERVAL_MS = 1000;
    /** /robot_app/command 服务调用超时 */
    private static final long SERVICE_TIMEOUT_MS = 5000;
    /** SERVICE 启停：systemctl stop 需等待 ExecStop + 雷达待机 ExecStopPost，放宽超时 */
    private static final long SERVICE_CONTROL_TIMEOUT_MS = 40000;
    /** WebSocket 重连退避：1s 起步，最大 5s */
    private static final long RECONNECT_MIN_MS = 1000;
    private static final long RECONNECT_MAX_MS = 5000;
    /** 连接建立后等待点云 meta 的宽限期，超时未收到则请求机载重发 */
    private static final long PCD_REFRESH_GRACE_MS = 3000;

    private final Handler main = new Handler(Looper.getMainLooper());
    private final Telemetry telemetry = new Telemetry();

    private volatile Listener listener;
    private volatile boolean running;
    private volatile boolean online;
    private volatile long lastTelemetryMs;

    private OkHttpClient httpClient;
    private volatile WebSocket ws;
    private volatile int reconnectAttempt;
    private Runnable pendingReconnect;

    /** pcd chunk JSON parse executor: keep heavy parsing off the WS receive thread */
    private ExecutorService pcdExecutor;
    /** lock guarding pcd assembly state (parsed on pcdExecutor thread) */
    private final Object pcdLock = new Object();

    private final Map<String, CommandCallback> pendingCalls = new ConcurrentHashMap<>();
    /** call_service 请求 id -> 超时任务（应答到达时移除） */
    private final Map<String, Runnable> pendingTimeouts = new ConcurrentHashMap<>();
    private int callSeq;
    /** requestPcdRefresh 客户端防抖 */
    private volatile long lastPcdRefreshMs;
    /** 上次「遥测持续超时主动重连」时间，15s 防抖（仅 watchdog 线程访问） */
    private long lastTimeoutForceMs;

    /** 当前连接周期内是否已收到点云 meta（用于免刷新兜底判断） */
    private volatile boolean pcdMetaSeen;

    /** 记录各主题上次打印时间，仅在 WS 接收线程访问 */
    private final Map<String, Long> lastTopicLogMs = new ConcurrentHashMap<>();

    // 从机载聚合 JSON 解析的中间量
    private volatile double latitude;
    private volatile double longitude;
    private volatile float localX;
    private volatile float localY;
    private volatile float localZ;
    private volatile float vx;
    private volatile float vy;
    private volatile float headingRad;
    private volatile float qw = 1f;
    private volatile float qx;
    private volatile float qy;
    private volatile float qz;
    private volatile float batteryRemaining = 1f;
    private volatile int armingState = 1;
    private volatile int navState;
    private volatile boolean failsafe;

    // /robot_app/pcl_pose 定位数据，NaN 表示尚未收到
    private volatile float pclX = Float.NaN;
    private volatile float pclY = Float.NaN;
    private volatile float pclZ = Float.NaN;
    private volatile long pclLastMs;
    // 服务状态：建图服务运行/启动中时定位源直接用 /lio/odom，不用残留 /pcl_pose
    private volatile int buildMapServiceCode;
    private volatile int egoServiceCode;
    // /lio/odom 兜底位姿（与实时点云同 world 帧，建图模式没有 /pcl_pose 时使用）
    private volatile float lioX = Float.NaN;
    private volatile float lioY = Float.NaN;
    private volatile float lioZ = Float.NaN;
    private volatile float lioYawDeg = Float.NaN;
    private volatile long lioLastMs;

    // /robot_app/pcd_map 点云拼装状态
    private float[] pcdBuf;
    private int pcdTotal, pcdChunkPts, pcdChunks, pcdReceived;
    private boolean[] pcdDone;

    // /robot_app/grid_pcd 已采点云拼装状态（旧链路兼容，CLOUD:GET 按需请求）
    private float[] gridBuf;
    private int gridTotal, gridChunkPts, gridChunks, gridReceived;
    private boolean[] gridDone;
    /** lock guarding grid pcd assembly state (parsed on pcdExecutor thread) */
    private final Object gridLock = new Object();

    // /lio/cloud_world/web_processed 实时点云：App 直订并本地按体素去重累积（增量流，每体素只发一次）
    private static final float RAW_VOXEL_CELL = 0.10f;
    private static final int RAW_MAX_POINTS = 240000;
    private static final long RAW_NOTIFY_INTERVAL_MS = 250;
    private final Object rawLock = new Object();
    private float[] rawAccum = new float[3 * 4096];
    private int rawAccumCount;
    private final HashSet<Long> rawVoxels = new HashSet<>();
    private boolean rawNotifyScheduled;
    private long lastRawNotifyMs;
    private final Runnable rawNotifyTask = new Runnable() {
        @Override
        public void run() {
            long now = System.currentTimeMillis();
            long wait = RAW_NOTIFY_INTERVAL_MS - (now - lastRawNotifyMs);
            if (lastRawNotifyMs > 0 && wait > 0) {
                main.postDelayed(this, wait);
                return;
            }
            lastRawNotifyMs = now;
            float[] copy;
            int count;
            synchronized (rawLock) {
                rawNotifyScheduled = false;
                count = rawAccumCount;
                copy = Arrays.copyOf(rawAccum, count * 3);
            }
            Listener l = listener;
            if (l != null) l.onGridPcdLoaded(copy, count);
        }
    };

    // /robot_app/cloud_file 点云详情文件拼装状态（协议与 grid_pcd 一致，CLOUD:FILE:GET 按需请求）
    private float[] cloudFileBuf;
    private int cloudFileTotal, cloudFileChunkPts, cloudFileChunks, cloudFileReceived;
    private boolean[] cloudFileDone;
    /** lock guarding cloud file assembly state (parsed on pcdExecutor thread) */
    private final Object cloudFileLock = new Object();

    private int deadCount = 0;
    private int aliveCount = 0;

    private final Runnable watchdog = new Runnable() {
        @Override
        public void run() {
            if (!running) return;
            long now = System.currentTimeMillis();
            boolean alive = now - lastTelemetryMs < TELEMETRY_TIMEOUT_MS;
            // 连续两次判定才切换状态，避免 WiFi 抖动导致链路状态反复跳变
            if (lastTelemetryMs > 0 && !alive) {
                deadCount++;
                aliveCount = 0;
                Log.w(TAG, "telemetry stale " + (now - lastTelemetryMs) + "ms, deadCount=" + deadCount);
                if (online && deadCount >= 2) {
                    markOnline(false, "遥测超时");
                }
                // 遥测持续超时（连续 3 次判定）：主动断开走统一重连流程，
                // 不再依赖用户点击状态芯片；15s 防抖避免链路抖动时频繁重建
                if (deadCount >= 3 && now - lastTimeoutForceMs > 15000) {
                    lastTimeoutForceMs = now;
                    Log.w(TAG, "遥测持续超时，主动断开 WebSocket 并重连");
                    handleDisconnect("遥测超时自动重连");
                }
            } else if (lastTelemetryMs > 0 && alive) {
                aliveCount++;
                deadCount = 0;
                if (!online && aliveCount >= 2) {
                    markOnline(true, "遥测恢复");
                }
            }
            main.postDelayed(this, 1000);
        }
    };

    @Override
    public void setListener(Listener listener) {
        this.listener = listener;
    }

    @Override
    public void start() {
        if (running) return;
        running = true;
        online = false;
        reconnectAttempt = 0;
        lastTelemetryMs = System.currentTimeMillis();
        if (pcdExecutor == null) {
            pcdExecutor = Executors.newSingleThreadExecutor();
        }
        connect();
        main.postDelayed(watchdog, 1000);
    }

    private void connect() {
        if (!running) return;
        // 防重复连接：清理可能残留的重连任务与旧 WebSocket，
        // 避免多条连接并存导致机载 rosbridge 计数虚高、断一条殃及另一条
        if (pendingReconnect != null) {
            main.removeCallbacks(pendingReconnect);
            pendingReconnect = null;
        }
        WebSocket old = ws;
        if (old != null) {
            ws = null;
            old.close(1000, "reconnect cleanup");
        }
        if (httpClient == null) {
            // pingInterval 保活：探测半开连接并及时触发 onFailure 重连
            httpClient = new OkHttpClient.Builder()
                    .connectTimeout(5, TimeUnit.SECONDS)
                    // ping 间隔放宽到 10s：点云 TRANSIENT_LOCAL 缓存重发期间链路短暂繁忙，
                    // 5s ping 容易误判为链路死亡触发断连循环
                    .pingInterval(10, TimeUnit.SECONDS)
                    .build();
        }
        Request request = new Request.Builder().url(RobotConfig.WS_URL).build();
        ws = httpClient.newWebSocket(request, wsListener);
        Log.i(TAG, "连接 rosbridge: " + RobotConfig.WS_URL);
    }

    private final WebSocketListener wsListener = new WebSocketListener() {
        @Override
        public void onOpen(WebSocket webSocket, Response response) {
            if (!running) return;
            Log.i(TAG, "rosbridge WebSocket 已连接: " + RobotConfig.WS_URL);
            reconnectAttempt = 0;
            pcdMetaSeen = false;
            sendSetup(webSocket);
            main.postDelayed(() -> {
                // TRANSIENT_LOCAL 由 rosbridge 端 DDS 订阅承接；若 rosbridge 版本较旧
                // 不支持 qos 字段，则收不到缓存的历史点云，此处兜底请求机载重发
                if (running && !pcdMetaSeen) {
                    Log.i(TAG, "连接后未收到点云 meta，请求机载重发点云");
                    callRobotCommand("UAV:PCD_REFRESH", null);
                }
            }, PCD_REFRESH_GRACE_MS);
        }

        @Override
        public void onMessage(WebSocket webSocket, String text) {
            if (running) handleMessage(text);
        }

        @Override
        public void onFailure(WebSocket webSocket, Throwable t, Response response) {
            Log.w(TAG, "rosbridge 连接失败: " + t);
            handleDisconnect("连接失败：" + t.getMessage());
        }

        @Override
        public void onClosed(WebSocket webSocket, int code, String reason) {
            Log.w(TAG, "rosbridge 连接关闭: " + code + " " + reason);
            handleDisconnect("连接关闭：" + reason);
        }
    };

    /** 连接建立（或重建）后注册发布端与全部订阅。 */
    private void sendSetup(WebSocket webSocket) {
        // 发布端注册（App → 机载），std_msgs/String
        send(advertise(RobotConfig.TOPIC_UAV_COMMAND));
        send(advertise(RobotConfig.TOPIC_MISSION_EVENT));
        // 订阅（机载 → App）。qos 与 robot_app_service 发布端对应；
        // rosbridge < v2.1.0 不识别 qos 字段时会忽略并使用自动探测 QoS
        send(subscribe(RobotConfig.TOPIC_TELEMETRY, 1, "best_effort", "volatile"));
        send(subscribe(RobotConfig.TOPIC_PCL_POSE, 1, "reliable", "transient_local"));
        send(subscribe(RobotConfig.TOPIC_LIO_ODOM, "nav_msgs/msg/Odometry",
                1, "best_effort", "volatile"));
        send(subscribe(RobotConfig.TOPIC_PCD_MAP, 128, "reliable", "transient_local"));
        send(subscribe(RobotConfig.TOPIC_GRID_PCD, 128, "reliable", "volatile"));
        // 实时点云增量流：与 web_pointcloud_bridge 发布端 QoS(200) RELIABLE VOLATILE 匹配；
        // 必须显式指定 PointCloud2 类型，否则 rosbridge 自动探测不到默认按 std_msgs/String 订阅失败
        send(subscribe(RobotConfig.TOPIC_RAW_CLOUD, "sensor_msgs/msg/PointCloud2",
                200, "reliable", "volatile"));
        // 点云详情：归档文件 1.5m 降采样分块下发（RELIABLE + VOLATILE，depth 128 匹配块数）
        send(subscribe(RobotConfig.TOPIC_CLOUD_FILE, 128, "reliable", "volatile"));
        // 地图栅格图：MAP:IMG:<md5> 请求后 base64 单帧下发（RELIABLE + VOLATILE）
        send(subscribe(RobotConfig.TOPIC_MAP_IMG, 1, "reliable", "volatile"));
        send(subscribe(RobotConfig.TOPIC_SERVICE_STATE, 10, "reliable", "volatile"));
        send(subscribe(RobotConfig.TOPIC_MISSION_EVENT, 10, "reliable", "volatile"));
        send(subscribe(RobotConfig.TOPIC_TASK_EVENT, 10, "reliable", "transient_local"));
        // 规划器 B 样条轨迹（world ENU 米，采样点 JSON），用于点云地图叠加
        send(subscribe(RobotConfig.TOPIC_PLAN_PATH, 2, "reliable", "volatile"));
        markOnline(true, "rosbridge 已连接");
    }

    private void send(JSONObject obj) {
        WebSocket w = ws;
        if (w != null) w.send(obj.toString());
    }

    private JSONObject advertise(String topic) {
        JSONObject o = new JSONObject();
        try {
            o.put("op", "advertise");
            o.put("topic", topic);
            o.put("type", "std_msgs/String");
        } catch (Exception ignored) {
        }
        return o;
    }

    private JSONObject subscribe(String topic, int depth, String reliability, String durability) {
        return subscribe(topic, "std_msgs/String", depth, reliability, durability);
    }

    private JSONObject subscribe(String topic, String type, int depth,
                                 String reliability, String durability) {
        JSONObject o = new JSONObject();
        try {
            o.put("op", "subscribe");
            o.put("topic", topic);
            o.put("type", (type == null || type.isEmpty()) ? "std_msgs/String" : type);
            JSONObject qos = new JSONObject();
            qos.put("reliability", reliability);
            qos.put("durability", durability);
            qos.put("depth", depth);
            o.put("qos", qos);
        } catch (Exception ignored) {
        }
        return o;
    }

    /** 断链统一处理：失败挂起调用、置离线并安排重连。 */
    private void handleDisconnect(String reason) {
        WebSocket w = ws;
        if (w != null) w.close(1000, null);
        ws = null;
        failPendingCalls(reason);
        if (running) markOnline(false, reason);
        scheduleReconnect();
    }

    private void scheduleReconnect() {
        if (!running) return;
        // 幂等：并发触发（如 onFailure/onClosed 同时到达）时先移除旧任务再安排，
        // 防止多个重连任务排队导致重复建连
        if (pendingReconnect != null) {
            main.removeCallbacks(pendingReconnect);
            pendingReconnect = null;
        }
        long delay = Math.min(RECONNECT_MIN_MS * (reconnectAttempt + 1), RECONNECT_MAX_MS);
        reconnectAttempt++;
        Log.i(TAG, "rosbridge " + delay + "ms 后重连（第 " + reconnectAttempt + " 次）");
        pendingReconnect = this::connect;
        main.postDelayed(pendingReconnect, delay);
    }

    /* ---------------- rosbridge 消息分发 ---------------- */

    private void handleMessage(String text) {
        JSONObject o;
        try {
            o = new JSONObject(text);
        } catch (Exception e) {
            Log.w(TAG, "rosbridge 消息 JSON 解析失败: " + text, e);
            return;
        }
        String op = o.optString("op", "");
        if ("publish".equals(op)) {
            String topic = o.optString("topic", "");
            JSONObject msg = o.optJSONObject("msg");
            String data = msg == null ? "" : msg.optString("data", "");
            if (topic.isEmpty()) return;
            lastTelemetryMs = System.currentTimeMillis();
            switch (topic) {
                case RobotConfig.TOPIC_TELEMETRY:
                    applyTelemetry(data);
                    break;
                case RobotConfig.TOPIC_PCL_POSE:
                    applyPclPose(data);
                    break;
                case RobotConfig.TOPIC_LIO_ODOM:
                    if (msg != null) applyLioOdom(msg);
                    break;
                case RobotConfig.TOPIC_PCD_MAP:
                    applyPcdMap(data);
                    break;
                case RobotConfig.TOPIC_GRID_PCD:
                    applyGridPcd(data);
                    break;
                case RobotConfig.TOPIC_RAW_CLOUD:
                    if (msg != null) applyRawCloudPcd(msg);
                    break;
                case RobotConfig.TOPIC_CLOUD_FILE:
                    applyCloudFile(data);
                    break;
                case RobotConfig.TOPIC_MAP_IMG:
                    applyMapImage(data);
                    break;
                case RobotConfig.TOPIC_SERVICE_STATE:
                    applyServiceState(data);
                    break;
                case RobotConfig.TOPIC_MISSION_EVENT:
                    applyMissionEvent(data);
                    break;
                case RobotConfig.TOPIC_TASK_EVENT:
                    applyTaskEvent(data);
                    break;
                case RobotConfig.TOPIC_PLAN_PATH:
                    applyPlanPath(data);
                    break;
                default:
                    break;
            }
        } else if ("service_response".equals(op)) {
            handleServiceResponse(o);
        } else if ("pong".equals(op)) {
            // rosbridge 应用层心跳，无需处理（OkHttp ping 已保活）
        } else if ("status".equals(op)) {
            Log.d(TAG, "rosbridge status: " + o.optString("message", ""));
        }
    }

    private void handleServiceResponse(JSONObject o) {
        String id = o.optString("id", "");
        CommandCallback callback = pendingCalls.remove(id);
        Runnable timeout = pendingTimeouts.remove(id);
        if (timeout != null) main.removeCallbacks(timeout);
        if (callback == null) return;
        JSONObject values = o.optJSONObject("values");
        boolean success = o.optBoolean("result", false);
        String message;
        if (values != null && values.has("success")) {
            success = success && values.optBoolean("success", false);
            message = values.optString("message", "OK");
        } else if (values != null && values.has("error")) {
            message = values.optString("error", "服务调用失败");
        } else {
            message = success ? "OK" : "服务调用失败";
        }
        final boolean ok = success;
        final String msg = message;
        main.post(() -> callback.onResult(ok, msg));
    }

    private void failPendingCalls(String reason) {
        for (Map.Entry<String, CommandCallback> e : pendingCalls.entrySet()) {
            Runnable timeout = pendingTimeouts.remove(e.getKey());
            if (timeout != null) main.removeCallbacks(timeout);
            CommandCallback cb = e.getValue();
            if (cb != null) {
                final String msg = reason;
                main.post(() -> cb.onResult(false, msg));
            }
        }
        pendingCalls.clear();
        pendingTimeouts.clear();
    }

    /* ---------------- PX4 / 机载 JSON 消息处理 ---------------- */

    /** 按主题限流打印收到的消息，避免高频主题刷屏 */
    private void logTopic(String topic, String detail) {
        long now = System.currentTimeMillis();
        Long last = lastTopicLogMs.get(topic);
        if (last != null && now - last < TOPIC_LOG_INTERVAL_MS) return;
        lastTopicLogMs.put(topic, now);
        Log.d(TAG, topic + " <- " + detail);
    }

    /** 解析机载聚合遥测 JSON（/robot_app/telemetry，字段定义见 px4_telemetry.py） */
    private void applyTelemetry(String json) {
        if (json == null || json.isEmpty()) return;
        try {
            JSONObject o = new JSONObject(json);
            armingState = o.optInt("arming", 1);
            navState = o.optInt("nav", 0);
            failsafe = o.optBoolean("fs", false);
            latitude = o.optDouble("lat", 0.0);
            longitude = o.optDouble("lon", 0.0);
            localX = (float) o.optDouble("x", 0.0);
            localY = (float) o.optDouble("y", 0.0);
            localZ = (float) o.optDouble("z", 0.0);
            vx = (float) o.optDouble("vx", 0.0);
            vy = (float) o.optDouble("vy", 0.0);
            headingRad = (float) o.optDouble("hdg", 0.0);
            float remaining = (float) o.optDouble("bat", -1.0);
            telemetry.charging = o.optBoolean("chg", false);
            if (remaining >= 0f) {
                batteryRemaining = remaining;
                telemetry.batteryPercent = Math.max(0f, Math.min(100f, remaining * 100f));
            }
            telemetry.armed = armingState == 2; // PX4 ARMING_STATE_ARMED = 2
            telemetry.flying = telemetry.armed;
            logTopic(RobotConfig.TOPIC_TELEMETRY,
                    String.format(Locale.US, "arming=%d nav=%d lat=%.7f x=%.2f y=%.2f bat=%.0f%%",
                            armingState, navState, latitude, localX, localY, remaining * 100f));
            publishTelemetry();
        } catch (Exception e) {
            Log.w(TAG, "telemetry JSON 解析失败: " + json, e);
        }
    }

    private void applyPclPose(String json) {
        if (json == null || json.isEmpty()) return;
        try {
            JSONObject o = new JSONObject(json);
            pclX = (float) o.optDouble("x", Float.NaN);
            pclY = (float) o.optDouble("y", Float.NaN);
            pclZ = (float) o.optDouble("z", Float.NaN);
            pclLastMs = System.currentTimeMillis();
            logTopic(RobotConfig.TOPIC_PCL_POSE,
                    String.format(Locale.US, "x=%.2f y=%.2f z=%.2f", pclX, pclY, pclZ));
            publishTelemetry();
        } catch (Exception e) {
            Log.w(TAG, "pcl_pose JSON 解析失败: " + json, e);
        }
    }

    /** /lio/odom（nav_msgs/Odometry）：建图模式下与实时点云同 world 帧的设备位姿兜底 */
    private void applyLioOdom(JSONObject msg) {
        try {
            JSONObject poseStamped = msg.optJSONObject("pose");
            JSONObject pose = poseStamped == null ? null : poseStamped.optJSONObject("pose");
            if (pose == null) return;
            JSONObject pos = pose.optJSONObject("position");
            if (pos == null) return;
            float x = (float) pos.optDouble("x", Float.NaN);
            float y = (float) pos.optDouble("y", Float.NaN);
            if (Float.isNaN(x) || Float.isNaN(y)) return;
            lioX = x;
            lioY = y;
            lioZ = (float) pos.optDouble("z", Float.NaN);
            JSONObject q = pose.optJSONObject("orientation");
            if (q != null) {
                double qx = q.optDouble("x", 0.0), qy = q.optDouble("y", 0.0);
                double qz = q.optDouble("z", 0.0), qw = q.optDouble("w", 1.0);
                double siny = 2.0 * (qw * qz + qx * qy);
                double cosy = 1.0 - 2.0 * (qy * qy + qz * qz);
                float deg = (float) Math.toDegrees(Math.atan2(siny, cosy));
                deg %= 360f;
                if (deg < 0f) deg += 360f;
                lioYawDeg = deg;
            }
            lioLastMs = System.currentTimeMillis();
            publishTelemetry();
        } catch (Exception e) {
            Log.w(TAG, "lio odom 解析失败", e);
        }
    }

    private void applyPcdMap(String json) {
        if (json == null || json.isEmpty()) return;
        ExecutorService exec = pcdExecutor;
        if (exec == null) return;
        // Chunk JSON may contain 10k+ numbers; parsing on the receive thread
        // starves telemetry callbacks and causes false link-lost alarms.
        // Offload to a dedicated single-thread executor (keeps chunk order).
        exec.execute(() -> parsePcdMap(json));
    }

    /** Parse and assemble PCD chunk JSON (runs on pcdExecutor thread). */
    private void parsePcdMap(String json) {
        try {
            JSONObject o = new JSONObject(json);
            String type = o.optString("t", "");
            synchronized (pcdLock) {
                if ("meta".equals(type)) {
                    pcdMetaSeen = true;
                    pcdTotal = o.optInt("n", 0);
                    pcdChunks = o.optInt("c", 0);
                    pcdChunkPts = o.optInt("cp", 5000);
                    pcdReceived = 0;
                    pcdBuf = pcdTotal > 0 ? new float[pcdTotal * 3] : null;
                    pcdDone = new boolean[Math.max(pcdChunks, 1)];
                    logTopic(RobotConfig.TOPIC_PCD_MAP,
                            String.format(Locale.US, "meta n=%d chunks=%d", pcdTotal, pcdChunks));
                    if (pcdChunks > 0) {
                        final int totalChunks = pcdChunks;
                        main.post(() -> {
                            Listener current = listener;
                            if (current != null) current.onPcdMapProgress(0, totalChunks);
                        });
                    }
                } else if ("c".equals(type) && pcdBuf != null) {
                    int seq = o.optInt("i", -1);
                    JSONArray p = o.optJSONArray("p");
                    if (seq < 0 || seq >= pcdChunks || p == null) return;
                    // 重连/重发时可能重复投递同一块，去重保证进度与收齐判定准确
                    if (pcdDone[seq]) return;
                    pcdDone[seq] = true;
                    int base = seq * pcdChunkPts * 3;
                    int m = Math.min(p.length(), pcdBuf.length - base);
                    for (int i = 0; i < m; i++) {
                        pcdBuf[base + i] = (float) p.optDouble(i, 0);
                    }
                    pcdReceived++;
                    logTopic(RobotConfig.TOPIC_PCD_MAP,
                            String.format(Locale.US, "chunk %d/%d", pcdReceived, pcdChunks));
                    if (pcdChunks > 0) {
                        final int received = pcdReceived;
                        final int totalChunks = pcdChunks;
                        main.post(() -> {
                            Listener current = listener;
                            if (current != null) current.onPcdMapProgress(received, totalChunks);
                        });
                    }
                    if (pcdReceived >= pcdChunks && listener != null) {
                        final float[] out = pcdBuf;
                        pcdBuf = null;
                        main.post(() -> listener.onPcdMapLoaded(out, out.length / 3));
                    }
                }
            }
        } catch (Exception e) {
            Log.w(TAG, "pcd_map JSON 解析失败", e);
        }
    }

    @Override
    public void clearRawCloud() {
        synchronized (rawLock) {
            rawAccumCount = 0;
            rawVoxels.clear();
            rawAccum = new float[3 * 4096];
            rawNotifyScheduled = false;
        }
        lastRawNotifyMs = 0;
        main.removeCallbacks(rawNotifyTask);
    }

    private void scheduleRawNotify() {
        synchronized (rawLock) {
            if (rawNotifyScheduled) return;
            rawNotifyScheduled = true;
        }
        main.post(rawNotifyTask);
    }

    /** 收到 web_processed 的 PointCloud2 JSON：放 pcdExecutor 解析并按体素增量累积。 */
    private void applyRawCloudPcd(JSONObject msg) {
        ExecutorService exec = pcdExecutor;
        if (exec == null) return;
        exec.execute(() -> parseRawCloudPcd(msg));
    }

    private void parseRawCloudPcd(JSONObject msg) {
        try {
            JSONArray fields = msg.optJSONArray("fields");
            Object dataObj = msg.opt("data");
            if (fields == null || dataObj == null) return;
            byte[] raw;
            if (dataObj instanceof String) {
                String b64 = (String) dataObj;
                if (b64.isEmpty()) return;
                raw = android.util.Base64.decode(b64, android.util.Base64.DEFAULT);
            } else if (dataObj instanceof JSONArray) {
                JSONArray arr = (JSONArray) dataObj;
                raw = new byte[arr.length()];
                for (int i = 0; i < arr.length(); i++) raw[i] = (byte) arr.optInt(i, 0);
            } else {
                return;
            }
            int offX = -1, offY = -1, offZ = -1, typeX = 0, typeY = 0, typeZ = 0;
            for (int i = 0; i < fields.length(); i++) {
                JSONObject f = fields.optJSONObject(i);
                if (f == null) continue;
                String name = f.optString("name", "");
                int off = f.optInt("offset", -1);
                int dt = f.optInt("datatype", 0);
                if ("x".equals(name)) { offX = off; typeX = dt; }
                else if ("y".equals(name)) { offY = off; typeY = dt; }
                else if ("z".equals(name)) { offZ = off; typeZ = dt; }
            }
            if (offX < 0 || offY < 0 || offZ < 0) return;
            int pointStep = msg.optInt("point_step", 0);
            int width = msg.optInt("width", 0);
            int height = Math.max(msg.optInt("height", 1), 1);
            if (pointStep <= 0) return;
            int total = width * height;
            if (total <= 0) return;
            boolean big = msg.optBoolean("is_bigendian", false);

            int added = 0;
            synchronized (rawLock) {
                for (int i = 0; i < total; i++) {
                    int base = i * pointStep;
                    if (base + pointStep > raw.length) break;
                    float x = readPointField(raw, base + offX, typeX, big);
                    float y = readPointField(raw, base + offY, typeY, big);
                    float z = readPointField(raw, base + offZ, typeZ, big);
                    if (!Float.isFinite(x) || !Float.isFinite(y) || !Float.isFinite(z)) continue;
                    if (rawAccumCount >= RAW_MAX_POINTS) break;
                    long key = voxelKey(x, y, z);
                    if (!rawVoxels.add(key)) continue;
                    if ((rawAccumCount + 1) * 3 > rawAccum.length) {
                        rawAccum = Arrays.copyOf(rawAccum, rawAccum.length * 2);
                    }
                    int p = rawAccumCount * 3;
                    rawAccum[p] = x;
                    rawAccum[p + 1] = y;
                    rawAccum[p + 2] = z;
                    rawAccumCount++;
                    added++;
                }
            }
            if (added > 0) {
                logTopic(RobotConfig.TOPIC_RAW_CLOUD,
                        "accum " + rawAccumCount + " (+" + added + ")");
                scheduleRawNotify();
            }
        } catch (Exception e) {
            Log.w(TAG, "web_processed 点云解析失败", e);
        }
    }

    private static long voxelKey(float x, float y, float z) {
        long ix = (long) Math.floor(x / RAW_VOXEL_CELL) + (1L << 20);
        long iy = (long) Math.floor(y / RAW_VOXEL_CELL) + (1L << 20);
        long iz = (long) Math.floor(z / RAW_VOXEL_CELL) + (1L << 20);
        ix = Math.max(0, Math.min((1L << 21) - 1, ix));
        iy = Math.max(0, Math.min((1L << 21) - 1, iy));
        iz = Math.max(0, Math.min((1L << 21) - 1, iz));
        return (ix << 42) | (iy << 21) | iz;
    }

    private static float readPointField(byte[] b, int pos, int datatype, boolean bigEndian) {
        if (pos < 0) return Float.NaN;
        switch (datatype) {
            case 7: // FLOAT32
                if (pos + 4 > b.length) return Float.NaN;
                return Float.intBitsToFloat(bigEndian ? readInt32BE(b, pos) : readInt32LE(b, pos));
            case 8: // FLOAT64
                if (pos + 8 > b.length) return Float.NaN;
                long lo = readInt32LE(b, bigEndian ? pos + 4 : pos) & 0xFFFFFFFFL;
                long hi = readInt32LE(b, bigEndian ? pos : pos + 4) & 0xFFFFFFFFL;
                long bits = bigEndian ? ((lo << 32) | hi) : ((hi << 32) | lo);
                return (float) Double.longBitsToDouble(bits);
            default:
                return Float.NaN;
        }
    }

    private static int readInt32LE(byte[] b, int p) {
        return (b[p] & 0xFF) | ((b[p + 1] & 0xFF) << 8)
                | ((b[p + 2] & 0xFF) << 16) | ((b[p + 3] & 0xFF) << 24);
    }

    private static int readInt32BE(byte[] b, int p) {
        return ((b[p] & 0xFF) << 24) | ((b[p + 1] & 0xFF) << 16)
                | ((b[p + 2] & 0xFF) << 8) | (b[p + 3] & 0xFF);
    }

    private void applyGridPcd(String json) {
        if (json == null || json.isEmpty()) return;
        ExecutorService exec = pcdExecutor;
        if (exec == null) return;
        exec.execute(() -> parseGridPcd(json));
    }

    private void applyCloudFile(String json) {
        if (json == null || json.isEmpty()) return;
        ExecutorService exec = pcdExecutor;
        if (exec == null) return;
        exec.execute(() -> parseCloudFile(json));
    }

    /** 栅格地图 JSON（{"md5":..., "data":base64}）解码：pcdExecutor 线程执行。 */
    private void applyMapImage(String json) {
        if (json == null || json.isEmpty()) return;
        ExecutorService exec = pcdExecutor;
        if (exec == null) return;
        exec.execute(() -> parseMapImage(json));
    }

    private void parseMapImage(String json) {
        try {
            JSONObject o = new JSONObject(json);
            final String md5 = o.optString("md5", "");
            final String b64 = o.optString("data", "");
            if (md5.isEmpty() || b64.isEmpty()) return;
            final byte[] jpg = android.util.Base64.decode(b64, android.util.Base64.DEFAULT);
            main.post(() -> {
                Listener current = listener;
                if (current != null) current.onMapImage(md5, jpg);
            });
        } catch (Exception e) {
            Log.w(TAG, "map_img JSON 解析失败", e);
        }
    }

    /** Parse and assemble grid PCD chunk JSON (runs on pcdExecutor thread). */
    private void parseGridPcd(String json) {
        try {
            JSONObject o = new JSONObject(json);
            String type = o.optString("t", "");
            synchronized (gridLock) {
                if ("meta".equals(type)) {
                    gridTotal = o.optInt("n", 0);
                    gridChunks = o.optInt("c", 0);
                    gridChunkPts = o.optInt("cp", 5000);
                    gridReceived = 0;
                    gridBuf = gridTotal > 0 ? new float[gridTotal * 3] : null;
                    gridDone = new boolean[Math.max(gridChunks, 1)];
                    logTopic(RobotConfig.TOPIC_GRID_PCD,
                            String.format(Locale.US, "meta n=%d chunks=%d", gridTotal, gridChunks));
                    if (gridChunks > 0) {
                        final int totalChunks = gridChunks;
                        main.post(() -> {
                            Listener current = listener;
                            if (current != null) current.onGridPcdProgress(0, totalChunks);
                        });
                    }
                } else if ("c".equals(type) && gridBuf != null) {
                    int seq = o.optInt("i", -1);
                    JSONArray p = o.optJSONArray("p");
                    if (seq < 0 || seq >= gridChunks || p == null) return;
                    // 重发时可能重复投递同一块，去重保证进度与收齐判定准确
                    if (gridDone[seq]) return;
                    gridDone[seq] = true;
                    int base = seq * gridChunkPts * 3;
                    int m = Math.min(p.length(), gridBuf.length - base);
                    for (int i = 0; i < m; i++) {
                        gridBuf[base + i] = (float) p.optDouble(i, 0);
                    }
                    gridReceived++;
                    logTopic(RobotConfig.TOPIC_GRID_PCD,
                            String.format(Locale.US, "chunk %d/%d", gridReceived, gridChunks));
                    if (gridChunks > 0) {
                        final int received = gridReceived;
                        final int totalChunks = gridChunks;
                        main.post(() -> {
                            Listener current = listener;
                            if (current != null) current.onGridPcdProgress(received, totalChunks);
                        });
                    }
                    if (gridReceived >= gridChunks && listener != null) {
                        final float[] out = gridBuf;
                        gridBuf = null;
                        main.post(() -> listener.onGridPcdLoaded(out, out.length / 3));
                    }
                }
            }
        } catch (Exception e) {
            Log.w(TAG, "grid_pcd JSON 解析失败", e);
        }
    }

    /** 解析并拼装点云详情文件分块 JSON（协议与 grid_pcd 一致，pcdExecutor 线程执行）。 */
    private void parseCloudFile(String json) {
        try {
            JSONObject o = new JSONObject(json);
            String type = o.optString("t", "");
            synchronized (cloudFileLock) {
                if ("meta".equals(type)) {
                    cloudFileTotal = o.optInt("n", 0);
                    cloudFileChunks = o.optInt("c", 0);
                    cloudFileChunkPts = o.optInt("cp", 5000);
                    cloudFileReceived = 0;
                    cloudFileBuf = cloudFileTotal > 0 ? new float[cloudFileTotal * 3] : null;
                    cloudFileDone = new boolean[Math.max(cloudFileChunks, 1)];
                    logTopic(RobotConfig.TOPIC_CLOUD_FILE,
                            String.format(Locale.US, "meta n=%d chunks=%d", cloudFileTotal, cloudFileChunks));
                    if (cloudFileChunks > 0) {
                        final int totalChunks = cloudFileChunks;
                        main.post(() -> {
                            Listener current = listener;
                            if (current != null) current.onCloudFileProgress(0, totalChunks);
                        });
                    }
                } else if ("c".equals(type) && cloudFileBuf != null) {
                    int seq = o.optInt("i", -1);
                    JSONArray p = o.optJSONArray("p");
                    if (seq < 0 || seq >= cloudFileChunks || p == null) return;
                    // 重发时可能重复投递同一块，去重保证进度与收齐判定准确
                    if (cloudFileDone[seq]) return;
                    cloudFileDone[seq] = true;
                    int base = seq * cloudFileChunkPts * 3;
                    int m = Math.min(p.length(), cloudFileBuf.length - base);
                    for (int i = 0; i < m; i++) {
                        cloudFileBuf[base + i] = (float) p.optDouble(i, 0);
                    }
                    cloudFileReceived++;
                    logTopic(RobotConfig.TOPIC_CLOUD_FILE,
                            String.format(Locale.US, "chunk %d/%d", cloudFileReceived, cloudFileChunks));
                    if (cloudFileChunks > 0) {
                        final int received = cloudFileReceived;
                        final int totalChunks = cloudFileChunks;
                        main.post(() -> {
                            Listener current = listener;
                            if (current != null) current.onCloudFileProgress(received, totalChunks);
                        });
                    }
                    if (cloudFileReceived >= cloudFileChunks && listener != null) {
                        final float[] out = cloudFileBuf;
                        cloudFileBuf = null;
                        main.post(() -> listener.onCloudFileLoaded(out, out.length / 3));
                    }
                }
            }
        } catch (Exception e) {
            Log.w(TAG, "cloud_file JSON 解析失败", e);
        }
    }

    private void publishTelemetry() {
        long now = System.currentTimeMillis();
        lastTelemetryMs = now;
        // 定位源按服务模式选择：建图模式（build_map_drone 运行/启动中）直接读 /lio/odom；
        // 导航模式优先新鲜 /pcl_pose，避免残留旧 pcl_pose 造成 0,0 或定位冻结；
        // 均不可用时回退 PX4 本地位置（不同坐标帧，仅用于非点云显示）
        boolean buildMapMode = buildMapServiceCode == 1 || buildMapServiceCode == 2;
        boolean hasPcl = !Float.isNaN(pclX) && !Float.isNaN(pclY)
                && (now - pclLastMs < 3000);
        boolean hasLio = !Float.isNaN(lioX) && !Float.isNaN(lioY)
                && (now - lioLastMs < 3000);
        boolean usePcl = !buildMapMode && hasPcl;
        boolean useLio = buildMapMode ? hasLio : (!usePcl && hasLio);
        float posX, posY, hdg;
        if (usePcl) {
            posX = pclX;
            posY = pclY;
            hdg = resolveHeading();
        } else if (useLio) {
            posX = lioX;
            posY = lioY;
            hdg = !Float.isNaN(lioYawDeg) ? lioYawDeg : resolveHeading();
        } else {
            posX = localX;
            posY = localY;
            hdg = resolveHeading();
        }
        // 点云地图标记专用：仅定位同帧有效时提供米制坐标（不回退 PX4 本地坐标）
        boolean hasPointPos = usePcl || useLio;
        telemetry.posX = hasPointPos ? posX : Float.NaN;
        telemetry.posY = hasPointPos ? posY : Float.NaN;
        telemetry.posSource = usePcl ? 1 : (useLio ? 2 : 3);
        // 高度数据源：建图模式 /lio/odom；导航模式新鲜 /pcl_pose；回退 PX4 NED
        if (usePcl && !Float.isNaN(pclZ)) {
            telemetry.altitude = pclZ;
        } else if (useLio && !Float.isNaN(lioZ)) {
            telemetry.altitude = lioZ;
        } else {
            telemetry.altitude = -localZ;
        }
        telemetry.distance = (float) Math.hypot(posX, posY);
        telemetry.speed = (float) Math.hypot(vx, vy);
        telemetry.failsafe = failsafe;
        telemetry.armingState = armingState;
        telemetry.navState = navState;
        telemetry.heading = hdg;
        telemetry.timestampMs = now;
        telemetry.mapX = 0.5f + posX / (2f * RobotConfig.MAP_RANGE_M);
        telemetry.mapY = 0.5f + posY / (2f * RobotConfig.MAP_RANGE_M);

        main.post(() -> {
            Listener current = listener;
            if (current != null) current.onTelemetry(telemetry);
        });
    }

    private float resolveHeading() {
        float deg = (float) Math.toDegrees(headingRad);
        if (Float.isNaN(deg) || Float.isInfinite(deg) || headingRad == 0f) {
            // 由姿态四元数解算偏航角（ZYX）
            float siny = 2f * (qw * qz + qx * qy);
            float cosy = 1f - 2f * (qy * qy + qz * qz);
            deg = (float) Math.toDegrees(Math.atan2(siny, cosy));
        }
        deg %= 360f;
        if (deg < 0f) deg += 360f;
        return deg;
    }

    private void applyServiceState(String data) {
        if (data == null) return;
        for (String part : data.split(";")) {
            String[] kv = part.split("=");
            if (kv.length != 2) continue;
            String unit = kv[0].trim();
            int state = 0;
            try {
                state = Integer.parseInt(kv[1].trim());
            } catch (NumberFormatException e) {
                state = "1".equals(kv[1].trim()) ? 1 : 0;
            }
            final int stateCode = state;
            if ("build_map_drone".equals(unit)) {
                buildMapServiceCode = stateCode;
                publishTelemetry();
            } else if ("ego_planner".equals(unit)) {
                egoServiceCode = stateCode;
                publishTelemetry();
            }
            main.post(() -> {
                Listener current = listener;
                if (current != null) current.onServiceState(unit, stateCode);
            });
        }
    }

    private void applyMissionEvent(String json) {
        String data = json == null ? "" : json;
        main.post(() -> {
            Listener current = listener;
            if (current != null) current.onMissionEvent(data);
        });
    }

    /** robot_app_service 任务事件（JSON：taskId/event/progress/message），progress 缺省 0 */
    private void applyTaskEvent(String json) {
        if (json == null || json.isEmpty()) return;
        try {
            JSONObject o = new JSONObject(json);
            final String taskId = o.optString("taskId", "");
            final String event = o.optString("event", "");
            final int progress = o.optInt("progress", 0);
            final String message = o.optString("message", "");
            main.post(() -> {
                Listener current = listener;
                if (current != null) current.onTaskEvent(taskId, event, progress, message);
            });
        } catch (Exception e) {
            Log.w(TAG, "task_event JSON 解析失败: " + json, e);
        }
    }

    /** 规划器轨迹采样点（JSON：{id,n,p:[[x,y,z],...]}，兼容旧的 [x,y]），世界坐标 ENU 米 */
    private void applyPlanPath(String json) {
        if (json == null || json.isEmpty()) return;
        try {
            JSONObject o = new JSONObject(json);
            JSONArray arr = o.optJSONArray("p");
            if (arr == null || arr.length() < 2) return;
            int n = arr.length();
            float[] xs = new float[n];
            float[] ys = new float[n];
            float[] zs = new float[n];
            boolean hasZ = true;
            for (int i = 0; i < n; i++) {
                JSONArray pt = arr.optJSONArray(i);
                if (pt == null || pt.length() < 2) return;
                xs[i] = (float) pt.optDouble(0);
                ys[i] = (float) pt.optDouble(1);
                if (pt.length() >= 3 && !pt.isNull(2) && !Double.isNaN(pt.optDouble(2))) {
                    zs[i] = (float) pt.optDouble(2);
                } else {
                    zs[i] = Float.NaN;
                    hasZ = false;
                }
            }
            final float[] fzs = hasZ ? zs : null;
            final int id = o.optInt("id", 0);
            main.post(() -> {
                Listener current = listener;
                if (current != null) current.onPlanPath(xs, ys, fzs, id);
            });
        } catch (Exception e) {
            Log.w(TAG, "plan_path JSON 解析失败: " + json, e);
        }
    }

    private void markOnline(boolean value, String reason) {
        if (online == value) return;
        online = value;
        main.post(() -> {
            Listener current = listener;
            if (current != null) current.onConnectionChanged(value, reason);
        });
    }

    /* ---------------- 发送 ---------------- */

    @Override
    public boolean isOnline() {
        return online;
    }

    @Override
    public void sendUavCommand(String command) {
        WebSocket w = ws;
        if (!running || w == null) {
            Log.w(TAG, "rosbridge 未连接，忽略指令：" + command);
            return;
        }
        JSONObject o = new JSONObject();
        try {
            o.put("op", "publish");
            o.put("topic", RobotConfig.TOPIC_UAV_COMMAND);
            o.put("msg", new JSONObject().put("data", command));
            w.send(o.toString());
        } catch (Exception e) {
            Log.w(TAG, "发送 /uav_command 失败：" + command, e);
        }
    }

    @Override
    public void requestPcdRefresh() {
        long now = android.os.SystemClock.elapsedRealtime();
        if (now - lastPcdRefreshMs < 10000L) {
            return;
        }
        lastPcdRefreshMs = now;
        // 走服务触发：robot_app_service 仅在 /robot_app/command 处理 PCD_REFRESH，
        // /uav_command 上的该指令没有消费者
        callRobotCommand("UAV:PCD_REFRESH", null);
    }

    @Override
    public void callRobotCommand(String command, CommandCallback callback) {
        WebSocket w = ws;
        if (!running || w == null) {
            if (callback != null) main.post(() -> callback.onResult(false, "rosbridge 未连接"));
            return;
        }
        String id = "call_" + (++callSeq);
        JSONObject o = new JSONObject();
        try {
            o.put("op", "call_service");
            o.put("id", id);
            o.put("service", RobotConfig.SERVICE_ROBOT_COMMAND);
            o.put("type", "robot_app_interfaces/RobotCommand");
            o.put("args", new JSONObject().put("command", command));
            w.send(o.toString());
        } catch (Exception e) {
            Log.w(TAG, "发送服务调用失败：" + command, e);
            final String msg = e.getMessage();
            if (callback != null) main.post(() -> callback.onResult(false, msg));
            return;
        }
        // 即发即忘指令（UAV:PCD_REFRESH、MODE:manual、FLIGHT:rtl 等）回调为 null：
        // ConcurrentHashMap 不接受 null 值，且这类指令无需等待响应，直接返回不入表
        if (callback == null) return;
        Runnable timeout = () -> {
            if (pendingCalls.remove(id) != null) {
                pendingTimeouts.remove(id);
                Log.w(TAG, "服务调用超时：" + command);
                callback.onResult(false, "服务调用超时");
            }
        };
        pendingCalls.put(id, callback);
        pendingTimeouts.put(id, timeout);
        long timeoutMs = command.startsWith("SERVICE:")
                ? SERVICE_CONTROL_TIMEOUT_MS : SERVICE_TIMEOUT_MS;
        main.postDelayed(timeout, timeoutMs);
    }

    @Override
    public void sendMissionCommand(String action) {
        WebSocket w = ws;
        if (!running || w == null) return;
        JSONObject o = new JSONObject();
        try {
            o.put("op", "publish");
            o.put("topic", RobotConfig.TOPIC_MISSION_EVENT);
            o.put("msg", new JSONObject()
                    .put("data", action.toUpperCase(Locale.US)));
            w.send(o.toString());
        } catch (Exception e) {
            Log.w(TAG, "发送 /mission_event 失败：" + action, e);
        }
    }

    @Override
    public void stop() {
        running = false;
        main.removeCallbacks(watchdog);
        if (pendingReconnect != null) {
            main.removeCallbacks(pendingReconnect);
            pendingReconnect = null;
        }
        WebSocket w = ws;
        ws = null;
        if (w != null) {
            w.close(1000, "app stop");
            w.cancel();
        }
        failPendingCalls("rosbridge 已停止");
        if (pcdExecutor != null) {
            pcdExecutor.shutdownNow();
            pcdExecutor = null;
        }
    }

    @Override
    public void reconnect() {
        Log.i(TAG, "手动重连 rosbridge 链路");
        stop();
        main.postDelayed(() -> {
            if (!running) start();
        }, 500);
    }
}
