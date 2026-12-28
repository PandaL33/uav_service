package com.robotapp.uav.ros2;

import android.os.Handler;
import android.os.Looper;

import com.robotapp.uav.RobotConfig;
import com.robotapp.uav.model.Telemetry;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * 演示用 ROS2 客户端：不依赖 rcljava，可在普通手机上完整走通界面与交互逻辑。
 * 遥测数据、服务状态、任务事件均为本地模拟，指令仅打印日志。
 */
public class MockUavRos2Client implements UavRos2Client {

    private static final long TICK_MS = 200;

    private final Handler handler = new Handler(Looper.getMainLooper());
    private final Telemetry telemetry = new Telemetry();
    private final Map<String, Boolean> serviceStates = new HashMap<>();

    private Listener listener;
    private boolean running;
    private boolean online;

    private float targetAlt;
    private float targetX;
    private float targetY;
    private float targetHeading;
    private float posX;
    private float posY;
    private float heading;
    private float altitude;
    private float battery = 82f;

    public MockUavRos2Client() {
        serviceStates.put(RobotConfig.UNIT_COLLECT, true);
        serviceStates.put(RobotConfig.UNIT_VIDEO, true);
        serviceStates.put(RobotConfig.UNIT_LOCATE, true);
        telemetry.latitude = 31.230416;
        telemetry.longitude = 121.473701;
        telemetry.heading = 42f;
        telemetry.mapX = 0.42f;
        telemetry.mapY = 0.38f;
        telemetry.distance = 36f;
        // 与初始 mapX/mapY 对齐，避免第一帧位置跳变
        posX = -12.8f;
        posY = -19.2f;
        targetX = posX;
        targetY = posY;
        heading = 42f;
        targetHeading = 42f;
    }

    private final Runnable tick = new Runnable() {
        @Override
        public void run() {
            if (!running) return;
            update(0.2f);
            handler.postDelayed(this, TICK_MS);
        }
    };

    private void update(float dt) {
        float dx = targetX - posX;
        float dy = targetY - posY;
        float dist = (float) Math.hypot(dx, dy);
        if (dist > 0.5f) {
            float step = Math.min(dist, 1.6f * dt);
            posX += dx / dist * step;
            posY += dy / dist * step;
        }

        altitude += Math.signum(targetAlt - altitude) * Math.min(Math.abs(targetAlt - altitude), 0.9f * dt);
        heading = lerpAngle(heading, targetHeading, 0.35f);
        if (telemetry.flying) battery = Math.max(12f, battery - 0.02f * dt);

        telemetry.altitude = altitude;
        telemetry.distance = (float) Math.hypot(posX, posY);
        telemetry.speed = dist > 0.5f ? 1.6f : 0f;
        telemetry.heading = heading;
        telemetry.batteryPercent = battery;
        telemetry.armed = telemetry.flying;
        telemetry.charging = !telemetry.flying; // 演示：停机即接入充电坞
        telemetry.failsafe = false;
        telemetry.armingState = telemetry.flying ? 2 : 1;
        telemetry.navState = telemetry.flying ? 14 : 3;
        telemetry.timestampMs = System.currentTimeMillis();
        telemetry.mapX = 0.5f + posX / (2f * RobotConfig.MAP_RANGE_M);
        telemetry.mapY = 0.5f + posY / (2f * RobotConfig.MAP_RANGE_M);
        telemetry.posX = posX;
        telemetry.posY = posY;
        if (listener != null) listener.onTelemetry(telemetry);
    }

    private float lerpAngle(float from, float to, float t) {
        float diff = ((to - from + 540f) % 360f) - 180f;
        return (from + diff * t + 360f) % 360f;
    }

    @Override
    public void setListener(Listener listener) {
        this.listener = listener;
    }

    @Override
    public void start() {
        running = true;
        online = true;
        if (listener != null) listener.onConnectionChanged(true, "MOCK");
        for (Map.Entry<String, Boolean> e : serviceStates.entrySet()) {
            if (listener != null) listener.onServiceState(e.getKey(), e.getValue() ? 1 : 0);
        }
        handler.removeCallbacks(tick);
        handler.post(tick);
        handler.post(() -> {
            // 演示：模拟 /robot_app/pcd_map 分块接收进度（8 块、每块 250ms），收齐后回调完整点云
            final int chunks = 8;
            for (int i = 1; i <= chunks; i++) {
                final int received = i;
                handler.postDelayed(() -> {
                    if (running && listener != null) {
                        listener.onPcdMapProgress(received, chunks);
                    }
                }, received * 250L);
            }
            handler.postDelayed(() -> {
                if (!running || listener == null) return;
                float[] demo = buildDemoCloud();
                listener.onPcdMapLoaded(demo, demo.length / 3);
            }, chunks * 250L + 150L);
        });
    }

    @Override
    public void stop() {
        running = false;
        online = false;
        handler.removeCallbacks(tick);
    }

    @Override
    public void reconnect() {
        stop();
        start();
    }

    @Override
    public boolean isOnline() {
        return online;
    }

    @Override
    public void sendUavCommand(String command) {
        if (!running || command == null) return;
        String cmd = command.trim().toUpperCase(Locale.US);
        if (cmd.startsWith("TAKEOFF")) {
            float h = RobotConfig.TAKEOFF_HEIGHT_M;
            String[] parts = cmd.split(":");
            if (parts.length > 1) {
                try {
                    h = Float.parseFloat(parts[1]);
                } catch (NumberFormatException ignored) {
                }
            }
            telemetry.flying = true;
            targetAlt = h;
        } else if (cmd.startsWith("LAND") || cmd.startsWith("RTL")) {
            telemetry.flying = false;
            targetAlt = 0f;
            targetX = 0f;
            targetY = 0f;
        } else if (cmd.startsWith("HOVER")) {
            targetX = posX;
            targetY = posY;
        } else if (cmd.startsWith("GOTO")) {
            String[] parts = cmd.split(":");
            if (parts.length > 1) {
                String[] xyz = parts[1].split(",");
                try {
                    if (xyz.length >= 2) {
                        targetX = Float.parseFloat(xyz[0]);
                        targetY = Float.parseFloat(xyz[1]);
                    }
                    if (xyz.length >= 3) targetAlt = Float.parseFloat(xyz[2]);
                } catch (NumberFormatException ignored) {
                }
                telemetry.flying = true;
            }
        }
    }

    /** 演示任务 JSON 存储（模拟机载 RK3588 文件） */
    private String mockTasksJson = "[]";

    @Override
    public void callRobotCommand(String command, CommandCallback callback) {
        if (!running) {
            if (callback != null) callback.onResult(false, "ROS2 未启动");
            return;
        }
        String[] parts = command.split(":");
        // 模拟 robot_app_service 巡航任务：TASK:EXEC:<json> 异步上报任务事件
        if (command.toUpperCase(Locale.US).startsWith("TASK:EXEC:")) {
            simulateTaskExec(command.substring("TASK:EXEC:".length()));
            respondOk(callback);
            return;
        }
        // 模拟即时飞控指令：FLIGHT:rtl / hover / land / continue（事件仅返航演示）
        if ("FLIGHT".equalsIgnoreCase(parts[0]) && parts.length >= 2) {
            String kind = parts[1].toLowerCase(Locale.US);
            if ("rtl".equals(kind)) {
                telemetry.flying = false;
                targetAlt = 0f;
                targetX = 0f;
                targetY = 0f;
                simulateFlightRtl();
            } else if ("land".equals(kind)) {
                telemetry.flying = false;
                targetAlt = 0f;
            } else if ("hover".equals(kind)) {
                targetX = posX;
                targetY = posY;
            }
            respondOk(callback);
            return;
        }
        // 模拟建图任务：MAP:START 异步上报建图事件
        if ("MAP".equalsIgnoreCase(parts[0]) && parts.length >= 2
                && "START".equalsIgnoreCase(parts[1])) {
            simulateMapTask();
            respondOk(callback);
            return;
        }
        // 模拟采集数据目录（不做预设演示数据：Mock 环境下与空目录行为一致）
        if ("CLOUDS".equalsIgnoreCase(parts[0])) {
            String action = parts.length > 1 ? parts[1].toUpperCase(Locale.US) : "DAYS";
            final String resp = "LIST".equals(action)
                    ? "[]"
                    : "{\"root\":\"/home/cat/robot_app_data/<md5(3dmap.pcd)>/pcd\",\"total\":0,\"tree\":[]}";
            handler.postDelayed(() -> {
                if (callback != null) callback.onResult(true, resp);
            }, 300);
            return;
        }
        // 模拟已采点云请求：CLOUD:GET 异步分块进度后回调完整点云（onGridPcdLoaded）
        if ("CLOUD".equalsIgnoreCase(parts[0]) && parts.length >= 3
                && "GET".equalsIgnoreCase(parts[1]) && "FILE".equalsIgnoreCase(parts[2])) {
            respondOk(callback);
            simulateCloudFile();
            return;
        }
        if ("CLOUD".equalsIgnoreCase(parts[0]) && parts.length >= 2
                && "GET".equalsIgnoreCase(parts[1])) {
            respondOk(callback);
            simulateGridPcd();
            return;
        }
        if ("TASKS".equalsIgnoreCase(parts[0])) {
            String action = parts.length > 1 ? parts[1] : "";
            if ("SAVE".equalsIgnoreCase(action) && command.indexOf(':') != command.lastIndexOf(':')) {
                mockTasksJson = command.substring(command.indexOf(':', command.indexOf(':') + 1) + 1);
            }
            final String resp = "LOAD".equalsIgnoreCase(action) ? mockTasksJson : "OK";
            handler.postDelayed(() -> {
                if (callback != null) callback.onResult(true, resp);
            }, 300);
            return;
        }
        // 模拟返航预设点列表：WAYPT:PRESETS 返回与真机一致的默认预设点 JSON
        if ("WAYPT".equalsIgnoreCase(parts[0]) && parts.length >= 2
                && "PRESETS".equalsIgnoreCase(parts[1])) {
            final String resp = "[{\"name\":\"停机坪\",\"x\":0.0,\"y\":0.0,\"z\":1.0}]";
            handler.postDelayed(() -> {
                if (callback != null) callback.onResult(true, resp);
            }, 300);
            return;
        }
        if (parts.length >= 3 && "SERVICE".equalsIgnoreCase(parts[0])) {
            String action = parts[2].toLowerCase(Locale.US);
            if ("status".equals(action)) {
                boolean run = Boolean.TRUE.equals(serviceStates.get(parts[1]));
                final String resp = run ? "运行中" : "已停止";
                handler.postDelayed(() -> {
                    if (callback != null) callback.onResult(true, resp);
                }, 300);
                return;
            }
            boolean running2 = "start".equalsIgnoreCase(action) || "restart".equalsIgnoreCase(action);
            if (listener != null) listener.onServiceState(parts[1], running2 ? 2 : 3);
            serviceStates.put(parts[1], running2);
            handler.postDelayed(() -> {
                if (listener != null) listener.onServiceState(parts[1], running2 ? 1 : 0);
            }, 1200);
            final String resp = running2 ? "正在启动 " + parts[1] + "…" : "正在停止 " + parts[1] + "…";
            handler.postDelayed(() -> {
                if (callback != null) callback.onResult(true, resp);
            }, 300);
            return;
        }
        handler.postDelayed(() -> {
            if (callback != null) callback.onResult(true, "OK");
        }, 300);
    }

    @Override
    public void sendMissionCommand(String action) {
        if (!running || listener == null) return;
        String json = String.format(Locale.US,
                "{\"event\":\"%s\",\"task_id\":\"T-1018\",\"progress\":68,\"message\":\"演示模式任务指令\"}",
                action.toUpperCase(Locale.US));
        listener.onMissionEvent(json);
    }

    /** 延迟回调统一封装：running 为 false 时不再分发 */
    private void respondOk(CommandCallback callback) {
        handler.postDelayed(() -> {
            if (callback != null) callback.onResult(true, "OK");
        }, 300);
    }

    /** 模拟巡航任务事件：STARTED → 3 次 IN_PROGRESS（每 20%）→ COMPLETED */
    private void simulateTaskExec(String json) {
        String taskId = "";
        try {
            org.json.JSONObject o = new org.json.JSONObject(json);
            taskId = o.optString("taskId", "");
        } catch (Exception ignored) {
        }
        final String tid = taskId;
        notifyTaskEvent(tid, "STARTED", 0, "任务已开始");
        handler.postDelayed(() -> notifyTaskEvent(tid, "IN_PROGRESS", 20, "执行中 20%"), 1200);
        handler.postDelayed(() -> notifyTaskEvent(tid, "IN_PROGRESS", 40, "执行中 40%"), 2400);
        handler.postDelayed(() -> notifyTaskEvent(tid, "IN_PROGRESS", 60, "执行中 60%"), 3600);
        handler.postDelayed(() -> notifyTaskEvent(tid, "COMPLETED", 100, "任务已完成"), 4800);
    }

    /** 模拟返航事件：ACCEPTED → RTL_DONE */
    private void simulateFlightRtl() {
        notifyTaskEvent("", "ACCEPTED", 0, "返航指令已接受");
        handler.postDelayed(() -> notifyTaskEvent("", "RTL_DONE", 0, "已返航"), 3000);
    }

    /** 模拟建图任务事件：STARTED → IN_PROGRESS → COMPLETED */
    private void simulateMapTask() {
        notifyTaskEvent("", "STARTED", 0, "建图任务已开始");
        handler.postDelayed(() -> notifyTaskEvent("", "IN_PROGRESS", 0, "建图中"), 1500);
        handler.postDelayed(() -> notifyTaskEvent("", "COMPLETED", 0, "建图完成"), 3000);
    }

    private void notifyTaskEvent(String taskId, String event, int progress, String message) {
        if (running && listener != null) listener.onTaskEvent(taskId, event, progress, message);
    }

    /** 模拟点云详情文件下发：分块进度（4 块、每块 300ms）后回调降采样点云 */
    private void simulateCloudFile() {
        final int chunks = 4;
        for (int i = 1; i <= chunks; i++) {
            final int received = i;
            handler.postDelayed(() -> {
                if (running && listener != null) listener.onCloudFileProgress(received, chunks);
            }, received * 300L);
        }
        handler.postDelayed(() -> {
            if (!running || listener == null) return;
            float[] demo = buildDemoCloud();
            listener.onCloudFileLoaded(demo, demo.length / 3);
        }, chunks * 300L + 150L);
    }

    /** 模拟已采点云分块接收进度（6 块、每块 250ms），收齐后回调完整点云 */
    private void simulateGridPcd() {
        final int chunks = 6;
        for (int i = 1; i <= chunks; i++) {
            final int received = i;
            handler.postDelayed(() -> {
                if (running && listener != null) listener.onGridPcdProgress(received, chunks);
            }, received * 250L);
        }
        handler.postDelayed(() -> {
            if (!running || listener == null) return;
            float[] demo = buildDemoCloud();
            listener.onGridPcdLoaded(demo, demo.length / 3);
        }, chunks * 250L + 150L);
    }

    /** 演示点云：库区 40m x 30m 地面 + 四周墙体（高度渐变色演示） + 两组货架 */
    private float[] buildDemoCloud() {
        java.util.ArrayList<Float> list = new java.util.ArrayList<>();
        java.util.Random r = new java.util.Random(42);
        for (int i = 0; i < 8000; i++) {
            list.add(r.nextFloat() * 40f - 20f);
            list.add(r.nextFloat() * 30f - 15f);
            list.add(0.05f * r.nextFloat());
        }
        for (int i = 0; i < 6000; i++) {
            float z = r.nextFloat() * 8f;
            int side = r.nextInt(4);
            float x = side == 0 ? -20f : side == 1 ? 20f : r.nextFloat() * 40f - 20f;
            float y = side == 2 ? -15f : side == 3 ? 15f : r.nextFloat() * 30f - 15f;
            list.add(x); list.add(y); list.add(z);
        }
        for (int i = 0; i < 6000; i++) {
            float x = r.nextFloat() * 30f - 15f;
            float y = (r.nextBoolean() ? -5f : 5f) + (r.nextFloat() - 0.5f) * 2f;
            float z = 2f + r.nextFloat() * 6f;
            list.add(x); list.add(y); list.add(z);
        }
        float[] out = new float[list.size()];
        for (int i = 0; i < out.length; i++) out[i] = list.get(i);
        return out;
    }
}
