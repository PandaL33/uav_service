package com.robotapp.uav.ros2;

import com.robotapp.uav.model.Telemetry;

/**
 * 遥控器端 ROS2 交互抽象。
 *
 * <p>真实实现 {@code RosBridgeUavRos2Client} 基于 rosbridge_suite WebSocket（ws://机载IP:9090）；
 * {@code RobotConfig.USE_MOCK_CLIENT = true} 时由 {@link MockUavRos2Client} 提供可演示的数据。</p>
 *
 * <p>所有回调都已在主线程触发，UI 可直接使用。</p>
 */
public interface UavRos2Client {

    interface Listener {
        /** 聚合后的 PX4 遥测 */
        void onTelemetry(Telemetry telemetry);

        /** robot_app_service 上报的 systemd 服务状态：0 已停止 1 运行中 2 启动中 3 停止中 */
        void onServiceState(String unit, int state);

        /** uav_service 的 /mission_event JSON 事件 */
        void onMissionEvent(String json);

        /** robot_app_service 的 /robot_app/task_event 任务事件（taskId/event/progress/message） */
        void onTaskEvent(String taskId, String event, int progress, String message);

        /** ROS2 链路状态变化 */
        void onConnectionChanged(boolean online, String reason);

        /** /robot_app/pcd_map 分块接收进度：received 已收块数，total 总块数（meta 消息后开始上报） */
        default void onPcdMapProgress(int received, int total) {
        }

        /** /robot_app/pcd_map 汇齐后的点云（xyz 平铺），count 为点数 */
        void onPcdMapLoaded(float[] xyz, int count);

        /** /robot_app/grid_pcd 分块接收进度：received 已收块数，total 总块数（meta 消息后开始上报） */
        default void onGridPcdProgress(int received, int total) {
        }

        /** /robot_app/grid_pcd 汇齐后的已采点云（xyz 平铺），count 为点数 */
        void onGridPcdLoaded(float[] xyz, int count);

        /** /robot_app/cloud_file 分块接收进度：received 已收块数 / total 总块数（点云详情文件下发） */
        default void onCloudFileProgress(int received, int total) {
        }

        /** /robot_app/cloud_file 汇齐后的归档点云文件降采样数据（xyz 平铺），count 为点数 */
        void onCloudFileLoaded(float[] xyz, int count);

        /** /robot_app/map_img 栅格地图下发完成（MAP:IMG:<md5> 请求的 jpg 数据） */
        default void onMapImage(String md5, byte[] jpg) {
        }

        /** /robot_app/plan_path 规划器 B 样条轨迹采样点（世界坐标 ENU 米，用于点云地图叠加） */
        default void onPlanPath(float[] xs, float[] ys, int trajId) {
        }

        /** 含高度 z 的规划轨迹采样点（z 缺失时为 NaN，由视图回退投影高度） */
        default void onPlanPath(float[] xs, float[] ys, float[] zs, int trajId) {
            onPlanPath(xs, ys, trajId);
        }
    }

    interface CommandCallback {
        void onResult(boolean success, String message);
    }

    void setListener(Listener listener);

    /** 启动节点、订阅与 spin */
    void start();

    /** 停止 spin 并销毁节点 */
    void stop();

    /** 手动重连：销毁并重建 ROS2 节点（链路中断后点击状态芯片主动恢复） */
    void reconnect();

    boolean isOnline();

    /**
     * 直接向 uav_service 的 /uav_command 发布字符串指令。
     * 例：TAKEOFF、TAKEOFF:30、LAND、GOTO:12,-8,30、OFFBOARD、GPIO:1
     */
    void sendUavCommand(String command);

    /** 打开点云图层时请求机载重发点云地图（防抖由机载端处理） */
    default void requestPcdRefresh() {
        sendUavCommand("PCD_REFRESH");
    }

    /** 打开详情页「已采点云」页签时请求机载发布最近一帧已采点云（兼容旧链路） */
    default void requestGridPcd() {
        callRobotCommand("CLOUD:GET", null);
    }

    /** 清空 App 本地累积的实时点云（建图开始/结束轮次切换时调用） */
    default void clearRawCloud() {
    }

    /** 点云详情：请求机载下发归档点云文件（CLOUD:FILE:GET，1.5m 体素降采样分块回传 /robot_app/cloud_file） */
    default void requestCloudFile(String id) {
        callRobotCommand("CLOUD:FILE:GET:" + id, null);
    }

    /**
     * 调用 robot_app_service 的 /robot_app/command 服务。
     * 例：UAV:TAKEOFF:30、SERVICE:cam_control:start、ALGO:ego_planner:stop、MISSION:pause
     */
    void callRobotCommand(String command, CommandCallback callback);

    /** 发布任务控制指令到 /mission_event（如 START / PAUSE / RESUME / STOP） */
    void sendMissionCommand(String action);
}
