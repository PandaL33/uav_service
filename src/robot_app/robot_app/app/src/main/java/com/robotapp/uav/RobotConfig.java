package com.robotapp.uav;

/**
 * 全局配置：ROS2 话题/服务、RTSP 地址、robot_app_service 系统服务映射。
 * 现场部署时只需修改本文件即可适配不同机体。
 */
public final class RobotConfig {

    private RobotConfig() {
    }

    /* ---------------- ROS2 ---------------- */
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

    /** 机载服务 robot_app_service 提供的控制服务（srv: robot_app_interfaces/srv/RobotCommand） */
    public static final String SERVICE_ROBOT_COMMAND = "/robot_app/command";
    /** robot_app_service 周期发布的服务运行状态，格式 "unit=1;unit=0" */
    public static final String TOPIC_SERVICE_STATE = "/robot_app/service_state";
    /** 由 robot_app_service 从 /pcl_pose 转发的定位数据（JSON String: x/y/z/yaw_deg） */
    public static final String TOPIC_PCL_POSE = "/robot_app/pcl_pose";
    /** 由 robot_app_service 解析机载 3dmap.pcd 后分块发布的点云数据 */
    public static final String TOPIC_PCD_MAP = "/robot_app/pcd_map";
    /** 由 robot_app_service 缓存并按需分块发布的已采点云（源自 /grid_map/occupancy_inflate/web_processed） */
    public static final String TOPIC_GRID_PCD = "/robot_app/grid_pcd";
    /** 点云详情：归档点云文件 1.5m 降采样分块下发主题（CLOUD:FILE:GET 按需请求） */
    public static final String TOPIC_CLOUD_FILE = "/robot_app/cloud_file";
    /** 地图栅格图按需下发主题（MAP:IMG:<md5> 触发，base64 单帧 JSON） */
    public static final String TOPIC_MAP_IMG = "/robot_app/map_img";

    /* ---------------- robot_app_service systemd 服务 ---------------- */
    public static final String UNIT_COLLECT = "build_map_drone";   // 采集服务：点云采集与落盘
    public static final String UNIT_VIDEO = "cam_control";         // 图传服务：实时画面推流
    public static final String UNIT_LOCATE = "microxrce-agent";    // 定位服务：实时位置与航向

    /* ---------------- RTSP ---------------- */
    // public static final String RTSP_URL = "rtsp://192.168.144.25:8554/main.264";
    public static final String RTSP_URL = "rtsp://192.168.144.108:554/stream=0";
    public static final String RTSP_CODEC = "h265";
    public static final int RTSP_RETRY_MS = 5000;

    /* ---------------- rosbridge（WebSocket） ---------------- */
    /** 机载 RK3588 的 IP：rosbridge_server 所在主机（WebSocket 明文传输，需互通） */
    public static final String BRIDGE_HOST = "192.168.144.200";
    /** rosbridge_server 的 WebSocket 端口（默认 9090） */
    public static final int BRIDGE_PORT = 9090;
    /** WebSocket 连接地址：ws://<BRIDGE_HOST>:<BRIDGE_PORT> */
    public static final String WS_URL = "ws://" + BRIDGE_HOST + ":" + BRIDGE_PORT;
    /** 置为 true 时使用 MockUavRos2Client 演示（无 rosbridge 服务器也可走通界面） */
    public static final boolean USE_MOCK_CLIENT = false;

    /** 机载聚合遥测 JSON（robot_app_service @10Hz，App 与 PX4 消息版本解耦） */
    public static final String TOPIC_TELEMETRY = "/robot_app/telemetry";

    /* ---------------- 控制参数 ---------------- */
    public static final float TAKEOFF_HEIGHT_M = 30.0f;
    /** 现场建任务新航点默认高度（米） */
    public static final float DEFAULT_TASK_HEIGHT_M = 3.0f;
    /** 指点飞行高度范围（米），与原型一致 */
    public static final int NAV_HEIGHT_MIN = 0;
    public static final int NAV_HEIGHT_MAX = 200;

    /** 将 PX4 局部坐标 (x, y) 映射到地图 0~1 显示范围（±80m） */
    public static final float MAP_RANGE_M = 80.0f;

    /* ---------------- 天地图卫星影像 ---------------- */
    /** 天地图浏览器端 tk 授权码 */
    public static final String TIANDITU_TK = "4a98f44dcaf723cdccddb78f7c912aa3";
    /** 园区中心坐标（WGS84）：东经 118.035902，北纬 24.612154 */
    public static final double MAP_ORIGIN_LON = 118.035902;
    public static final double MAP_ORIGIN_LAT = 24.612154;
}
