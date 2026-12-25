package com.robotapp.uav.model;

/**
 * 遥测数据聚合：由 PX4 多个 topic 合并而成。
 */
public class Telemetry {

    public float altitude;        // 相对高度（米，取 -z）
    public float distance;        // 距起飞点水平距离（米）
    public float speed;           // 水平速度（米/秒）
    public float heading;         // 航向（度，0~360）
    public float batteryPercent;  // 0~100
    public double latitude;
    public double longitude;
    public boolean armed;
    public boolean flying;
    public boolean failsafe;
    /** 充电状态：来自 PX4 /fmu/out/battery_status（电流为正=充电） */
    public boolean charging;
    public int armingState;
    public int navState;
    public long timestampMs;

    /** 地图 0~1 归一化位置与朝向 */
    public float mapX = 0.22f;
    public float mapY = 0.26f;
    /** 点云/SLAM 帧原始米制坐标（来自 /pcl_pose，NaN=未收到） */
    public float posX = Float.NaN;
    public float posY = Float.NaN;
    /** 实时位置来源：0=无 1=/pcl_pose 2=/lio/odom 3=仅 PX4 本地 */
    public int posSource;

    public void copyFrom(Telemetry o) {
        if (o == null) return;
        altitude = o.altitude;
        distance = o.distance;
        speed = o.speed;
        heading = o.heading;
        batteryPercent = o.batteryPercent;
        latitude = o.latitude;
        longitude = o.longitude;
        armed = o.armed;
        flying = o.flying;
        failsafe = o.failsafe;
        charging = o.charging;
        armingState = o.armingState;
        navState = o.navState;
        timestampMs = o.timestampMs;
        mapX = o.mapX;
        mapY = o.mapY;
        posX = o.posX;
        posY = o.posY;
        posSource = o.posSource;
    }

    public boolean isCharging() {
        return charging;
    }
}
