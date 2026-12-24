package com.robotapp.uav.model;

import com.robotapp.uav.RobotConfig;

import java.util.ArrayList;
import java.util.List;
import org.json.JSONArray;
import org.json.JSONObject;

public class TaskItem {

    public static class Point {
        public final String name;
        public boolean done;
        /** 归一化地图坐标 0~1，现场建任务时记录；预置任务为 0 */
        public float x;
        public float y;
        /** 航点高度（米），0 表示未指定 */
        public float height;
        /** 航点航向（度，-180~180），0 表示未指定 */
        public float w;

        public Point(String name, boolean done) {
            this(name, done, 0f, 0f, 0f, 0f);
        }

        public Point(String name, boolean done, float x, float y, float height) {
            this(name, done, x, y, height, 0f);
        }

        public Point(String name, boolean done, float x, float y, float height, float w) {
            this.name = name;
            this.done = done;
            this.x = x;
            this.y = y;
            this.height = height;
            this.w = w;
        }
    }

    public String id;
    public String name;
    public String type;
    public String area;
    public String map;
    /** 任务关联的点云地图归档 MD5（用于任务详情按任务加载对应点云地图） */
    public String mapId;
    public String device;
    public String status;        // 待执行 / 执行中 / 已完成 / 异常
    public String scheme;
    public String lastRun = "—";
    public String nextRun = "—";
    public String creator;
    public String createdAt;
    public boolean paused;
    /** 平台下发任务：App 可离线执行与停止，联网时同步平台状态 */
    public boolean platform;
    /** 平台下发建图任务：可离线执行，完成后本地保存点云，联网自动上传平台 */
    public boolean buildMap;
    public List<Point> points = new ArrayList<>();

    public int totalPoints() {
        return points.size();
    }

    public int donePoints() {
        int n = 0;
        for (Point p : points) {
            if (p.done) n++;
        }
        return n;
    }

    public int progressPercent() {
        if (points.isEmpty()) return 0;
        return (int) (donePoints() * 100f / points.size());
    }

    /** 序列化为 JSON（用于同步到机载 RK3588 存储） */
    public JSONObject toJson() {
        try {
            JSONObject o = new JSONObject();
            o.put("id", id);
            o.put("name", name);
            o.put("type", type);
            o.put("area", area);
            o.put("map", map);
            if (mapId != null && !mapId.isEmpty()) o.put("map_md5", mapId);
            o.put("device", device);
            o.put("status", status);
            o.put("scheme", scheme);
            o.put("lastRun", lastRun);
            o.put("nextRun", nextRun);
            o.put("creator", creator);
            o.put("createdAt", createdAt);
            if (platform) {
                o.put("source", "platform");
                o.put("platform", true);
            }
            if (buildMap) {
                o.put("task_kind", "buildmap");
            }
            JSONArray ps = new JSONArray();
            for (Point p : points) {
                JSONObject po = new JSONObject();
                po.put("name", p.name);
                po.put("done", p.done);
                po.put("x", p.x);
                po.put("y", p.y);
                po.put("height", p.height);
                po.put("w", p.w);
                ps.put(po);
            }
            o.put("points", ps);
            return o;
        } catch (Exception e) {
            return new JSONObject();
        }
    }

    /** 从机载 RK3588 存储的 JSON 反序列化 */
    public static TaskItem fromJson(JSONObject o) {
        TaskItem t = new TaskItem();
        t.id = o.optString("id", "");
        t.name = o.optString("name", "");
        t.type = o.optString("type", "");
        t.area = o.optString("area", "");
        t.map = o.optString("map", "");
        t.mapId = o.optString("map_md5", "");
        t.device = o.optString("device", "");
        t.status = o.optString("status", "待执行");
        t.scheme = o.optString("scheme", "");
        t.lastRun = o.optString("lastRun", "—");
        t.nextRun = o.optString("nextRun", "—");
        t.creator = o.optString("creator", "");
        t.createdAt = o.optString("createdAt", "");
        t.platform = o.optBoolean("platform", false)
                || "platform".equalsIgnoreCase(o.optString("source", ""));
        t.buildMap = "buildmap".equalsIgnoreCase(o.optString("task_kind", ""))
                || "平台建图".equals(t.type);
        JSONArray ps = o.optJSONArray("points");
        if (ps != null) {
            for (int i = 0; i < ps.length(); i++) {
                JSONObject po = ps.optJSONObject(i);
                if (po == null) continue;
                String pname = po.optString("name", "");
                if (pname.isEmpty()) pname = "航点" + (i + 1);
                boolean hasHeight = po.has("height");
                float x, y, height, w;
                if (!hasHeight && po.has("z")) {
                    // 兼容旧版平台任务投影：{x,y,z,d} 为 ENU 米，转换为 App 归一化 0~1
                    x = (float) (po.optDouble("x") / (2.0 * RobotConfig.MAP_RANGE_M) + 0.5);
                    y = (float) (po.optDouble("y") / (2.0 * RobotConfig.MAP_RANGE_M) + 0.5);
                    height = (float) po.optDouble("z", 0);
                    w = 0f;
                } else {
                    x = (float) po.optDouble("x");
                    y = (float) po.optDouble("y");
                    height = (float) po.optDouble("height");
                    w = (float) po.optDouble("w", 0);
                }
                t.points.add(new Point(pname, po.optBoolean("done"), x, y, height, w));
            }
        }
        return t;
    }
}