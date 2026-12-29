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
        /** 到达该航点的速度（m/s），Web 航线格式 speed；默认 2.0 */
        public float speed = 2.0f;
        /** 关键点标记（Web 航线格式 key，沿线返航回溯点） */
        public boolean key = false;
        /** 到达动作（Web 航线格式 endActions，原样保留 [{actName,argv,onFailed}]） */
        public JSONArray endActions = null;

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

        /** 完整复制航点（含速度/关键点/到达动作），避免编辑或建任务时丢字段 */
        public Point copy() {
            Point q = new Point(name, false, x, y, height, w);
            q.speed = speed;
            q.key = key;
            if (endActions != null) {
                try {
                    q.endActions = new JSONArray(endActions.toString());
                } catch (Exception ignored) {
                }
            }
            return q;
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
                po.put("speed", p.speed > 0f ? p.speed : 2.0f);
                po.put("key", p.key);
                if (p.endActions != null && p.endActions.length() > 0) {
                    po.put("endActions", new JSONArray(p.endActions.toString()));
                }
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
        double rootDefaultSpeed = o.optDouble("defaultSpeed", 2.0);
        if (!Double.isFinite(rootDefaultSpeed) || rootDefaultSpeed <= 0) rootDefaultSpeed = 2.0;
        if (ps != null) {
            boolean[] autoYaw = new boolean[ps.length()];
            for (int i = 0; i < ps.length(); i++) {
                JSONObject po = ps.optJSONObject(i);
                if (po == null) {
                    autoYaw[i] = true;
                    continue;
                }
                JSONObject posObj = po.optJSONObject("pos");
                if (posObj == null) posObj = po;
                String pname = po.optString("name", "");
                if (pname.isEmpty()) pname = "航点" + (i + 1);
                boolean hasHeight = po.has("height");
                float x, y, height, w;
                if (!hasHeight && po.has("z")) {
                    // 兼容旧版平台任务投影：{x,y,z,d} 为 ENU 米，转换为 App 归一化 0~1
                    x = (float) (po.optDouble("x") / (2.0 * RobotConfig.MAP_RANGE_M) + 0.5);
                    y = (float) (po.optDouble("y") / (2.0 * RobotConfig.MAP_RANGE_M) + 0.5);
                    height = (float) po.optDouble("z", 0);
                    // d/yaw/heading 为弧度，必须保留，不能一律归零，否则所有航点朝向相同
                    Double yawRad = null;
                    for (String key : new String[]{"d", "yaw", "heading"}) {
                        if (po.has(key) && !po.isNull(key)) {
                            double v = po.optDouble(key, Double.NaN);
                            if (!Double.isNaN(v) && !Double.isInfinite(v)) {
                                yawRad = v;
                                break;
                            }
                        }
                    }
                    if (yawRad != null) {
                        w = normalizeDeg((float) Math.toDegrees(yawRad));
                    } else {
                        w = 0f;
                        autoYaw[i] = true;
                    }
                } else {
                    x = (float) po.optDouble("x");
                    y = (float) po.optDouble("y");
                    height = (float) po.optDouble("height");
                    if (po.has("w") && !po.isNull("w")) {
                        w = normalizeDeg((float) po.optDouble("w", 0));
                    } else if (po.has("d") && !po.isNull("d")) {
                        w = normalizeDeg((float) Math.toDegrees(po.optDouble("d", 0)));
                    } else {
                        w = 0f;
                        autoYaw[i] = true;
                    }
                }
                Point np = new Point(pname, po.optBoolean("done"), x, y, height, w);
                // 保留 Web 航线格式的 speed/key/endActions（兼容挂在航点外层或 pos 内）
                double spd = 2.0;
                boolean hasSpd = false;
                for (JSONObject holder : new JSONObject[]{po, posObj}) {
                    if (holder != null && holder.has("speed") && !holder.isNull("speed")) {
                        double v = holder.optDouble("speed", Double.NaN);
                        if (Double.isFinite(v) && v > 0) {
                            spd = v;
                            hasSpd = true;
                            break;
                        }
                    }
                }
                if (!hasSpd) spd = rootDefaultSpeed;
                np.speed = (float) spd;
                for (JSONObject holder : new JSONObject[]{po, posObj}) {
                    if (holder != null && holder.has("key") && !holder.isNull("key")) {
                        np.key = holder.optBoolean("key", false);
                        break;
                    }
                }
                for (JSONObject holder : new JSONObject[]{po, posObj}) {
                    JSONArray ea = holder != null ? holder.optJSONArray("endActions") : null;
                    if (ea != null) {
                        try {
                            np.endActions = new JSONArray(ea.toString());
                        } catch (Exception ignored) {
                        }
                        break;
                    }
                }
                t.points.add(np);
            }
            // 未提供朝向的航点按航线几何自动补方向（首点 0°，其余指向前一航点→本航点）
            for (int i = 0; i < t.points.size(); i++) {
                if (!autoYaw[i]) continue;
                Point cur = t.points.get(i);
                if (i == 0) {
                    cur.w = 0f;
                } else {
                    Point prev = t.points.get(i - 1);
                    double dx = (cur.x - prev.x) * 2.0 * RobotConfig.MAP_RANGE_M;
                    double dy = (cur.y - prev.y) * 2.0 * RobotConfig.MAP_RANGE_M;
                    if (Math.abs(dx) > 1e-6 || Math.abs(dy) > 1e-6) {
                        cur.w = normalizeDeg((float) Math.toDegrees(Math.atan2(dy, dx)));
                    } else {
                        cur.w = prev.w;
                    }
                }
            }
        }
        return t;
    }

    private static float normalizeDeg(float d) {
        while (d > 180f) d -= 360f;
        while (d < -180f) d += 360f;
        return d;
    }
}