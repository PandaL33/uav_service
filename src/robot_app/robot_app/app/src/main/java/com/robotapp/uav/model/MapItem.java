package com.robotapp.uav.model;

import org.json.JSONObject;

/**
 * 机载地图元信息（/home/cat/robot_app_data/map.json 数组元素，MAP:LIST 返回）。
 */
public class MapItem {

    public final String md5;
    public final String name;
    public final String created;
    public final long createdTs;
    public final long pcdSize;
    public final long jpgSize;
    public final String pcdPath;
    public final String jpgPath;
    /** ENU 原点 (0,0,0) 在栅格图中的像素坐标：col 从左到右、row 从下到上 */
    public final float originCol;
    public final float originRow;
    public final boolean hasOrigin;
    /** 是否为机载当前默认/生效地图（首页点云地图来源） */
    public final boolean active;

    public MapItem(JSONObject o) {
        md5 = o.optString("md5", "");
        name = o.optString("name", "");
        created = o.optString("created", "");
        createdTs = o.optLong("created_ts", 0);
        pcdSize = o.optLong("pcd_size", 0);
        jpgSize = o.optLong("jpg_size", 0);
        pcdPath = o.optString("pcd_path", "");
        jpgPath = o.optString("jpg_path", "");
        JSONObject og = o.optJSONObject("origin");
        hasOrigin = og != null;
        originCol = og != null ? (float) og.optDouble("col", 0) : 0f;
        originRow = og != null ? (float) og.optDouble("row", 0) : 0f;
        active = o.optBoolean("active", false) || o.optBoolean("default", false);
    }
}
