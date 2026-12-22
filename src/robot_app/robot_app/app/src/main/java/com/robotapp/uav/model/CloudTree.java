package com.robotapp.uav.model;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;

/**
 * 采集数据日期树：机载 CLOUDS:DAYS 返回的
 * {root, total, tree:[{month, count, days:[{date, count}]}]}。
 */
public class CloudTree {

    public String root = "";
    public int total;

    public final List<Month> months = new ArrayList<>();

    public static class Month {
        public String month;      // yyyy-MM
        public int count;
        public final List<Day> days = new ArrayList<>();
    }

    public static class Day {
        public String date;       // yyyy-MM-dd
        public int count;
    }

    public static CloudTree fromJson(String json) throws Exception {
        CloudTree tree = new CloudTree();
        JSONObject o = new JSONObject(json);
        tree.root = o.optString("root", "");
        tree.total = o.optInt("total", 0);
        JSONArray arr = o.optJSONArray("tree");
        if (arr == null) return tree;
        for (int i = 0; i < arr.length(); i++) {
            JSONObject mo = arr.optJSONObject(i);
            if (mo == null) continue;
            Month m = new Month();
            m.month = mo.optString("month", "");
            m.count = mo.optInt("count", 0);
            JSONArray days = mo.optJSONArray("days");
            if (days != null) {
                for (int j = 0; j < days.length(); j++) {
                    JSONObject djo = days.optJSONObject(j);
                    if (djo == null) continue;
                    Day d = new Day();
                    d.date = djo.optString("date", "");
                    d.count = djo.optInt("count", 0);
                    if (!d.date.isEmpty()) m.days.add(d);
                }
            }
            if (!m.month.isEmpty()) tree.months.add(m);
        }
        return tree;
    }

    /** 指定日期是否仍在目录树中（刷新后校验当前筛选是否有效）。 */
    public boolean hasDate(String date) {
        if (date == null) return true;
        for (Month m : months) {
            for (Day d : m.days) {
                if (date.equals(d.date)) return true;
            }
        }
        return false;
    }
}
