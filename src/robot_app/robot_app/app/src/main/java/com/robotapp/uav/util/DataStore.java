package com.robotapp.uav.util;

import com.robotapp.uav.model.PointCloud;
import com.robotapp.uav.model.TaskItem;

import java.util.ArrayList;
import java.util.List;

/**
 * 本地数据仓库：任务与采集数据的运行时缓存。
 * 任务列表来自机载 TASKS:LOAD，采集数据来自机载 CLOUDS:DAYS / CLOUDS:LIST。
 */
public class DataStore {

    private static final DataStore INSTANCE = new DataStore();

    public static DataStore get() {
        return INSTANCE;
    }

    public final List<TaskItem> tasks = new ArrayList<>();
    /** 当前展示的点云（机载 data/pcd 目录扫描结果，按日期筛选后的列表） */
    public final List<PointCloud> clouds = new ArrayList<>();

    private DataStore() {
    }

    private void addPoints(TaskItem task, Object... pairs) {
        for (int i = 0; i + 1 < pairs.length; i += 2) {
            task.points.add(new TaskItem.Point((String) pairs[i], (Boolean) pairs[i + 1]));
        }
    }

    public TaskItem findTask(String id) {
        for (TaskItem t : tasks) {
            if (t.id.equals(id)) return t;
        }
        return null;
    }

    public PointCloud findCloud(String id) {
        for (PointCloud c : clouds) {
            if (c.id.equals(id)) return c;
        }
        return null;
    }

    public int countTasks(String status) {
        if (status == null) return tasks.size();
        int n = 0;
        for (TaskItem t : tasks) {
            if (status.equals(t.status)) n++;
        }
        return n;
    }
}
