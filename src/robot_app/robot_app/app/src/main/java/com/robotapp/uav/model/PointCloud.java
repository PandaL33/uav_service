package com.robotapp.uav.model;

public class PointCloud {

    /** 机载本地归档点云（不上传平台） */
    public static final String STATUS_ARCHIVED = "本地归档";
    public static final String STATUS_UPLOADED = "已传";
    public static final String STATUS_PENDING = "待传";
    public static final String STATUS_UPLOADING = "上传中";
    public static final String STATUS_FAILED = "失败";
    public static final String STATUS_EXPIRED = "已失效";

    public String id;
    public String taskId;
    public String taskName;
    public String device;
    public String point;
    public String date;       // yyyy-MM-dd
    public String time;       // HH:mm
    public String size;       // 18MB
    public String status;
    public int progress;
    public String failureReason;
    public String customName;
    public int pointsCount;
    public int volume;
    /** 机载文件字节数（CLOUDS:LIST 下发）与绝对路径 */
    public long sizeBytes;
    public String path;

    public PointCloud(String id, String taskId, String taskName, String device, String point,
                      String date, String time, String size, String status, int progress, String failureReason) {
        this.id = id;
        this.taskId = taskId;
        this.taskName = taskName;
        this.device = device;
        this.point = point;
        this.date = date;
        this.time = time;
        this.size = size;
        this.status = status;
        this.progress = progress;
        this.failureReason = failureReason;
    }

    public String fileName() {
        if (customName != null && !customName.trim().isEmpty()) return customName;
        // 机载归档文件名形如 point_cloud_<时间戳>.pcd，优先取真实文件名，缺省按采集时间拼装
        if (path != null && path.endsWith(".pcd")) {
            int i = path.lastIndexOf('/');
            return i >= 0 ? path.substring(i + 1) : path;
        }
        return "point_cloud_" + (date + "_" + time).replaceAll("[-: ]", "") + ".pcd";
    }

    public boolean isPending() {
        return STATUS_PENDING.equals(status) || STATUS_FAILED.equals(status) || STATUS_UPLOADING.equals(status);
    }

    public boolean isExpired() {
        return STATUS_EXPIRED.equals(status);
    }

    public String monthKey() {
        return date != null && date.length() >= 7 ? date.substring(0, 7) : "";
    }

    public String monthLabel() {
        String k = monthKey();
        if (k.length() < 7) return k;
        return k.substring(0, 4) + "年" + (Integer.parseInt(k.substring(5, 7))) + "月";
    }

    public String dayLabel() {
        if (date == null || date.length() < 10) return date == null ? "" : date;
        return date.substring(0, 4) + "年"
                + Integer.parseInt(date.substring(5, 7)) + "月"
                + Integer.parseInt(date.substring(8, 10)) + "日";
    }
}
