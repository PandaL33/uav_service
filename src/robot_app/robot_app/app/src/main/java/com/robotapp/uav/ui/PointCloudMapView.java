package com.robotapp.uav.ui;

import com.robotapp.uav.RobotConfig;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.util.AttributeSet;
import android.view.GestureDetector;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;

import java.util.Locale;

/**
 * 机载点云地图查看器：三维正交投影渲染 robot_app_service 从 /home/cat/slam_data/3d_map/3dmap.pcd
 * 转发而来的点云（/robot_app/pcd_map），按高度渐变着色 Blue->Green->Yellow->Red；
 * 支持单指旋转（偏航/俯仰）、双指缩放与平移、双击复位；指点飞行取点模式下单击返回归一化坐标，
 * 并渲染绿色临时航点标记及避障圈/TF/轨迹/航点等叠加层。
 */
public class PointCloudMapView extends View {

    /** 是否将 HUD 信息文字绘制在左下角（任务视图作业地图使用） */
    public void setHudBottom(boolean bottom) {
        if (hudBottom == bottom) return;
        hudBottom = bottom;
        invalidate();
    }

    /** 取点回调：nx/ny 为相对视图的归一化坐标（0~1，原点左上）；
     * yawDeg 为按下拖拽方向确定的 ENU 偏航角（度，0°=+X 东），单击未拖拽时为 Float.NaN。
     */
    public interface OnPointPickListener {
        void onPointPick(float nx, float ny, float yawDeg);
    }

    private float[] cloud;      // x,y,z 三元组平铺
    private int pointCount;
    private int[] colors;       // 预计算的高度渐变色（按当前显示高度范围归一化）
    private float minX, minY, zMin, zMax, worldW, worldH;
    /** 高度裁剪：启用后仅绘制 [zClipLo, zClipHi] 内点云，并按该区间重新归一化高度渐变色 */
    private boolean zClip;
    private float zClipLo, zClipHi;

    // 三维相机参数（正交投影）：yaw 绕世界 Z 轴旋转，elev 为俯仰角（90°=正俯视）
    private static final float MIN_SCALE = 0.0005f;
    private static final float MAX_SCALE = 1000f;
    /** 默认视角 yaw=90°：世界 +X 轴朝屏幕上方（+Y 朝左）。 */
    private static final float DEFAULT_YAW_DEG = 90f;

    private float scale = 1f;
    private float panX, panY;
    private float yawDeg = DEFAULT_YAW_DEG;
    private float elevDeg = 90f;
    private float centerX, centerY;
    private float cyaw = 1f, syaw = 0f, sinE = 1f, cosE = 0f;
    private boolean fitDone = true;
    /** 用户手动调整过视角（旋转/缩放/平移）后，后续点云刷新不再自动适配，避免画面自己跳 */
    private boolean userViewAdjusted = false;
    private boolean dirty = true;
    private Bitmap cache;
    private int cacheW, cacheH;

    // 取点与临时航点标记
    private boolean pickMode;
    private boolean hudBottom;
    private OnPointPickListener pickListener;
    /** 取点手势：按下确定航点位置，拖拽方向确定偏航角 */
    private float pickDownX, pickDownY;
    private float pickDownNX, pickDownNY;
    private boolean pickDragging;
    private boolean hasTemp;
    private float tempNX, tempNY, tempH;
    private float tempYaw;
    private float deviceMarkX = 0.5f, deviceMarkY = 0.5f, deviceHeading;
    private float deviceWx, deviceWy, deviceZ;
    private boolean deviceMeters;
    private float[] wpNX, wpNY;
    private float[] wpZ;
    private String[] wpLabels;
    private float[] wpHeads;
    /** 航点三角标记复用路径（箭头方向 = 航向角） */
    private final Path wpPath = new Path();
    private int wpCount;
    private boolean deviceMarkVisible;
    /** 停机坪 (0,0) 标注开关（现场建任务地图使用） */
    private boolean padVisible;
    /** 无人机三角标记颜色（默认红，可经 setDeviceMarkColor 定制） */
    private int deviceMarkColor = 0xFFF04438;
    private String deviceLabel = "U-01";
    private final Paint devicePaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Path devicePath = new Path();
    private final Paint dot = new Paint();
    /** 世界地面 1m 网格（随缩放/旋转投影） */
    private final Paint gridPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint info = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint mark = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint markText = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint padText = new Paint(Paint.ANTI_ALIAS_FLAG);
    /** 任务航点连线（虚线，相邻航点按顺序连接） */
    private final Paint wpLine = new Paint(Paint.ANTI_ALIAS_FLAG);

    // ---- 叠加层：避障圈 / TF 坐标轴 / 飞行轨迹 / 规划轨迹 / 视角模式 ----
    private boolean showAvoid;
    private float avoidRadiusM = 0.3f;
    private int avoidObstacleCount;
    private final Paint avoidFill = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint avoidStroke = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint avoidPoint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint avoidText = new Paint(Paint.ANTI_ALIAS_FLAG);
    private boolean showTf = false;
    private final Paint tfPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint tfText = new Paint(Paint.ANTI_ALIAS_FLAG);
    private float[] trailX, trailY, trailZ;
    private int trailN;
    private final Paint trailPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private float[] planX, planY, planZ;
    private int planN;
    private final Paint planPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    /** 视角：0=全图俯视 1=跟随设备 2=机头朝上 */
    private int viewMode;

    // 多指手势状态：双指拖动平移，单指拖动旋转
    private boolean multiTouch;
    private boolean hasMulti;
    /** 小窗紧凑模式：隐藏 HUD 文案，避免遮挡点云 */
    private boolean compact;

    public void setCompact(boolean c) {
        if (compact == c) return;
        compact = c;
        dirty = true;
        invalidate();
    }
    private float lastMultiX, lastMultiY;

    // /robot_app/pcd_map 分块接收进度：pcdRecv >= 0 且未收齐时绘制进度条，收齐后 setCloud 复位
    private int pcdRecv = -1;
    private int pcdTotal;
    /** animated bar value: sweeps toward pcdRecv so burst delivery still shows progress */
    private int pcdShown = -1;
    private final Paint progTrack = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint progFill = new Paint(Paint.ANTI_ALIAS_FLAG);

    private final ScaleGestureDetector scaleDetector;
    private final GestureDetector gestureDetector;

    public PointCloudMapView(Context context, AttributeSet attrs) {
        super(context, attrs);
        dot.setStrokeWidth(2f);
        gridPaint.setStyle(Paint.Style.STROKE);
        gridPaint.setStrokeWidth(2f);
        gridPaint.setColor(0x1AFFFFFF);
        info.setColor(0xFFD0E3FF);
        info.setTextSize(30f);
        info.setShadowLayer(4f, 0f, 0f, 0xCC101828);
        markText.setColor(0xFF22C55E);
        markText.setShadowLayer(4f, 0f, 0f, 0xCC101828);
        padText.setColor(0xFFFFFFFF);
        padText.setShadowLayer(4f, 0f, 0f, 0xCC101828);
        wpLine.setStyle(Paint.Style.STROKE);
        wpLine.setStrokeWidth(3f);
        wpLine.setColor(0xFFF04438);
        wpLine.setPathEffect(new android.graphics.DashPathEffect(new float[]{14f, 10f}, 0f));
        progTrack.setStyle(Paint.Style.FILL);
        progTrack.setColor(0xFF334155);
        progFill.setStyle(Paint.Style.FILL);
        progFill.setColor(0xFF3B82F6);
        avoidFill.setStyle(Paint.Style.FILL);
        avoidFill.setColor(0x22F04438);
        avoidStroke.setStyle(Paint.Style.STROKE);
        avoidStroke.setStrokeWidth(3f);
        avoidStroke.setColor(0xFFF97316);
        avoidStroke.setPathEffect(new android.graphics.DashPathEffect(new float[]{12f, 8f}, 0f));
        avoidPoint.setStyle(Paint.Style.FILL);
        avoidPoint.setColor(0xFFFF5A1F);
        avoidText.setStyle(Paint.Style.FILL);
        avoidText.setColor(0xFFFFB020);
        avoidText.setTextSize(22f);
        avoidText.setShadowLayer(3f, 0f, 0f, 0xCC101828);
        tfPaint.setStyle(Paint.Style.STROKE);
        tfPaint.setStrokeWidth(3.5f);
        tfText.setStyle(Paint.Style.FILL);
        tfText.setTextSize(22f);
        tfText.setShadowLayer(3f, 0f, 0f, 0xCC101828);
        trailPaint.setStyle(Paint.Style.STROKE);
        trailPaint.setStrokeWidth(4f);
        trailPaint.setColor(0xFFFFD166);
        trailPaint.setStrokeJoin(Paint.Join.ROUND);
        trailPaint.setStrokeCap(Paint.Cap.ROUND);
        planPaint.setStyle(Paint.Style.STROKE);
        planPaint.setStrokeWidth(4f);
        planPaint.setColor(0xFF22D3EE);
        planPaint.setPathEffect(new android.graphics.DashPathEffect(new float[]{10f, 6f}, 0f));
        ScaleGestureDetector.SimpleOnScaleGestureListener sl =
                new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                    @Override
                    public boolean onScale(ScaleGestureDetector d) {
                        float old = scale;
                        float next = Math.max(MIN_SCALE, Math.min(MAX_SCALE, old * d.getScaleFactor()));
                        float k = next / old;
                        // 围绕双指中心缩放，保持焦点世界位置不动
                        float fx = d.getFocusX() - getWidth() / 2f;
                        float fy = d.getFocusY() - getHeight() / 2f;
                        panX = fx - (fx - panX) * k;
                        panY = fy - (fy - panY) * k;
                        scale = next;
                        userViewAdjusted = true;
                        dirty = true;
                        invalidate();
                        return true;
                    }
                };
        scaleDetector = new ScaleGestureDetector(context, sl);
        gestureDetector = new GestureDetector(context, new GestureDetector.SimpleOnGestureListener() {
            @Override
            public boolean onDown(MotionEvent e) { return true; }

            @Override
            public boolean onScroll(MotionEvent e1, MotionEvent e2, float dx, float dy) {
                if (multiTouch) return true;
                // 取点模式下单指拖拽用于确定航点偏航角，不再旋转视角
                if (pickMode) return true;
                // 单指旋转：dx 横向偏航、dy 纵向俯仰（distanceX/Y = 旧点-新点，取反向使画面跟随手指）
                // 俯仰允许 0°（水平视角）~90°（正俯视）
                yawDeg -= dx * 0.35f;
                elevDeg = Math.max(0f, Math.min(90f, elevDeg - dy * 0.25f));
                userViewAdjusted = true;
                dirty = true;
                invalidate();
                return true;
            }

            @Override
            public boolean onDoubleTap(MotionEvent e) {
                yawDeg = DEFAULT_YAW_DEG;
                elevDeg = 90f;
                panX = 0f;
                panY = 0f;
                userViewAdjusted = false;
                fitDone = false;
                dirty = true;
                invalidate();
                return true;
            }

            @Override
            public boolean onSingleTapUp(MotionEvent e) {
                if (pickMode && pickListener != null && getWidth() > 0 && getHeight() > 0
                        && pointCount > 0 && scale > 0f) {
                    float[] n = screenToNorm(e.getX(), e.getY());
                    float nx = n[0];
                    float ny = n[1];
                    // 仅允许在点云世界范围内取点：范围外点击忽略，
                    // 避免归一化坐标被钳到 0/1 后读数固定为 ±MAP_RANGE_M
                    if (!inCloudRange(nx, ny)) {
                        return true;
                    }
                    pickListener.onPointPick(nx, ny, Float.NaN);
                    return true;
                }
                return super.onSingleTapUp(e);
            }
        });
    }

    /** 收到完整点云（xyz 平铺数组）。 */
    public void setCloud(float[] xyz, int count) {
        boolean wasEmpty = this.cloud == null || this.pointCount <= 0;
        this.cloud = xyz;
        this.pointCount = count;
        pcdRecv = -1; // 收齐本次传输，进度条随新地图复位
        pcdShown = -1;
        if (xyz == null || count <= 0) {
            colors = null;
            dirty = true;
            invalidate();
            return;
        }
        minX = minY = Float.MAX_VALUE;
        float maxX = -Float.MAX_VALUE, maxY = -Float.MAX_VALUE;
        zMin = Float.MAX_VALUE;
        zMax = -Float.MAX_VALUE;
        for (int i = 0; i < count; i++) {
            float x = xyz[i * 3], y = xyz[i * 3 + 1], z = xyz[i * 3 + 2];
            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
            if (y < minY) minY = y;
            if (y > maxY) maxY = y;
            if (z < zMin) zMin = z;
            if (z > zMax) zMax = z;
        }
        worldW = Math.max(maxX - minX, 0.001f);
        worldH = Math.max(maxY - minY, 0.001f);
        centerX = minX + worldW / 2f;
        centerY = minY + worldH / 2f;
        if (!(zMin <= zMax)) {
            zMin = 0f;
            zMax = 0f;
        }
        if (zClip) {
            // 新数据沿用已有裁剪区间（越界则收敛到新范围；完全错开则取消裁剪）
            float lo = Math.max(zMin, Math.min(zMax, zClipLo));
            float hi = Math.max(zMin, Math.min(zMax, zClipHi));
            if (hi - lo < 1e-3f) {
                zClip = false;
            } else {
                zClipLo = lo;
                zClipHi = hi;
            }
        }
        colors = new int[count];
        applyZColors();
        // 首次有点云、或用户还没手动调过视角时才自动适配；点云重复下发不再打断用户操作
        if (wasEmpty || !userViewAdjusted) fitDone = false;
        dirty = true;
        invalidate();
    }

    public float getZMin() { return zMin; }
    public float getZMax() { return zMax; }
    public boolean isZClipActive() { return zClip; }
    public float getClipLo() { return zClip ? zClipLo : zMin; }
    public float getClipHi() { return zClip ? zClipHi : zMax; }

    /** 设置高度显示范围（米）：范围外点不绘制，并按 [lo, hi] 重新归一化 Z 轴渐变色后立即重绘。 */
    public void setZRange(float lo, float hi) {
        if (cloud == null || pointCount <= 0) return;
        float l = Math.max(zMin, Math.min(zMax, Math.min(lo, hi)));
        float h = Math.max(zMin, Math.min(zMax, Math.max(lo, hi)));
        if (h - l < 1e-3f) {
            h = Math.min(zMax, l + 1e-3f);
            l = Math.max(zMin, h - 1e-3f);
        }
        boolean full = l <= zMin + 1e-4f && h >= zMax - 1e-4f;
        zClip = !full;
        zClipLo = l;
        zClipHi = h;
        applyZColors();
        dirty = true;
        invalidate();
    }

    /** 取消高度裁剪：恢复全云范围与全云高度着色。 */
    public void resetZRange() {
        zClip = false;
        if (cloud != null && pointCount > 0 && colors != null) applyZColors();
        dirty = true;
        invalidate();
    }

    /** 按当前显示高度范围重算 Z 渐变色（裁剪后以 [lo, hi] 为新的归一化区间）。 */
    private void applyZColors() {
        if (cloud == null || colors == null) return;
        float lo = zClip ? zClipLo : zMin;
        float hi = zClip ? zClipHi : zMax;
        float span = Math.max(hi - lo, 0.001f);
        for (int i = 0; i < pointCount; i++) {
            float z = cloud[i * 3 + 2];
            if (zClip && (z < lo || z > hi)) continue;
            colors[i] = heightRamp((z - lo) / span);
        }
    }

    /** Wait state text uses unicode escapes: shell edits keep this file ASCII-safe. */
    private static final String WAITING_TEXT = "\u6b63\u5728\u7b49\u5f85\u673a\u8f7d\u70b9\u4e91\u6570\u636e";
    /** Receiving-state text (same wording as the old inline literal). */
    private static final String RECV_WAITING_TEXT = "\u6b63\u5728\u63a5\u6536\u70b9\u4e91\u6570\u636e\u2026";

    /** Sweep pcdShown toward pcdRecv so burst chunk delivery still shows a moving bar. */
    private boolean advancePcdProgress() {
        if (pcdTotal <= 0 || pcdShown < 0 || pcdShown >= pcdRecv) return false;
        int step = Math.max(1, Math.round((pcdRecv - pcdShown) * 0.15f));
        pcdShown = Math.min(pcdRecv, pcdShown + step);
        return pcdShown < pcdRecv;
    }

    /** Animated dots for the waiting state ("", ".", "..", "..."). */
    private String dotsSuffix() {
        int n = (int) ((android.os.SystemClock.uptimeMillis() / 400) % 4);
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < n; i++) sb.append('.');
        return sb.toString();
    }

    public boolean hasCloud() {
        return pointCount > 0;
    }

    /** 更新 /robot_app/pcd_map 分块接收进度（已收块数/总块数），由 MainActivity 转发回调驱动。 */
    public void setPcdProgress(int received, int total) {
        if (total <= 0) return;
        pcdRecv = Math.max(0, received);
        pcdTotal = total;
        if (received == 0 || pcdShown < 0) pcdShown = (received == 0) ? 0 : Math.min(pcdRecv, 4);
        invalidate();
    }

    /** 开/关取点模式：开启后单击返回归一化坐标。 */
    public void setPickMode(boolean on) {
        pickMode = on;
    }

    /** 开/关 (0,0) 停机坪标注（现场建任务地图使用）。 */
    public void setPadMarker(boolean on) {
        padVisible = on;
        dirty = true;
        invalidate();
    }

    public void setOnPointPickListener(OnPointPickListener l) {
        pickListener = l;
    }

    /** 渲染绿色临时航点标记（nx/ny 归一化，h 米，yawDeg 偏航角 ENU 度）。 */
    public void setTempPoint(float nx, float ny, float h) {
        setTempPoint(nx, ny, h, 0f);
    }

    public void setTempPoint(float nx, float ny, float h, float yawDeg) {
        tempNX = nx;
        tempNY = ny;
        tempH = h;
        tempYaw = yawDeg;
        hasTemp = true;
        invalidate();
    }

    public void clearTempPoint() {
        hasTemp = false;
        invalidate();
    }

    /** 高度渐变：Blue(0) -> Cyan -> Green -> Yellow -> Red(1)。 */
    private static int heightRamp(float t) {
        if (t < 0f) t = 0f;
        if (t > 1f) t = 1f;
        float r, g, b;
        if (t < 0.25f) {
            float k = t / 0.25f;
            r = 0; g = k; b = 1;
        } else if (t < 0.5f) {
            float k = (t - 0.25f) / 0.25f;
            r = 0; g = 1; b = 1 - k;
        } else if (t < 0.75f) {
            float k = (t - 0.5f) / 0.25f;
            r = k; g = 1; b = 0;
        } else {
            float k = (t - 0.75f) / 0.25f;
            r = 1; g = 1 - k; b = 0;
        }
        return Color.rgb((int) (r * 255), (int) (g * 255), (int) (b * 255));
    }

    /** 根据当前 yaw/elev 与视角模式刷新相机三角函数缓存。 */
    private void updateCamera() {
        float effYaw = yawDeg;
        if (viewMode == 2 && deviceMarkVisible && cloud != null && pointCount > 0) {
            // 机头朝上：deviceHeading 为 ENU 偏航角（0°=+X 东），换算成使机头指向屏幕上方
            effYaw = 90f - deviceHeading;
        }
        double y = Math.toRadians(effYaw);
        double e = Math.toRadians(elevDeg);
        cyaw = (float) Math.cos(y);
        syaw = (float) Math.sin(y);
        sinE = (float) Math.sin(e);
        cosE = (float) Math.cos(e);
    }

    /** 世界坐标 -> 屏幕 X（正交投影，地面 X/Y 经 yaw 旋转）。 */
    private float projX(float wx, float wy) {
        float xr = wx - centerX, yr = wy - centerY;
        return getWidth() * 0.5f + panX + (cyaw * xr - syaw * yr) * scale;
    }

    /** 世界坐标 -> 屏幕 Y（地面 Y 按俯仰角压缩，Z 高度抬升）。 */
    private float projY(float wx, float wy, float wz) {
        float xr = wx - centerX, yr = wy - centerY;
        float ry = syaw * xr + cyaw * yr;
        return getHeight() * 0.5f + panY - (ry * sinE + wz * cosE) * scale;
    }

    /** 世界地面(z=0) 1m 网格：按当前相机投影绘制，随缩放/旋转变化。 */
    private void drawWorldGrid(Canvas c, float halfW, float halfH) {
        if (pointCount <= 0 || scale <= 0f || cacheW <= 0 || cacheH <= 0) return;
        float sE = Math.max(Math.abs(sinE), 0.05f);
        float minX = Float.MAX_VALUE, maxX = -Float.MAX_VALUE;
        float minY = Float.MAX_VALUE, maxY = -Float.MAX_VALUE;
        float[] xs = {0f, cacheW};
        float[] ys = {0f, cacheH};
        for (float sx : xs) {
            for (float sy : ys) {
                float rx = (sx - halfW) / scale;
                float ry = -(sy - halfH) / (scale * sE);
                float xr = cyaw * rx + syaw * ry;
                float yr = -syaw * rx + cyaw * ry;
                float wx = centerX + xr;
                float wy = centerY + yr;
                if (wx < minX) minX = wx;
                if (wx > maxX) maxX = wx;
                if (wy < minY) minY = wy;
                if (wy > maxY) maxY = wy;
            }
        }
        if (!(minX < maxX) || !(minY < maxY)) return;
        // 极端缩小时按整数倍抽稀，正常比例保持 1m 一格
        final int maxLines = 160;
        float step = Math.max(1f, Math.max((float) Math.ceil((maxX - minX) / maxLines),
                (float) Math.ceil((maxY - minY) / maxLines)));
        float startX = (float) Math.floor(minX / step) * step;
        for (float x = startX; x <= maxX; x += step) {
            c.drawLine(projX(x, minY), projY(x, minY, 0f), projX(x, maxY), projY(x, maxY, 0f), gridPaint);
        }
        float startY = (float) Math.floor(minY / step) * step;
        for (float y = startY; y <= maxY; y += step) {
            c.drawLine(projX(minX, y), projY(minX, y, 0f), projX(maxX, y), projY(maxX, y, 0f), gridPaint);
        }
    }

    private void fitToView() {
        int w = getWidth(), h = getHeight();
        if (w <= 0 || h <= 0 || pointCount <= 0) return;
        updateCamera();
        float minPx = Float.MAX_VALUE, maxPx = -Float.MAX_VALUE;
        float minPy = Float.MAX_VALUE, maxPy = -Float.MAX_VALUE;
        float x0 = centerX - worldW / 2f, x1 = centerX + worldW / 2f;
        float y0 = centerY - worldH / 2f, y1 = centerY + worldH / 2f;
        for (int ix = 0; ix < 2; ix++) {
            float x = ix == 0 ? x0 : x1;
            for (int iy = 0; iy < 2; iy++) {
                float y = iy == 0 ? y0 : y1;
                float xr = x - centerX, yr = y - centerY;
                float px = cyaw * xr - syaw * yr;
                float ry = syaw * xr + cyaw * yr;
                for (int iz = 0; iz < 2; iz++) {
                    float z = iz == 0 ? zMin : zMax;
                    float py = -(ry * sinE + z * cosE);
                    if (px < minPx) minPx = px;
                    if (px > maxPx) maxPx = px;
                    if (py < minPy) minPy = py;
                    if (py > maxPy) maxPy = py;
                }
            }
        }
        float spanX = Math.max(maxPx - minPx, 0.001f);
        float spanY = Math.max(maxPy - minPy, 0.001f);
        scale = Math.max(MIN_SCALE, Math.min(MAX_SCALE, Math.min(w * 0.9f / spanX, h * 0.9f / spanY)));
        float cpx = (minPx + maxPx) / 2f;
        float cpy = (minPy + maxPy) / 2f;
        panX = -cpx * scale;
        panY = -cpy * scale;
        fitDone = true;
    }

    @Override
    protected void onSizeChanged(int w, int h, int oldw, int oldh) {
        super.onSizeChanged(w, h, oldw, oldh);
        fitDone = false;
        dirty = true;
    }

    /** 设置无人机标记位置（共享归一化坐标 ±MAP_RANGE_M 帧，航向为罗盘角度） */
    public void setDevicePosition(float nx, float ny, float headingDeg, String label) {
        deviceMarkX = nx;
        deviceMarkY = ny;
        deviceHeading = headingDeg;
        deviceLabel = label != null ? label : "U-01";
        deviceMarkVisible = true;
        if (viewMode == 2) dirty = true;
        invalidate();
    }

    /** 设置无人机三角标记颜色（作业地图默认红，点云地图绿色） */
    public void setDeviceMarkColor(int color) {
        deviceMarkColor = color;
        invalidate();
    }

    /** 设置无人机标记（点云原始米制坐标，与 /pcl_pose 同帧；坐标无效时隐藏标记） */
    public void setDevicePositionMeters(float x, float y, float headingDeg, String label) {
        setDevicePositionMeters(x, y, Float.NaN, headingDeg, label);
    }

    /** 含高度（点云帧 z 米）的无人机标记，箭头按实际高度投影，不再贴在点云地面 */
    public void setDevicePositionMeters(float x, float y, float z, float headingDeg, String label) {
        if (Float.isNaN(x) || Float.isNaN(y)) {
            deviceMarkVisible = false;
            if (viewMode == 2) dirty = true;
            invalidate();
            return;
        }
        deviceWx = x;
        deviceWy = y;
        deviceZ = Float.isNaN(z) ? 0f : z;
        deviceMeters = true;
        deviceHeading = headingDeg;
        deviceLabel = label != null ? label : "Uav";
        deviceMarkVisible = true;
        if (viewMode == 2) dirty = true;
        invalidate();
    }

    /** 配置避障半径（米）：在设备周围绘制避障圈并高亮圈内点云；<=0 关闭显示 */
    public void setAvoidRadius(float meters) {
        showAvoid = meters > 0f;
        avoidRadiusM = Math.max(0f, meters);
        invalidate();
    }

    public void setShowTf(boolean on) {
        showTf = on;
        invalidate();
    }

    public boolean isShowTf() {
        return showTf;
    }

    /** 切换视角：0=全图俯视 1=跟随设备 2=机头朝上 */
    public void setViewMode(int mode) {
        viewMode = ((mode % 3) + 3) % 3;
        dirty = true;
        invalidate();
    }

    public int getViewMode() {
        return viewMode;
    }

    /** 实际飞行轨迹（点云世界坐标，米） */
    public void setFlightTrail(float[] xs, float[] ys) {
        setFlightTrail(xs, ys, null);
    }

    /** 实际飞行轨迹（含每点高度 z 米，世界坐标） */
    public void setFlightTrail(float[] xs, float[] ys, float[] zs) {
        trailX = xs;
        trailY = ys;
        trailZ = zs;
        trailN = xs != null && ys != null ? Math.min(xs.length, ys.length) : 0;
        invalidate();
    }

    /** 规划器输出轨迹采样点（点云世界坐标，米） */
    public void setPlanPath(float[] xs, float[] ys) {
        setPlanPath(xs, ys, null);
    }

    /** 规划器输出轨迹采样点（含每点高度 z 米，世界坐标） */
    public void setPlanPath(float[] xs, float[] ys, float[] zs) {
        planX = xs;
        planY = ys;
        planZ = zs;
        planN = xs != null && ys != null ? Math.min(xs.length, ys.length) : 0;
        invalidate();
    }

    private boolean hasDevicePos() {
        return deviceMarkVisible && cloud != null && pointCount > 0 && scale > 0f;
    }

    private float deviceWorldX() {
        return deviceMeters ? deviceWx : (deviceMarkX - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
    }

    private float deviceWorldY() {
        return deviceMeters ? deviceWy : (deviceMarkY - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
    }

    /** 设备在点云帧中的高度（米），归一化帧无高度信息时按地面处理 */
    private float deviceWorldZ() {
        return deviceMeters ? deviceZ : 0f;
    }

    private float followShiftX() {
        if (viewMode == 0 || !hasDevicePos()) return 0f;
        float sx = projX(deviceWorldX(), deviceWorldY());
        return getWidth() / 2f - sx;
    }

    private float followShiftY() {
        if (viewMode == 0 || !hasDevicePos()) return 0f;
        float sy = projY(deviceWorldX(), deviceWorldY(), deviceWorldZ());
        return getHeight() / 2f - sy;
    }

    /** 同步已标注航点列表（归一化坐标 + 名称），在点云上以红色三角渲染（航向默认 0°） */
    public void setWaypoints(float[] xs, float[] ys, String[] labels) {
        setWaypoints(xs, ys, labels, null, null);
    }

    /** 同步已标注航点列表（含航向角，度），三角形箭头方向即航向角 */
    public void setWaypoints(float[] xs, float[] ys, String[] labels, float[] heads) {
        setWaypoints(xs, ys, labels, heads, null);
    }

    /** 同步已标注航点列表（含航向角与 Z 高度米），航点按三维坐标投影 */
    public void setWaypoints(float[] xs, float[] ys, String[] labels, float[] heads, float[] zs) {
        wpCount = xs != null ? xs.length : 0;
        wpNX = xs;
        wpNY = ys;
        wpLabels = labels;
        wpHeads = heads;
        wpZ = zs;
        invalidate();
    }

    /** 航向角（ENU 度，0°=+X 东）在屏幕上的旋转角：使向上三角指向航向方向。 */
    private float screenHeadingRotation(float wx, float wy, float wz, float headingDeg) {
        return waypointScreenRotation(wx, wy, wz, headingDeg);
    }

    /** 航点航向（ENU 米系弧度角，0°=+X 东）投影到屏幕的旋转角：使向上三角指向航向方向。 */
    private float waypointScreenRotation(float wx, float wy, float wz, float yawDeg) {
        float sx = projX(wx, wy);
        float sy = projY(wx, wy, wz);
        double h = Math.toRadians(yawDeg);
        float ex = projX(wx + (float) Math.cos(h), wy + (float) Math.sin(h));
        float ey = projY(wx + (float) Math.cos(h), wy + (float) Math.sin(h), wz);
        return (float) Math.toDegrees(Math.atan2(ey - sy, ex - sx)) + 90f;
    }

    private float waypointZ(int i) {
        return wpZ != null && i >= 0 && i < wpZ.length ? wpZ[i] : 0f;
    }

    private void drawWaypoints(Canvas canvas) {
        if (wpCount == 0 || cloud == null || scale <= 0f) return;
        // 航点与航线按各点实际高度投影到点云上
        for (int i = 1; i < wpCount; i++) {
            float ax = (wpNX[i - 1] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float ay = (wpNY[i - 1] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float az = waypointZ(i - 1);
            float bx = (wpNX[i] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float by = (wpNY[i] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float bz = waypointZ(i);
            canvas.drawLine(projX(ax, ay), projY(ax, ay, az),
                    projX(bx, by), projY(bx, by, bz), wpLine);
        }
        for (int i = 0; i < wpCount; i++) {
            float wx = (wpNX[i] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float wy = (wpNY[i] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float wz = waypointZ(i);
            float sx = projX(wx, wy);
            float sy = projY(wx, wy, wz);
            float gy = projY(wx, wy, 0f);
            if (gy - sy > 4f) {
                devicePaint.setStyle(Paint.Style.STROKE);
                devicePaint.setStrokeWidth(2f);
                devicePaint.setColor(0x88F04438);
                canvas.drawLine(sx, sy, sx, gy, devicePaint);
            }
            // 红色三角航点标记：箭头指向航向角（0° 朝北/屏幕上方）
            float head = wpHeads != null && i < wpHeads.length ? wpHeads[i] : 0f;
            canvas.save();
            canvas.rotate(waypointScreenRotation(wx, wy, wz, head), sx, sy);
            wpPath.reset();
            wpPath.moveTo(sx, sy - 13f);
            wpPath.lineTo(sx - 10f, sy + 10f);
            wpPath.lineTo(sx + 10f, sy + 10f);
            wpPath.close();
            devicePaint.setStyle(Paint.Style.FILL);
            devicePaint.setColor(0xCCF04438);
            canvas.drawPath(wpPath, devicePaint);
            devicePaint.setStyle(Paint.Style.STROKE);
            devicePaint.setStrokeWidth(2f);
            devicePaint.setColor(0xFFFFFFFF);
            canvas.drawPath(wpPath, devicePaint);
            canvas.restore();
            if (!compact && wpLabels != null && i < wpLabels.length && wpLabels[i] != null) {
                devicePaint.setStyle(Paint.Style.FILL);
                devicePaint.setTextSize(24f);
                canvas.drawText(wpLabels[i] + String.format(java.util.Locale.US, " %.1fm", wz),
                        sx + 13f, sy + 8f, devicePaint);
            }
        }
    }

    private void drawDeviceMark(Canvas canvas) {
        if (!deviceMarkVisible || cloud == null || scale <= 0f) return;
        float wx = deviceMeters ? deviceWx : (deviceMarkX - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float wy = deviceMeters ? deviceWy : (deviceMarkY - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float sx = projX(wx, wy);
        float sy = projY(wx, wy, deviceWorldZ());
        // 高度引线：地面落点到机体的竖线，直观体现离地高度
        float groundY = projY(wx, wy, 0f);
        if (groundY - sy > 6f) {
            devicePaint.setStyle(Paint.Style.STROKE);
            devicePaint.setStrokeWidth(2f);
            devicePaint.setColor(0x6615B77A);
            canvas.drawLine(sx, sy, sx, groundY, devicePaint);
        }
        canvas.save();
        canvas.rotate(screenHeadingRotation(wx, wy, deviceWorldZ(), deviceHeading), sx, sy);
        devicePath.reset();
        devicePath.moveTo(sx, sy - 16f);
        devicePath.lineTo(sx - 9f, sy + 11f);
        devicePath.lineTo(sx + 9f, sy + 11f);
        devicePath.close();
        devicePaint.setColor(deviceMarkColor);
        devicePaint.setStyle(Paint.Style.FILL);
        canvas.drawPath(devicePath, devicePaint);
        canvas.restore();
        if (!compact) {
            devicePaint.setTextSize(28f);
            canvas.drawText(deviceLabel, sx + 14f, sy + 10f, devicePaint);
        }
    }

    /** 归一化坐标是否落在点云世界范围内 */
    private boolean inCloudRange(float nx, float ny) {
        if (cloud == null || pointCount <= 0 || scale <= 0f) return false;
        float wx = (nx - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float wy = (ny - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        return wx >= minX && wx <= minX + worldW && wy >= minY && wy <= minY + worldH;
    }

    /** 由两点归一化坐标求世界 ENU 方向角（度，0°=+X 东，逆时针为正） */
    private float worldYawBetween(float nx1, float ny1, float nx2, float ny2) {
        float wx1 = (nx1 - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float wy1 = (ny1 - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float wx2 = (nx2 - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float wy2 = (ny2 - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        return (float) Math.toDegrees(Math.atan2(wy2 - wy1, wx2 - wx1));
    }

    /** 屏幕坐标 -> 共享归一化坐标（±MAP_RANGE_M 米帧）：反投影到 z=0 地面平面。 */
    private float[] screenToNorm(float sx, float sy) {
        updateCamera();
        float x = sx - followShiftX();
        float y = sy - followShiftY();
        float rx = (x - getWidth() / 2f - panX) / scale;
        float ry = -(y - getHeight() / 2f - panY) / (scale * Math.max(sinE, 0.05f));
        float xr = cyaw * rx + syaw * ry;
        float yr = -syaw * rx + cyaw * ry;
        float wx = xr + centerX;
        float wy = yr + centerY;
        return new float[]{0.5f + wx / (2f * RobotConfig.MAP_RANGE_M),
                0.5f + wy / (2f * RobotConfig.MAP_RANGE_M)};
    }

    /** 避障圈：以设备为圆心绘制半径圈，高亮圈内近处点云并标注半径/点数 */
    private void drawAvoidZone(Canvas canvas) {
        if (!showAvoid || avoidRadiusM <= 0f || !hasDevicePos()) return;
        float wx = deviceWorldX(), wy = deviceWorldY();
        float sx = projX(wx, wy);
        float sy = projY(wx, wy, 0f);
        float rPx = avoidRadiusM * scale;
        if (rPx < 6f) return;
        // 地面圆在三维视角下投影为椭圆
        Path ring = new Path();
        for (int i = 0; i <= 48; i++) {
            double a = 2.0 * Math.PI * i / 48.0;
            float px = wx + avoidRadiusM * (float) Math.cos(a);
            float py = wy + avoidRadiusM * (float) Math.sin(a);
            float qx = projX(px, py), qy = projY(px, py, 0f);
            if (i == 0) ring.moveTo(qx, qy);
            else ring.lineTo(qx, qy);
        }
        ring.close();
        canvas.drawPath(ring, avoidFill);
        canvas.drawPath(ring, avoidStroke);
        int stride = Math.max(1, pointCount / 25000);
        int hit = 0;
        float r2 = avoidRadiusM * avoidRadiusM;
        for (int i = 0; i < pointCount; i += stride) {
            if (zClip) {
                float z = cloud[i * 3 + 2];
                if (z < zClipLo || z > zClipHi) continue;
            }
            float dx = cloud[i * 3] - wx, dy = cloud[i * 3 + 1] - wy;
            if (dx * dx + dy * dy <= r2) {
                float px = projX(cloud[i * 3], cloud[i * 3 + 1]);
                float py = projY(cloud[i * 3], cloud[i * 3 + 1], cloud[i * 3 + 2]);
                canvas.drawCircle(px, py, 3.2f, avoidPoint);
                hit++;
            }
        }
        avoidObstacleCount = hit;
        if (!compact) {
            canvas.drawText(String.format(Locale.US, "避障 %.2fm · 圈内点云 %d",
                    avoidRadiusM, avoidObstacleCount), sx + rPx * 0.15f + 8f,
                    sy - rPx * 0.8f - 8f, avoidText);
        }
    }

    /** TF 坐标轴：设备位置绘制机体 X（前，红）/ Y（左，绿）轴与航向 */
    private void drawTfAxes(Canvas canvas) {
        if (!showTf || !hasDevicePos()) return;
        float wx = deviceWorldX(), wy = deviceWorldY();
        float sx = projX(wx, wy);
        float sy = projY(wx, wy, deviceWorldZ());
        float len = 48f;
        double h = Math.toRadians(deviceHeading);
        // deviceHeading 为 ENU 偏航角（0°=+X 东，逆时针）
        float fxw = (float) Math.cos(h), fyw = (float) Math.sin(h);
        float lxw = -fyw, lyw = fxw;
        float dx = projX(wx + fxw, wy + fyw) - sx;
        float dy = projY(wx + fxw, wy + fyw, deviceWorldZ()) - sy;
        float n = (float) Math.hypot(dx, dy);
        if (n > 1e-4f) { dx /= n; dy /= n; }
        float ldx = projX(wx + lxw, wy + lyw) - sx;
        float ldy = projY(wx + lxw, wy + lyw, deviceWorldZ()) - sy;
        float ln = (float) Math.hypot(ldx, ldy);
        if (ln > 1e-4f) { ldx /= ln; ldy /= ln; }
        tfPaint.setColor(0xFFEF4444);
        canvas.drawLine(sx, sy, sx + dx * len, sy + dy * len, tfPaint);
        tfPaint.setColor(0xFF22C55E);
        canvas.drawLine(sx, sy, sx + ldx * len * 0.8f, sy + ldy * len * 0.8f, tfPaint);
        tfText.setColor(0xFFF87171);
        canvas.drawText("X", sx + dx * (len + 8f), sy + dy * (len + 8f), tfText);
        tfText.setColor(0xFF4ADE80);
        canvas.drawText("Y", sx + ldx * (len * 0.8f + 8f), sy + ldy * (len * 0.8f + 8f), tfText);
    }

    private void drawPlanPath(Canvas canvas) {
        if (planN < 2 || cloud == null || scale <= 0f) return;
        Path p = new Path();
        for (int i = 0; i < planN; i++) {
            float sx = projX(planX[i], planY[i]);
            float sy = projY(planX[i], planY[i], pointZ(planZ, i));
            if (i == 0) p.moveTo(sx, sy);
            else p.lineTo(sx, sy);
        }
        canvas.drawPath(p, planPaint);
    }

    private void drawFlightTrail(Canvas canvas) {
        if (trailN < 2 || cloud == null || scale <= 0f) return;
        Path p = new Path();
        for (int i = 0; i < trailN; i++) {
            float sx = projX(trailX[i], trailY[i]);
            float sy = projY(trailX[i], trailY[i], pointZ(trailZ, i));
            if (i == 0) p.moveTo(sx, sy);
            else p.lineTo(sx, sy);
        }
        canvas.drawPath(p, trailPaint);
    }

    /** 轨迹点高度：缺失或 NaN 时按地面 0 投影（不跟随无人机高度） */
    private static float pointZ(float[] zs, int i) {
        if (zs == null || i < 0 || i >= zs.length) return 0f;
        float z = zs[i];
        return Float.isNaN(z) ? 0f : z;
    }

    @Override
    protected void onDraw(Canvas canvas) {
        canvas.drawColor(0xFF101828);
        boolean animating = advancePcdProgress();
        if (pointCount <= 0) {
            boolean receiving = pcdTotal > 0 && pcdShown >= 0 && pcdShown < pcdTotal;
            info.setTextAlign(Paint.Align.CENTER);
            canvas.drawText(receiving ? RECV_WAITING_TEXT : WAITING_TEXT + dotsSuffix(),
                    getWidth() / 2f, getHeight() / 2f - 30f, info);
            if (receiving) {
                drawPcdProgress(canvas, true);
            } else {
                info.setTextSize(24f);
                canvas.drawText("请确认机载 /home/cat/slam_data/3d_map/3dmap.pcd 存在且 robot_app_service 已运行",
                        getWidth() / 2f, getHeight() / 2f + 54f, info);
                info.setTextSize(30f);
            }
            info.setTextAlign(Paint.Align.LEFT);
            postInvalidateOnAnimation();
            return;
        }
        if (!fitDone) fitToView();
        updateCamera();
        if (dirty || cache == null || cacheW != getWidth() || cacheH != getHeight()) {
            renderCache();
        }
        float shiftX = followShiftX(), shiftY = followShiftY();
        canvas.save();
        canvas.translate(shiftX, shiftY);
        if (cache != null) {
            canvas.drawBitmap(cache, 0, 0, null);
        }
        drawAvoidZone(canvas);
        drawPadMark(canvas);
        drawTempMark(canvas);
        drawPlanPath(canvas);
        drawFlightTrail(canvas);
        drawWaypoints(canvas);
        drawTfAxes(canvas);
        drawDeviceMark(canvas);
        canvas.restore();
        drawHud(canvas);
        // 已有地图时收到新 meta（PCD_REFRESH 重发），刷新期间顶部叠加接收进度条
        drawPcdProgress(canvas, false);
        if (animating) postInvalidateOnAnimation();
    }

    /**
     * 点云接收进度条：居中文本（"接收点云数据 x/y 块 · n%"）+ 圆角横条。
     * centered 为 true 时画在视图中央（无地图首次接收），否则画在顶部 HUD 下方（地图刷新）。
     */
    private void drawPcdProgress(Canvas canvas, boolean centered) {
        if (compact) return;
        if (pcdTotal <= 0 || pcdShown < 0 || pcdShown >= pcdTotal) return;
        float cx = getWidth() / 2f;
        float w = Math.min(getWidth() * 0.6f, 560f);
        float barY = centered ? getHeight() / 2f + 10f : 188f;
        info.setTextAlign(Paint.Align.CENTER);
        info.setTextSize(24f);
        canvas.drawText(String.format(Locale.US, "接收点云数据 %d/%d 块 · %d%%",
                        pcdShown, pcdTotal, Math.round(pcdShown * 100f / pcdTotal)),
                cx, barY - 14f, info);
        info.setTextSize(30f);
        info.setTextAlign(Paint.Align.LEFT);
        canvas.drawRoundRect(cx - w / 2f, barY, cx + w / 2f, barY + 10f, 5f, 5f, progTrack);
        float fw = w * pcdShown / (float) pcdTotal;
        if (fw > 10f) {
            canvas.drawRoundRect(cx - w / 2f, barY, cx - w / 2f + fw, barY + 10f, 5f, 5f, progFill);
        }
    }

    /** 绿色临时航点标记：按偏航角旋转的箭头 + 白描边，随三维视角实时跟随。 */
    private void drawTempMark(Canvas canvas) {
        if (!hasTemp || pointCount <= 0) return;
        float d = getResources().getDisplayMetrics().density;
        float wx = (tempNX - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float wy = (tempNY - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float sx = projX(wx, wy);
        float sy = projY(wx, wy, tempH);
        // 目标点按实际高度投影，并画垂线落到地面（高度 0）便于辨认高度
        float gy = projY(wx, wy, 0f);
        if (gy - sy > 4f * d) {
            mark.setStyle(Paint.Style.STROKE);
            mark.setStrokeWidth(2f * d);
            mark.setColor(0xAA22C55E);
            canvas.drawLine(sx, gy, sx, sy, mark);
        }
        // 箭头指向偏航方向（ENU 度，与已标注航点一致）
        canvas.save();
        canvas.rotate(waypointScreenRotation(wx, wy, tempH, tempYaw), sx, sy);
        wpPath.reset();
        wpPath.moveTo(sx, sy - 13f * d);
        wpPath.lineTo(sx - 10f * d, sy + 10f * d);
        wpPath.lineTo(sx, sy + 4f * d);
        wpPath.lineTo(sx + 10f * d, sy + 10f * d);
        wpPath.close();
        mark.setStyle(Paint.Style.FILL);
        mark.setColor(0xFF22C55E);
        canvas.drawPath(wpPath, mark);
        mark.setStyle(Paint.Style.STROKE);
        mark.setStrokeWidth(2.5f * d);
        mark.setColor(0xFFFFFFFF);
        canvas.drawPath(wpPath, mark);
        canvas.restore();
        mark.setStyle(Paint.Style.FILL);
        if (!compact) {
            markText.setTextSize(14f * d);
            canvas.drawText(String.format(java.util.Locale.US, "临时点 %.1fm %.0f°", tempH, tempYaw),
                    sx + 12f * d, sy - 10f * d, markText);
        }
    }

    /** 蓝色停机坪标注：世界坐标 (0,0) 处圆点 + "停机坪"文字，随三维视角实时跟随。 */
    private void drawPadMark(Canvas canvas) {
        if (!padVisible || pointCount <= 0) return;
        float d = getResources().getDisplayMetrics().density;
        float sx = projX(0f, 0f);
        float sy = projY(0f, 0f, 0f);
        mark.setStyle(Paint.Style.FILL);
        mark.setColor(0xFFFFFFFF);
        canvas.drawCircle(sx, sy, 4f * d, mark);
        mark.setStyle(Paint.Style.STROKE);
        mark.setStrokeWidth(2f * d);
        mark.setColor(0xFFFFFFFF);
        canvas.drawCircle(sx, sy, 4f * d, mark);
        mark.setStyle(Paint.Style.FILL);
        if (!compact) {
            padText.setTextSize(14f * d);
            canvas.drawText("停机坪", sx + 10f * d, sy - 10f * d, padText);
        }
    }

    private void renderCache() {
        cacheW = getWidth();
        cacheH = getHeight();
        if (cacheW <= 0 || cacheH <= 0) return;
        if (cache == null || cache.getWidth() != cacheW || cache.getHeight() != cacheH) {
            cache = Bitmap.createBitmap(cacheW, cacheH, Bitmap.Config.RGB_565);
        }
        Canvas c = new Canvas(cache);
        c.drawColor(0xFF101828);
        updateCamera();
        float halfW = cacheW * 0.5f + panX;
        float halfH = cacheH * 0.5f + panY;
        drawWorldGrid(c, halfW, halfH);
        // 单帧最多绘制约 6 万点，超出按步长抽稀（旋转/缩放保持流畅）
        int stride = (pointCount + 59999) / 60000;
        for (int i = 0; i < pointCount; i += stride) {
            float z = cloud[i * 3 + 2];
            if (zClip && (z < zClipLo || z > zClipHi)) continue;
            float xr = cloud[i * 3] - centerX;
            float yr = cloud[i * 3 + 1] - centerY;
            float rx = cyaw * xr - syaw * yr;
            float ry = syaw * xr + cyaw * yr;
            float sx = halfW + rx * scale;
            float sy = halfH - (ry * sinE + z * cosE) * scale;
            dot.setColor(colors[i]);
            c.drawPoint(sx, sy, dot);
        }
        dirty = false;
    }

    private void drawHud(Canvas canvas) {
        if (compact) return;
        info.setTextAlign(Paint.Align.LEFT);
        // 任务视图（作业地图）将 HUD 信息移到左下角，避免遮挡顶部控制栏
        float line1Y = hudBottom ? getHeight() - 90f : 96f;
        float line2Y = hudBottom ? getHeight() - 42f : 144f;
        if (zClip) {
            canvas.drawText(String.format(Locale.US,
                            "点云地图 · 高度裁剪 %.1fm ~ %.1fm（全云 %.1fm ~ %.1fm）· 范围 %.0fm x %.0fm",
                            zClipLo, zClipHi, zMin, zMax, worldW, worldH),
                    42f, line1Y, info);
        } else {
            canvas.drawText(String.format(Locale.US,
                            "点云地图 · 高度 %.1fm ~ %.1fm · 范围 %.0fm x %.0fm",
                            zMin, zMax, worldW, worldH),
                    42f, line1Y, info);
        }
        String viewName = viewMode == 0 ? "全图" : (viewMode == 1 ? "跟随设备" : "机头朝上");
        canvas.drawText((pickMode ? "按下拖拽定偏航 · " : "")
                + "单指旋转 · 双指缩放/平移 · 双击复位 · 视角:" + viewName, 42f, line2Y, info);
    }

    @Override
    public boolean onGenericMotionEvent(MotionEvent event) {
        // 鼠标/触控板滚轮：按屏幕中心缩放（而不是上下旋转视角）
        if (event.getActionMasked() == MotionEvent.ACTION_SCROLL) {
            float v = event.getAxisValue(MotionEvent.AXIS_VSCROLL);
            if (v == 0f) v = event.getAxisValue(MotionEvent.AXIS_HSCROLL);
            if (v != 0f) {
                zoomAt(event.getX(), event.getY(), v > 0f ? 1.12f : 1f / 1.12f);
                return true;
            }
        }
        return super.onGenericMotionEvent(event);
    }

    /** 围绕指定屏幕点缩放，保持该点对应的世界位置不动 */
    private void zoomAt(float fx0, float fy0, float factor) {
        float old = scale;
        float next = Math.max(MIN_SCALE, Math.min(MAX_SCALE, old * factor));
        if (next == old) return;
        float k = next / old;
        float fx = fx0 - getWidth() / 2f;
        float fy = fy0 - getHeight() / 2f;
        panX = fx - (fx - panX) * k;
        panY = fy - (fy - panY) * k;
        scale = next;
        userViewAdjusted = true;
        dirty = true;
        invalidate();
    }

    @Override
    public boolean onTouchEvent(MotionEvent event) {
        scaleDetector.onTouchEvent(event);
        int action = event.getActionMasked();
        // 取点模式单指手势：按下确定航点位置并预览标记，拖拽方向确定偏航角，抬起提交
        if (pickMode && event.getPointerCount() == 1 && !multiTouch) {
            if (action == MotionEvent.ACTION_DOWN) {
                pickDownX = event.getX();
                pickDownY = event.getY();
                pickDragging = false;
                float[] n = screenToNorm(pickDownX, pickDownY);
                pickDownNX = n[0];
                pickDownNY = n[1];
                if (inCloudRange(pickDownNX, pickDownNY)) {
                    tempNX = pickDownNX;
                    tempNY = pickDownNY;
                    hasTemp = true;
                    dirty = true;
                    invalidate();
                }
            } else if (action == MotionEvent.ACTION_MOVE) {
                if (inCloudRange(pickDownNX, pickDownNY)) {
                    float dx = event.getX() - pickDownX;
                    float dy = event.getY() - pickDownY;
                    if (!pickDragging && Math.hypot(dx, dy) > 8f) pickDragging = true;
                    if (pickDragging) {
                        float[] nu = screenToNorm(event.getX(), event.getY());
                        tempYaw = worldYawBetween(pickDownNX, pickDownNY, nu[0], nu[1]);
                        dirty = true;
                        invalidate();
                    }
                }
            } else if (action == MotionEvent.ACTION_UP) {
                if (pickDragging && inCloudRange(pickDownNX, pickDownNY)) {
                    float[] nu = screenToNorm(event.getX(), event.getY());
                    tempYaw = worldYawBetween(pickDownNX, pickDownNY, nu[0], nu[1]);
                    tempNX = pickDownNX;
                    tempNY = pickDownNY;
                    hasTemp = true;
                    pickDragging = false;
                    dirty = true;
                    invalidate();
                    if (pickListener != null) pickListener.onPointPick(tempNX, tempNY, tempYaw);
                    return true;
                }
                pickDragging = false;
            } else if (action == MotionEvent.ACTION_CANCEL) {
                pickDragging = false;
            }
        }
        if (action == MotionEvent.ACTION_DOWN) {
            multiTouch = false;
            hasMulti = false;
        } else if (action == MotionEvent.ACTION_POINTER_DOWN) {
            multiTouch = true;
            hasMulti = false;
        }
        if (multiTouch && event.getPointerCount() >= 2) {
            int n = event.getPointerCount();
            float cx = 0f, cy = 0f;
            for (int i = 0; i < n; i++) {
                cx += event.getX(i);
                cy += event.getY(i);
            }
            cx /= n;
            cy /= n;
            if (action == MotionEvent.ACTION_MOVE && hasMulti) {
                panX += cx - lastMultiX;
                panY += cy - lastMultiY;
                userViewAdjusted = true;
                dirty = true;
                invalidate();
            }
            lastMultiX = cx;
            lastMultiY = cy;
            hasMulti = true;
        }
        if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
            multiTouch = false;
            hasMulti = false;
        }
        gestureDetector.onTouchEvent(event);
        return true;
    }
}
