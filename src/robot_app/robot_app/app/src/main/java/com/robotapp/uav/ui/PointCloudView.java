package com.robotapp.uav.ui;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.AttributeSet;
import android.view.GestureDetector;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * 已采点云视图：
 * - 真实点云（xyz 平铺，机载米坐标）绕原点 (0,0,0) 三维查看：
 *   单指拖动绕 Z 轴（水平）/X 轴（垂直）旋转，双指捏合缩放，双击复位初始视角；
 *   原点固定投影到屏幕中心，初始比例按含原点的投影包围盒自适应；
 * - 无真实数据时按 seed 生成伪随机点云做俯视渲染（采集数据缩略图 mediaCloudThumb）。
 */
public class PointCloudView extends View {

    private static class Pt {
        float x, y, z;
        int color;
    }

    /** 取点回调：返回点击位置在地面(z=0)的机载 ENU 米坐标。 */
    public interface OnPointPickListener {
        void onPointPick(float wx, float wy);
    }

    private boolean pickMode;
    private OnPointPickListener pickListener;
    private float[] wpWx, wpWy, wpWz, wpYaw;
    private String[] wpLabels;
    private int wpCount;
    private final Paint wpLinePaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint wpPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint wpText = new Paint(Paint.ANTI_ALIAS_FLAG);

    private final Paint dotPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint gridPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    /** 原点标注画笔：绿色十字 + 圆点 + 文字 */
    private final Paint originPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final List<Pt> points = new ArrayList<>();
    /** 真实点云数据（xyz 平铺，机载米坐标）；非空时优先渲染真实数据 */
    private float[] cloudXyz;
    /** 单帧最大绘制点数（超出按步长抽稀） */
    private static final int MAX_DRAW_POINTS = 20000;
    private long seed;
    private int pointCount;
    private boolean dirty = true;
    private int viewWidth;
    private int viewHeight;

    // 转台式正交投影：只允许绕世界 Z 轴的 yaw 与俯仰角 pitch，禁止 roll（画面永不倾斜）
    private static final float DEFAULT_YAW = 45f;
    private static final float DEFAULT_PITCH = 55f;
    private static final float PITCH_MIN = 5f;
    private static final float PITCH_MAX = 90f;

    // 旋转/缩放状态：原点 (0,0,0) 居中，不平移
    private GestureDetector gesture;
    private ScaleGestureDetector scaleGesture;
    /** 水平拖动：绕世界 Z 轴偏航角（度） */
    private float yawDeg = DEFAULT_YAW;
    /** 垂直拖动：俯仰角（度，90=正俯视），限制 5~90 避免翻转 */
    private float pitchDeg = DEFAULT_PITCH;
    /** 双指缩放系数 */
    private float zoom = 1f;
    /** 双指平移（屏幕像素偏移） */
    private float panX = 0f, panY = 0f;
    /** 单指/双指触控跟踪 */
    private float downX, downY, lastX, lastY, multiMidX, multiMidY;
    private boolean dragging, multiPanning;
    private int touchSlop;
    /** 自适应基准比例（初始视角下含原点的投影包围盒适配视口） */
    private float baseScale = 1f;
    private boolean needFit = true;
    /** 每像素旋转角（度） */
    private static final float ROT_PER_PX = 0.4f;
    private static final float MIN_ZOOM = 0.25f;
    private static final float MAX_ZOOM = 6f;

    /** 抽稀后的真实点云（机载米坐标）与高度渐变色 */
    private float[] cloudPts;
    private int[] cloudColors;
    private int cloudN;
    /** 全点云高度范围 */
    private float cloudZMin, cloudZMax;
    /** 高度裁剪：启用后只绘制 [clipLo, clipHi] 内点云，并按该区间重新归一化高度渐变色 */
    private boolean zClip;
    private float clipLo, clipHi;
    /** 设备位姿/TF/视角：0=全图俯视 1=跟随设备 2=机头朝上 */
    private boolean showTf = true;
    private int viewMode = 0;
    private boolean deviceValid;
    private float deviceX, deviceY, deviceHeading;
    private String deviceLabel = "Uav";
    private final Paint tfPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint tfText = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint devPaint = new Paint(Paint.ANTI_ALIAS_FLAG);

    public PointCloudView(Context context) {
        super(context);
        init();
    }

    public PointCloudView(Context context, AttributeSet attrs) {
        super(context, attrs);
        init();
    }

    private void init() {
        gridPaint.setColor(0x33FFFFFF);
        gridPaint.setStrokeWidth(dp(1));
        originPaint.setColor(0xFF22C55E);
        originPaint.setStyle(Paint.Style.FILL_AND_STROKE);
        originPaint.setShadowLayer(4f, 0f, 0f, 0xCC101828);
        wpLinePaint.setStyle(Paint.Style.STROKE);
        wpLinePaint.setStrokeWidth(dp(1.5f));
        wpLinePaint.setColor(0x99FF6B6B);
        wpPaint.setStyle(Paint.Style.FILL);
        wpText.setColor(0xFFFFE58F);
        wpText.setTextSize(dp(12f));
        wpText.setShadowLayer(4f, 0f, 0f, 0xCC101828);
        touchSlop = android.view.ViewConfiguration.get(getContext()).getScaledTouchSlop();
        gesture = new GestureDetector(getContext(), new GestureDetector.SimpleOnGestureListener() {
            @Override
            public boolean onDown(MotionEvent e) { return true; }

            @Override
            public boolean onScroll(MotionEvent e1, MotionEvent e2, float dx, float dy) {
                return false; // 拖动旋转/双指平移在 onTouchEvent 里按真实手指位移处理
            }

            @Override
            public boolean onDoubleTap(MotionEvent e) {
                // 双击复位：初始视角 + 1x 缩放 + 平移归零，并按当前点云重新自适应基准比例
                yawDeg = DEFAULT_YAW;
                pitchDeg = DEFAULT_PITCH;
                zoom = 1f;
                panX = 0f;
                panY = 0f;
                needFit = true;
                invalidate();
                return true;
            }

            @Override
            public boolean onSingleTapUp(MotionEvent e) {
                if (!pickMode || pickListener == null || cloudXyz == null
                        || viewWidth <= 0 || viewHeight <= 0) {
                    return super.onSingleTapUp(e);
                }
                // 优先拾取点击处最近的可见点云点（保留其真实平面位置）；附近无点时退回地面反投影
                float[] w = pickNearestCloudPoint(e.getX(), e.getY());
                if (w == null) w = screenToWorldGround(e.getX(), e.getY());
                if (w != null) pickListener.onPointPick(w[0], w[1]);
                return true;
            }
        });
        scaleGesture = new ScaleGestureDetector(getContext(),
                new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                    @Override
                    public boolean onScale(ScaleGestureDetector d) {
                        zoom = clamp(zoom * d.getScaleFactor(), MIN_ZOOM, MAX_ZOOM);
                        invalidate();
                        return true;
                    }
                });
    }

    private static float clamp(float v, float lo, float hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private float dp(float v) {
        return v * getResources().getDisplayMetrics().density;
    }

    public void setSeed(long seed) {
        this.seed = seed;
        dirty = true;
        invalidate();
    }

    public void setPointCount(int pointCount) {
        this.pointCount = pointCount;
        dirty = true;
        invalidate();
    }

    /** 真实点云数据（xyz 平铺，机载米坐标）：传入后覆盖 seed 演示模式；传 null 清除。
     *  定时刷新仅更新数据，保留用户当前的旋转/缩放；需要复位时调用 resetView()。 */
    public void setCloud(float[] xyz, int count) {
        cloudXyz = (xyz != null && count > 0) ? xyz : null;
        cloudN = 0;
        cloudPts = null;
        cloudColors = null;
        if (cloudXyz == null) {
            invalidate();
            return;
        }
        float minZ = Float.MAX_VALUE, maxZ = -Float.MAX_VALUE;
        for (int i = 0; i + 2 < cloudXyz.length; i += 3) {
            float z = cloudXyz[i + 2];
            if (z < minZ) minZ = z;
            if (z > maxZ) maxZ = z;
        }
        cloudZMin = minZ;
        cloudZMax = maxZ;
        if (zClip) {
            // 新数据沿用已有裁剪区间（越界则收敛到新范围；完全错开则取消裁剪）
            clipLo = Math.max(cloudZMin, Math.min(cloudZMax, clipLo));
            clipHi = Math.max(cloudZMin, Math.min(cloudZMax, clipHi));
            if (clipHi - clipLo < 1e-3f) zClip = false;
        }
        rebuildCloud();
        invalidate();
    }

    /** 复位视角：初始朝向 + 1x 缩放，并按当前点云重新自适应基准比例。 */
    public void resetView() {
        yawDeg = DEFAULT_YAW;
        pitchDeg = DEFAULT_PITCH;
        zoom = 1f;
        needFit = true;
        invalidate();
    }

    /** 开/关点击取点模式：开启后单击点云返回地面(z=0)世界坐标。 */
    public void setPickMode(boolean on) {
        pickMode = on;
    }

    public void setOnPointPickListener(OnPointPickListener l) {
        pickListener = l;
    }

    /** 同步航点（世界 ENU 米坐标 + 高度米 + 名称 + 航向角 w 度），按当前三维投影绘制。 */
    public void setWaypoints(float[] xs, float[] ys, String[] labels, float[] zs, float[] yaws) {
        wpCount = xs != null && ys != null ? Math.min(xs.length, ys.length) : 0;
        wpWx = xs;
        wpWy = ys;
        wpLabels = labels;
        wpWz = zs;
        wpYaw = yaws;
        invalidate();
    }

    public void setWaypoints(float[] xs, float[] ys, String[] labels, float[] zs) {
        setWaypoints(xs, ys, labels, zs, null);
    }

    /** 清空航点叠加层。 */
    public void clearWaypoints() {
        wpCount = 0;
        wpWx = wpWy = wpWz = wpYaw = null;
        wpLabels = null;
        invalidate();
    }

    public boolean hasCloudData() { return cloudXyz != null; }

    /** 设备位姿（SLAM ENU 米坐标与航向罗盘角度，0°=北），用于 TF 与跟随视角 */
    public void setDevicePositionMeters(float x, float y, float headingDeg, String label) {
        if (Float.isNaN(x) || Float.isNaN(y)) {
            deviceValid = false;
        } else {
            deviceX = x;
            deviceY = y;
            deviceHeading = headingDeg;
            deviceValid = true;
            deviceLabel = label != null ? label : "Uav";
        }
        invalidate();
    }

    public void setShowTf(boolean on) {
        showTf = on;
        invalidate();
    }

    public boolean isShowTf() { return showTf; }

    public void setViewMode(int mode) {
        viewMode = ((mode % 3) + 3) % 3;
        invalidate();
    }

    public int getViewMode() { return viewMode; }

    private float centerWorldX() {
        return (viewMode != 0 && deviceValid) ? deviceX : 0f;
    }

    private float centerWorldY() {
        return (viewMode != 0 && deviceValid) ? deviceY : 0f;
    }

    private float effectiveYaw() {
        // 机头朝上：让设备当前 ENU 航向指向屏幕上方（屏幕纵轴为 -y）
        return (viewMode == 2 && deviceValid) ? (90f - deviceHeading) : yawDeg;
    }
    public float getZMin() { return cloudZMin; }
    public float getZMax() { return cloudZMax; }
    public boolean isZClipActive() { return zClip; }
    public float getClipLo() { return zClip ? clipLo : cloudZMin; }
    public float getClipHi() { return zClip ? clipHi : cloudZMax; }

    /** 设置高度显示范围（米）：范围外点不绘制，并按 [lo, hi] 重新归一化 Z 轴渐变色后立即重绘。 */
    public void setZRange(float lo, float hi) {
        if (cloudXyz == null) return;
        float l = Math.max(cloudZMin, Math.min(cloudZMax, Math.min(lo, hi)));
        float h = Math.max(cloudZMin, Math.min(cloudZMax, Math.max(lo, hi)));
        if (h - l < 1e-3f) {
            h = Math.min(cloudZMax, l + 1e-3f);
            l = Math.max(cloudZMin, h - 1e-3f);
        }
        boolean full = l <= cloudZMin + 1e-4f && h >= cloudZMax - 1e-4f;
        zClip = !full;
        clipLo = l;
        clipHi = h;
        rebuildCloud();
        invalidate();
    }

    /** 取消高度裁剪：恢复全云范围与全云高度着色。 */
    public void resetZRange() {
        zClip = false;
        if (cloudXyz != null) rebuildCloud();
        invalidate();
    }

    /** 按当前显示高度范围重建抽稀点云与 Z 渐变色。 */
    private void rebuildCloud() {
        if (cloudXyz == null) return;
        float lo = zClip ? clipLo : cloudZMin;
        float hi = zClip ? clipHi : cloudZMax;
        float span = Math.max(hi - lo, 1e-3f);
        int total = cloudXyz.length / 3;
        int inRange = 0;
        for (int i = 0; i + 2 < cloudXyz.length; i += 3) {
            float z = cloudXyz[i + 2];
            if (!zClip || (z >= lo && z <= hi)) inRange++;
        }
        int stride = Math.max(1, inRange / MAX_DRAW_POINTS);
        int m = 0;
        for (int i = 0; i + 2 < cloudXyz.length; i += 3 * stride) {
            float z = cloudXyz[i + 2];
            if (zClip && (z < lo || z > hi)) continue;
            m++;
        }
        if (m > total) m = total;
        cloudPts = new float[m * 3];
        cloudColors = new int[m];
        int idx = 0;
        for (int i = 0; i + 2 < cloudXyz.length; i += 3 * stride) {
            float z = cloudXyz[i + 2];
            if (zClip && (z < lo || z > hi)) continue;
            cloudPts[idx * 3] = cloudXyz[i];
            cloudPts[idx * 3 + 1] = cloudXyz[i + 1];
            cloudPts[idx * 3 + 2] = z;
            cloudColors[idx] = colorFor((z - lo) / span);
            idx++;
        }
        cloudN = idx;
    }

    @Override
    protected void onSizeChanged(int w, int h, int oldw, int oldh) {
        super.onSizeChanged(w, h, oldw, oldh);
        viewWidth = w;
        viewHeight = h;
        needFit = true;
        dirty = true;
    }

    private void build() {
        points.clear();
        buildFromSeed();
        dirty = false;
    }

    private void buildFromSeed() {
        Random r = new Random(seed);
        int n = Math.max(pointCount, 1);
        for (int i = 0; i < n; i++) {
            Pt p = new Pt();
            p.x = r.nextFloat();
            p.y = r.nextFloat();
            p.z = r.nextFloat();
            p.color = colorFor(p.z);
            points.add(p);
        }
    }

    /** 高度渐变：Blue -> Cyan -> Green -> Yellow -> Red */
    private int colorFor(float t) {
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

    /** 初始视角自适应：按当前点云的平面半径与高度投影包围盒适配视口（缩放计算基准） */
    private void computeFit() {
        float maxR = 0f, maxAbsZ = 0f;
        for (int i = 0; i < cloudN; i++) {
            float x = cloudPts[i * 3];
            float y = cloudPts[i * 3 + 1];
            float z = cloudPts[i * 3 + 2];
            float r = (float) Math.hypot(x, y);
            if (r > maxR) maxR = r;
            if (Math.abs(z) > maxAbsZ) maxAbsZ = Math.abs(z);
        }
        if (viewWidth > 0 && viewHeight > 0) {
            float inset = dp(16);
            float half = Math.min(viewWidth - inset * 2, viewHeight - inset * 2) / 2f;
            float sinP = (float) Math.sin(Math.toRadians(pitchDeg));
            float cosP = (float) Math.cos(Math.toRadians(pitchDeg));
            float maxPx = maxR;
            float maxPy = maxR * sinP + maxAbsZ * cosP;
            baseScale = half / Math.max(Math.max(maxPx, maxPy), 1e-3f);
        }
        needFit = false;
    }

    @Override
    protected void onDraw(Canvas canvas) {
        if (dirty) build();
        int w = viewWidth, h = viewHeight;
        if (w <= 0 || h <= 0) return;
        float step = dp(18);
        for (float gx = 0; gx < w; gx += step) {
            canvas.drawLine(gx, 0, gx, h, gridPaint);
        }
        for (float gy = 0; gy < h; gy += step) {
            canvas.drawLine(0, gy, w, gy, gridPaint);
        }
        if (cloudXyz != null) {
            drawCloud(canvas);
            return;
        }
        // seed 演示模式：俯视渲染（缩略图无需交互）
        float dotR = dp(2.5f);
        float inset = dp(10);
        for (Pt p : points) {
            float x = inset + p.x * (w - inset * 2);
            float y = inset + p.y * (h - inset * 2);
            dotPaint.setColor(p.color);
            canvas.drawCircle(x, y, dotR, dotPaint);
        }
    }

    /** 世界 ENU 米坐标 -> 屏幕坐标（与 drawCloud 使用完全相同的转台投影与缩放） */
    private boolean worldToScreen(float wx, float wy, float wz, float[] out) {
        if (viewWidth <= 0 || viewHeight <= 0 || cloudN <= 0) return false;
        if (needFit) computeFit();
        float scale = baseScale * zoom;
        if (scale <= 0f) return false;
        float effYaw = effectiveYaw();
        float cosYaw = (float) Math.cos(Math.toRadians(effYaw));
        float sinYaw = (float) Math.sin(Math.toRadians(effYaw));
        float cosPitch = (float) Math.cos(Math.toRadians(pitchDeg));
        float sinPitch = (float) Math.sin(Math.toRadians(pitchDeg));
        float dx = wx - centerWorldX(), dy = wy - centerWorldY();
        float rx = cosYaw * dx - sinYaw * dy;
        float ry = sinYaw * dx + cosYaw * dy;
        out[0] = viewWidth / 2f + panX + rx * scale;
        out[1] = viewHeight / 2f + panY - (ry * sinPitch + wz * cosPitch) * scale;
        return true;
    }

    /** 屏幕点击拾取：返回距离点击位置最近且在阈值内的点云世界坐标（米）。 */
    private float[] pickNearestCloudPoint(float sx, float sy) {
        if (cloudXyz == null || cloudN <= 0 || viewWidth <= 0 || viewHeight <= 0) return null;
        if (needFit) computeFit();
        float scale = baseScale * zoom;
        if (scale <= 0f) return null;
        float effYaw = effectiveYaw();
        float cosYaw = (float) Math.cos(Math.toRadians(effYaw));
        float sinYaw = (float) Math.sin(Math.toRadians(effYaw));
        float cosPitch = (float) Math.cos(Math.toRadians(pitchDeg));
        float sinPitch = (float) Math.sin(Math.toRadians(pitchDeg));
        float cx = viewWidth / 2f + panX, cy = viewHeight / 2f + panY;
        float cwx = centerWorldX(), cwy = centerWorldY();
        float bestD2 = dp(42f) * dp(42f);
        float bestX = 0f, bestY = 0f;
        boolean found = false;
        for (int i = 0; i < cloudN; i++) {
            float x = cloudPts[i * 3] - cwx;
            float y = cloudPts[i * 3 + 1] - cwy;
            float z = cloudPts[i * 3 + 2];
            float rx = x * cosYaw - y * sinYaw;
            float ry = x * sinYaw + y * cosYaw;
            float px = cx + rx * scale;
            float py = cy - (ry * sinPitch + z * cosPitch) * scale;
            float ddx = px - sx, ddy = py - sy;
            float d2 = ddx * ddx + ddy * ddy;
            if (d2 < bestD2) {
                bestD2 = d2;
                bestX = cloudPts[i * 3];
                bestY = cloudPts[i * 3 + 1];
                found = true;
            }
        }
        return found ? new float[]{bestX, bestY} : null;
    }

    /** 屏幕坐标 -> 地面(z=0) ENU 米坐标（worldToScreen 在 z=0 平面上的解析逆变换）。 */
    private float[] screenToWorldGround(float sx, float sy) {
        if (viewWidth <= 0 || viewHeight <= 0 || cloudN <= 0) return null;
        if (needFit) computeFit();
        float scale = baseScale * zoom;
        if (scale <= 0f) return null;
        float u = (sx - (viewWidth / 2f + panX)) / scale;
        float v = (sy - (viewHeight / 2f + panY)) / scale;
        float effYaw = effectiveYaw();
        float cosYaw = (float) Math.cos(Math.toRadians(effYaw));
        float sinYaw = (float) Math.sin(Math.toRadians(effYaw));
        float sinPitch = (float) Math.sin(Math.toRadians(pitchDeg));
        if (sinPitch < 0.05f) sinPitch = 0.05f;
        float rx = u;
        float ry = -v / sinPitch;
        float x0 = cosYaw * rx + sinYaw * ry + centerWorldX();
        float y0 = -sinYaw * rx + cosYaw * ry + centerWorldY();
        return new float[]{x0, y0};
    }

    /** 绘制已标记航点：地面落点 + 竖直引线 + 高度处三角标记与名称，与点云共用同一投影。 */
    private void drawWaypoints(Canvas canvas) {
        if (wpCount <= 0 || cloudXyz == null || cloudN <= 0) return;
        float[] ground = new float[2];
        float[] top = new float[2];
        float d = dp(1f);
        for (int i = 0; i < wpCount; i++) {
            float wx = wpWx[i];
            float wy = wpWy[i];
            float wz = wpWz != null && i < wpWz.length ? wpWz[i] : 0f;
            if (!worldToScreen(wx, wy, 0f, ground)) continue;
            if (!worldToScreen(wx, wy, wz, top)) continue;
            // 地面落点：红圈白心，表示点击/记录的平面位置
            wpPaint.setStyle(Paint.Style.STROKE);
            wpPaint.setStrokeWidth(2f * d);
            wpPaint.setColor(0xFFFFFFFF);
            canvas.drawCircle(ground[0], ground[1], 5f * d, wpPaint);
            wpPaint.setColor(0xFFFF4D4F);
            canvas.drawCircle(ground[0], ground[1], 3f * d, wpPaint);
            // 航向箭头（地面投影，按 yaw 方向绘制 1.2m 长）
            float yaw = wpYaw != null && i < wpYaw.length ? wpYaw[i] : 0f;
            float dirX = Float.NaN, dirY = Float.NaN;
            if (wpYaw != null) {
                float rad = (float) Math.toRadians(yaw);
                float[] tip = new float[2];
                if (worldToScreen(wx + (float) Math.cos(rad) * 1.2f,
                        wy + (float) Math.sin(rad) * 1.2f, 0f, tip)) {
                    dirX = tip[0];
                    dirY = tip[1];
                    canvas.drawLine(ground[0], ground[1], dirX, dirY, wpLinePaint);
                    // 箭头两翼
                    float vx = dirX - ground[0], vy = dirY - ground[1];
                    float len = (float) Math.hypot(vx, vy);
                    if (len > 1e-3f) {
                        float ux = vx / len, uy = vy / len;
                        float ax = dirX - ux * 12f * d, ay = dirY - uy * 12f * d;
                        float px = -uy * 6f * d, py = ux * 6f * d;
                        canvas.drawLine(dirX, dirY, ax + px, ay + py, wpLinePaint);
                        canvas.drawLine(dirX, dirY, ax - px, ay - py, wpLinePaint);
                    }
                }
            }
            // 竖直引线连接到航点高度
            canvas.drawLine(ground[0], ground[1], top[0], top[1], wpLinePaint);
            // 航点高度处红色三角
            android.graphics.Path p = new android.graphics.Path();
            p.moveTo(top[0], top[1] - 13f * d);
            p.lineTo(top[0] - 9f * d, top[1] + 9f * d);
            p.lineTo(top[0] + 9f * d, top[1] + 9f * d);
            p.close();
            wpPaint.setStyle(Paint.Style.FILL);
            wpPaint.setColor(0xFFFF4D4F);
            canvas.drawPath(p, wpPaint);
            wpPaint.setStyle(Paint.Style.STROKE);
            wpPaint.setStrokeWidth(1.5f * d);
            wpPaint.setColor(0xFFFFFFFF);
            canvas.drawPath(p, wpPaint);
            if (wpLabels != null && i < wpLabels.length && wpLabels[i] != null) {
                String text = wpYaw != null
                        ? String.format(Locale.US, "%s %.0f°", wpLabels[i], yaw)
                        : wpLabels[i];
                canvas.drawText(text, top[0] + 11f * d, top[1] + 6f * d, wpText);
            }
        }
    }

    /** 真实点云渲染：转台式正交投影（只含 yaw 与 pitch），原点固定屏幕中心，支持双指缩放 */
    private void drawCloud(Canvas canvas) {
        if (cloudN == 0) return;
        if (needFit) computeFit();
        float effYaw = effectiveYaw();
        float cosYaw = (float) Math.cos(Math.toRadians(effYaw));
        float sinYaw = (float) Math.sin(Math.toRadians(effYaw));
        float cosPitch = (float) Math.cos(Math.toRadians(pitchDeg));
        float sinPitch = (float) Math.sin(Math.toRadians(pitchDeg));
        float scale = baseScale * zoom;
        float cx = viewWidth / 2f + panX;
        float cy = viewHeight / 2f + panY;
        float cwx = centerWorldX(), cwy = centerWorldY();
        float dotR = dp(2.5f);
        for (int i = 0; i < cloudN; i++) {
            float x = cloudPts[i * 3] - cwx;
            float y = cloudPts[i * 3 + 1] - cwy;
            float z = cloudPts[i * 3 + 2];
            // 绕世界 Z 轴偏航（yaw）
            float rx = x * cosYaw - y * sinYaw;
            float ry = x * sinYaw + y * cosYaw;
            // 俯仰（pitch）只压缩地面纵深并抬升高度，不引入画面 roll
            float sx = cx + rx * scale;
            float sy = cy - (ry * sinPitch + z * cosPitch) * scale;
            dotPaint.setColor(cloudColors[i]);
            canvas.drawCircle(sx, sy, dotR, dotPaint);
        }
        // 原点标注：(0,0,0) 固定投影，旋转/缩放不动
        drawWaypoints(canvas);
        drawTfAndDevice(canvas);
        float[] o = new float[2];
        boolean originVisible = worldToScreen(0f, 0f, 0f, o);
        if (originVisible) {
            originPaint.setStrokeWidth(dp(1.5f));
            canvas.drawLine(o[0] - dp(10), o[1], o[0] + dp(10), o[1], originPaint);
            canvas.drawLine(o[0], o[1] - dp(10), o[0], o[1] + dp(10), originPaint);
            originPaint.setStyle(Paint.Style.FILL);
            canvas.drawCircle(o[0], o[1], dp(4), originPaint);
            originPaint.setTextSize(dp(11));
            canvas.drawText("原点 (0,0,0)", o[0] + dp(12), o[1] - dp(10), originPaint);
            originPaint.setStyle(Paint.Style.FILL_AND_STROKE);
        }
    }

    /** 设备标记与 TF 坐标轴：X 前(红)/Y 左(绿) 及朝向三角 */
    private void drawTfAndDevice(Canvas canvas) {
        if (!deviceValid) return;
        float[] pos = new float[2];
        if (!worldToScreen(deviceX, deviceY, 0f, pos)) return;
        float sx = pos[0], sy = pos[1];
        float d = dp(1f);
        // 朝向：世界 heading 投影到屏幕
        float rad = (float) Math.toRadians(deviceHeading);
        float fxw = (float) Math.cos(rad), fyw = (float) Math.sin(rad);
        float lxw = -fyw, lyw = fxw;
        float[] f1 = new float[2], l1 = new float[2];
        if (showTf) {
            float len = dp(48f);
            if (worldToScreen(deviceX + fxw, deviceY + fyw, 0f, f1)) {
                float dx = f1[0] - sx, dy = f1[1] - sy;
                float n = (float) Math.hypot(dx, dy);
                if (n > 1e-4f) { dx /= n; dy /= n; }
                tfPaint.setStrokeWidth(dp(2.5f));
                tfPaint.setColor(0xFFEF4444);
                canvas.drawLine(sx, sy, sx + dx * len, sy + dy * len, tfPaint);
                tfText.setColor(0xFFF87171);
                tfText.setTextSize(dp(12f));
                canvas.drawText("X", sx + dx * (len + dp(8f)), sy + dy * (len + dp(8f)), tfText);
            }
            if (worldToScreen(deviceX + lxw, deviceY + lyw, 0f, l1)) {
                float dx = l1[0] - sx, dy = l1[1] - sy;
                float n = (float) Math.hypot(dx, dy);
                if (n > 1e-4f) { dx /= n; dy /= n; }
                tfPaint.setStrokeWidth(dp(2.5f));
                tfPaint.setColor(0xFF22C55E);
                canvas.drawLine(sx, sy, sx + dx * len * 0.8f, sy + dy * len * 0.8f, tfPaint);
                tfText.setColor(0xFF4ADE80);
                tfText.setTextSize(dp(12f));
                canvas.drawText("Y", sx + dx * (len * 0.8f + dp(8f)),
                        sy + dy * (len * 0.8f + dp(8f)), tfText);
            }
        }
        // 设备三角标记（指向机头）
        float[] tip = new float[2];
        float angle = (float) Math.toDegrees(Math.atan2(fyw, fxw)) + 90f;
        if (worldToScreen(deviceX + fxw, deviceY + fyw, 0f, tip)) {
            angle = (float) Math.toDegrees(Math.atan2(tip[1] - sy, tip[0] - sx)) + 90f;
        }
        canvas.save();
        canvas.rotate(angle, sx, sy);
        android.graphics.Path p = new android.graphics.Path();
        p.moveTo(sx, sy - 14f * d);
        p.lineTo(sx - 8f * d, sy + 10f * d);
        p.lineTo(sx + 8f * d, sy + 10f * d);
        p.close();
        devPaint.setStyle(Paint.Style.FILL);
        devPaint.setColor(0xFF22C55E);
        canvas.drawPath(p, devPaint);
        devPaint.setStyle(Paint.Style.STROKE);
        devPaint.setStrokeWidth(1.5f * d);
        devPaint.setColor(0xFFFFFFFF);
        canvas.drawPath(p, devPaint);
        canvas.restore();
        devPaint.setStyle(Paint.Style.FILL);
        devPaint.setColor(0xFFE0F2FE);
        devPaint.setTextSize(dp(12f));
        canvas.drawText(deviceLabel, sx + 12f * d, sy + 6f * d, devPaint);
    }

    private static float multiMidX(MotionEvent e) {
        if (e.getPointerCount() < 2) return e.getX();
        return (e.getX(0) + e.getX(1)) * 0.5f;
    }

    private static float multiMidY(MotionEvent e) {
        if (e.getPointerCount() < 2) return e.getY();
        return (e.getY(0) + e.getY(1)) * 0.5f;
    }

    @Override
    public boolean onTouchEvent(MotionEvent event) {
        // 仅真实点云（已采点云详情页）响应旋转/缩放/平移，seed 缩略图不拦截点击
        if (cloudXyz == null) return super.onTouchEvent(event);
        int action = event.getActionMasked();
        switch (action) {
            case MotionEvent.ACTION_DOWN:
                downX = lastX = event.getX();
                downY = lastY = event.getY();
                dragging = false;
                multiPanning = false;
                break;
            case MotionEvent.ACTION_POINTER_DOWN:
                multiPanning = true;
                dragging = false;
                multiMidX = multiMidX(event);
                multiMidY = multiMidY(event);
                break;
            case MotionEvent.ACTION_MOVE:
                if (event.getPointerCount() >= 2) {
                    float mx = multiMidX(event);
                    float my = multiMidY(event);
                    if (!multiPanning) {
                        multiPanning = true;
                        multiMidX = mx;
                        multiMidY = my;
                    } else {
                        // 双指平移：跟随双指中点移动
                        panX += mx - multiMidX;
                        panY += my - multiMidY;
                        multiMidX = mx;
                        multiMidY = my;
                        invalidate();
                    }
                } else {
                    if (multiPanning) {
                        // 从双指变单指：重置基准，避免视角跳变
                        multiPanning = false;
                        lastX = event.getX();
                        lastY = event.getY();
                        downX = lastX;
                        downY = lastY;
                        break;
                    }
                    float x = event.getX(), y = event.getY();
                    if (!dragging && Math.hypot(x - downX, y - downY) > touchSlop) {
                        dragging = true;
                    }
                    if (dragging) {
                        float dx = x - lastX;
                        float dy = y - lastY;
                        // 单指拖动：水平只改 yaw（绕世界 Z 轴），垂直只改 pitch；无 roll
                        yawDeg = normalizeDeg(yawDeg + dx * ROT_PER_PX);
                        pitchDeg = clamp(pitchDeg - dy * ROT_PER_PX, PITCH_MIN, PITCH_MAX);
                        invalidate();
                    }
                    lastX = x;
                    lastY = y;
                }
                break;
            case MotionEvent.ACTION_POINTER_UP:
                // 抬起一指后剩下的一指重新作为拖动起点
                multiPanning = false;
                lastX = event.getX();
                lastY = event.getY();
                downX = lastX;
                downY = lastY;
                break;
            case MotionEvent.ACTION_UP:
            case MotionEvent.ACTION_CANCEL:
                dragging = false;
                multiPanning = false;
                break;
            default:
                break;
        }
        scaleGesture.onTouchEvent(event);
        gesture.onTouchEvent(event);
        return true;
    }

    private static float normalizeDeg(float d) {
        while (d > 180f) d -= 360f;
        while (d < -180f) d += 360f;
        return d;
    }
}