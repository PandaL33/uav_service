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

    // 等轴测投影：地面东/南轴分别向屏幕右下/左下投影，高度向上
    private static final float ISO_COS = 0.866f;   // cos30°
    private static final float ISO_SIN = 0.5f;     // sin30°
    private static final float ISO_Z_SCALE = 0.7f; // 高度夸张系数

    // 旋转/缩放状态：原点 (0,0,0) 居中，不平移
    private GestureDetector gesture;
    private ScaleGestureDetector scaleGesture;
    /** 水平拖动：绕 Z 轴偏航角（度） */
    private float yawDeg;
    /** 垂直拖动：绕 X 轴俯仰角（度），限制 ±89° 避免翻转 */
    private float pitchDeg;
    /** 双指缩放系数 */
    private float zoom = 1f;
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
        gesture = new GestureDetector(getContext(), new GestureDetector.SimpleOnGestureListener() {
            @Override
            public boolean onDown(MotionEvent e) { return true; }

            @Override
            public boolean onScroll(MotionEvent e1, MotionEvent e2, float dx, float dy) {
                // 单指拖动旋转：水平绕 Z 轴、垂直绕 X 轴（不平移）
                yawDeg += dx * ROT_PER_PX;
                pitchDeg = clamp(pitchDeg + dy * ROT_PER_PX, -89f, 89f);
                invalidate();
                return true;
            }

            @Override
            public boolean onDoubleTap(MotionEvent e) {
                // 双击复位：初始视角 + 1x 缩放
                yawDeg = 0;
                pitchDeg = 0;
                zoom = 1f;
                invalidate();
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
     *  首次传入复位视角；后续定时刷新仅更新数据，保留用户当前旋转/缩放。 */
    public void setCloud(float[] xyz, int count) {
        boolean first = cloudXyz == null;
        cloudXyz = (xyz != null && count > 0) ? xyz : null;
        cloudN = 0;
        cloudPts = null;
        cloudColors = null;
        if (first || cloudXyz == null) {
            yawDeg = 0;
            pitchDeg = 0;
            zoom = 1f;
            needFit = true;
        }
        if (cloudXyz != null) {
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
        }
        invalidate();
    }

    public boolean hasCloudData() { return cloudXyz != null; }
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

    /** 初始视角自适应：含原点 (0,0,0) 在内的投影包围盒适配视口（缩放计算基准） */
    private void computeFit() {
        float maxE = 0f;
        for (int i = 0; i < cloudN; i++) {
            // y 取反：机载 ENU 北向对应屏幕上方（与旋转投影共用同一约定）
            float x = cloudPts[i * 3];
            float y = -cloudPts[i * 3 + 1];
            float px = Math.abs((x - y) * ISO_COS);
            float py = Math.abs((x + y) * ISO_SIN);
            if (px > maxE) maxE = px;
            if (py > maxE) maxE = py;
        }
        if (viewWidth > 0 && viewHeight > 0) {
            float inset = dp(16);
            float half = Math.min(viewWidth - inset * 2, viewHeight - inset * 2) / 2f;
            baseScale = half / Math.max(maxE, 1e-3f);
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

    /** 真实点云渲染：绕原点旋转（偏航/俯仰）后等轴测投影，原点固定屏幕中心，支持双指缩放 */
    private void drawCloud(Canvas canvas) {
        if (cloudN == 0) return;
        if (needFit) computeFit();
        float cosYaw = (float) Math.cos(Math.toRadians(yawDeg));
        float sinYaw = (float) Math.sin(Math.toRadians(yawDeg));
        float cosPitch = (float) Math.cos(Math.toRadians(pitchDeg));
        float sinPitch = (float) Math.sin(Math.toRadians(pitchDeg));
        float scale = baseScale * zoom;
        float cx = viewWidth / 2f;
        float cy = viewHeight / 2f;
        float dotR = dp(2.5f);
        for (int i = 0; i < cloudN; i++) {
            float x = cloudPts[i * 3];
            float y = -cloudPts[i * 3 + 1]; // 北向对应屏幕上方
            float z = cloudPts[i * 3 + 2];
            // 绕 Z 轴偏航
            float rx = x * cosYaw - y * sinYaw;
            float ry = x * sinYaw + y * cosYaw;
            // 绕 X 轴俯仰
            float ry2 = ry * cosPitch - z * sinPitch;
            float rz = ry * sinPitch + z * cosPitch;
            // 等轴测投影，原点 (0,0,0) 投影到屏幕中心
            float px = (rx - ry2) * ISO_COS;
            float py = (rx + ry2) * ISO_SIN - rz * ISO_Z_SCALE;
            dotPaint.setColor(cloudColors[i]);
            canvas.drawCircle(cx + px * scale, cy + py * scale, dotR, dotPaint);
        }
        // 原点标注：(0,0,0) 固定投影在屏幕中心，旋转/缩放不动
        originPaint.setStrokeWidth(dp(1.5f));
        canvas.drawLine(cx - dp(10), cy, cx + dp(10), cy, originPaint);
        canvas.drawLine(cx, cy - dp(10), cx, cy + dp(10), originPaint);
        originPaint.setStyle(Paint.Style.FILL);
        canvas.drawCircle(cx, cy, dp(4), originPaint);
        originPaint.setTextSize(dp(11));
        canvas.drawText("原点 (0,0,0)", cx + dp(12), cy - dp(10), originPaint);
        originPaint.setStyle(Paint.Style.FILL_AND_STROKE);
    }

    @Override
    public boolean onTouchEvent(MotionEvent event) {
        // 仅真实点云（已采点云详情页）响应旋转/缩放，seed 缩略图不拦截点击
        if (cloudXyz == null) return super.onTouchEvent(event);
        scaleGesture.onTouchEvent(event);
        if (!scaleGesture.isInProgress()) {
            gesture.onTouchEvent(event);
        }
        return true;
    }
}