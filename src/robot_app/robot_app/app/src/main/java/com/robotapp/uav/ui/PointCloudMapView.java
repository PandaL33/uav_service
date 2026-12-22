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
 * 机载点云地图查看器：俯视渲染 robot_app_service 从 /home/cat/slam_data/3d_map/3dmap.pcd
 * 转发而来的点云（/robot_app/pcd_map），按高度渐变着色 Blue->Green->Yellow->Red，
 * 支持拖动平移、双指缩放、双击复位；指点飞行取点模式下单击返回归一化坐标，
 * 并渲染绿色临时航点标记。
 */
public class PointCloudMapView extends View {

    /** 取点回调：nx/ny 为相对视图的归一化坐标（0~1，原点左上）。 */
    public interface OnPointPickListener {
        void onPointPick(float nx, float ny);
    }

    private float[] cloud;      // x,y,z 三元组平铺
    private int pointCount;
    private int[] colors;       // 预计算的高度渐变色
    private float minX, minY, zMin, zMax, worldW, worldH;

    // 视图变换：screenX = (x - minX) * scale + offsetX；screenY 高度方向翻转
    private float scale = 1f;
    private float offsetX, offsetY;
    private boolean fitDone = true;
    private boolean dirty = true;
    private Bitmap cache;
    private int cacheW, cacheH;

    // 取点与临时航点标记
    private boolean pickMode;
    private OnPointPickListener pickListener;
    private boolean hasTemp;
    private float tempNX, tempNY, tempH;
    private float deviceMarkX = 0.5f, deviceMarkY = 0.5f, deviceHeading;
    private float deviceWx, deviceWy;
    private boolean deviceMeters;
    private float[] wpNX, wpNY;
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
    private final Paint info = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint mark = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint markText = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint padText = new Paint(Paint.ANTI_ALIAS_FLAG);
    /** 任务航点连线（虚线，相邻航点按顺序连接） */
    private final Paint wpLine = new Paint(Paint.ANTI_ALIAS_FLAG);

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
        ScaleGestureDetector.SimpleOnScaleGestureListener sl =
                new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                    @Override
                    public boolean onScale(ScaleGestureDetector d) {
                        scale = Math.max(0.002f, Math.min(50f, scale * d.getScaleFactor()));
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
                offsetX -= dx;
                offsetY += dy; // distanceY = e1-e2（手指反向量），加号才是内容跟随手指
                dirty = true;
                invalidate();
                return true;
            }

            @Override
            public boolean onDoubleTap(MotionEvent e) {
                fitDone = false;
                dirty = true;
                invalidate();
                return true;
            }

            @Override
            public boolean onSingleTapUp(MotionEvent e) {
                if (pickMode && pickListener != null && getWidth() > 0 && getHeight() > 0
                        && pointCount > 0 && scale > 0f) {
                    float nx = screenToNormX(e.getX());
                    float ny = screenToNormY(e.getY());
                    // 仅允许在点云世界范围内取点：范围外点击忽略，
                    // 避免归一化坐标被钳到 0/1 后读数固定为 ±MAP_RANGE_M
                    float wx = (nx - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
                    float wy = (ny - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
                    if (wx < minX || wx > minX + worldW || wy < minY || wy > minY + worldH) {
                        return true;
                    }
                    pickListener.onPointPick(nx, ny);
                    return true;
                }
                return super.onSingleTapUp(e);
            }
        });
    }

    /** 收到完整点云（xyz 平铺数组）。 */
    public void setCloud(float[] xyz, int count) {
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
        colors = new int[count];
        float span = Math.max(zMax - zMin, 0.001f);
        for (int i = 0; i < count; i++) {
            float t = (xyz[i * 3 + 2] - zMin) / span;
            colors[i] = heightRamp(t);
        }
        fitDone = false;
        dirty = true;
        invalidate();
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

    /** 渲染绿色临时航点标记（nx/ny 归一化，h 米）。 */
    public void setTempPoint(float nx, float ny, float h) {
        tempNX = nx;
        tempNY = ny;
        tempH = h;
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

    private void fitToView() {
        int w = getWidth(), h = getHeight();
        if (w <= 0 || h <= 0 || pointCount <= 0) return;
        scale = Math.min(w / worldW, h / worldH) * 0.9f;
        offsetX = (w - worldW * scale) / 2f;
        offsetY = (h - worldH * scale) / 2f;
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
        invalidate();
    }

    /** 设置无人机三角标记颜色（作业地图默认红，点云地图绿色） */
    public void setDeviceMarkColor(int color) {
        deviceMarkColor = color;
        invalidate();
    }

    /** 设置无人机标记（点云原始米制坐标，与 /pcl_pose 同帧；坐标无效时隐藏标记） */
    public void setDevicePositionMeters(float x, float y, float headingDeg, String label) {
        if (Float.isNaN(x) || Float.isNaN(y)) {
            deviceMarkVisible = false;
            invalidate();
            return;
        }
        deviceWx = x;
        deviceWy = y;
        deviceMeters = true;
        deviceHeading = headingDeg;
        deviceLabel = label != null ? label : "Uav";
        deviceMarkVisible = true;
        invalidate();
    }
    /** 同步已标注航点列表（归一化坐标 + 名称），在点云上以红色三角渲染（航向默认 0°） */
    public void setWaypoints(float[] xs, float[] ys, String[] labels) {
        setWaypoints(xs, ys, labels, null);
    }

    /** 同步已标注航点列表（含航向角，度），三角形箭头方向即航向角 */
    public void setWaypoints(float[] xs, float[] ys, String[] labels, float[] heads) {
        wpCount = xs != null ? xs.length : 0;
        wpNX = xs;
        wpNY = ys;
        wpLabels = labels;
        wpHeads = heads;
        invalidate();
    }

    private void drawWaypoints(Canvas canvas) {
        if (wpCount == 0 || cloud == null || scale <= 0f) return;
        // 相邻航点按顺序虚线连接
        for (int i = 1; i < wpCount; i++) {
            float ax = (wpNX[i - 1] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float ay = (wpNY[i - 1] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float bx = (wpNX[i] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float by = (wpNY[i] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            canvas.drawLine((ax - minX) * scale + offsetX,
                    getHeight() - ((ay - minY) * scale + offsetY),
                    (bx - minX) * scale + offsetX,
                    getHeight() - ((by - minY) * scale + offsetY),
                    wpLine);
        }
        for (int i = 0; i < wpCount; i++) {
            float wx = (wpNX[i] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float wy = (wpNY[i] - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
            float sx = (wx - minX) * scale + offsetX;
            float sy = getHeight() - ((wy - minY) * scale + offsetY);
            // 红色三角航点标记：箭头指向航向角（0° 朝东/屏幕右方，90° 朝北）
            float head = wpHeads != null && i < wpHeads.length ? wpHeads[i] : 0f;
            canvas.save();
            canvas.rotate(90f - head, sx, sy);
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
            if (wpLabels != null && i < wpLabels.length && wpLabels[i] != null) {
                devicePaint.setStyle(Paint.Style.FILL);
                devicePaint.setTextSize(24f);
                canvas.drawText(wpLabels[i], sx + 13f, sy + 8f, devicePaint);
            }
        }
    }
    private void drawDeviceMark(Canvas canvas) {
        if (!deviceMarkVisible || cloud == null || scale <= 0f) return;
        float wx = deviceMeters ? deviceWx : (deviceMarkX - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float wy = deviceMeters ? deviceWy : (deviceMarkY - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float sx = (wx - minX) * scale + offsetX;
        float sy = getHeight() - ((wy - minY) * scale + offsetY);
        canvas.save();
        // 机载 heading 为罗盘角（0°=北），换算为 0°=东 的显示角（与航点航向约定一致）
        canvas.rotate(90f - deviceHeading, sx, sy);
        devicePath.reset();
        devicePath.moveTo(sx, sy - 16f);
        devicePath.lineTo(sx - 9f, sy + 11f);
        devicePath.lineTo(sx + 9f, sy + 11f);
        devicePath.close();
        devicePaint.setColor(deviceMarkColor);
        devicePaint.setStyle(Paint.Style.FILL);
        canvas.drawPath(devicePath, devicePaint);
        canvas.restore();
        devicePaint.setTextSize(28f);
        canvas.drawText(deviceLabel, sx + 14f, sy + 10f, devicePaint);
    }
    /** 屏幕 X -> 共享归一化坐标（±MAP_RANGE_M 米帧，含当前平移缩放与点云世界边界） */
    private float screenToNormX(float sx) {
        float wx = (sx - offsetX) / scale + minX;
        return 0.5f + wx / (2f * RobotConfig.MAP_RANGE_M);
    }

    /** 屏幕 Y -> 共享归一化坐标（屏幕 Y 向下、世界 Y 向上，需翻转） */
    private float screenToNormY(float sy) {
        float wy = (getHeight() - sy - offsetY) / scale + minY;
        return 0.5f + wy / (2f * RobotConfig.MAP_RANGE_M);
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
        if (dirty || cache == null || cacheW != getWidth() || cacheH != getHeight()) {
            renderCache();
        }
        if (cache != null) {
            canvas.drawBitmap(cache, 0, 0, null);
        }
        drawPadMark(canvas);
        drawTempMark(canvas);
        drawDeviceMark(canvas);
        drawWaypoints(canvas);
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

    /** 绿色临时航点标记：大圆点 + 白描边，随平移缩放实时跟随。 */
    private void drawTempMark(Canvas canvas) {
        if (!hasTemp || pointCount <= 0) return;
        float d = getResources().getDisplayMetrics().density;
        float wx = (tempNX - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float wy = (tempNY - 0.5f) * 2f * RobotConfig.MAP_RANGE_M;
        float sx = (wx - minX) * scale + offsetX;
        float sy = getHeight() - ((wy - minY) * scale + offsetY);
        mark.setStyle(Paint.Style.FILL);
        mark.setColor(0xFF22C55E);
        canvas.drawCircle(sx, sy, 9f * d, mark);
        mark.setStyle(Paint.Style.STROKE);
        mark.setStrokeWidth(2.5f * d);
        mark.setColor(0xFFFFFFFF);
        canvas.drawCircle(sx, sy, 9f * d, mark);
        mark.setStyle(Paint.Style.FILL);
    }

    /** 蓝色停机坪标注：世界坐标 (0,0) 处圆点 + "停机坪"文字，随平移缩放实时跟随。 */
    private void drawPadMark(Canvas canvas) {
        if (!padVisible || pointCount <= 0) return;
        float d = getResources().getDisplayMetrics().density;
        float sx = (0f - minX) * scale + offsetX;
        float sy = getHeight() - ((0f - minY) * scale + offsetY);
        mark.setStyle(Paint.Style.FILL);
        mark.setColor(0xFFFFFFFF);
        canvas.drawCircle(sx, sy, 4f * d, mark);
        mark.setStyle(Paint.Style.STROKE);
        mark.setStrokeWidth(2f * d);
        mark.setColor(0xFFFFFFFF);
        canvas.drawCircle(sx, sy, 4f * d, mark);
        mark.setStyle(Paint.Style.FILL);
        padText.setTextSize(14f * d);
        canvas.drawText("停机坪", sx + 10f * d, sy - 10f * d, padText);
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
        // 单帧最多绘制约 6 万点，超出按步长抽稀（拖动/缩放保持流畅）
        int stride = (pointCount + 59999) / 60000;
        for (int i = 0; i < pointCount; i += stride) {
            float sx = (cloud[i * 3] - minX) * scale + offsetX;
            float sy = cacheH - ((cloud[i * 3 + 1] - minY) * scale + offsetY);
            dot.setColor(colors[i]);
            c.drawPoint(sx, sy, dot);
        }
        dirty = false;
    }

    private void drawHud(Canvas canvas) {
        info.setTextAlign(Paint.Align.LEFT);
        canvas.drawText(String.format(Locale.US,
                        "点云地图 · 高度 %.1fm ~ %.1fm · 范围 %.0fm x %.0fm",
                        zMin, zMax, worldW, worldH),
                42f, 96f, info);
        canvas.drawText(pickMode
                ? "点击取点 · 拖动平移 · 双指缩放 · 双击复位"
                : "拖动平移 · 双指缩放 · 双击复位", 42f, 144f, info);
    }

    @Override
    public boolean onTouchEvent(MotionEvent event) {
        scaleDetector.onTouchEvent(event);
        gestureDetector.onTouchEvent(event);
        return true;
    }
}
