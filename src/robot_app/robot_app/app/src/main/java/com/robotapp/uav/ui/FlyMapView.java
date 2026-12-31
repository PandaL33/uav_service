package com.robotapp.uav.ui;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.util.Log;
import android.util.LruCache;
import android.graphics.Color;
import android.graphics.DashPathEffect;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.util.AttributeSet;
import android.view.MotionEvent;
import android.view.GestureDetector;
import android.view.ScaleGestureDetector;
import android.view.View;

import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import com.robotapp.uav.RobotConfig;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

import com.robotapp.uav.RobotConfig;

import androidx.annotation.Nullable;

/**
 * 轻量 ROS2 位姿地图：网格、库区轮廓、航线、航点与无人机实时位置。
 * 坐标均为 0~1 归一化值，与原型一致。
 */
public class FlyMapView extends View {

    public interface OnPointPickListener {
        /**
         * 取点回调：x/y 为归一化坐标；yawDeg 为按下拖拽方向确定的偏航角
         * （ENU 度，0°=+X 东），单击未拖拽时为 Float.NaN（保持原偏航角不变）。
         */
        void onPick(float x, float y, float yawDeg);
    }

    public static final int LAYER_CAMPUS = 0;
    public static final int LAYER_SATELLITE = 1;
    public static final int LAYER_FLOOR = 2;


    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint text = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final RectF rect = new RectF();

    /* ---------------- 天地图卫星影像瓦片 ---------------- */
    private final ExecutorService tilePool = Executors.newFixedThreadPool(2);
    private final Set<String> pendingTiles = new HashSet<>();
    private LruCache<String, Bitmap> tileCache;
    private GestureDetector gestures;
    private ScaleGestureDetector scaleGestures;
    /** 视野中心（WGS84），初始为园区中心 */
    private double centerLat = RobotConfig.MAP_ORIGIN_LAT;
    private double centerLon = RobotConfig.MAP_ORIGIN_LON;
    /** 天地图 img_w 最高 18 级；允许最高 19.5（18 级瓦片约放大 1.4 倍） */
    private float zoom = 18f;
    private static final float ZOOM_MIN = 12f;
    private static final float ZOOM_MAX = 21f;

    private int layer = LAYER_CAMPUS;
    private float deviceX = 0.22f;
    private float deviceY = 0.26f;
    private float heading = 0f;
    private String deviceLabel = "巡检无人机 U-01";
    private boolean deviceVisible;

    private boolean pickMode = false;
    private boolean hasTemp = false;
    private float tempX;
    private float tempY;
    private float tempHeight = 3f;
    private float tempYaw = 0f;
    private OnPointPickListener pickListener;
    /** 取点手势：按下确定航点位置，拖拽方向确定偏航角 */
    private float pickDownX, pickDownY;
    private float pickDownNX, pickDownNY;
    private boolean pickDragging;

    public FlyMapView(Context context) {
        super(context);
        init();
    }

    public FlyMapView(Context context, @Nullable AttributeSet attrs) {
        super(context, attrs);
        init();
    }

    private void init() {
        text.setColor(Color.WHITE);
        text.setTextSize(dp(16.5f));
        long maxKb = Runtime.getRuntime().maxMemory() / 1024;
        tileCache = new LruCache<String, Bitmap>((int) (maxKb / 6)) {
            @Override
            protected int sizeOf(String key, Bitmap value) {
                return value.getByteCount() / 1024;
            }
        };
        gestures = new GestureDetector(getContext(), new GestureDetector.SimpleOnGestureListener() {
            @Override
            public boolean onDown(MotionEvent e) {
                return true;
            }

            @Override
            public boolean onScroll(MotionEvent e1, MotionEvent e2, float dx, float dy) {
                panBy(dx, dy);
                return true;
            }
        });
        scaleGestures = new ScaleGestureDetector(getContext(),
                new ScaleGestureDetector.SimpleOnScaleGestureListener() {
                    @Override
                    public boolean onScale(ScaleGestureDetector d) {
                        zoom = Math.max(ZOOM_MIN, Math.min(ZOOM_MAX,
                                zoom + (float) (Math.log(d.getScaleFactor()) / Math.log(2))));
                        invalidate();
                        return true;
                    }
                });
    }

    private float dp(float v) {
        return v * getResources().getDisplayMetrics().density;
    }

    public void setLayer(int layer) {
        this.layer = layer;
        invalidate();
    }

    public int getLayer() {
        return layer;
    }

    private final List<float[]> presetWp = new ArrayList<>();
    private final List<String> presetName = new ArrayList<>();
    private final List<float[]> extraWp = new ArrayList<>();
    private final List<String> extraWpName = new ArrayList<>();

    /** 设置返航预设点（机载下发，ENU 米坐标；第 4 项为偏航角，单位度） */
    public void setPresetPoints(float[][] ptsMeters, String[] names) {
        presetWp.clear();
        presetName.clear();
        if (ptsMeters != null) {
            for (int i = 0; i < ptsMeters.length; i++) {
                float z = ptsMeters[i].length > 2 ? ptsMeters[i][2] : 0f;
                float yaw = ptsMeters[i].length > 3 ? ptsMeters[i][3] : 0f;
                presetWp.add(new float[]{
                        clamp01(0.5f + ptsMeters[i][0] / (2f * RobotConfig.MAP_RANGE_M)),
                        clamp01(0.5f + ptsMeters[i][1] / (2f * RobotConfig.MAP_RANGE_M)), z, yaw});
                presetName.add(names != null && i < names.length && names[i] != null ? names[i] : "P-" + (i + 1));
            }
        }
        invalidate();
    }
    /** 清空本地临时航点（机载已持久化，刷新时以机载数据为准） */
    public void clearExtraWaypoints() {
        extraWp.clear();
        extraWpName.clear();
        invalidate();
    }

    /** 本地临时航点数量 */
    public int getExtraWaypointCount() {
        return extraWp.size();
    }

    /** 删除指定索引航点（预设区或临时区），返回是否成功 */
    public boolean removeWaypointAt(int index) {
        int n = presetWp.size() + extraWp.size();
        if (index < 0 || index >= n) return false;
        if (index < presetWp.size()) {
            presetWp.remove(index);
            presetName.remove(index);
        } else {
            int i = index - presetWp.size();
            extraWp.remove(i);
            extraWpName.remove(i);
        }
        invalidate();
        return true;
    }
    /** 添加临时航点（归一化坐标），返回显示名 */
    public String addWaypoint(float nx, float ny) {
        return addWaypoint(nx, ny, 0f);
    }

    public String addWaypoint(float nx, float ny, float z) {
        return addWaypoint(nx, ny, z, 0f);
    }

    public String addWaypoint(float nx, float ny, float z, float yawDeg) {
        String name = "A" + (extraWp.size() + 1) + " 临时";
        extraWp.add(new float[]{nx, ny, z, yawDeg});
        extraWpName.add(name);
        invalidate();
        return name;
    }

    public int getWaypointCount() {
        return presetWp.size() + extraWp.size();
    }

    public String waypointLabel(int index) {
        int n = presetWp.size() + extraWp.size();
        if (index < 0 || index >= n) return "暂无预设点";
        if (index >= presetWp.size()) return extraWpName.get(index - presetWp.size());
        return presetName.get(index);
    }

    public float waypointX(int index) {
        int n = presetWp.size() + extraWp.size();
        if (index < 0 || index >= n) return 0.5f;
        if (index >= presetWp.size()) return extraWp.get(index - presetWp.size())[0];
        return presetWp.get(index)[0];
    }

    public float waypointY(int index) {
        int n = presetWp.size() + extraWp.size();
        if (index < 0 || index >= n) return 0.5f;
        if (index >= presetWp.size()) return extraWp.get(index - presetWp.size())[1];
        return presetWp.get(index)[1];
    }

    /** 航点高度（米），与预设点/临时点同步用于三维点云图投影 */
    public float waypointZ(int index) {
        int n = presetWp.size() + extraWp.size();
        if (index < 0 || index >= n) return 0f;
        float[] wp = index >= presetWp.size()
                ? extraWp.get(index - presetWp.size()) : presetWp.get(index);
        return wp.length > 2 ? wp[2] : 0f;
    }

    /** 航点偏航角（度，ENU：0°=+X 东，逆时针为正） */
    public float waypointYaw(int index) {
        int n = presetWp.size() + extraWp.size();
        if (index < 0 || index >= n) return 0f;
        float[] wp = index >= presetWp.size()
                ? extraWp.get(index - presetWp.size()) : presetWp.get(index);
        return wp.length > 3 ? wp[3] : 0f;
    }

    public String layerName() {
        if (layer == LAYER_SATELLITE) return "卫星影像";
        if (layer == LAYER_FLOOR) return "楼层平面图";
        return "园区底图";
    }

    public void setDevicePosition(float x, float y, float headingDeg, String label) {
        deviceVisible = true;
        deviceX = clamp01(x);
        deviceY = clamp01(y);
        heading = headingDeg;
        if (label != null) deviceLabel = label;
        invalidate();
    }

    public void setPickMode(boolean on) {
        pickMode = on;
        invalidate();
    }

    public void setTempPoint(float x, float y, float height) {
        setTempPoint(x, y, height, 0f);
    }

    public void setTempPoint(float x, float y, float height, float yawDeg) {
        hasTemp = true;
        tempX = clamp01(x);
        tempY = clamp01(y);
        tempHeight = height;
        tempYaw = yawDeg;
        invalidate();
    }

    public void clearTempPoint() {
        hasTemp = false;
        invalidate();
    }

    public void setOnPointPickListener(OnPointPickListener l) {
        pickListener = l;
    }

    private float clamp01(float v) {
        return Math.max(0f, Math.min(1f, v));
    }

    /** 屏幕坐标 -> 当前地图层归一化坐标 */
    private float[] pickNorm(float sx, float sy) {
        if (layer == LAYER_SATELLITE) {
            float k = currentK();
            float[] off = satelliteOffset(getWidth(), getHeight(), k);
            return new float[]{clamp01((sx - off[0]) / k), clamp01((sy - off[1]) / k)};
        }
        return new float[]{clamp01(sx / Math.max(1, getWidth())),
                clamp01(sy / Math.max(1, getHeight()))};
    }

    @Override
    public boolean onTouchEvent(MotionEvent event) {
        if (layer == LAYER_SATELLITE && !pickMode) {
            boolean handled = scaleGestures.onTouchEvent(event);
            handled = gestures.onTouchEvent(event) || handled;
            return handled || super.onTouchEvent(event);
        }
        if (pickMode) {
            // 地图标注航点：按下处为航点位置，拖拽方向为偏航角（屏幕 x 右 y 下 -> ENU 逆时针为正）
            int action = event.getActionMasked();
            if (action == MotionEvent.ACTION_DOWN) {
                pickDownX = event.getX();
                pickDownY = event.getY();
                pickDragging = false;
                float[] n = pickNorm(pickDownX, pickDownY);
                pickDownNX = n[0];
                pickDownNY = n[1];
                tempX = pickDownNX;
                tempY = pickDownNY;
                hasTemp = true;
                invalidate();
                return true;
            }
            if (action == MotionEvent.ACTION_MOVE) {
                float dx = event.getX() - pickDownX;
                float dy = event.getY() - pickDownY;
                if (!pickDragging && Math.hypot(dx, dy) > dp(8f)) pickDragging = true;
                if (pickDragging) {
                    tempYaw = (float) Math.toDegrees(Math.atan2(-dy, dx));
                    invalidate();
                }
                return true;
            }
            if (action == MotionEvent.ACTION_UP) {
                float dx = event.getX() - pickDownX;
                float dy = event.getY() - pickDownY;
                boolean dragged = pickDragging || Math.hypot(dx, dy) > dp(8f);
                float yawOut = Float.NaN;
                if (dragged) {
                    yawOut = (float) Math.toDegrees(Math.atan2(-dy, dx));
                    tempYaw = yawOut;
                }
                tempX = pickDownNX;
                tempY = pickDownNY;
                hasTemp = true;
                pickDragging = false;
                invalidate();
                if (pickListener != null) pickListener.onPick(tempX, tempY, yawOut);
                return true;
            }
            if (action == MotionEvent.ACTION_CANCEL) {
                pickDragging = false;
                invalidate();
                return true;
            }
            return true;
        }
        return super.onTouchEvent(event);
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        int w = getWidth();
        int h = getHeight();
        if (w == 0 || h == 0) return;

        if (layer == LAYER_SATELLITE) {
            // 天地图卫星影像：瓦片底图 + 归一化叠加层（航线/航点/无人机/临时点）
            float k = drawSatellite(canvas, w, h);
            if (k > 0) {
                float[] off = satelliteOffset(w, h, k);
                canvas.save();
                canvas.translate(off[0], off[1]);
                drawRoute(canvas, (int) k, (int) k);
                drawWaypoints(canvas, (int) k, (int) k);
                drawDevice(canvas, (int) k, (int) k);
                if (hasTemp) drawTemp(canvas, (int) k, (int) k);
                canvas.restore();
            }
            return;
        }

        canvas.drawColor(Color.parseColor("#0A1725"));

        float grid = dp(66);
        paint.setColor(0x3A8CBFFF);
        paint.setStrokeWidth(dp(1.5f));
        for (float x = 0; x < w; x += grid) canvas.drawLine(x, 0, x, h, paint);
        for (float y = 0; y < h; y += grid) canvas.drawLine(0, y, w, y, paint);

        if (layer == LAYER_FLOOR) {
            drawZone(canvas, w, h, 0.06f, 0.08f, 0.88f, 0.82f, "1F 平面图");
            drawBuilding(canvas, w, h, 0.12f, 0.22f, 0.24f, 0.16f);
            drawBuilding(canvas, w, h, 0.44f, 0.22f, 0.26f, 0.16f);
            drawBuilding(canvas, w, h, 0.12f, 0.52f, 0.22f, 0.20f);
            drawBuilding(canvas, w, h, 0.62f, 0.48f, 0.24f, 0.24f);
        } else {
            drawZone(canvas, w, h, 0.08f, 0.12f, 0.34f, 0.30f, "A 库区");
            drawZone(canvas, w, h, 0.52f, 0.10f, 0.28f, 0.26f, "B 厂区");
            drawZone(canvas, w, h, 0.50f, 0.46f, 0.36f, 0.34f, "C 粮仓");
            drawBuilding(canvas, w, h, 0.12f, 0.20f, 0.12f, 0.08f);
            drawBuilding(canvas, w, h, 0.28f, 0.20f, 0.10f, 0.08f);
            drawBuilding(canvas, w, h, 0.60f, 0.52f, 0.22f, 0.12f);
        }

        drawRoute(canvas, w, h);
        drawWaypoints(canvas, w, h);
        drawDevice(canvas, w, h);

        if (hasTemp) drawTemp(canvas, w, h);
    }

    /* ---------------- 卫星影像（天地图 WMTS） ---------------- */

    /** 绘制天地图瓦片，返回归一化坐标→屏幕像素的比例（园区边长像素数），失败返回 0 */
    private float drawSatellite(Canvas c, int w, int h) {
        if (tileCache == null) return 0f;
        paint.setFilterBitmap(true);
        paint.setPathEffect(null);
        paint.setStyle(Paint.Style.FILL);

        int zb = baseZoom();
        double sf = Math.pow(2, zoom - zb);
        double[] wc = project(centerLat, centerLon, zb);
        double viewLeft = wc[0] - (w / 2) / sf;
        double viewTop = wc[1] - (h / 2) / sf;
        int t0x = (int) Math.floor(viewLeft / 256);
        int t0y = (int) Math.floor(viewTop / 256);
        int t1x = (int) Math.floor((viewLeft + w / sf) / 256);
        int t1y = (int) Math.floor((viewTop + h / sf) / 256);
        int max = (1 << zb) - 1;

        for (int tx = t0x; tx <= t1x; tx++) {
            for (int ty = t0y; ty <= t1y; ty++) {
                if (tx < 0 || ty < 0 || tx > max || ty > max) continue;
                Bitmap img = getTile("img_w", zb, tx, ty);
                if (img != null) {
                    c.drawBitmap(img, null, tileRect(tx, ty, viewLeft, viewTop, sf), paint);
                }
            }
        }
        paint.setAlpha(235);
        for (int tx = t0x; tx <= t1x; tx++) {
            for (int ty = t0y; ty <= t1y; ty++) {
                if (tx < 0 || ty < 0 || tx > max || ty > max) continue;
                Bitmap cia = getTile("cia_w", zb, tx, ty);
                if (cia != null) {
                    c.drawBitmap(cia, null, tileRect(tx, ty, viewLeft, viewTop, sf), paint);
                }
            }
        }
        paint.setAlpha(255);
        return currentK();
    }

    /** 瓦片基础级别（天地图最大 18） */
    private int baseZoom() {
        return Math.max(2, Math.min(18, (int) zoom));
    }

    /** 当前比例：园区边长（MAP_RANGE_M 米）对应的屏幕像素数 */
    private float currentK() {
        int zb = baseZoom();
        double sf = Math.pow(2, zoom - zb);
        double mpp = 156543.03392 * Math.cos(Math.toRadians(centerLat)) / Math.pow(2, zb);
        return (float) (RobotConfig.MAP_RANGE_M * sf / mpp);
    }

    /** 园区归一化坐标原点(0,0)在屏幕上的偏移，使园区中心按地理真实位置绘制 */
    private float[] satelliteOffset(int w, int h, float k) {
        int zb = baseZoom();
        double sf = Math.pow(2, zoom - zb);
        double[] wc = project(centerLat, centerLon, zb);
        double[] wo = project(RobotConfig.MAP_ORIGIN_LAT, RobotConfig.MAP_ORIGIN_LON, zb);
        return new float[]{
                (float) (w / 2 + (wo[0] - wc[0]) * sf - k / 2),
                (float) (h / 2 + (wo[1] - wc[1]) * sf - k / 2)
        };
    }

    private RectF tileRect(int tx, int ty, double viewLeft, double viewTop, double sf) {
        rect.set((float) ((tx * 256 - viewLeft) * sf),
                (float) ((ty * 256 - viewTop) * sf),
                (float) ((tx * 256 - viewLeft + 256) * sf),
                (float) ((ty * 256 - viewTop + 256) * sf));
        return rect;
    }

    private String tileUrl(String type, int z, int x, int y) {
        int s = (x + y) % 7;
        return "https://t" + s + ".tianditu.gov.cn/DataServer?T=" + type
                + "&x=" + x + "&y=" + y + "&l=" + z + "&tk=" + RobotConfig.TIANDITU_TK;
    }

    private Bitmap getTile(String type, int z, int x, int y) {
        String key = type + "/" + z + "/" + x + "/" + y;
        Bitmap bmp = tileCache.get(key);
        if (bmp != null) return bmp;
        File f = tileFile(key);
        if (f.exists()) {
            bmp = BitmapFactory.decodeFile(f.getAbsolutePath());
            if (bmp != null) {
                tileCache.put(key, bmp);
                return bmp;
            }
        }
        if (pendingTiles.add(key)) {
            tilePool.execute(() -> {
                Bitmap b = downloadTile(tileUrl(type, z, x, y));
                if (b != null) {
                    tileCache.put(key, b);
                    saveTile(f, b);
                    postInvalidate();
                }
                pendingTiles.remove(key);
            });
        }
        return null;
    }

    private File tileFile(String key) {
        return new File(getContext().getCacheDir(), "tdt/" + key.replace('/', '_') + ".png");
    }

    private void saveTile(File f, Bitmap b) {
        try {
            f.getParentFile().mkdirs();
            FileOutputStream out = new FileOutputStream(f);
            b.compress(Bitmap.CompressFormat.PNG, 100, out);
            out.close();
        } catch (Exception ignored) {
        }
    }

    private Bitmap downloadTile(String url) {
        HttpURLConnection conn = null;
        try {
            conn = (HttpURLConnection) new URL(url).openConnection();
            conn.setConnectTimeout(8000);
            conn.setReadTimeout(8000);
            conn.setRequestProperty("User-Agent",
                    "Mozilla/5.0 (Linux; Android 9) AppleWebKit/537.36 Chrome/91.0 Mobile Safari/537.36");
            int code = conn.getResponseCode();
            InputStream in = conn.getInputStream();
            Bitmap b = BitmapFactory.decodeStream(in);
            in.close();
            if (b != null) {
                Log.i("TDT", "tile ok " + url);
                return b;
            }
            // 天地图对无效 tk/超限会返回 200 + JSON 错误体而非图片
            java.io.ByteArrayOutputStream bos = new java.io.ByteArrayOutputStream();
            byte[] buf = new byte[256];
            try {
                java.io.InputStream err = new URL(url).openConnection().getInputStream();
                int n = err.read(buf);
                if (n > 0) bos.write(buf, 0, Math.min(n, buf.length));
                err.close();
            } catch (Exception ignored) {
            }
            Log.w("TDT", "tile decode null code=" + code
                    + " body=" + bos.toString().trim() + " " + url);
            return null;
        } catch (Exception e) {
            Log.w("TDT", "tile fail " + url + " : " + e);
            return null;
        } finally {
            if (conn != null) conn.disconnect();
        }
    }

    /** 拖动地图：像素位移 → 视野中心经纬度 */
    private void panBy(float dx, float dy) {
        int zb = baseZoom();
        double sf = Math.pow(2, zoom - zb);
        double[] wc = project(centerLat, centerLon, zb);
        centerLon = unprojectX(wc[0] + dx / sf, zb);
        centerLat = unprojectY(wc[1] + dy / sf, zb);
        // 限制视野中心偏离园区不超过约 2km，避免迷失
        double maxOff = 0.02;
        centerLat = Math.max(RobotConfig.MAP_ORIGIN_LAT - maxOff,
                Math.min(RobotConfig.MAP_ORIGIN_LAT + maxOff, centerLat));
        centerLon = Math.max(RobotConfig.MAP_ORIGIN_LON - maxOff,
                Math.min(RobotConfig.MAP_ORIGIN_LON + maxOff, centerLon));
        invalidate();
    }

    /* ---------------- Web 墨卡托投影 ---------------- */

    private static double[] project(double lat, double lon, int z) {
        double n = Math.pow(2, z) * 256.0;
        double x = (lon + 180) / 360 * n;
        double sinLat = Math.sin(Math.toRadians(Math.max(-85.05, Math.min(85.05, lat))));
        double y = (0.5 - Math.log((1 + sinLat) / (1 - sinLat)) / (4 * Math.PI)) * n;
        return new double[]{x, y};
    }

    private static double unprojectX(double px, int z) {
        return px / (Math.pow(2, z) * 256.0) * 360 - 180;
    }

    private static double unprojectY(double py, int z) {
        double n = Math.PI - 2 * Math.PI * py / (Math.pow(2, z) * 256.0);
        return Math.toDegrees(Math.atan(0.5 * (Math.exp(n) - Math.exp(-n))));
    }

    private void drawZone(Canvas c, int w, int h, float l, float t, float rw, float rh, String label) {
        rect.set(0, 0, 0, 0);
        rect.set(l * w, t * h, (l + rw) * w, (t + rh) * h);
        paint.setStyle(Paint.Style.FILL);
        paint.setColor(0x1F2D6EB4);
        c.drawRoundRect(rect, dp(9), dp(9), paint);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(dp(1.5f));
        paint.setColor(0x738CBFFF);
        paint.setPathEffect(new DashPathEffect(new float[]{dp(6), dp(6)}, 0));
        c.drawRoundRect(rect, dp(9), dp(9), paint);
        paint.setPathEffect(null);
        paint.setStyle(Paint.Style.FILL);
        text.setColor(0xFF9FC5FF);
        text.setTextSize(dp(16.5f));
        c.drawText(label, rect.left + dp(9), rect.top + dp(22.5f), text);
    }

    private void drawBuilding(Canvas c, int w, int h, float l, float t, float rw, float rh) {
        rect.set(l * w, t * h, (l + rw) * w, (t + rh) * h);
        paint.setStyle(Paint.Style.FILL);
        paint.setColor(0x2478A0D2);
        c.drawRect(rect, paint);
        paint.setStyle(Paint.Style.STROKE);
        paint.setColor(0x388CBFFF);
        c.drawRect(rect, paint);
        paint.setStyle(Paint.Style.FILL);
    }

    /** 预设航点（入口/通道/货位/月台）已移除，不再绘制航线与航点标记 */
    private void drawRoute(Canvas c, int w, int h) {
    }

    private void drawWaypoints(Canvas c, int w, int h) {
    }



    private void drawDevice(Canvas c, int w, int h) {
        if (!deviceVisible) return;
        float x = deviceX * w;
        float y = deviceY * h;

        paint.setStyle(Paint.Style.FILL);
        paint.setColor(0x4053B1FD);
        c.drawCircle(x, y, dp(24), paint);

        paint.setColor(0xFF32D583);
        c.drawCircle(x, y, dp(16.5f), paint);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(dp(3));
        paint.setColor(Color.WHITE);
        c.drawCircle(x, y, dp(16.5f), paint);

        paint.setStyle(Paint.Style.FILL);
        double rad = Math.toRadians(heading - 90);
        float tipX = x + (float) Math.cos(rad) * dp(24);
        float tipY = y + (float) Math.sin(rad) * dp(24);
        paint.setColor(Color.WHITE);
        paint.setStrokeWidth(dp(3));
        c.drawLine(x, y, tipX, tipY, paint);

        text.setColor(Color.WHITE);
        text.setTextSize(dp(16.5f));
        String label = deviceLabel;
        float tw = text.measureText(label);
        rect.set(x + dp(21), y - dp(15), x + dp(36) + tw, y + dp(12));
        paint.setColor(0x9908121E);
        c.drawRoundRect(rect, dp(9), dp(9), paint);
        c.drawText(label, x + dp(28.5f), y + dp(6), text);
    }

    private void drawTemp(Canvas c, int w, int h) {
        float x = tempX * w;
        float y = tempY * h;
        // 临时目标点：按偏航角旋转的橙色箭头（ENU 0°=+X 东，屏幕 x 右 y 下）
        c.save();
        c.rotate(tempYaw + 90f, x, y);
        Path arrow = new Path();
        arrow.moveTo(x, y - dp(14));
        arrow.lineTo(x - dp(10.5f), y + dp(11));
        arrow.lineTo(x, y + dp(5));
        arrow.lineTo(x + dp(10.5f), y + dp(11));
        arrow.close();
        paint.setStyle(Paint.Style.FILL);
        paint.setColor(0x42F79009);
        c.drawCircle(x, y, dp(19.5f), paint);
        paint.setColor(0xFFF79009);
        c.drawPath(arrow, paint);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(dp(2.5f));
        paint.setColor(Color.WHITE);
        c.drawPath(arrow, paint);
        c.restore();
        text.setColor(0xFFFDB022);
        text.setTextSize(dp(15));
        text.setFakeBoldText(true);
        c.drawText(String.format(java.util.Locale.US, "临时点 %.1fm %.0f°", tempHeight, tempYaw),
                x + dp(18), y + dp(6), text);
        text.setFakeBoldText(false);
    }
}
