package com.robotapp.uav.ui;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.LinearGradient;
import android.graphics.Paint;
import android.graphics.RadialGradient;
import android.graphics.RectF;
import android.graphics.Shader;
import android.util.AttributeSet;
import android.view.View;

import androidx.annotation.Nullable;

/**
 * RTSP 无画面时的占位底图：深蓝渐变 + 网格 + 扫描线 + 准星。
 */
public class VideoPlaceholderView extends View {

    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private RadialGradient gradient;
    private Shader scanShader;
    private float gridStep;
    private long startMs;

    public VideoPlaceholderView(Context context) {
        super(context);
        init();
    }

    public VideoPlaceholderView(Context context, @Nullable AttributeSet attrs) {
        super(context, attrs);
        init();
    }

    private void init() {
        gridStep = dp(90);
        startMs = System.currentTimeMillis();
        paint.setStrokeWidth(dp(1.5f));
    }

    private float dp(float v) {
        return v * getResources().getDisplayMetrics().density;
    }

    @Override
    protected void onSizeChanged(int w, int h, int oldw, int oldh) {
        super.onSizeChanged(w, h, oldw, oldh);
        gradient = new RadialGradient(w * 0.5f, h * 0.30f, Math.max(w, h) * 0.95f,
                new int[]{0xFF1B3A57, 0xFF0E2233, 0xFF08131E},
                new float[]{0f, 0.55f, 1f}, Shader.TileMode.CLAMP);
        scanShader = new LinearGradient(0, 0, 0, h * 0.26f,
                new int[]{0x2878C8FF, 0x0078C8FF},
                new float[]{0f, 1f}, Shader.TileMode.CLAMP);
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        int w = getWidth();
        int h = getHeight();
        if (w == 0 || h == 0) return;

        if (gradient != null) {
            paint.setShader(gradient);
            canvas.drawRect(0, 0, w, h, paint);
            paint.setShader(null);
        }

        paint.setColor(0x3878B4FF);
        for (float x = 0; x < w; x += gridStep) {
            canvas.drawLine(x, 0, x, h, paint);
        }
        for (float y = 0; y < h; y += gridStep) {
            canvas.drawLine(0, y, w, y, paint);
        }

        if (scanShader != null) {
            float phase = ((System.currentTimeMillis() - startMs) % 5000L) / 5000f;
            float y = (-0.3f + phase * 4.3f) * h;
            canvas.translate(0, y);
            paint.setShader(scanShader);
            canvas.drawRect(0, 0, w, h * 0.26f, paint);
            paint.setShader(null);
            canvas.translate(0, -y);
        }

        float cx = w / 2f;
        float cy = h * 0.48f;
        float arm = dp(90);
        paint.setColor(0xB3FFFFFF);
        paint.setStrokeWidth(dp(1.5f));
        canvas.drawLine(cx, cy - arm, cx, cy + arm, paint);
        canvas.drawLine(cx - arm, cy, cx + arm, cy, paint);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(dp(1.5f));
        canvas.drawCircle(cx, cy, dp(33), paint);
        paint.setStyle(Paint.Style.FILL);

        postInvalidateDelayed(60);
    }
}
