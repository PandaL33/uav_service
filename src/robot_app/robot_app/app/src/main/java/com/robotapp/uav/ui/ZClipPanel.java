package com.robotapp.uav.ui;

import android.content.Context;
import android.graphics.Color;
import android.util.AttributeSet;
import android.view.Gravity;
import android.widget.LinearLayout;
import android.widget.SeekBar;
import android.widget.TextView;

import com.robotapp.uav.R;

import java.util.Locale;

/**
 * 高度（Z）裁剪面板：双滑块选择显示高度下限/上限，拖动或重置时回调，
 * 由外部立即按新的高度范围重新渲染点云及 Z 轴渐变色。
 */
public class ZClipPanel extends LinearLayout {

    public interface Listener {
        void onRangeChanged(float lo, float hi);
        void onReset();
    }

    private static final int SB_MAX = 1000;

    private final TextView tvTitle;
    private final TextView tvLo;
    private final TextView tvHi;
    private final TextView btnReset;
    private final SeekBar sbLo;
    private final SeekBar sbHi;

    private Listener listener;
    private float fullMin, fullMax;
    private boolean hasData;
    private boolean binding;

    public ZClipPanel(Context context) {
        this(context, null);
    }

    public ZClipPanel(Context context, AttributeSet attrs) {
        super(context, attrs);
        setOrientation(VERTICAL);
        setClickable(true);

        tvTitle = new TextView(context);
        tvTitle.setTextSize(12f);
        tvTitle.setTextColor(0xFFD0E3FF);
        tvTitle.setText("高度裁剪 · 无点云");
        tvTitle.setSingleLine(true);
        tvTitle.setEllipsize(android.text.TextUtils.TruncateAt.END);

        btnReset = new TextView(context);
        btnReset.setTextSize(12f);
        btnReset.setTextColor(Color.WHITE);
        btnReset.setText("重置");
        btnReset.setGravity(Gravity.CENTER);
        btnReset.setBackgroundResource(R.drawable.bg_btn_dark);
        btnReset.setMinHeight(dp(28));
        btnReset.setPadding(dp(12), 0, dp(12), 0);
        btnReset.setOnClickListener(v -> {
            if (listener != null && hasData) listener.onReset();
        });

        LinearLayout header = new LinearLayout(context);
        header.setOrientation(HORIZONTAL);
        header.setGravity(Gravity.CENTER_VERTICAL);
        LayoutParams titleLp = new LayoutParams(0, LayoutParams.WRAP_CONTENT, 1f);
        header.addView(tvTitle, titleLp);
        LinearLayout.LayoutParams resetLp = new LinearLayout.LayoutParams(
                LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT);
        resetLp.leftMargin = dp(6);
        header.addView(btnReset, resetLp);
        // 标题栏与下方两行滑块区同宽（104dp 标签 + 180dp 滑条），右缘对齐
        addView(header, new LayoutParams(dp(284), LayoutParams.WRAP_CONTENT));

        tvLo = new TextView(context);
        tvLo.setTextSize(12f);
        tvLo.setTextColor(Color.WHITE);
        sbLo = new SeekBar(context);
        sbLo.setMax(SB_MAX);
        sbLo.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override
            public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                onSliderChanged(true);
            }

            @Override
            public void onStartTrackingTouch(SeekBar seekBar) {
            }

            @Override
            public void onStopTrackingTouch(SeekBar seekBar) {
            }
        });
        addView(buildRow(tvLo, sbLo), new LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT));

        tvHi = new TextView(context);
        tvHi.setTextSize(12f);
        tvHi.setTextColor(Color.WHITE);
        sbHi = new SeekBar(context);
        sbHi.setMax(SB_MAX);
        sbHi.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override
            public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                onSliderChanged(false);
            }

            @Override
            public void onStartTrackingTouch(SeekBar seekBar) {
            }

            @Override
            public void onStopTrackingTouch(SeekBar seekBar) {
            }
        });
        addView(buildRow(tvHi, sbHi), new LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT));

        applyNoData();
    }

    private LinearLayout buildRow(TextView label, SeekBar bar) {
        LinearLayout row = new LinearLayout(getContext());
        row.setOrientation(HORIZONTAL);
        row.setGravity(Gravity.CENTER_VERTICAL);
        row.addView(label, new LayoutParams(dp(104), LayoutParams.WRAP_CONTENT));
        row.addView(bar, new LayoutParams(dp(180), LayoutParams.WRAP_CONTENT));
        return row;
    }

    private int dp(int v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }

    public void setListener(Listener l) {
        listener = l;
    }

    /** 绑定当前全云高度范围与生效的显示范围；不触发回调。 */
    public void bind(float zMin, float zMax, float clipLo, float clipHi, boolean clipActive) {
        fullMin = zMin;
        fullMax = zMax;
        hasData = zMax - zMin > 1e-4f;
        if (!hasData) {
            applyNoData();
            return;
        }
        binding = true;
        float span = fullMax - fullMin;
        int pLo = clampInt(Math.round((clipLo - fullMin) / span * SB_MAX), 0, SB_MAX);
        int pHi = clampInt(Math.round((clipHi - fullMin) / span * SB_MAX), 0, SB_MAX);
        if (sbLo.getProgress() != pLo) sbLo.setProgress(pLo);
        if (sbHi.getProgress() != pHi) sbHi.setProgress(pHi);
        binding = false;
        setSlidersEnabled(true);
        updateLabels(clipLo, clipHi, clipActive);
        btnReset.setEnabled(clipActive);
        btnReset.setAlpha(clipActive ? 1f : 0.4f);
    }

    /** 无点云数据时禁用并提示。 */
    public void setNoData() {
        applyNoData();
    }

    private void applyNoData() {
        hasData = false;
        binding = true;
        sbLo.setProgress(0);
        sbHi.setProgress(SB_MAX);
        binding = false;
        setSlidersEnabled(false);
        tvTitle.setText("高度裁剪 · 无点云");
        tvLo.setText("下限 —");
        tvHi.setText("上限 —");
        btnReset.setEnabled(false);
        btnReset.setAlpha(0.4f);
    }

    private void setSlidersEnabled(boolean enabled) {
        sbLo.setEnabled(enabled);
        sbHi.setEnabled(enabled);
        sbLo.setAlpha(enabled ? 1f : 0.5f);
        sbHi.setAlpha(enabled ? 1f : 0.5f);
    }

    private void updateLabels(float lo, float hi, boolean clipActive) {
        tvTitle.setText(clipActive ? "高度裁剪 · 已裁剪" : "高度裁剪 · 全高");
        tvLo.setText(String.format(Locale.US, "下限 %.1fm", lo));
        tvHi.setText(String.format(Locale.US, "上限 %.1fm", hi));
    }

    private void onSliderChanged(boolean lower) {
        if (binding || !hasData) return;
        int pLo = sbLo.getProgress();
        int pHi = sbHi.getProgress();
        if (lower && pLo > pHi) {
            pHi = pLo;
            binding = true;
            sbHi.setProgress(pHi);
            binding = false;
        } else if (!lower && pHi < pLo) {
            pLo = pHi;
            binding = true;
            sbLo.setProgress(pLo);
            binding = false;
        }
        float span = fullMax - fullMin;
        float lo = fullMin + span * pLo / SB_MAX;
        float hi = fullMin + span * pHi / SB_MAX;
        boolean active = !(pLo == 0 && pHi == SB_MAX);
        updateLabels(lo, hi, active);
        btnReset.setEnabled(active);
        btnReset.setAlpha(active ? 1f : 0.4f);
        if (listener != null) listener.onRangeChanged(lo, hi);
    }

    private static int clampInt(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
