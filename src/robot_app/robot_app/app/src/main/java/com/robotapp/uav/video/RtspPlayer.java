package com.robotapp.uav.video;

import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;

import androidx.annotation.Nullable;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.net.Inet4Address;
import java.net.NetworkInterface;
import java.util.ArrayList;
import java.util.Enumeration;
import java.util.List;
import androidx.media3.common.MediaItem;
import androidx.media3.common.PlaybackException;
import androidx.media3.common.Player;
import androidx.media3.exoplayer.DefaultLoadControl;
import androidx.media3.exoplayer.ExoPlayer;
import androidx.media3.exoplayer.LivePlaybackSpeedControl;
import androidx.media3.exoplayer.analytics.AnalyticsListener;
import androidx.media3.exoplayer.rtsp.RtspMediaSource;
import androidx.media3.exoplayer.video.VideoFrameMetadataListener;
import androidx.media3.ui.PlayerView;

import com.robotapp.uav.RobotConfig;

/**
 * RTSP 视频拉流：基于 Media3 ExoPlayer，断流后按固定间隔自动重连。
 */
public class RtspPlayer {

    private static final String TAG = "RtspPlayer";

    public interface Listener {
        void onRtspState(boolean playing, String message);
    }

    public interface CatchupListener {
        void onCatchupChanged(boolean catchingUp);
    }

    private final Handler handler = new Handler(Looper.getMainLooper());
    private final PlayerView playerView;

    private ExoPlayer player;
    private String url = RobotConfig.RTSP_URL;
    private boolean released;
    private boolean retryScheduled;
    private float currentSpeed = 1.0f;
    private long lagStartMs = 0;
    private long lastJumpMs = 0;
    private long lastStatusLogMs = 0;
    private long lastFrameOffsetLogMs = 0;
    private long lastSpeedChangeMs = 0;
    /** 解码/渲染相对媒体时间戳的滞后（毫秒），由 ExoPlayer 帧处理偏移统计得到 */
    private volatile long frameLagMs = 0;
    /** 帧时间戳相对墙上时钟的漂移（毫秒），持续增大说明播放/解码在累积延迟 */
    private volatile long ptsDriftMs = 0;
    private volatile long baseWallMinusPtsMs = Long.MIN_VALUE;
    private Listener listener;
    private CatchupListener catchupListener;
    private boolean catchingUp = false;
    private long catchupStartMs = 0;
    /** 起播后首个关键帧时间戳（毫秒），用于推算后续关键帧位置 */
    private long lastKeyframeJumpMs = 0;
    private boolean initialSeekDone = false;
    private boolean tsShiftDone = false;
    private long retryDelayMs = Math.max(2000, RobotConfig.RTSP_RETRY_MS);
    private long lastFrameRenderMs = 0;
    private long lastCatchupMs = 0;
    private final Runnable frameWatchdog = new Runnable() {
        @Override
        public void run() {
            if (released || player == null) return;
            long now = SystemClock.elapsedRealtime();
            boolean playing = player.getPlayWhenReady()
                    && player.getPlaybackState() == Player.STATE_READY;
            if (playing && lastFrameRenderMs > 0 && now - lastFrameRenderMs > 4000) {
                if (now - lastJumpMs >= 10000) {
                    lastJumpMs = now;
                    Log.w(TAG, "无帧超时(" + (now - lastFrameRenderMs) + "ms)，重连 RTSP 恢复");
                    resyncToLive();
                    return;
                }
            }
            handler.postDelayed(this, 1000);
        }
    };
    private final Runnable bufferingWatchdog = new Runnable() {
        @Override
        public void run() {
            if (released || player == null) return;
            if (player.getPlaybackState() == Player.STATE_BUFFERING) {
                long now = SystemClock.elapsedRealtime();
                // 限制重连频率，避免高频重建 RTSP 会话把摄像头服务打挂
                if (now - lastJumpMs < 10000) {
                    handler.postDelayed(this, 1000);
                    return;
                }
                lastJumpMs = now;
                Log.w(TAG, "缓冲超时，重连 RTSP 恢复");
                resyncToLive();
            }
        }
    };

    public RtspPlayer(PlayerView playerView) {
        this.playerView = playerView;
        if (playerView != null) {
            playerView.setUseController(false);
            playerView.setKeepScreenOn(true);
        }
    }

    public void setListener(Listener listener) {
        this.listener = listener;
    }

    public void setCatchupListener(CatchupListener listener) {
        this.catchupListener = listener;
    }

    public boolean isCatchingUp() {
        return catchingUp;
    }

    private void setCatchup(boolean value) {
        if (catchingUp == value) return;
        catchingUp = value;
        if (catchupListener != null) catchupListener.onCatchupChanged(value);
    }

    public void setUrl(String url) {
        this.url = url;
    }

    public void start() {
        released = false;
        prepare();
    }

    private void prepare() {
        if (released) return;
        releasePlayer();
        handler.removeCallbacks(bufferingWatchdog);
        handler.removeCallbacks(frameWatchdog);
        lastFrameRenderMs = 0;
        lastCatchupMs = 0;
        setCatchup(false);
        catchupStartMs = 0;
        lastKeyframeJumpMs = 0;
        initialSeekDone = false;
        tsShiftDone = false;
        LowLatencySpeedControl.setSpeed(1.0f);
        currentSpeed = 1.0f;
        lagStartMs = 0;
        frameLagMs = 0;
        ptsDriftMs = 0;
        baseWallMinusPtsMs = Long.MIN_VALUE;
        lastFrameOffsetLogMs = 0;
        lastSpeedChangeMs = 0;
        try {
            // 低延迟：尽量缩短起播与重缓冲等待；RTP over TCP 避免 UDP 丢包导致花屏
            DefaultLoadControl loadControl = new DefaultLoadControl.Builder()
                    .setBufferDurationsMs(
                            RobotConfig.RTSP_BUFFER_MIN_MS,
                            RobotConfig.RTSP_BUFFER_MAX_MS,
                            RobotConfig.RTSP_BUFFER_PLAYBACK_MS,
                            RobotConfig.RTSP_BUFFER_REBUFFER_MS)
                    .build();
            // 显式优先高通硬件 HEVC 解码器，避免落到软件解码
            final androidx.media3.exoplayer.mediacodec.MediaCodecSelector selector =
                    (mimeType, secure, tunneling) -> {
                        java.util.List<androidx.media3.exoplayer.mediacodec.MediaCodecInfo> all =
                                androidx.media3.exoplayer.mediacodec.MediaCodecUtil.getDecoderInfos(
                                        mimeType, secure, tunneling);
                        if ("video/hevc".equals(mimeType)) {
                            java.util.List<androidx.media3.exoplayer.mediacodec.MediaCodecInfo> sorted =
                                    new ArrayList<>(all);
                            sorted.sort((a, b) -> Integer.compare(
                                    "OMX.qcom.video.decoder.hevc".equals(a.name) ? 0 : 1,
                                    "OMX.qcom.video.decoder.hevc".equals(b.name) ? 0 : 1));
                            return sorted;
                        }
                        return all;
                    };
            androidx.media3.exoplayer.DefaultRenderersFactory renderersFactory =
                    new androidx.media3.exoplayer.DefaultRenderersFactory(playerView.getContext())
                            .setEnableDecoderFallback(true)
                            .setMediaCodecSelector(selector);
            player = new ExoPlayer.Builder(playerView.getContext(), renderersFactory)
                    .setLoadControl(loadControl)
                    .setLivePlaybackSpeedControl(new LowLatencySpeedControl())
                    .build();
            player.addListener(new Player.Listener() {
                @Override
                public void onPlaybackStateChanged(int state) {
                    Log.i(TAG, "播放状态: " + state + " pos=" + player.getCurrentPosition()
                        + " bufPos=" + player.getBufferedPosition());
                if (state == Player.STATE_READY) {
                        retryDelayMs = Math.max(2000, RobotConfig.RTSP_RETRY_MS);
                        handler.removeCallbacks(bufferingWatchdog);
                        notifyState(true, "RTSP 已连接");
                        if (!tsShiftDone) {
                            tsShiftDone = true;
                            shiftSampleTimestampsToFirst();
                        }
                        handler.removeCallbacks(latencyController);
                        handler.post(latencyController);
                        if (lastFrameRenderMs == 0) lastFrameRenderMs = SystemClock.elapsedRealtime();
                        handler.removeCallbacks(frameWatchdog);
                        handler.postDelayed(frameWatchdog, 1000);
                    } else if (state == Player.STATE_BUFFERING) {
                        notifyState(false, "RTSP 缓冲中…");
                        handler.removeCallbacks(bufferingWatchdog);
                        handler.postDelayed(bufferingWatchdog, 8000);
                    } else if (state == Player.STATE_ENDED) {
                        notifyState(false, "RTSP 流结束");
                    }
                }

                @Override
                public void onPlayerError(PlaybackException error) {
                    Log.w(TAG, "RTSP 播放失败: " + error.getMessage());
                    logNetworkDiagnostics();
                    notifyState(false, "RTSP 连接失败，重试中…");
                    scheduleRetry();
                }
            });
            player.addAnalyticsListener(new AnalyticsListener() {
                @Override
                public void onVideoDecoderInitialized(
                        EventTime eventTime, String decoderName, long initializedTimestampMs,
                        long initializationDurationMs) {
                    Log.i(TAG, "解码器: " + decoderName);
                }

                @Override
                public void onVideoFrameProcessingOffset(
                        EventTime eventTime, long totalProcessingOffsetUs, int frameCount) {
                    if (frameCount <= 0) return;
                    long avgMs = totalProcessingOffsetUs / frameCount / 1000;
                    frameLagMs = avgMs;
                    long now = SystemClock.elapsedRealtime();
                    if (now - lastFrameOffsetLogMs >= 2000) {
                        lastFrameOffsetLogMs = now;
                        long bufMs = player == null ? -1 : player.getTotalBufferedDuration() / 1000;
                        Log.i(TAG, "帧处理偏移: avg=" + avgMs + "ms frames=" + frameCount
                                + " buf=" + bufMs + "ms speed=" + currentSpeed);
                    }
                }

                @Override
                public void onDroppedVideoFrames(
                        EventTime eventTime, int droppedFrames, long elapsedMs) {
                    if (droppedFrames > 0) {
                        Log.i(TAG, "丢帧: " + droppedFrames + " 统计时长=" + elapsedMs + "ms");
                    }
                }
            });
            player.setVideoFrameMetadataListener(new VideoFrameMetadataListener() {
                @Override
                public void onVideoFrameAboutToBeRendered(
                        long presentationTimeUs, long releaseTimeNs,
                        androidx.media3.common.Format format, android.media.MediaFormat mediaFormat) {
                    long nowNs = System.nanoTime();
                    long lateMs = (nowNs - releaseTimeNs) / 1_000_000;
                    frameLagMs = lateMs;
                    long nowWallMs = SystemClock.elapsedRealtime();
                    lastFrameRenderMs = nowWallMs;
                    long ptsMs = presentationTimeUs / 1000;
                    long delta = nowWallMs - ptsMs;
                    if (baseWallMinusPtsMs == Long.MIN_VALUE) {
                        baseWallMinusPtsMs = delta;
                    } else {
                        ptsDriftMs = delta - baseWallMinusPtsMs;
                    }
                    if (nowWallMs - lastFrameOffsetLogMs >= 2000) {
                        lastFrameOffsetLogMs = nowWallMs;
                        Log.i(TAG, "帧回调: late=" + lateMs + "ms drift=" + ptsDriftMs
                                + "ms pts=" + ptsMs + "ms speed=" + currentSpeed);
                    }
                }
            });
            if (playerView != null) playerView.setPlayer(player);
            RtspMediaSource mediaSource = new RtspMediaSource.Factory()
                    .setForceUseRtpTcp(RobotConfig.RTSP_FORCE_TCP)
                    .setTimeoutMs(RobotConfig.RTSP_TIMEOUT_MS)
                    .createMediaSource(MediaItem.fromUri(url));
            player.setMediaSource(mediaSource);
            player.prepare();
            player.setPlayWhenReady(true);
        } catch (Throwable t) {
            Log.w(TAG, "RTSP 初始化失败", t);
            notifyState(false, "RTSP 初始化失败，重试中…");
            scheduleRetry();
        }
    }

    /**
     * 接管直播流的自动变速：RTSP 时间轴没有 live offset（ExoPlayer 默认会一直保持 1x），
     * 这里按当前缓冲水位直接给出播放倍速，缓冲超阈值时微加速并丢弃迟到帧，降到目标水位恢复 1x。
     */
    private static final class LowLatencySpeedControl implements LivePlaybackSpeedControl {
        private static volatile float speed = 1.0f;

        static void setSpeed(float value) {
            speed = value;
        }

        @Override
        public void setLiveConfiguration(MediaItem.LiveConfiguration liveConfiguration) {
        }

        @Override
        public void setTargetLiveOffsetOverrideUs(long targetLiveOffsetOverrideUs) {
        }

        @Override
        public void notifyRebuffer() {
        }

        @Override
        public float getAdjustedPlaybackSpeed(long playbackPositionUs, long bufferedDurationUs) {
            return speed;
        }

        @Override
        public long getTargetLiveOffsetUs() {
            return 0;
        }
    }

    private static boolean reflectionReady = false;
    private static boolean reflectionFailed = false;
    private static Field fInternalPlayer;
    private static Field fQueue;
    private static Field fPlaying;
    private static Field fMaskedPeriod;
    private static Field fMediaPeriod;
    private static Field fLoaderWrappers;
    private static Field fSampleQueue;
    private static Field fTimesUs;
    private static Field fFlags;
    private static Field fLength;
    private static Field fCapacity;
    private static Field fRelativeFirstIndex;
    private static Field fSampleOffsetUs;
    private static Field fPendingSeek;
    private static Field fReadPosition;
    private static Field fLargestQueued;
    private static Method mSeekToInternal;

    private static Field findField(Class<?> cls, String name) throws Exception {
        Field f = cls.getDeclaredField(name);
        f.setAccessible(true);
        return f;
    }

    private static synchronized boolean initReflection() {
        if (reflectionReady) return true;
        if (reflectionFailed) return false;
        try {
            fInternalPlayer = findField(
                    Class.forName("androidx.media3.exoplayer.ExoPlayerImpl"), "internalPlayer");
            fQueue = findField(
                    Class.forName("androidx.media3.exoplayer.ExoPlayerImplInternal"), "queue");
            mSeekToInternal = Class.forName("androidx.media3.exoplayer.ExoPlayerImplInternal")
                    .getMethod("seekTo", androidx.media3.common.Timeline.class, int.class, long.class);
            mSeekToInternal.setAccessible(true);
            fPlaying = findField(
                    Class.forName("androidx.media3.exoplayer.MediaPeriodQueue"), "playing");
            fMaskedPeriod = findField(
                    Class.forName("androidx.media3.exoplayer.source.MaskingMediaPeriod"),
                    "mediaPeriod");
            fMediaPeriod = findField(
                    Class.forName("androidx.media3.exoplayer.MediaPeriodHolder"), "mediaPeriod");
            fLoaderWrappers = findField(
                    Class.forName("androidx.media3.exoplayer.rtsp.RtspMediaPeriod"),
                    "rtspLoaderWrappers");
            fSampleQueue = findField(
                    Class.forName("androidx.media3.exoplayer.rtsp.RtspMediaPeriod$RtspLoaderWrapper"),
                    "sampleQueue");
            Class<?> sq = Class.forName("androidx.media3.exoplayer.source.SampleQueue");
            fTimesUs = findField(sq, "timesUs");
            fFlags = findField(sq, "flags");
            fLength = findField(sq, "length");
            fCapacity = findField(sq, "capacity");
            fRelativeFirstIndex = findField(sq, "relativeFirstIndex");
            fSampleOffsetUs = findField(sq, "sampleOffsetUs");
            fReadPosition = findField(sq, "readPosition");
            fLargestQueued = findField(sq, "largestQueuedTimestampUs");
            fPendingSeek = findField(
                    Class.forName("androidx.media3.exoplayer.rtsp.RtspMediaPeriod"),
                    "pendingSeekPositionUs");
            reflectionReady = true;
            return true;
        } catch (Throwable t) {
            reflectionFailed = true;
            Log.w(TAG, "关键帧反射初始化失败: " + t);
            return false;
        }
    }

    private static long lastReflectionLogMs = 0;

    private static void maybeLogReflection(String msg) {
        long now = SystemClock.elapsedRealtime();
        if (now - lastReflectionLogMs >= 2000) {
            lastReflectionLogMs = now;
            Log.i(TAG, "关键帧探测: " + msg);
        }
    }

    /**
     * 从 RTSP SampleQueue 缓冲中找最新关键帧，返回可直接传给 player.seekTo 的毫秒目标。
     * 若关键帧时间戳不是整毫秒，把它对齐到整毫秒（最多提前 1ms），
     * 避免 seek 后关键帧早于 startTimeUs 被标为 DECODE_ONLY 导致解码器不出帧。
     */
    private long findLatestBufferedKeyframeTargetMs() {
        try {
            if (!initReflection()) {
                maybeLogReflection("initReflection=false");
                return Long.MIN_VALUE;
            }
            Object internal = fInternalPlayer.get(player);
            if (internal == null) {
                maybeLogReflection("internal=null");
                return Long.MIN_VALUE;
            }
            Object queue = fQueue.get(internal);
            Object holder = queue == null ? null : fPlaying.get(queue);
            Object period = holder == null ? null : fMediaPeriod.get(holder);
            for (int depth = 0; period != null && depth < 3
                    && period.getClass().getName().contains("MaskingMediaPeriod"); depth++) {
                period = fMaskedPeriod.get(period);
            }
            if (period == null) {
                maybeLogReflection("period=null holder=" + holder);
                return Long.MIN_VALUE;
            }
            Object wrappersObj = fLoaderWrappers.get(period);
            if (!(wrappersObj instanceof List)) {
                maybeLogReflection("periodCls=" + period.getClass().getName() + " wrappers=" + wrappersObj);
                return Long.MIN_VALUE;
            }
            long latest = Long.MIN_VALUE;
            long[] latestTimes = null;
            int latestIdx = -1;
            StringBuilder diag = new StringBuilder();
            for (Object w : (List<?>) wrappersObj) {
                if (w == null) continue;
                Object sq = fSampleQueue.get(w);
                if (sq == null) continue;
                int len = fLength.getInt(sq);
                int cap = fCapacity.getInt(sq);
                int rel = fRelativeFirstIndex.getInt(sq);
                long offset = fSampleOffsetUs.getLong(sq);
                if (len <= 0 || cap <= 0) continue;
                long[] times = (long[]) fTimesUs.get(sq);
                int[] flags = (int[]) fFlags.get(sq);
                if (times == null || flags == null) continue;
                int kfCount = 0;
                long firstT = Long.MAX_VALUE;
                for (int i = 0; i < len; i++) {
                    int idx = (rel + i) % cap;
                    // timesUs 在 sampleMetadata 阶段已加上 sampleOffsetUs，这里不能再加
                    long t = times[idx];
                    if (t < firstT) firstT = t;
                    if ((flags[idx] & 1) != 0) {
                        kfCount++;
                        if (t > latest) {
                            latest = t;
                            latestTimes = times;
                            latestIdx = idx;
                        }
                    }
                }
                diag.append("off=").append(offset).append(" len=").append(len)
                        .append(" cap=").append(cap).append(" readPos=")
                        .append(fReadPosition.getInt(sq)).append(" largest=")
                        .append(fLargestQueued.getLong(sq) / 1000)
                        .append(" kf=").append(kfCount).append(" first=").append(firstT / 1000)
                        .append("ms latestKf=").append(latest == Long.MIN_VALUE ? -1 : latest / 1000);
            }
            maybeLogReflection(diag.toString());
            if (latest == Long.MIN_VALUE || latestTimes == null || latestIdx < 0) {
                return Long.MIN_VALUE;
            }
            long targetMs = latest / 1000;
            long alignedUs = targetMs * 1000;
            if (alignedUs < latest) {
                latestTimes[latestIdx] = alignedUs;
            }
            return targetMs;
        } catch (Throwable t) {
            maybeLogReflection("err=" + t);
            return Long.MIN_VALUE;
        }
    }

    /**
     * 起播时把已缓冲样本的时间戳整体前移到首帧为 0，消除 RTSP 握手/等关键帧造成的
     * 数百毫秒时间轴空洞；不 seek、不 flush 解码器，后续样本通过 sampleOffsetUs 同步偏移。
     */
    private void shiftSampleTimestampsToFirst() {
        try {
            if (!initReflection()) return;
            Object internal = fInternalPlayer.get(player);
            Object queue = internal == null ? null : fQueue.get(internal);
            Object holder = queue == null ? null : fPlaying.get(queue);
            Object period = holder == null ? null : fMediaPeriod.get(holder);
            for (int depth = 0; period != null && depth < 3
                    && period.getClass().getName().contains("MaskingMediaPeriod"); depth++) {
                period = fMaskedPeriod.get(period);
            }
            if (period == null) return;
            Object wrappersObj = fLoaderWrappers.get(period);
            if (!(wrappersObj instanceof List)) return;
            List<Object> queues = new ArrayList<>();
            long first = Long.MAX_VALUE;
            for (Object w : (List<?>) wrappersObj) {
                if (w == null) continue;
                Object sq = fSampleQueue.get(w);
                if (sq == null) continue;
                int len = fLength.getInt(sq);
                int cap = fCapacity.getInt(sq);
                int rel = fRelativeFirstIndex.getInt(sq);
                if (len <= 0 || cap <= 0) continue;
                long[] times = (long[]) fTimesUs.get(sq);
                if (times == null) continue;
                queues.add(sq);
                for (int i = 0; i < len; i++) {
                    long t = times[(rel + i) % cap];
                    if (t < first) first = t;
                }
            }
            if (queues.isEmpty() || first <= 0 || first == Long.MAX_VALUE) return;
            shiftQueues(queues, first);
            Log.i(TAG, "时间戳前移: shift=" + first / 1000 + "ms queues=" + queues.size());
        } catch (Throwable t) {
            Log.w(TAG, "时间戳前移失败: " + t);
        }
    }

    /** 把各 SampleQueue 缓冲样本时间戳整体前移 deltaUs（同时调整后续样本偏移），不 seek、不 flush。 */
    private void shiftSamplesBy(long deltaUs) {
        try {
            if (!initReflection()) return;
            Object internal = fInternalPlayer.get(player);
            Object queue = internal == null ? null : fQueue.get(internal);
            Object holder = queue == null ? null : fPlaying.get(queue);
            Object period = holder == null ? null : fMediaPeriod.get(holder);
            for (int depth = 0; period != null && depth < 3
                    && period.getClass().getName().contains("MaskingMediaPeriod"); depth++) {
                period = fMaskedPeriod.get(period);
            }
            if (period == null) return;
            Object wrappersObj = fLoaderWrappers.get(period);
            if (!(wrappersObj instanceof List)) return;
            List<Object> queues = new ArrayList<>();
            for (Object w : (List<?>) wrappersObj) {
                if (w == null) continue;
                Object sq = fSampleQueue.get(w);
                if (sq != null) queues.add(sq);
            }
            if (queues.isEmpty()) return;
            shiftQueues(queues, deltaUs);
        } catch (Throwable t) {
            Log.w(TAG, "时间戳追赶失败: " + t);
        }
    }

    private void shiftQueues(List<Object> queues, long deltaUs) throws Exception {
        for (Object sq : queues) {
            int len = fLength.getInt(sq);
            int cap = fCapacity.getInt(sq);
            int rel = fRelativeFirstIndex.getInt(sq);
            if (len <= 0 || cap <= 0) continue;
            long[] times = (long[]) fTimesUs.get(sq);
            if (times == null) continue;
            for (int i = 0; i < len; i++) {
                int idx = (rel + i) % cap;
                times[idx] -= deltaUs;
            }
            fLargestQueued.setLong(sq, fLargestQueued.getLong(sq) - deltaUs);
            fSampleOffsetUs.setLong(sq, fSampleOffsetUs.getLong(sq) - deltaUs);
        }
    }

    private final Runnable latencyController = new Runnable() {
        @Override
        public void run() {
            if (released || player == null) return;
            if (player.getPlaybackState() == Player.STATE_READY) {
                long now = SystemClock.elapsedRealtime();
                long posMs = Math.max(0, player.getCurrentPosition());
                long bufPosMs = player.getBufferedPosition();
                long bufferedMs = bufPosMs > posMs ? (bufPosMs - posMs) : 0;
                // RTSP 的 getTotalBufferedDuration() 不可用（长期 0~2ms），
                // 用 已缓冲位置 - 当前播放位置 作为播放点落后直播边缘的真实积压。
                long lagMs = Math.max(bufferedMs, Math.max(0, frameLagMs));
                // 低频、限幅追帧：每秒最多一次，每次最多前移 100ms，降低并发改写 SampleQueue 的风险。
                if (bufferedMs > RobotConfig.RTSP_CATCHUP_TARGET_MS + 50
                        && now - lastCatchupMs >= RobotConfig.RTSP_CATCHUP_INTERVAL_MS) {
                    long excessMs = Math.min(
                            bufferedMs - RobotConfig.RTSP_CATCHUP_TARGET_MS,
                            RobotConfig.RTSP_CATCHUP_MAX_SHIFT_MS);
                    if (excessMs >= 30) {
                        lastCatchupMs = now;
                        shiftSamplesBy(excessMs * 1000);
                        Log.i(TAG, "低频追赶: lag=" + bufferedMs + "ms shift=" + excessMs + "ms");
                    }
                }
                if (now - lastStatusLogMs >= 2000) {
                    lastStatusLogMs = now;
                    Log.i(TAG, "视频状态: lag=" + lagMs + "ms buf=" + bufferedMs
                            + "ms pos=" + posMs + " bufPos=" + bufPosMs
                            + " live=" + player.isCurrentMediaItemLive()
                            + " drift=" + ptsDriftMs + "ms speed=" + currentSpeed
                            + " actualSpeed=" + player.getPlaybackParameters().speed);
                }
            }
            handler.postDelayed(this, RobotConfig.RTSP_LATENCY_CHECK_MS);
        }
    };

    /** 重新建立 RTSP 会话，丢弃已堆积的缓冲，直接看最新帧。 */
    private void resyncToLive() {
        if (released) return;
        prepare();
    }

    private void scheduleRetry() {
        if (released || retryScheduled) return;
        retryScheduled = true;
        long delay = retryDelayMs;
        retryDelayMs = Math.min(30000, retryDelayMs * 2);
        handler.postDelayed(() -> {
            retryScheduled = false;
            prepare();
        }, delay);
    }

    /** 连接失败时打印本机各网卡 IPv4 地址，便于确认是否存在 192.168.144.x 路由 */
    private void logNetworkDiagnostics() {
        try {
            StringBuilder sb = new StringBuilder("本机网卡: ");
            Enumeration<NetworkInterface> nis = NetworkInterface.getNetworkInterfaces();
            boolean any = false;
            while (nis != null && nis.hasMoreElements()) {
                NetworkInterface ni = nis.nextElement();
                if (!ni.isUp() || ni.isLoopback()) continue;
                java.util.List<java.net.InterfaceAddress> addrs = ni.getInterfaceAddresses();
                for (java.net.InterfaceAddress ia : addrs) {
                    if (ia.getAddress() instanceof Inet4Address) {
                        sb.append(ni.getName()).append('=')
                                .append(ia.getAddress().getHostAddress()).append(' ');
                        any = true;
                    }
                }
            }
            Log.w(TAG, any ? sb.toString() : "本机网卡: 无可用 IPv4 接口");
        } catch (Throwable t) {
            Log.w(TAG, "网络诊断失败", t);
        }
    }

    private void notifyState(boolean playing, String message) {
        if (listener != null) listener.onRtspState(playing, message);
    }

    public void pause() {
        if (player != null) player.setPlayWhenReady(false);
    }

    public void resume() {
        if (player != null) {
            player.setPlayWhenReady(true);
        } else {
            prepare();
        }
    }

    public void stop() {
        released = true;
        handler.removeCallbacksAndMessages(null);
        releasePlayer();
    }

    private void releasePlayer() {
        handler.removeCallbacks(latencyController);
        handler.removeCallbacks(frameWatchdog);
        LowLatencySpeedControl.setSpeed(1.0f);
        currentSpeed = 1.0f;
        if (player != null) {
            player.setPlayWhenReady(false);
            player.stop();
            player.release();
            player = null;
        }
        if (playerView != null) playerView.setPlayer((ExoPlayer) null);
    }
}