package com.robotapp.uav.video;

import android.os.Handler;
import android.os.Looper;
import android.util.Log;

import androidx.annotation.Nullable;

import java.net.Inet4Address;
import java.net.NetworkInterface;
import java.util.Enumeration;
import androidx.media3.common.MediaItem;
import androidx.media3.common.PlaybackException;
import androidx.media3.common.Player;
import androidx.media3.exoplayer.ExoPlayer;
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

    private final Handler handler = new Handler(Looper.getMainLooper());
    private final PlayerView playerView;

    private ExoPlayer player;
    private String url = RobotConfig.RTSP_URL;
    private boolean released;
    private boolean retryScheduled;
    private Listener listener;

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
        try {
            player = new ExoPlayer.Builder(playerView.getContext()).build();
            player.addListener(new Player.Listener() {
                @Override
                public void onPlaybackStateChanged(int state) {
                    if (state == Player.STATE_READY) {
                        notifyState(true, "RTSP 已连接");
                    } else if (state == Player.STATE_BUFFERING) {
                        notifyState(false, "RTSP 缓冲中…");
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
            if (playerView != null) playerView.setPlayer(player);
            player.setMediaItem(MediaItem.fromUri(url));
            player.prepare();
            player.setPlayWhenReady(true);
        } catch (Throwable t) {
            Log.w(TAG, "RTSP 初始化失败", t);
            notifyState(false, "RTSP 初始化失败，重试中…");
            scheduleRetry();
        }
    }

    private void scheduleRetry() {
        if (released || retryScheduled) return;
        retryScheduled = true;
        handler.postDelayed(() -> {
            retryScheduled = false;
            prepare();
        }, RobotConfig.RTSP_RETRY_MS);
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
        if (player != null) {
            player.setPlayWhenReady(false);
            player.stop();
            player.release();
            player = null;
        }
        if (playerView != null) playerView.setPlayer((ExoPlayer) null);
    }
}