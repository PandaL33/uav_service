package com.robotapp.uav.ros2;

import android.content.Context;
import android.util.Log;

import com.robotapp.uav.RobotConfig;

/**
 * ROS 客户端工厂：默认使用基于 rosbridge_suite 的 WebSocket 客户端
 * （{@link RosBridgeUavRos2Client}，连接 ws://机载IP:9090）；
 * 置 {@link RobotConfig#USE_MOCK_CLIENT} = true 时回退 {@link MockUavRos2Client} 演示。
 */
public final class Ros2Manager {

    private static final String TAG = "Ros2Manager";

    private static UavRos2Client client;
    private static boolean mock;

    private Ros2Manager() {
    }

    public static synchronized UavRos2Client init(Context context) {
        if (client != null) return client;
        if (RobotConfig.USE_MOCK_CLIENT) {
            client = new MockUavRos2Client();
            mock = true;
            Log.i(TAG, "使用 Mock 演示客户端（USE_MOCK_CLIENT=true）");
        } else {
            client = new RosBridgeUavRos2Client();
            mock = false;
            Log.i(TAG, "使用 rosbridge WebSocket 客户端: " + RobotConfig.WS_URL);
        }
        return client;
    }

    public static synchronized UavRos2Client getClient() {
        if (client == null) init(null);
        return client;
    }

    public static synchronized boolean isMock() {
        return mock;
    }

    public static synchronized void shutdown() {
        if (client != null) {
            client.stop();
            client = null;
        }
    }
}
