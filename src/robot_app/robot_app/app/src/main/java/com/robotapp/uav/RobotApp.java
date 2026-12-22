package com.robotapp.uav;

import android.app.Application;

import com.robotapp.uav.ros2.Ros2Manager;

public class RobotApp extends Application {

    @Override
    public void onCreate() {
        super.onCreate();
        // 提前选择 ROS2 实现：RobotConfig.USE_MOCK_CLIENT=true 时用演示客户端，否则用 rosbridge 真实客户端
        Ros2Manager.init(this);
    }

    @Override
    public void onTerminate() {
        Ros2Manager.shutdown();
        super.onTerminate();
    }
}
