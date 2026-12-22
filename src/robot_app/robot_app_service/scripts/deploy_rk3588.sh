#!/bin/bash
# robot_app_service RK3588 部署脚本（在 RK3588 机载电脑上执行）
# 本仓库即 colcon 工作区：src/ 下含 robot_app_service 与 robot_app_interfaces 两个包
# 依赖：Ubuntu 22.04 + ROS2 Humble + colcon + px4_msgs（版本与 uav_service 一致）
# 默认部署路径：~/robot_app_service（可通过环境变量修改后拷贝）
set -e

SRC_DIR="$(cd "$(dirname "$0")/.." && pwd)"   # 仓库根目录（工作区）
DEPLOY_DIR=${ROBOT_APP_SERVICE_DIR:-$HOME/robot_app_service}

source /opt/ros/humble/setup.bash

# rosbridge_suite：App 经 WebSocket(JSON) 接入，rosbridge_server 在 launch 中随服务启动
if ! ros2 pkg list 2>/dev/null | grep -q '^rosbridge_server$'; then
    echo "未检测到 rosbridge_server，正在安装 rosbridge_suite ..."
    sudo apt-get update && sudo apt-get install -y ros-humble-rosbridge-suite
fi

# 同步到机载部署目录（在本机仓库执行时即原目录）
mkdir -p "$(dirname "$DEPLOY_DIR")"
if [ "$SRC_DIR" != "$DEPLOY_DIR" ]; then
    rm -rf "$DEPLOY_DIR"
    mkdir -p "$DEPLOY_DIR"
    cp -r "$SRC_DIR/src" "$SRC_DIR/systemd" "$SRC_DIR/scripts" "$DEPLOY_DIR/"
fi

cd "$DEPLOY_DIR"
colcon build --packages-select robot_app_interfaces robot_app_service

# systemd 服务
sudo cp "$DEPLOY_DIR/systemd/robot_app_service.service" /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable robot_app_service.service

# 必须重启：colcon build 只更新 install/，不重启时旧进程仍运行旧代码，
# 会出现 App 已升级但机载仍返回「未知指令类型: CLOUDS」等问题
sudo systemctl restart robot_app_service.service

echo "部署完成（工作区: $DEPLOY_DIR），robot_app_service 已重启并加载新构建"
echo "查看状态: systemctl status robot_app_service"
echo "查看日志: journalctl -u robot_app_service -f"
