#!/bin/bash
# robot_app_service RK3588 部署脚本（在 RK3588 机载电脑上执行）
# 构建与 source 统一在 ~/git/xtd2_ws（主工作区，含 px4_msgs 等全部依赖）；
# ~/robot_app_service 仅作为软链接指向仓库源码目录，build/install 也软链接到主工作区。
# 依赖：Ubuntu 22.04 + ROS2 Humble + colcon + px4_msgs（版本与 uav_service 一致）
set -e

SRC_DIR="$(cd "$(dirname "$0")/.." && pwd)"   # robot_app_service 源码目录（仓库内）
WS_DIR=${WS_DIR:-$HOME/git/xtd2_ws}            # 统一构建/运行工作区
DEPLOY_DIR=${ROBOT_APP_SERVICE_DIR:-$HOME/robot_app_service}

source /opt/ros/humble/setup.bash

# rosbridge_suite：App 经 WebSocket(JSON) 接入，rosbridge_server 在 launch 中随服务启动
if ! ros2 pkg list 2>/dev/null | grep -q '^rosbridge_server$'; then
    echo "未检测到 rosbridge_server，正在安装 rosbridge_suite ..."
    sudo apt-get update && sudo apt-get install -y ros-humble-rosbridge-suite
fi

# ~/robot_app_service 软链接到仓库源码目录（不再复制源码）
if [ "$(readlink -f "$DEPLOY_DIR" 2>/dev/null || true)" != "$SRC_DIR" ]; then
    rm -rf "$DEPLOY_DIR"
    ln -s "$SRC_DIR" "$DEPLOY_DIR"
fi
echo "源码软链接: $DEPLOY_DIR -> $SRC_DIR"

# 源码目录下 build/install 软链接到主工作区（与 uav_service 约定一致），
# 这样旧的 $DEPLOY_DIR/install/... 路径仍可用，但实际产物都在主工作区
link_ws_dir() {
    local target="$1" link="$2"
    if [ -e "$link" ] && [ ! -L "$link" ]; then
        rm -rf "$link"
    fi
    ln -sfn "$target" "$link"
}
link_ws_dir "$WS_DIR/build" "$SRC_DIR/build"
link_ws_dir "$WS_DIR/install" "$SRC_DIR/install"

# 统一在主工作区构建
if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
fi
cd "$WS_DIR"
colcon build --packages-select robot_app_interfaces robot_app_service

# px4_msgs 必须在主工作区 install 中，否则节点启动会报 ModuleNotFoundError
if ! python3 -c "import px4_msgs" >/dev/null 2>&1; then
    echo "错误: ${WS_DIR}/install 中缺少 px4_msgs，请先在 ${WS_DIR} 构建：" >&2
    echo "  cd ${WS_DIR} && source install/setup.bash && colcon build --packages-select px4_msgs" >&2
    exit 1
fi

# cyclonedds.xml 要求 socket 接收缓冲 >= 16MB；内核上限不够时 rmw_create_node 直接失败
RMEM_MAX="$(sysctl -n net.core.rmem_max 2>/dev/null || echo 0)"
if [ "$RMEM_MAX" -lt 16777216 ]; then
    echo "提升 net.core.rmem_max / wmem_max 到 32MB（CycloneDDS 16MB 缓冲要求）..."
    printf 'net.core.rmem_max=33554432\nnet.core.wmem_max=33554432\n' \
        | sudo tee /etc/sysctl.d/99-rkdrone-dds.conf >/dev/null
    sudo sysctl -q -p /etc/sysctl.d/99-rkdrone-dds.conf
fi

# systemd 服务（按当前用户/工作区路径渲染，避免新机路径不一致）
sed -e "s#/home/cat/git/xtd2_ws#${WS_DIR}#g" \
    -e "s#/home/cat#${HOME}#g" \
    -e "s#^User=cat#User=$(id -un)#" \
    "$SRC_DIR/systemd/robot_app_service.service" \
    | sudo tee /etc/systemd/system/robot_app_service.service >/dev/null
sudo systemctl daemon-reload
# 默认不开机自启，避免随系统自动拉起；需要时手动 systemctl start
sudo systemctl disable robot_app_service.service 2>/dev/null || true

# 必须重启：colcon build 只更新 install/，不重启时旧进程仍运行旧代码，
# 会出现 App 已升级但机载仍返回「未知指令类型: CLOUDS」等问题
sudo systemctl restart robot_app_service.service

echo "部署完成（主工作区: $WS_DIR，源码软链接: $DEPLOY_DIR），robot_app_service 已重启并加载新构建"
echo "查看状态: systemctl status robot_app_service"
echo "查看日志: journalctl -u robot_app_service -f"
