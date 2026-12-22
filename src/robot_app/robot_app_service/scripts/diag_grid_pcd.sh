#!/usr/bin/env bash
# 已采点云主题可见性诊断（RK3588 机载）
#
# 用途：App「已采点云」提示「暂无已采点云数据」时，确认 robot_app_service 所在的
#       DDS 环境能否看到采集链路主题 /grid_map/occupancy_inflate/web_processed。
#
# 用法：bash ~/robot_app_service/scripts/diag_grid_pcd.sh
set -uo pipefail

TOPIC="${1:-/grid_map/occupancy_inflate/web_processed}"
SERVICE=robot_app_service
UNIT_FILE="/etc/systemd/system/${SERVICE}.service"

echo "==== 1. 服务单元环境 ===="
if [ -f "$UNIT_FILE" ]; then
    grep -E '^\s*Environment' "$UNIT_FILE" || echo '（未显式设置 Environment）'
else
    echo "未找到 $UNIT_FILE"
fi

echo
echo "==== 2. 当前 shell 的 DDS 环境（与上面必须一致） ===="
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>}"
echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset>}"
echo "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-<unset>}"

echo
echo "==== 3. 服务是否在运行 ===="
systemctl is-active "$SERVICE" || true

# 以服务相同的环境进入 ROS 环境（ROS_DOMAIN_ID=0 与 systemd 单元一致）
source /opt/ros/humble/setup.bash
if [ -f /home/cat/robot_app_service/install/setup.bash ]; then
    source /home/cat/robot_app_service/install/setup.bash
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo
echo "==== 4. 主题列表中的相关项 ===="
ros2 topic list 2>/dev/null | grep -E 'web_processed|occupancy_inflate|grid_map' || echo '（未发现相关主题）'

echo
echo "==== 5. 目标主题 info（关注 Publisher count / QoS） ===="
ros2 topic info -v "$TOPIC" 2>/dev/null || echo "主题不存在或不可见: $TOPIC"

echo
echo "==== 6. robot_app_service 节点是否已订阅该主题 ===="
ros2 node list 2>/dev/null | grep -E 'robot_app_service|rosbridge' || true
ros2 node info /robot_app_service 2>/dev/null | sed -n '/Subscribers/,$p' | head -n 30 || true

echo
echo "==== 7. 主题是否有持续数据（5s 采样） ===="
timeout 5 ros2 topic hz "$TOPIC" 2>&1 | tail -n 5 || true

echo
echo "==== 8. 服务日志中的已采点云记录 ===="
journalctl -u "$SERVICE" -n 2000 --no-pager 2>/dev/null | grep -E '已采点云' | tail -n 20 || true

echo
echo "==== 判定建议 ===="
echo "· 第 5 步 Publisher count = 0 → 服务与采集链路不在同一 DDS 图（检查 ROS_DOMAIN_ID / RMW_IMPLEMENTATION / ROS_LOCALHOST_ONLY / 多网卡）"
echo "· Publisher count > 0 但第 8 步无「首次收到消息」→ QoS 或类型不匹配，对比第 5 步的 QoS 与类型"
echo "· 有「首次收到消息」但随后是「无有效点」→ 点云 x/y/z 全为 NaN，需检查采集链路输出"
