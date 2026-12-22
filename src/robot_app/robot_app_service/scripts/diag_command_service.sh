#!/usr/bin/env bash
# 命令服务诊断（RK3588 机载）
#
# 用途：App 调用 /robot_app/command 时 rosbridge 报
#       "call_service InvalidServiceException: Service /robot_app/command does not exist"
#       时，定位是「主节点进程已退出」还是「服务未注册 / 类型不可用 / DDS 不可见」。
#
# 用法：bash ~/robot_app_service/scripts/diag_command_service.sh
set -uo pipefail

SERVICE=robot_app_service
UNIT_FILE="/etc/systemd/system/${SERVICE}.service"
COMMAND_SERVICE=/robot_app/command

echo "==== 1. 服务单元状态（关注 Active / Main PID / 重启次数） ===="
systemctl status "$SERVICE" --no-pager -l 2>/dev/null | head -n 15 || echo "未找到 $SERVICE"

echo
echo "==== 2. 进程是否都还活着（launch 只拉起子进程，单节点退出不会结束 launch） ===="
pgrep -af 'robot_app_service_node' || echo '× robot_app_service_node 未运行（崩溃/未启动）'
pgrep -af 'rosbridge_websocket' || echo '× rosbridge_websocket 未运行'

echo
echo "==== 3. 主节点启动期错误（关键：Traceback / ModuleNotFound / process has died） ===="
journalctl -u "$SERVICE" -b --no-pager 2>/dev/null \
    | grep -nE 'Traceback|ModuleNotFoundError|ImportError|process has died|已启动，等待遥控器指令|robot_app_service_node' \
    | tail -n 40 || echo '（无匹配记录）'

echo
echo "==== 4. 以服务相同的环境进入 ROS（ROS_DOMAIN_ID=0 与 systemd 单元一致） ===="
source /opt/ros/humble/setup.bash
if [ -f /home/cat/robot_app_service/install/setup.bash ]; then
    source /home/cat/robot_app_service/install/setup.bash
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset>}"

echo
echo "==== 5. 节点与服务列表 ===="
ros2 node list 2>/dev/null | grep -E 'robot_app|rosbridge' || echo '（未发现 robot_app / rosbridge 节点）'
ros2 service list 2>/dev/null | grep -E 'robot_app' || echo "（未发现机器人服务，$COMMAND_SERVICE 不在 DDS 图中）"

echo
echo "==== 6. 服务类型（应为 robot_app_interfaces/srv/RobotCommand） ===="
ros2 service type "$COMMAND_SERVICE" 2>&1 || true
ros2 interface show robot_app_interfaces/srv/RobotCommand 2>&1 | head -n 5 || true

echo
echo "==== 7. Python 依赖导入自检（与 systemd 环境一致，最容易踩坑） ===="
python3 - <<'PY' 2>&1
for name in ('px4_msgs.msg', 'robot_app_interfaces.srv', 'sensor_msgs.msg', 'std_srvs.srv'):
    try:
        __import__(name)
        print(f'  OK   {name}')
    except Exception as exc:
        print(f'  FAIL {name}: {exc}')
PY

echo
echo "==== 8. 判定建议 ===="
echo "· 第 2 步缺 robot_app_service_node → 主节点已崩溃；看第 3 步的 Traceback / ModuleNotFoundError"
echo "· 第 7 步 px4_msgs FAIL → systemd 的 ExecStart 未 source px4_msgs 所在工作区（如 ~/uav_service/install/setup.bash）"
echo "· 第 7 步 robot_app_interfaces FAIL → 未 colcon build 该接口包，或 install/ 未 source"
echo "· 节点在、服务列表也有 → 检查 App 侧服务名拼写与 rosbridge 连接的目标机载 IP"
