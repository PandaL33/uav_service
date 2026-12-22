#!/bin/bash
# 修复 rosbridge_websocket "Address already in use"（9090 被残留进程占用）
# 用法（RK3588 机载电脑上执行）：
#     bash scripts/fix_rosbridge_port.sh [端口，默认 9090]
set -u

PORT=${1:-9090}

echo "== 1. 查看占用 ${PORT} 的进程 =="
sudo ss -ltnp "sport = :${PORT}" || true
echo
echo "== 2. 查看相关进程（含 systemd 之外的游离实例）=="
ps -ef | grep -E "rosbridge_websocket|robot_app_service\.launch|robot_app_service_node" | grep -v grep || true
echo

echo "== 3. 停止 robot_app_service =="
sudo systemctl stop robot_app_service || true

echo "== 4. 清理残留进程 =="
sudo fuser -k "${PORT}/tcp" 2>/dev/null || true
sudo pkill -f rosbridge_websocket 2>/dev/null || true
sleep 1

if sudo ss -ltn "sport = :${PORT}" | grep -q .; then
    echo "端口 ${PORT} 仍被占用，请按第 1 步的 PID 手动排查（可能是其它服务）"
    exit 1
fi
echo "端口 ${PORT} 已释放"
echo

echo "== 5. 启动 robot_app_service =="
sudo systemctl start robot_app_service
sleep 3
echo "== 6. 服务状态（关键日志）=="
sudo systemctl --no-pager --lines=20 status robot_app_service || true
echo
echo "== 7. 端口确认 =="
sudo ss -ltnp "sport = :${PORT}" || true
echo "若上面出现 rosbridge 监听 0.0.0.0:${PORT}，则 App 可正常连接。"
