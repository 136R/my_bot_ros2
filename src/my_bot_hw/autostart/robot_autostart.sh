#!/usr/bin/env bash
# 开机自启：底盘 → 模式管家（定位 → 导航+任务层，APP 上可切建图）→ APP 后端。由 robot.service 调用。
# 手动调试前先 `sudo systemctl stop robot`，否则会起两套抢同一批节点。

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
source /opt/ros/humble/setup.bash
# 工作空间根目录 = 本脚本往上三级（src/my_bot_hw/autostart/）
WS="$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)"
source "$WS/install/setup.bash"

# 可用环境变量 LIDAR_PORT 覆盖
# 建议换成 /dev/serial/by-id/ 下的固定路径，避免插拔后编号变化
LIDAR_PORT=${LIDAR_PORT:-/dev/ttyUSB0}

# 停服务时（KillMode=mixed 只发给本脚本）把 SIGINT 转给各 launch，由它们按顺序关子节点、不会 respawn。
# 后端外面套着 sh（后台 sh 忽略 SIGINT 且不转发），直接发给 sh 的子进程。
PIDS=()
stop() {
    kill -INT "${PIDS[@]}" 2>/dev/null
    [ -n "$APP_SH" ] && pkill -INT -P "$APP_SH"
    wait
    exit 0
}
trap stop INT TERM

# 等 wlan0 拿到 IP 再起 ROS：DDS 在节点启动时选网卡，网卡中途才起来会导致节点间互相发现不到
for _ in $(seq 60); do
    ip -4 -o addr show wlan0 | grep -q inet && break
    sleep 1
done
echo "[autostart] wlan0: $(ip -4 -o addr show wlan0 | awk '{print $4}')"

# 后台 & 起的进程默认忽略 SIGINT，launch 会继承；env --default-signal 恢复，否则停服务时 launch 收不到信号
env --default-signal=INT ros2 launch my_bot_hw robot_bringup.launch.py lidar_port:=$LIDAR_PORT &
PIDS+=($!)
sleep 10
# 定位 + 导航 + 任务层交给模式管家起（APP 上能切到建图模式再切回来）
env --default-signal=INT python3 "$(dirname "$0")/robot_mode.py" &
PIDS+=($!)
# APP 后端（可选）：~/ros_flutter_gui 不存在就跳过
if [ -d ~/ros_flutter_gui ]; then
    (cd ~/ros_flutter_gui && exec sh ./start.sh) &
    APP_SH=$!
fi

wait
