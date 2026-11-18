#!/usr/bin/env bash
# 演示脚本：准备环境 -> 启动官方仿真（若未运行）-> 启动自瞄 -> 录制视频。
#
# 用法：
#   scripts/run_demo.sh [输出 mp4 路径]
#
# 环境变量：
#   SIM_ROOT   官方仿真根目录（默认 ../robomini_sim-main）
#   ROS_SETUP  ROS 2 setup 脚本（默认 /opt/ros/jazzy/setup.bash）
#   SIDE       blue / red（默认 blue）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"
SIM_ROOT="${SIM_ROOT:-$(cd "$WS_DIR/../robomini_sim-main" 2>/dev/null && pwd || true)}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
SIDE="${SIDE:-blue}"
OUT="${1:-$WS_DIR/../demo/autoaim_demo.mp4}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$WS_DIR/../.ros_logs}"
export ROS_HOME="${ROS_HOME:-$WS_DIR/../.ros_home}"
export HOME="${HOME:-$WS_DIR/../.home}"

if [[ -z "$SIM_ROOT" || ! -d "$SIM_ROOT/ros2_ws/install" ]]; then
  echo "[demo] 找不到官方仿真构建，请设置 SIM_ROOT=<官方仿真根目录>" >&2
  exit 1
fi

set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$SIM_ROOT/ros2_ws/install/setup.bash"
# shellcheck disable=SC1090
source "$WS_DIR/install/setup.bash"
set -u

mkdir -p "$(dirname "$OUT")"

echo "[demo] 官方仿真: $SIM_ROOT"
echo "[demo] 输出视频: $OUT"

if ! ros2 topic list 2>/dev/null | grep -q '^/camera/image_raw$'; then
  echo "[demo] 启动官方仿真..."
  nohup ros2 launch robomini_sim sim.launch.py side:="$SIDE" > "$WS_DIR/../sim_demo.log" 2>&1 &
  sleep 8
fi

echo "[demo] 复位能量机关..."
ros2 service call /sim/reset std_srvs/srv/Trigger >/dev/null 2>&1 || true

echo "[demo] 启动自瞄 + 录制（Ctrl-C 结束）"
exec ros2 launch robomini_autoaim autoaim.launch.py \
  side:="$SIDE" fire:=true display:=false record:=true record_path:="$OUT"
