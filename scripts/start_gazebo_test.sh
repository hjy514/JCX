#!/bin/bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/sim_env.bash"
echo "Gazebo 仿真：独立 ROS 11321 / Gazebo 11355；不启动硬件雷达或 SocketCAN。"
echo "其他终端请先 source scripts/sim_env.bash"
exec roslaunch vehicle_sim full_stack.launch "$@"
