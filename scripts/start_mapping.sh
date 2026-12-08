#!/bin/bash
# ============================================================
# 后雷达建图：车辆外参统一由 vehicle_tf 发布
# ============================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd "$SCRIPT_DIR/.." && pwd)"
source /opt/ros/noetic/setup.bash
source "$WORKSPACE/devel/setup.bash"
echo "后雷达建图：默认后雷达 192.168.1.201，前雷达用于感知"
echo "固定外参：vehicle_tf/urdf/rear_lidar.urdf；铰接角：/vehicle/state"
echo "可覆盖参数，例如 start_can:=false、sensor_ip:=192.168.1.201"
exec roslaunch vehicle_tf rear_mapping.launch viz:=true "$@"
