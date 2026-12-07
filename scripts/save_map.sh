#!/bin/bash
# ============================================================
# 一键保存地图
# 固定保存到 ~/桌面/JCX/maps/ 下，按日期命名
# ============================================================

set -e

# ---- 配置 ----
MAP_BASE="$HOME/桌面/JCX/maps"
# 地图名称: map_日期_时间
MAP_NAME="map_$(date +'%Y-%m-%d_%H-%M-%S')"

# ros service 中 destination 会拼接到 $HOME 后面
# 所以 destination 填的是相对于 $HOME 的路径
DESTINATION="/桌面/JCX/maps/${MAP_NAME}"

echo "=============================================="
echo "  保存地图"
echo "=============================================="
echo "  保存路径: ${MAP_BASE}/${MAP_NAME}"
echo "  完整路径: ${HOME}${DESTINATION}"
echo "=============================================="
echo ""
echo "⚠️  注意: liorf 会先删除目标目录再保存,"
echo "   如果目录已存在将被覆盖!"
echo ""

read -p "确认保存? (y/n) " -n 1 -r
echo
if [[ ! $REPLY =~ ^[Yy]$ ]]; then
    echo "已取消"
    exit 0
fi

# ---- Source 环境 ----
source /opt/ros/noetic/setup.bash
source "$HOME/桌面/JCX/devel/setup.bash"

# 确保 maps 目录存在
mkdir -p "$MAP_BASE"

# 检查 roscore 是否在运行
if ! rostopic list &>/dev/null; then
    echo "❌ 错误: ROS master 未运行，请先启动建图"
    exit 1
fi

# 调用 liorf 存图 service
echo "正在保存地图..."
rosservice call /liorf/save_map "resolution: 0.2
destination: '${DESTINATION}'"

echo ""
echo "✅ 地图已保存到: ${MAP_BASE}/${MAP_NAME}"
echo ""
ls -la "${MAP_BASE}/${MAP_NAME}/" 2>/dev/null || echo "  (检查目录内容)"
