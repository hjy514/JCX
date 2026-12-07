#!/bin/bash
# ============================================================
# 一键启动 Ouster 定位 (HDL Localization)
# ============================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd "$SCRIPT_DIR/.." && pwd)"
MAP_DIR="$WORKSPACE/maps"

# ---- 默认配置：均可由后面的命令行参数覆盖 ----
SENSOR_IP="192.168.1.201"
LOCAL_IP="192.168.1.237"
TIMESTAMP_MODE="TIME_FROM_ROS_TIME"
POINTS_TOPIC="/rear/ouster/points"
IMU_TOPIC="/rear/ouster/imu"
# 前车体里程计只能使用前车体 IMU，不能仅旋转后 IMU 来代替。
ODOM_IMU_TOPIC="/front/ouster/imu"
URDF_FILE="$WORKSPACE/src/vehicle_tf/urdf/rear_lidar.urdf"

ENABLE_CAN=true
ENABLE_MCU=false
ENABLE_VEHICLE_ODOM=false
VEHICLE_ODOM_EXPLICIT=false
USE_IMU=false
USE_ODOM=false
USE_GLOBAL_LOCALIZATION=true
ENABLE_RVIZ=true

VCU_CHANNEL="can_vcu_3"
MCU_CHANNEL="can_back_4"
ODOM_FRAME="vehicle_odom"
BASE_FRAME="base_link"
SENSOR_FRAME="rear_os_sensor"

# 航向轴/方向作用于 TF 转换后的 base_link 角速度。
YAW_RATE_AXIS="z"
YAW_RATE_SIGN="1.0"
SPEED_TIMEOUT="0.2"
FUTURE_TOLERANCE="0.1"
MAX_DT="0.2"
MAX_SPEED_MPS="30.0"
ODOM_VALID_TIMEOUT="15"

MAP_FILE=""
RELOCALIZE_MAX_TRIES=3
RELOCALIZE_WAIT_AFTER_CALL=8
RELOCALIZE_GOOD_INLIER=0.35
RELOCALIZE_GOOD_ERROR=1.0

usage() {
    cat <<'EOF'
用法：
  start_localization.sh [地图文件] [选项]

融合模式：
  --lidar-only              纯激光定位（默认）
  --use-imu / --no-imu      开启/关闭 HDL IMU 预测
  --use-odom / --no-odom    开启/关闭 HDL 车辆里程计预测
  --full-fusion             同时开启 IMU 和车辆里程计预测

数据节点：
  --can / --no-can                  启动/不启动多路 CAN 接收解析
  --mcu / --no-mcu                  保留旧选项；CAN4 铰接反馈始终随 CAN 启动
  --vehicle-odom / --no-vehicle-odom
                                    启动/不启动车辆里程计节点
  --vcu-channel IFACE               VCU SocketCAN 接口，默认 can_vcu_3
  --mcu-channel IFACE               CAN4 铰接/转发反馈接口，默认 can_back_4

里程计参数：
  --yaw-rate-axis x|y|z             转到车体后的航向角速度轴，默认 z
  --yaw-rate-sign VALUE             航向角速度方向，默认 1.0
  --speed-timeout SEC               车速有效期，默认 0.2
  --future-tolerance SEC            允许车速时间略超前，默认 0.1
  --max-dt SEC                      IMU 最大积分间隔，默认 0.2
  --max-speed-mps VALUE             最大允许车速，默认 30.0
  --odom-valid-timeout SEC          等待里程计有效的秒数，默认 15

雷达、坐标系和地图：
  --sensor-ip IP                    后雷达 IP，默认 192.168.1.201
  --local-ip IP                     本机雷达网卡 IP
  --timestamp-mode MODE             默认 TIME_FROM_ROS_TIME
  --points-topic TOPIC              默认 /rear/ouster/points
  --imu-topic TOPIC                 后 IMU，默认 /rear/ouster/imu
  --odom-imu-topic TOPIC            前车体 IMU，默认 /front/ouster/imu
  --urdf-file FILE                  唯一车辆外参文件 rear_lidar.urdf
  --map FILE                        指定地图文件
  --base-frame FRAME                默认 base_link
  --sensor-frame FRAME              默认 rear_os_sensor
  --odom-frame FRAME                默认 vehicle_odom

其他：
  --global-localization / --no-global-localization
  --rviz / --no-rviz
  -h, --help

常用对比：
  # 纯激光
  ./scripts/start_localization.sh --lidar-only

  # 激光 + IMU
  ./scripts/start_localization.sh --use-imu --no-odom

  # 激光 + 车辆里程计
  ./scripts/start_localization.sh --no-imu --use-odom

  # 全融合还需要前 IMU，以及 CAN4 的铰接角反馈
  ./scripts/start_localization.sh --full-fusion \
    --vcu-channel can_vcu_3

  # 指定 CAN4 铰接角/转发反馈接口
  ./scripts/start_localization.sh --full-fusion --mcu \
    --vcu-channel can_vcu_3 --mcu-channel can_mcu_2

  # 使用外部已经启动的 CAN 和里程计
  ./scripts/start_localization.sh --no-can --no-vehicle-odom --use-odom
EOF
}

need_value() {
    if [ "$#" -lt 2 ]; then
        echo "❌ 参数 $1 缺少取值"
        usage
        exit 2
    fi
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --lidar-only)
            USE_IMU=false
            USE_ODOM=false
            shift
            ;;
        --full-fusion)
            USE_IMU=true
            USE_ODOM=true
            ENABLE_CAN=true
            ENABLE_VEHICLE_ODOM=true
            shift
            ;;
        --use-imu)
            USE_IMU=true
            shift
            ;;
        --no-imu)
            USE_IMU=false
            shift
            ;;
        --use-odom)
            USE_ODOM=true
            shift
            ;;
        --no-odom)
            USE_ODOM=false
            shift
            ;;
        --can)
            ENABLE_CAN=true
            shift
            ;;
        --no-can)
            ENABLE_CAN=false
            shift
            ;;
        --mcu)
            ENABLE_MCU=true
            shift
            ;;
        --no-mcu)
            ENABLE_MCU=false
            shift
            ;;
        --vehicle-odom)
            ENABLE_VEHICLE_ODOM=true
            VEHICLE_ODOM_EXPLICIT=true
            shift
            ;;
        --no-vehicle-odom)
            ENABLE_VEHICLE_ODOM=false
            VEHICLE_ODOM_EXPLICIT=true
            shift
            ;;
        --global-localization)
            USE_GLOBAL_LOCALIZATION=true
            shift
            ;;
        --no-global-localization)
            USE_GLOBAL_LOCALIZATION=false
            shift
            ;;
        --rviz)
            ENABLE_RVIZ=true
            shift
            ;;
        --no-rviz)
            ENABLE_RVIZ=false
            shift
            ;;
        --sensor-ip)
            need_value "$@"
            SENSOR_IP="$2"
            shift 2
            ;;
        --local-ip)
            need_value "$@"
            LOCAL_IP="$2"
            shift 2
            ;;
        --timestamp-mode)
            need_value "$@"
            TIMESTAMP_MODE="$2"
            shift 2
            ;;
        --points-topic)
            need_value "$@"
            POINTS_TOPIC="$2"
            shift 2
            ;;
        --imu-topic)
            need_value "$@"
            IMU_TOPIC="$2"
            shift 2
            ;;
        --odom-imu-topic)
            need_value "$@"
            ODOM_IMU_TOPIC="$2"
            shift 2
            ;;
        --urdf-file)
            need_value "$@"
            URDF_FILE="$2"
            shift 2
            ;;
        --map)
            need_value "$@"
            MAP_FILE="$2"
            shift 2
            ;;
        --vcu-channel)
            need_value "$@"
            VCU_CHANNEL="$2"
            shift 2
            ;;
        --mcu-channel)
            need_value "$@"
            MCU_CHANNEL="$2"
            shift 2
            ;;
        --yaw-rate-axis)
            need_value "$@"
            YAW_RATE_AXIS="$2"
            shift 2
            ;;
        --yaw-rate-sign)
            need_value "$@"
            YAW_RATE_SIGN="$2"
            shift 2
            ;;
        --speed-timeout)
            need_value "$@"
            SPEED_TIMEOUT="$2"
            shift 2
            ;;
        --future-tolerance)
            need_value "$@"
            FUTURE_TOLERANCE="$2"
            shift 2
            ;;
        --max-dt)
            need_value "$@"
            MAX_DT="$2"
            shift 2
            ;;
        --max-speed-mps)
            need_value "$@"
            MAX_SPEED_MPS="$2"
            shift 2
            ;;
        --odom-valid-timeout)
            need_value "$@"
            ODOM_VALID_TIMEOUT="$2"
            shift 2
            ;;
        --base-to-sensor-tf)
            echo "❌ 外参已集中到 vehicle_tf/urdf/rear_lidar.urdf，请修改该文件或使用 --urdf-file"
            exit 2
            ;;
        --base-frame)
            need_value "$@"
            BASE_FRAME="$2"
            shift 2
            ;;
        --sensor-frame)
            need_value "$@"
            SENSOR_FRAME="$2"
            shift 2
            ;;
        --odom-frame)
            need_value "$@"
            ODOM_FRAME="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        --*)
            echo "❌ 未知参数: $1"
            usage
            exit 2
            ;;
        *)
            if [ -z "$MAP_FILE" ]; then
                MAP_FILE="$1"
                shift
            else
                echo "❌ 多余的位置参数: $1"
                usage
                exit 2
            fi
            ;;
    esac
done

if [ "$USE_ODOM" = true ] && [ "$VEHICLE_ODOM_EXPLICIT" = false ]; then
    ENABLE_VEHICLE_ODOM=true
fi
USE_VEHICLE_ODOM_TF=false
if [ "$ENABLE_VEHICLE_ODOM" = true ] || [ "$USE_ODOM" = true ]; then
    USE_VEHICLE_ODOM_TF=true
fi

if [ "$YAW_RATE_AXIS" != "x" ] &&
   [ "$YAW_RATE_AXIS" != "y" ] &&
   [ "$YAW_RATE_AXIS" != "z" ]; then
    echo "❌ --yaw-rate-axis 只能是 x、y 或 z"
    exit 2
fi

if [ "$BASE_FRAME" != "base_link" ] || [ "$SENSOR_FRAME" != "rear_os_sensor" ]; then
    echo "❌ 当前统一 TF 模型固定使用 base_link 和 rear_os_sensor，不能只在脚本里改帧名"
    exit 2
fi
if [ ! -f "$URDF_FILE" ]; then
    echo "❌ TF 配置文件不存在: $URDF_FILE"
    exit 2
fi

if [ -z "$MAP_FILE" ]; then
    MAP_NAME="$(find "$MAP_DIR" -mindepth 1 -maxdepth 1 -type d \
        -printf '%T@ %f\n' 2>/dev/null | sort -nr | awk 'NR == 1 {print $2}')"
    MAP_FILE="${MAP_DIR}/${MAP_NAME}/GlobalMap.pcd"
fi

if [ ! -f "$MAP_FILE" ]; then
    echo "❌ 地图文件不存在: $MAP_FILE"
    echo "   可用地图目录："
    find "$MAP_DIR" -mindepth 1 -maxdepth 1 -type d -printf '   %f\n' 2>/dev/null || true
    exit 1
fi

if ! ping -c 2 -W 1 "$SENSOR_IP" >/dev/null 2>&1; then
    echo "❌ 无法 ping 通雷达 $SENSOR_IP"
    echo "   请检查雷达供电、网线、雷达 IP 和本机网卡 IP"
    exit 1
fi

if [ "$ENABLE_CAN" = true ]; then
    if ! ip link show dev "$VCU_CHANNEL" >/dev/null 2>&1; then
        echo "❌ 找不到 VCU CAN 接口: $VCU_CHANNEL"
        echo "   使用 --vcu-channel 指定，或使用 --no-can 跳过 CAN 节点"
        exit 1
    fi
    if ! ip link show dev "$MCU_CHANNEL" >/dev/null 2>&1; then
        echo "❌ 找不到铰接角 CAN4 接口: $MCU_CHANNEL"
        echo "   使用 --mcu-channel 指定，或 --no-can 使用外部已启动的 CAN 节点"
        exit 1
    fi
fi

echo "=============================================="
echo "  实车定位启动配置"
echo "=============================================="
echo "地图:             $MAP_FILE"
echo "Ouster:           $SENSOR_IP -> $LOCAL_IP"
echo "时间模式:         $TIMESTAMP_MODE"
echo "CAN 节点:         $ENABLE_CAN (VCU=$VCU_CHANNEL)"
echo "CAN4 铰接反馈:    $ENABLE_CAN (接口=$MCU_CHANNEL)"
echo "车辆里程计节点:   $ENABLE_VEHICLE_ODOM"
echo "HDL IMU 预测:     $USE_IMU"
echo "HDL 里程计预测:   $USE_ODOM"
echo "全局重定位:       $USE_GLOBAL_LOCALIZATION"
echo "RViz:             $ENABLE_RVIZ"
echo "统一车辆外参:     $URDF_FILE"
echo "后雷达/IMU:       $POINTS_TOPIC / $IMU_TOPIC"
echo "前车体里程计 IMU: $ODOM_IMU_TOPIC"
echo "=============================================="

source /opt/ros/noetic/setup.bash
source "$WORKSPACE/devel/setup.bash"
rosrun vehicle_tf load_rear_urdf "$URDF_FILE" >/dev/null

CHILD_PIDS=()
LOCALIZATION_PID=""

cleanup() {
    if [ "${#CHILD_PIDS[@]}" -gt 0 ]; then
        echo ""
        echo "正在关闭定位相关进程..."
        for pid in "${CHILD_PIDS[@]}"; do
            kill "$pid" >/dev/null 2>&1 || true
        done
        for pid in "${CHILD_PIDS[@]}"; do
            wait "$pid" 2>/dev/null || true
        done
    fi
}

trap cleanup EXIT
trap 'exit 130' INT TERM

start_background() {
    "$@" &
    local pid=$!
    CHILD_PIDS+=("$pid")
    STARTED_PID="$pid"
}

if ! rosnode list >/dev/null 2>&1; then
    echo "启动 ROS master..."
    start_background roscore
    ROSCORE_READY=false
    for _ in $(seq 1 20); do
        if rosnode list >/dev/null 2>&1; then
            ROSCORE_READY=true
            break
        fi
        sleep 0.5
    done
    if [ "$ROSCORE_READY" != true ]; then
        echo "❌ ROS master 启动失败"
        exit 1
    fi
fi

# 实车统一使用电脑系统时间，避免等待 bag 的 /clock。
rosparam set use_sim_time false

echo "启动统一车辆 TF..."
start_background roslaunch vehicle_tf vehicle_tf.launch urdf_file:="$URDF_FILE"

echo "启动后雷达 Ouster 驱动..."
start_background roslaunch vehicle_tf rear_sensor.launch \
    sensor_ip:="$SENSOR_IP" \
    local_ip:="$LOCAL_IP" \
    timestamp_mode:="$TIMESTAMP_MODE"
DRIVER_PID="$STARTED_PID"
echo "  Ouster PID: $DRIVER_PID"

if [ "$ENABLE_CAN" = true ]; then
    echo "启动多路 CAN 接收和解析..."
    start_background roslaunch vehicle_can multi_can_receivers.launch \
        channel_can3:="$VCU_CHANNEL" \
        channel_can4:="$MCU_CHANNEL" \
        frame_channel_can3:=can3 \
        frame_channel_can4:=can4 \
        enable_can0:=false \
        enable_can1:=false \
        enable_can2:=false \
        enable_can3:=true \
        enable_can4:=true
    CAN_PID="$STARTED_PID"
    echo "  CAN PID: $CAN_PID"
fi

if [ "$ENABLE_VEHICLE_ODOM" = true ]; then
    echo "启动车辆里程计..."
    start_background roslaunch vehicle_can vehicle_odometry.launch \
        twist_topic:=/vehicle/signed_twist \
        imu_topic:="$ODOM_IMU_TOPIC" \
        odom_frame:="$ODOM_FRAME" \
        base_frame:="$BASE_FRAME" \
        publish_tf:=true \
        speed_timeout:="$SPEED_TIMEOUT" \
        future_tolerance:="$FUTURE_TOLERANCE" \
        max_dt:="$MAX_DT" \
        max_speed_mps:="$MAX_SPEED_MPS" \
        yaw_rate_axis:="$YAW_RATE_AXIS" \
        yaw_rate_sign:="$YAW_RATE_SIGN"
    VEHICLE_ODOM_PID="$STARTED_PID"
    echo "  车辆里程计 PID: $VEHICLE_ODOM_PID"
fi

echo "等待 Ouster 数据..."
POINTS_READY=false
for _ in $(seq 1 15); do
    if timeout 2 rostopic echo -n 1 "$POINTS_TOPIC/header" >/dev/null 2>&1; then
        POINTS_READY=true
        break
    fi
    sleep 1
done
if [ "$POINTS_READY" != true ]; then
    echo "❌ 15 秒内没有收到点云: $POINTS_TOPIC"
    exit 1
fi
echo "✅ 点云正常: $POINTS_TOPIC"

if [ "$USE_IMU" = true ]; then
    if timeout 5 rostopic echo -n 1 "$IMU_TOPIC/header" >/dev/null 2>&1; then
        echo "✅ IMU 正常: $IMU_TOPIC"
    else
        echo "❌ 没有收到所需 IMU: $IMU_TOPIC"
        exit 1
    fi
fi

if [ "$ENABLE_VEHICLE_ODOM" = true ]; then
    if ! timeout 5 rostopic echo -n 1 "$ODOM_IMU_TOPIC/header" >/dev/null 2>&1; then
        echo "❌ 前车体里程计缺少前 IMU: $ODOM_IMU_TOPIC；后 IMU 不能直接代替"
        exit 1
    fi
fi

if [ "$USE_ODOM" = true ]; then
    echo "等待 /vehicle/odometry_valid=True，最长 ${ODOM_VALID_TIMEOUT} 秒..."
    ODOM_READY=false
    for _ in $(seq 1 "$ODOM_VALID_TIMEOUT"); do
        ODOM_STATUS="$(timeout 2 rostopic echo -n 1 /vehicle/odometry_valid 2>/dev/null || true)"
        if echo "$ODOM_STATUS" | grep -Eiq 'data:[[:space:]]*true'; then
            ODOM_READY=true
            break
        fi
        sleep 1
    done
    if [ "$ODOM_READY" != true ]; then
        echo "❌ 车辆里程计未变为有效，拒绝开启 HDL 里程计预测"
        echo "   请检查 /vehicle/signed_twist、$ODOM_IMU_TOPIC 及两者时间戳"
        exit 1
    fi
    echo "✅ 车辆里程计有效"
fi

if [ "$ENABLE_RVIZ" = true ]; then
    echo "启动 RViz..."
    RVIZ_CONFIG="$(rospack find hdl_localization)/rviz/hdl_localization_ouster.rviz"
    start_background rviz -d "$RVIZ_CONFIG"
    RVIZ_PID="$STARTED_PID"
    echo "  RViz PID: $RVIZ_PID"
fi

echo "启动 HDL Localization..."
start_background roslaunch hdl_localization hdl_localization_ouster.launch \
    globalmap_pcd:="$MAP_FILE" \
    points_topic:="$POINTS_TOPIC" \
    imu_topic:="$IMU_TOPIC" \
    use_imu:="$USE_IMU" \
    use_global_localization:="$USE_GLOBAL_LOCALIZATION" \
    enable_robot_odometry_prediction:="$USE_ODOM" \
    robot_odom_frame_id:="$ODOM_FRAME" \
    odom_child_frame_id:="$SENSOR_FRAME" \
    start_vehicle_tf:=false \
    use_vehicle_odom_tf:="$USE_VEHICLE_ODOM_TF" \
    urdf_file:="$URDF_FILE"
LOCALIZATION_PID="$STARTED_PID"
echo "  定位 PID: $LOCALIZATION_PID"
echo "  按 Ctrl+C 停止全部节点"

if [ "$USE_GLOBAL_LOCALIZATION" = true ]; then
    echo "等待 /relocalize 服务..."
    RELOCALIZE_READY=false
    for _ in $(seq 1 30); do
        if rosservice list 2>/dev/null | grep -q "^/relocalize$"; then
            RELOCALIZE_READY=true
            break
        fi
        sleep 1
    done

    if [ "$RELOCALIZE_READY" = true ]; then
        echo "✅ /relocalize 服务已就绪，等待点云进入定位节点..."
        sleep 5

        for try in $(seq 1 "$RELOCALIZE_MAX_TRIES"); do
            echo "第 ${try}/${RELOCALIZE_MAX_TRIES} 次调用 /relocalize..."
            if ! rosservice call /relocalize; then
                echo "⚠️ 第 ${try} 次自动重定位调用失败"
            fi

            sleep "$RELOCALIZE_WAIT_AFTER_CALL"
            STATUS_MSG="$(timeout 5 rostopic echo -n 1 /status 2>/dev/null || true)"
            HAS_CONVERGED="$(echo "$STATUS_MSG" | awk '/has_converged:/ {print $2; exit}')"
            MATCHING_ERROR="$(echo "$STATUS_MSG" | awk '/matching_error:/ {print $2; exit}')"
            INLIER_FRACTION="$(echo "$STATUS_MSG" | awk '/inlier_fraction:/ {print $2; exit}')"

            echo "  converged=${HAS_CONVERGED:-未知}, error=${MATCHING_ERROR:-未知}, inlier=${INLIER_FRACTION:-未知}"
            if { [ "$HAS_CONVERGED" = "True" ] || [ "$HAS_CONVERGED" = "true" ]; } &&
               [ -n "$MATCHING_ERROR" ] &&
               [ -n "$INLIER_FRACTION" ] &&
               awk "BEGIN {exit !(($INLIER_FRACTION >= $RELOCALIZE_GOOD_INLIER) && ($MATCHING_ERROR <= $RELOCALIZE_GOOD_ERROR))}"; then
                echo "✅ 自动重定位质量满足阈值"
                break
            fi

            if [ "$try" -eq "$RELOCALIZE_MAX_TRIES" ]; then
                echo "⚠️ 自动重定位达到最大次数，请在 RViz 中确认点云与地图"
            fi
        done
    else
        echo "⚠️ 30 秒内未检测到 /relocalize，跳过自动重定位"
    fi
fi

wait "$LOCALIZATION_PID"
echo "定位已停止"
