# liorf 适配 Ouster OS1-128（内置 6 轴 IMU）配置说明

> 设备：Ouster OS1-128 + 内置 6 轴 IMU (ICM-20948)
> 驱动：ouster-ros（工作区 `~/桌面/catkin_ws`，liorf 软链接进 `src/`）
> 配置文件：`config/lio_sam_ouster.yaml`，启动文件：`run_lio_sam_ouster.launch`

---

## 一、改了哪些源码（改完必须重新编译 `catkin_make`）

### 1. `src/imageProjection.cpp` — 过滤 Ouster 点云的 NaN 点
Ouster 发的是有组织点云（`is_dense=false`，含 NaN 占位），liorf 检测到非 dense 会直接退出。
在 `else if (sensor == SensorType::OUSTER)` 分支里跳过 NaN 点并标记 dense：
```cpp
size_t valid = 0;
for (size_t i = 0; i < tmpOusterCloudIn->size(); i++) {
    auto &src = tmpOusterCloudIn->points[i];
    if (!pcl::isFinite(src)) continue;
    auto &dst = laserCloudIn->points[valid++];
    dst.x=src.x; dst.y=src.y; dst.z=src.z;
    dst.intensity=src.intensity; dst.ring=src.ring; dst.time=src.t*1e-9f;
}
laserCloudIn->points.resize(valid);
laserCloudIn->is_dense = true;
```

### 2. `src/imageProjection.cpp` — 修正 `OusterPointXYZIRT` 结构（字段对齐）
本驱动 `ring` 是 **uint16**、字段名是 **`ambient`**（不是 `noise`）。改成：
```cpp
struct OusterPointXYZIRT {
    PCL_ADD_POINT4D; float intensity; uint32_t t;
    uint16_t reflectivity; uint16_t ring; uint16_t ambient; uint32_t range;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
POINT_CLOUD_REGISTER_POINT_STRUCT(OusterPointXYZIRT,
    (float,x,x)(float,y,y)(float,z,z)(float,intensity,intensity)
    (uint32_t,t,t)(uint16_t,reflectivity,reflectivity)
    (uint16_t,ring,ring)(uint16_t,ambient,ambient)(uint32_t,range,range))
```
> 用 `rostopic echo -n1 /ouster/points/fields` 确认你驱动的字段类型。

### 3. `include/utility.h` — 加头文件
在 pcl include 区加：`#include <pcl/common/point_tests.h>`（提供 `pcl::isFinite`）。

---

## 二、改了哪些配置（`config/lio_sam_ouster.yaml`，运行时生效，不用编译）

| 参数 | 值 | 说明 |
|------|----|----|
| `pointCloudTopic` | `/ouster/points` | 驱动话题 |
| `imuTopic` | `/ouster/imu` | 驱动话题 |
| `useImuHeadingInitialization` | `false` | 6 轴无绝对航向 |
| `sensor` | `ouster` | |
| `N_SCAN` | `128` | OS1-128 |
| `Horizon_SCAN` | `1024` | 1024 模式 |
| `imuType` | `0` | 6 轴 |
| `imuRate` | `100.0` | 内置 IMU 实测 100Hz |
| `imuGravity` | `9.72` | 实测重力均值 |
| `extrinsicTrans` | `[-0.002, -0.010, 0.008]` | 来自 `tf_echo os_sensor os_imu` |
| `extrinsicRot` | 单位阵 `[1,0,0, 0,1,0, 0,0,1]` | 点云在 `os_sensor` 帧，与 IMU 同向 |

> ⚠️ 外参关键点：点云 `frame_id` 是 **`os_sensor`**（不是 `os_lidar`！）。
> 用 `rostopic echo -n1 /ouster/points/header/frame_id` 确认，再用 `rosrun tf tf_echo <该帧> os_imu` 取真实外参。

### 近距离/桌面测试专用参数（见第四节，去大场景要改回）
| 参数 | 当前(桌面) | 说明 |
|------|----------|----|
| `lidarMinRange` | `0.3` | 不丢弃 1m 内的点（桌面关键！） |
| `mappingSurfLeafSize` | `0.1` | 体素细化 |
| `surroundingKeyframeMapLeafSize` | `0.2` | 局部地图细化 |

---

## 三、依赖安装 & 编译运行命令

```bash
# 依赖（只装一次）
sudo add-apt-repository ppa:borglab/gtsam-release-4.0
sudo apt update
sudo apt install libgtsam-dev libgtsam-unstable-dev libgeographic-dev

# 把 liorf 软链接进驱动工作区（只做一次）
ln -s ~/桌面/雷达/liorf/liorf ~/桌面/catkin_ws/src/liorf

# 编译（改了 .cpp/.h 才需要重编；只改 yaml 不用）
cd ~/桌面/catkin_ws
catkin_make
source devel/setup.bash
```

### 启动顺序（三个终端，每个都先 source）
```bash
# 终端1
roscore

# 终端2（启动驱动）
roslaunch ouster_ros sensor.launch sensor_hostname:=<你的雷达IP> viz:=false

# 终端3（启动 liorf）
roslaunch liorf run_lio_sam_ouster.launch
```

### 常用排查命令
```bash
rostopic hz /ouster/imu                          # 确认 IMU 频率 ~100Hz
rostopic echo -n1 /ouster/points/fields          # 确认点云字段类型
rostopic echo -n1 /ouster/points/header/frame_id # 确认点云坐标系
rosrun tf tf_echo os_sensor os_imu               # 取外参
rostopic echo /liorf/mapping/odometry/pose/pose/position  # 看里程计是否稳定
```

---

## 四、出去大环境建图，要改什么参数？

只需改这几个体素/距离参数（其它硬件相关参数不变）：

| 参数 | 桌面/极窄 | 室内(房间/走廊) | 室外 |
|------|----------|----------------|------|
| `mappingSurfLeafSize` | 0.1 | **0.2** | **0.4** |
| `surroundingKeyframeMapLeafSize` | 0.2 | **0.3~0.4** | **0.5** |
| `lidarMinRange` | 0.3 | **0.5~1.0** | **1.0** |

> - 大场景若不改回（继续用 0.1）：点太多、CPU 飙升、变卡。
> - 小空间若用室外值（0.4 + minRange 1.0）：配准发散，重现 `Large velocity, reset IMU-preintegration!`。
> - 实际**走动建图**通常比静止桌面稳得多；想要 z 轴更稳，选有墙面/家具、特征丰富的环境。

---

## 五、踩过的坑（按出现顺序）
1. 启动崩溃 `not in dense format` → 源码加 NaN 过滤
2. 缺 GTSAM / GeographicLib → 装依赖
3. `Large velocity` + 地图乱飞 → **真正原因是桌面近距离 + 室外参数**，把 `lidarMinRange` 和体素调小解决（外参、IMU、时间戳其实都是好的）
