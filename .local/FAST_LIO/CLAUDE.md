# FAST-LIO 项目记忆（Ouster OS1-128 配置）

## 硬件与环境
- **雷达**: Ouster OS1-128（128 线，1024x10 模式），内置 IMU
- **驱动**: 新版 `ouster-ros`（话题前缀 `/ouster/`，点云 `point_step=48` 字节，`ring` 为 uint16，`is_dense=False` 即含 NaN 无效点）
- **工作空间**: `~/桌面/catkin_ws`，FAST_LIO 源码经软链接指向 `~/桌面/雷达/hku-fastlio/FAST_LIO`
- **启动**: `roslaunch fast_lio mapping_ouster64.launch`
- **雷达 IP**: 192.168.1.200（metadata 可用 `curl http://192.168.1.200/api/v1/sensor/metadata/...` 获取）

## 关键经验教训（务必牢记）
1. **改 `.cpp/.h` 源码后必须 `cd ~/桌面/catkin_ws && catkin_make` 重新编译**，否则改动不生效。改 yaml/launch 只需重启 roslaunch。
2. **launch 里的 `<param>` 会覆盖 yaml 中的同名参数**。`mapping_ouster64.launch` 覆盖了 `point_filter_num`、`max_iteration`、`filter_size_surf`、`filter_size_map`、`cube_side_length`。改这些参数要改 launch，不是 yaml。
3. 诊断"建图飘移"先看终端日志和 `top` 的 CPU 占用，再用 `rostopic hz` 确认数据源稳定，最后用 Python `wait_for_message` 抓一帧点云实测坐标/NaN 比例——不要靠猜。
4. `rostopic echo /ouster/points --noarr -n1` 可快速看 header/point_step/is_dense（加 `--noarr` 不刷屏）。

## 本次飘移问题的真正根因（已解决）
**点云 17% 是 NaN 点**（`is_dense:False`，131072 点中约 22667 个 NaN）。PCL VoxelGrid 遇 NaN 计算包围盒失败 → 整帧降采样塌缩成 2 个点（`downsampled=2`）→ 无法匹配 → 纯靠 IMU 递推 → 飘 + "No point/Too few downsampled" 警告。
**修复**: 在 `preprocess.cpp` 的 `oust64_handler` 里、进入 VoxelGrid 前过滤 NaN/Inf 点。

> 注意：`acc_cov`、`extrinsic`、`timestamp_unit` 都不是飘的主因；字节/结构体是匹配的（sizeof 因对齐=48，与驱动一致），不要改字节。

## 有效改动清单

### config/ouster64.yaml
- `lid_topic`: `/os_cloud_node/points` → `/ouster/points`
- `imu_topic`: `/os_cloud_node/imu` → `/ouster/imu`
- `scan_line`: 64 → **128**（OS1-128）
- `timestamp_unit`: **3**（纳秒，对应 time_unit_scale=1e-6）—— Ouster 时间戳是纳秒
- `blind`: 4 → **1**
- `fov_degree`: 180 → **360**
- `acc_cov` / `gyr_cov`: **0.1 / 0.1**（曾被设为 0.4/0.2 导致运动飘，改回默认）
- 外参（LiDAR→IMU，点云发布在 os_sensor 帧；旋转因 lidar→sensor 差 180° 而为 diag(-1,-1,1)）:
  - `extrinsic_T: [0.002441, 0.009725, 0.031]`（米；由 imu_to_sensor⁻¹·lidar_to_sensor 算得，Z≈30.7mm）
  - `extrinsic_R: [-1,0,0, 0,-1,0, 0,0,1]`
  - 注：外参对静止飘影响很小，主要影响旋转运动精度。

### launch/mapping_ouster64.launch（这些会覆盖 yaml）
- `point_filter_num`: 4 → **3**
- `max_iteration`: **3**
- `filter_size_surf`: 0.5 → **0.2**
- `cube_side_length`: 1000 → **500**
- `feature_extract_enable`: **0**（走 oust64_handler 的 else 非 feature 分支）

### src/preprocess.h
- `ouster_ros::Point` 结构体的 `ring`: `uint8_t` → **`uint16_t`**（匹配新版驱动）。
  POINT_CLOUD_REGISTER 里 ring 同步改为 `std::uint16_t`。
  （结构体 sizeof 因 EIGEN_ALIGN16 对齐为 48，与驱动 point_step=48 一致，解析正确。）

### src/preprocess.cpp —— 核心修复
- `oust64_handler` 的 else（非 feature）分支，在 `i % point_filter_num` 之后、range 计算之前加入 NaN 过滤：
  ```cpp
  if (!pcl_isfinite(pl_orig.points[i].x) || !pcl_isfinite(pl_orig.points[i].y) || !pcl_isfinite(pl_orig.points[i].z)) continue;
  ```
  这是解决飘移的关键。
- 文件顶部加 `#include <algorithm>`；handler 末尾按 curvature 排序 pl_surf（去畸变需要时间有序）。
- feature 分支有一处把 curvature 硬编码为 `* 1e-6`（数值上等于 timestamp_unit=3 的 scale，未生效因为走 else 分支）。非主因。

### src/laserMapping.cpp
- 仅增加了诊断日志（Sync info / Undistorted points / Too few downsampled / No Effective Points 等 ROS_INFO/WARN_THROTTLE），**未改动任何算法逻辑**。可保留用于调试。

## 修复后正常指标
- `undistorted` ≈ 10万+（131072 滤掉 ~2.2万 NaN）
- `downsampled` 从 2 → 几千
- `effective_points` 上千，匹配正常，不再飘
