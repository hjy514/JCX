# 双雷达与铰接车体的统一 TF

前雷达用于感知，后雷达（192.168.1.201）用于建图定位。所有车辆安装外参统一
存放于 `urdf/rear_lidar.urdf`；文件名保留以兼容原入口，但现已包含前雷达。
建图/定位文件不再保存车辆外参数值，也不再发布临时的前轴到雷达单位变换。

## 坐标系与数据流

```text
map
└── base_link（前轴；由后雷达位姿换算得到）
    ├── front_os_sensor（前雷达感知）
    │   ├── front_os_lidar       前雷达驱动发布
    │   └── front_os_imu         前雷达驱动发布
    └── articulation_front
        └── articulation_rear   实时铰接角
            └── rear_axle
                └── rear_os_sensor
                    ├── rear_os_lidar   后雷达驱动发布
                    └── rear_os_imu     后雷达驱动发布
```

若启用前车体轮速里程计，顶部变为 `map -> vehicle_odom -> base_link`。
前轴本身不会同时被地图节点和轮速里程计重复指定父节点。

| 用途 | 点云/IMU 话题 | 刚性估计参考系 |
| --- | --- | --- |
| 前雷达感知 | `/front/ouster/points`、`/front/ouster/imu` | `front_os_sensor` |
| 后雷达建图/定位 | `/rear/ouster/points`、`/rear/ouster/imu` | `rear_os_sensor` |

后 IMU 只转换到同一刚性设备的 `rear_os_sensor`；不能仅旋转它就当作前车体 IMU。
算法输出后雷达位姿后，`rear_pose_to_base_node` 查询**同一时间戳**的铰接 TF：

```text
T_map_from_base = T_map_from_rear_sensor × inverse(T_base_from_rear_sensor)
```

公共前轴位姿输出为 `/odom` 和 `/localization/odometry`，后者供轨迹控制使用。
HDL 原始后雷达位姿为 `/localization/rear/odom`。前轴输出的 twist 没有被估计，
因此不复制后车体速度，使用零值和大协方差标记；未包含铰接角不确定度。
RViz 的 `/initialpose` 解释为前轴位姿，桥接节点会转换为后雷达初始化位姿。

## 唯一外参文件

编辑 `urdf/rear_lidar.urdf`，XYZ 单位米、RPY 单位弧度，
`p_parent = Rz(yaw) Ry(pitch) Rx(roll) p_child + t`。

| 关节 | 数据来源 |
| --- | --- |
| `front_axle_to_front_lidar` | 前雷达标定，原定位脚本中的数值原样迁入 |
| `front_axle_to_articulation` | 前轴至铰接点 1.40 m |
| `articulation_joint` | `/vehicle/state` 中有效铰接角，单位度 |
| `articulation_to_rear_axle` | 后侧铰接点至后轴 1.75 m |
| `rear_axle_to_lidar` | `变换矩阵_轴距3.15m.txt` 中完整后雷达标定 |

沿用前轴、铰接点、后轴等高及直车 theta=0 约定。
本次实车试验将 `articulation_sign` 设为 `-1`：CAN 右转角为负时，
TF 正角使后轴中心相对前车体向右偏。原值 `+1` 的 URDF 已备份为
`urdf/rear_lidar.urdf.before_sign_flip_20261028.bak`；最终方向仍需停车保持转角验证。
偏角为 0°，标定开关已设为 true。
直车后轴位置为 `(-3.15, 0, 0)` m，后雷达为
`(-5.324036646197, 0.068461494923, 1.3)` m。后向安装旋转已在外参中，不额外加 180°。

雷达内部的 sensor/lidar/IMU 外参仍由各自驱动读取设备元数据发布，不复制示例数值。
`start_rear_mapping` 从后雷达实时 TF 设置 LIO 的内部 IMU 外参，再启动原算法；
原 `liorf` 源码和旧配置文件不做外部路径修改。

## 编译

```bash
cd /home/xiaoa/桌面/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES='vehicle_can;mine_autonomy;hdl_localization;hdl_global_localization;fast_gicp;ndt_omp;vehicle_tf' -j2 -l2
source devel/setup.bash
```

Ouster 驱动和 liorf 使用工程现有可执行文件；若尚未编译，需先单独编译它们。
`liorf` 是指向工作空间外的符号链接，本包提供包装入口，不修改该外部源码。

## 启动方式（建图与定位分开运行）

### 同时启动实车前后雷达

先关闭 Gazebo。实车终端只加载 ROS 和工作空间，不加载 `scripts/sim_env.bash`。
如果该终端此前加载过仿真环境，先改回实车 ROS master（单机通常为
`export ROS_MASTER_URI=http://127.0.0.1:11311`）。本机网卡必须能连接两台雷达，
`local_ip` 必须填写实际收包网卡地址，以下沿用本项目原值 `.237`。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
# 仅启动两个驱动，不启动 CAN、车辆 TF 或 RViz：
roslaunch ouster_ros dual_sensor.launch local_ip:=192.168.1.237

# 或：驱动 + 统一车辆 TF + RViz（不要与上一条同时运行）
roslaunch vehicle_tf dual_lidar.launch local_ip:=192.168.1.237
# CAN 接口已就绪且未有接收节点时，可在上一条加 start_can:=true。
```

`dual_sensor.launch` 分别调用两次原有 `sensor.launch`，不改变原单雷达入口。
默认前雷达 `.200` 使用 UDP 8500/8501，后雷达 `.201` 使用 8502/8503。
两路完整话题树分别是 `/front/ouster/*` 和 `/rear/ouster/*`，IMU 帧为
`front_os_imu` / `rear_os_imu`，点云帧显式指定为 `front_os_sensor` / `rear_os_sensor`。
原前雷达 `/ouster/*` 和 `os_*` 名称已迁移；外部感知节点与手动 RViz 配置也应同步修改。
原驱动单雷达默认值和已有录包的坐标系名并未改写，回放旧包需要显式适配。

`front_enabled:=false` 或 `rear_enabled:=false` 可只开一台。
驱动各自读取自身元数据发布设备内部 TF，不共用某一台设备的内部标定。
仅发布两路话题不需要 CAN；要在 `base_link` 下叠加后点云，需要新鲜、有效的
`/vehicle/state` 铰接角。无角度时不伪造零角度，不会有完整前后车体 TF 链；
此时可在 RViz 分别使用各自 sensor frame 单独看云，不能直接统一叠加。

默认 `TIME_FROM_ROS_TIME` 用于初步联调，不代表双雷达硬件级同步；运动融合时需
另行确认时间戳偏差，按实际 PTP/同步脉冲设施配置，不能仅改名称就当作已同步。

```bash
rostopic hz /front/ouster/points
rostopic hz /rear/ouster/points
rostopic echo -n 1 /front/ouster/imu/header
rostopic echo -n 1 /rear/ouster/imu/header
rosrun tf tf_echo base_link front_os_sensor
rosrun tf tf_echo base_link rear_os_sensor
```

若双雷达入口已启动 TF 和 CAN，再运行建图时复用它们，避免重复驱动/重复发布 TF：

```bash
./scripts/start_mapping.sh start_driver:=false start_vehicle_tf:=false start_can:=false
```

下面的旧单后雷达脚本会自行启动后驱动、TF、CAN，不能与双雷达整套入口重复运行。

后雷达建图，默认启动后驱动、CAN3/CAN4 和统一 TF：

```bash
./scripts/start_mapping.sh
# 已有 CAN 节点时：
./scripts/start_mapping.sh start_can:=false
# 若外部还在发布 vehicle_odom -> base_link：
./scripts/start_mapping.sh start_can:=false use_vehicle_odom_tf:=true
```

后驱动使用命名空间 `/rear/ouster`，UDP 端口 8502/8503，与前驱动默认端口分开。
LIO 状态保持在后雷达坐标系；其原 TF 重映射到 `/mapping/internal_tf`，避免它
直接给已有 URDF 子节点添加第二个父节点。无 GPS 的现有 LIO 使用单位 map/odom
关系，本包装入口发布 `map -> mapping_odom` 单位变换并统一换算前轴位姿。
保存地图仍用 `scripts/save_map.sh` 和原 `/liorf/save_map` 服务。

后雷达定位，默认不开 HDL IMU 或轮速预测，也不启动前车体轮速里程计：

```bash
./scripts/start_localization.sh --lidar-only
./scripts/start_localization.sh --use-imu
# 需要前驱动已提供 /front/ouster/imu 才可使用前车体轮速预测：
./scripts/start_localization.sh --full-fusion --odom-imu-topic /front/ouster/imu
```

定位脚本调用 `vehicle_tf.launch`，再以 `start_vehicle_tf:=false` 启动定位入口。
前后设备现在可由 `dual_lidar.launch` 一起启动；不可再重复启动同一设备的单雷达驱动。
`--base-to-sensor-tf` 已移除，应直接修改统一 URDF 或传入 `--urdf-file`。

只启动统一 TF（旧 `rear_lidar_tf.launch` 是此入口的兼容包装）：

```bash
roslaunch vehicle_tf vehicle_tf.launch
```

已在别处启动统一 TF 时，其他 launch 应传 `start_vehicle_tf:=false`，不能重复启动。
动态关节需要 `/vehicle/state` 有效角度及时间戳，发布 `/vehicle_tf/joint_states`。
缺失或过期铰接数据时，不猜测角度，不用“最新角度”替代扫描时刻的角度，
前轴位姿转换会等待/跳过；后雷达自身的原始估计仍可继续。
只回放点云和 IMU 的旧 bag 不足以恢复转向中的前轴位姿，还需同步铰接角。

## 检查

```bash
rostopic echo /vehicle_tf/joint_states
rostopic echo /localization/rear/odom
rosrun tf tf_echo base_link rear_os_sensor
rosrun tf tf_echo map base_link
rosrun tf view_frames
```

历史地图不会被修改或删除。新入口选用后雷达和新 TF 后，旧地图须核对原始传感器、
点云处理及坐标约定；不能仅凭文件名认定与新流程完全一致。实车仍需验证角度方向、
时间同步、实际前后雷达话题和 TF 发布者。

## 测试

```bash
catkin_make -j2 -l2 run_tests_vehicle_tf
# 可选：独立本机 ROS master，模拟 CAN 状态和后雷达位姿，不连接硬件。
python3 src/vehicle_tf/test/ros_smoke.py
```
