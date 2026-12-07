# Gazebo 双雷达铰接车测试场

场景是本地生成的矿井 T 字通道，包含墙面、顶板、立柱、箱体和不对称障碍物；
不需要在线模型。车辆前后轴距、安装外参从 `vehicle_tf/urdf/rear_lidar.urdf` 读取，
设备内部坐标关系从工作空间 `ouslidar.json` 读取，不重复手填标定数值。

本包提供软件集成测试，不等于所有实车功能验收。车辆为理想平面铰接运动学，
Gazebo 用于可视化和 CPU 射线碰撞查询；不模拟轮胎打滑、液压滞后或车辆碰撞响应。
车体被运动学驱动，可以穿过障碍物，不能用它验证制动距离或碰撞安全。

## 编译

本机已安装 Gazebo 11 / ROS Noetic。

```bash
cd /home/xiaoa/桌面/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES='vehicle_can;mine_autonomy;hdl_localization;hdl_global_localization;fast_gicp;ndt_omp;vehicle_tf;vehicle_sim' -j2 -l2 vehicle_sim_ouster
source devel/setup.bash
```

## 1. 看标定、传感器、模拟 CAN

```bash
./scripts/start_gazebo_test.sh
# 无界面 / 降低负载：
./scripts/start_gazebo_test.sh gui:=false rviz:=false rings:=16 columns:=256
```

默认独立 ROS master `11321` 和 Gazebo master `11355`。**每个其他终端先运行**：

```bash
cd /home/xiaoa/桌面/catkin_ws
source scripts/sim_env.bash
```

默认 `mode:=sensors` 用真值位姿驱动公共 TF 和控制反馈，仅用于标定/控制接口测试，
并没有运行或验证建图定位算法。RViz 中前雷达绿色、后雷达紫色；实际 CPU 射线
点云按 Ouster 字段发布 `x,y,z,intensity,t,reflectivity,ring,ambient,range`。
原始点云位于 `front_os_sensor` / `rear_os_sensor`，IMU 位于对应的
`front_os_imu` / `rear_os_imu`；话题分别为 `/front/ouster/*`、`/rear/ouster/*`。

默认 32 线、512 列、5 Hz，是减轻 CPU 负载的仿真参数，不是假装实机 128 线。
CPU 射线是瞬时扫描，点的 `t=0`；该场景不能验证旋转扫描运动畸变与去畸变精度。
IMU 按运动学位置/角速度和重力合成，加少量固定随机种子的噪声，不是实机噪声模型。

检查整条基础链路：

```bash
rosrun vehicle_sim sim_check_node --once
rostopic echo /simulation/status
rosrun tf tf_echo base_link rear_os_sensor
```

模拟原始 CAN 发布到 `/simulation/can3/raw`、`/simulation/can4/raw`，经过**现有**
`vehicle_parser_node`、控制反馈解析、指令 mux、运动控制和 dry-run 发送节点。
不会启动 Ouster 硬件驱动或 SocketCAN 接收节点。植物模型还检查发送节点的 armed
和 failsafe 状态，未解锁或指令超时不会继续按油门命令运动。

手动驾驶：终端 A 连续发布安全空挡，终端 B 解锁，再在 A 中替换为低速指令：

```bash
# A：持续安全空挡，保持运行
rostopic pub -r 20 /vehicle/drive_command vehicle_can/DriveCommand '{enable: true, gear: 0, throttle_percent: 0, brake_percent: 20, steering_percent: 0}'
# B：仅仿真 master
rosservice call /vehicle/drive_control/set_armed 'data: true'
# A：停止上一条发布，再连续发布前进；steering_percent 正为左，负为右
rostopic pub -r 20 /vehicle/drive_command vehicle_can/DriveCommand '{enable: true, gear: 1, throttle_percent: 8, brake_percent: 0, steering_percent: 0}'
```

停止持续指令后会进入失效保护，新的前进指令可能需重新按原发送节点规则解锁。
观察弯折时，CAN 铰接角与 TF 沿用“后轴相对前车体偏右为正”的约定。
仿真专用运动控制配置翻转 steering command_sign，以适配正左的执行指令；
原实车控制 YAML 不做修改。

## 2. 真实建图代码接入

先关闭上述场景，再启动：

```bash
./scripts/start_gazebo_test.sh mode:=mapping
```

此模式调用现有 `vehicle_tf/rear_mapping.launch`，关闭硬件驱动/真实 CAN/重复 TF，
运行原 liorf 可执行文件，扫描线数、列数和重力参数自动匹配仿真。
真值位姿仅发布 `/simulation/ground_truth/*`，**不直接提供 `/localization/odometry` 或 map->base_link**。
公共位姿必须经过实际 LIO 和铰接位姿转换节点产生。
可低速手动驾驶采集场景，再调用原存图脚本：

```bash
./scripts/save_map.sh
```

## 3. 真实定位代码接入

关闭建图场景，使用保存的地图启动同一个场景：

```bash
./scripts/start_gazebo_test.sh mode:=localization map_file:=/绝对路径/GlobalMap.pcd
```

运行实际 HDL 定位，默认使用后 IMU。必须提供有效地图路径，不能用空文件代替。
地面真值使用独立 `sim_world` 名称，不污染算法 TF；诊断会用第一组同步位姿做一次
刚体对齐，再报告位置误差，不把初始地图原点差异当作定位误差。
低性能机器可降低 rings/columns，但建议建图定位使用相同设置。

## 4. 可选轨迹控制

```bash
./scripts/start_gazebo_test.sh enable_autonomy:=true
```

现有轨迹控制器使用后轴参考点和左正曲率角，而公共定位输出前轴位姿、CAN 为右正。
仿真适配节点显式转换这两个约定，生成的临时配置使用统一 URDF 中的车体尺寸；
不修改实车的轨迹控制文件。适配节点在自动模式未解锁、轨迹未启用前提供安全空挡，
以满足原发送节点“切换来源后必须重新解锁”的规则。切换自动源后稍等反馈稳定，
再解锁和开启轨迹控制：

```bash
rosservice call /vehicle/drive_command_mux/select_auto 'data: true'
rosservice call /vehicle/drive_control/set_armed 'data: true'
rosservice call /trajectory_controller_node/set_enabled 'data: true'
```

此配置用于观察控制接口、反馈和跟踪效果，不承诺给定路线在所有参数下都能通过。
同一 master 中不要再启动旧 `virtual_vehicle_test.launch`，否则会重复发布虚拟反馈和位姿。

## 测试边界

默认仿真真值与 TF 使用同一份标定，所以点云一致仅证明软件正确使用了这些数值，
不能证明真实车辆测量正确。可用 `truth_urdf_file` 与 `urdf_file` 分别提供物理真值和
待验证标定，故意加入小偏差，检查点云叠加是否能暴露误差。
场景不包含仓库中尚不存在的感知算法；它提供标准前点云供感知节点接入。
真实 CAN 电气通信、传感器时钟误差、液压/轮胎动力学和实车标定仍需硬件验证。
