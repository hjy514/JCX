# mine_autonomy

地下矿用铰接车辆的第一版路线和轨迹控制框架。当前版本包含：

- YAML 路线加载、等间距采样和 `nav_msgs/Path` 可视化；
- 每个轨迹点的车体姿态、速度、曲率、档位和停车标志；
- Pure Pursuit 前视点跟踪；
- 由目标曲率反解目标铰接角；
- 只输出 `vehicle_can/MotionControlCommand` 目标量，不在轨迹层执行速度/转向闭环；
- 默认禁用、定位/车辆状态超时、横向偏差越界停止输出。

## 仿真运行

仿真启动文件不打开 SocketCAN，也不会向实车发送报文。
它只放大虚拟车的油门-车速响应，不修改实车速度控制中的 5% 油门上限。

```bash
cd /home/xiaoa/桌面/catkin_ws
# 本工作区已经完成构建；以后修改这两个包时可定向编译：
catkin_make -DCATKIN_WHITELIST_PACKAGES='vehicle_can;mine_autonomy'
source devel/setup.bash
roslaunch mine_autonomy trajectory_control_sim.launch
```

另开终端，先选择自动指令源，再开启轨迹控制器：

```bash
source /home/xiaoa/桌面/catkin_ws/devel/setup.bash
rosservice call /vehicle/drive_command_mux/select_auto "data: true"
rosservice call /trajectory_controller_node/set_enabled "data: true"
```

观察闭环：

```bash
rostopic echo /control/trajectory_control/status
rostopic echo /vehicle/steering/articulation_angle
rostopic echo /localization/odometry
rostopic echo /vehicle/motion_control/command
rostopic echo /vehicle/motion_control/status
```

停止轨迹跟踪：

```bash
rosservice call /trajectory_controller_node/set_enabled "data: false"
```

## 路线文件

示例在 `config/routes/demo_s_route.yaml`。第一版要求一份路线只使用一种档位；
前进和倒车需拆成两份路线，交由后续任务/行为状态机切换。

## 实车前必须标定

`config/trajectory_control.yaml` 现在只保留轨迹跟踪几何和速度目标参数。
编码器标定已移到 `vehicle_can/config/vehicle.yaml`，速度/转向执行闭环参数
已移到 `vehicle_can/config/motion_control.yaml`。轨迹层仍需标定：

- 铰接中心到前、后车桥的距离；
- 最大铰接角；
- 车速与前视距离。

完成上述标定、独立安全监督和低速场地验证前，不得将这个启动文件改接到实车 CAN。
