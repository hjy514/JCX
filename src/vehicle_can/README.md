# vehicle_can

ROS 1 SocketCAN receiver and YAML-driven vehicle CAN parser.

## IMU 与前轴坐标系

`base_link` 使用前轴坐标系。前 Ouster 原始 `/front/ouster/imu` 以 `front_os_imu`
发布；车辆里程计通过消息时间戳查询 `base_link <- front_os_imu` 的 TF，先旋转
角速度和协方差，再取车体 `z` 轴作为航向角速度。`yaw_rate_axis` 和
`yaw_rate_sign` 均作用于转换后的车体数据，正常配置为 `z`、`1.0`。

前车体 IMU 的 TF 链为 `base_link -> front_os_sensor -> front_os_imu`：第一段由
`vehicle_tf/urdf/rear_lidar.urdf` 统一定义并发布，第二段由前雷达驱动发布。
缺少 TF 时跳过该帧并提示，不使用未转换的角速度积分。单独启动里程计时，
也需要提供这条 TF 链。后雷达建图定位则使用后 IMU，HDL 内部只把其向量
旋转到刚性相连的 `rear_os_sensor` 后预测，不能把后 IMU 直接当作前车体 IMU。
转换在消费者内部完成，不新增或改写原始 IMU 话题。
该处理只统一坐标轴，不包含 IMU 安装距离导致的加速度杆臂补偿。

## 无人驾驶 CAN4 行走控制

行走控制位于同一个 ROS 包内，但使用独立节点和独立发送配置：

| 文件 | 用途 |
| --- | --- |
| `config/vehicle.yaml` | CAN 接收报文、车辆状态与行走反馈解析 |
| `config/drive_control.yaml` | `0x1E5`/`0x1E6`/`0x1E7` 发送报文、标定和失效策略 |
| `vehicle_drive_control_node` | 把行走、灯光和喇叭 `DriveCommand` 转换为 20 ms 周期 CAN 报文 |
| `vehicle_drive_feedback_node` | 解析 CAN4 上三条 100 ms 行走控制反馈 |

发送节点不会在启动时自动解锁。它要求上层持续刷新指令，并在
200 ms 指令超时后锁定失效状态：空挡、转向中位、零油门和配置的
刹车百分比。油门和刹车同时非零时始终优先刹车。

### 构建和 dry-run

```bash
cd /home/xiaoa/桌面/catkin_ws
catkin_make --pkg vehicle_can
source devel/setup.bash
roslaunch vehicle_can drive_control.launch \
  enable_receiver:=false \
  dry_run:=true
```

`dry_run:=true` 只打印报文，不打开 SocketCAN。可先在另一个终端以
10--20 Hz 发布安全的空挡指令：

```bash
source /home/xiaoa/桌面/catkin_ws/devel/setup.bash
rostopic pub -r 20 /vehicle/drive_command vehicle_can/DriveCommand \
  "{enable: true, gear: 0, steering_percent: 0.0, \
    throttle_percent: 0.0, brake_percent: 20.0, \
    engine_start_switch: false, engine_stop_switch: false, \
    manual_auto_switch: false, power_on_f3_switch: false, \
    parking_brake_request: false, emergency_stop: false, \
    gear_up_request: false, gear_down_request: false, \
    front_light_switch: false, rear_light_switch: false, \
    high_low_beam_switch: false, left_turn_light_request: false, \
    right_turn_light_request: false, reverse_light_request: false, \
    horn_request: false}"
```

新版 Excel 的发动机启停、手动/自动切换、F3 上电、挡位加减、灯光和
喇叭字段都在 `0x1E5` 内，因此由同一个 `vehicle_drive_control_node`
统一组帧，不另启节点重复发送 `0x1E5`。
首次实车发送应保持空挡、转向中位、零油门，先用
`front_light_switch`、`rear_light_switch` 和 `high_low_beam_switch`
执行短时 `true -> false` 按键脉冲，确认车辆和 CAN 字节响应后
才进入挡位、转向和油门测试。

指令正在持续发布时，在第三个终端显式解锁：

```bash
source /home/xiaoa/桌面/catkin_ws/devel/setup.bash
rosservice call /vehicle/drive_control/set_armed true
rostopic echo /vehicle/drive_control/status
```

当前启动文件已使用指令选择器。RQT 人工指令仍发布到
`/vehicle/drive_command`，统一速度/转向闭环发布到
`/vehicle/drive_command/automatic`，底层发送节点只订阅选择后的
`/vehicle/drive_command/selected`。

## 速度/转向统一闭环和人工/自动指令选择

`can3_can4.launch` 默认启动 `vehicle_motion_controller_node` 和
`vehicle_drive_command_mux_node`。轨迹层只发布目标速度与目标铰接角，
运动控制节点同时完成速度 PI 与转向位置闭环：

```text
vehicle_parser_node -> /vehicle/state（车速 + 实际铰接角）
                                      \
/vehicle/motion_control/command ------> vehicle_motion_controller_node
                                         -> /vehicle/drive_command/automatic
                                         -> command_mux
                                         -> /vehicle/drive_command/selected
                                         -> CAN4 发送节点
```

选择自动闭环前，先以 20 Hz 发布空挡、零速、转向禁用目标：

```bash
rostopic pub -r 20 /vehicle/motion_control/command \
  vehicle_can/MotionControlCommand \
  "{enable: true, steering_enable: false, gear: 0, \
    target_speed_kph: 0.0, target_articulation_angle_deg: 0.0}"
```

然后选择自动来源。每次切换都会强制取消当前解锁：

```bash
rosservice call /vehicle/drive_command_mux/select_auto "data: true"
rostopic echo /vehicle/drive_command/selected
rostopic echo /vehicle/motion_control/status
rosservice call /vehicle/drive_control/set_armed "data: true"
```

低速联合目标示例：

```bash
rostopic pub -r 20 /vehicle/motion_control/command \
  vehicle_can/MotionControlCommand \
  "{enable: true, steering_enable: true, gear: 1, \
    target_speed_kph: 1.0, target_articulation_angle_deg: 0.0}"
```

停车时保持目标指令连续发布，只把 `target_speed_kph` 改为 `0.0`。
目标断流超过 0.2 s 会使底层取消解锁并进入失效制动。
切回人工模式前，先在 `/vehicle/drive_command` 持续发布安全空挡指令。

统一闭环参数位于 `config/motion_control.yaml`。速度 PI 和转向闭环是两个独立、
可测试的纯算法，但由同一 ROS 节点读取同一份车辆状态并输出唯一
`DriveCommand`。转向已配置 30% 最小有效输出、0.3/0.8 deg 启停回差、
目标角与机械软限位。任何目标或反馈超时/无效时，节点输出
`enable=false`。

`speed_control.launch` 和 `vehicle_speed_controller_node` 仅保留给旧测试工具，
不得与 `motion_control.launch` 同时启动。

### 接入实车

`can_vcu_3`（逻辑通道 `can3`）是 VCU 数据总线，`can_back_4`（逻辑通道
`can4`）是无人驾驶总线。`can_back_4` 同时包含 MCU
转发数据和行走控制反馈，并用于向 VCU 发送控制指令。两路波特率为
250 kbit/s。完整系统启动：

```bash
roslaunch vehicle_can can3_can4.launch \
  dry_run:=false
```

实车模式仍需持续安全空挡指令和 `set_armed` 服务才会发送。首次必须在
架空车轮或已隔离的低速试验区执行，现场人员持有硬件急停。实车验证后，
设置 `runtime.require_feedback_before_arm: true`，并根据制动标定调整
`failsafe.brake_percent`。

中文现场操作说明：
[四路 CAN 独立接收与录包操作手册](docs/四路CAN独立接收与录包操作手册.md)

## 当前双总线结构

| 物理接口 | 内容 | raw topic |
| --- | --- | --- |
| `can_vcu_3`（逻辑 `can3`） | VCU 数据 | `/can/can_vcu_3/raw` |
| `can_back_4`（逻辑 `can4`） | 无人驾驶数据、MCU 转发、行走控制反馈与控制发送 | `/can/can_back_4/raw` |

推荐直接使用 `can3_can4.launch`。它只为每条物理总线启动一个接收
节点，并启动通用状态解析、行走反馈解析和行走控制：

```text
can_vcu_3 (can3) -> can3_vcu_receiver_node -> vehicle_parser_node

can_back_4 (can4) -> can4_autonomous_receiver_node
     -> vehicle_parser_node          （取 MCU 转发数据）
     -> vehicle_drive_feedback_node  （取 CAN4 行走控制反馈）

vehicle_drive_control_node -> can_back_4 -> VCU
```

`vehicle_parser_node` 和 `vehicle_drive_feedback_node` 同时订阅 `/can/can_back_4/raw`
是正常的，因为两者从同一总线取不同 CAN ID。不要再另外启动第二个
`can_back_4` 的 `can_receiver_node`。

## 独立只读监控界面

`vehicle_monitor_ui` 只订阅已有 ROS 话题，显示两路 CAN 接收频率、
每个状态量对应 CAN ID 的实际接收频率、VCU 解析状态、无人驾驶控制反馈、
发送节点状态和当前人可读指令。表格频率按最近 2 秒滚动计算；同一 CAN
报文中的多个状态量会显示相同频率。
当顶部“VCU 解析”为橙色时，徽标会直接列出无效字段，VCU
车辆状态区会进一步说明是对应 CAN ID 未收到、报文超时，还是 VCU
返回了 `INVALID` 值。

“无人驾驶本地内容（状态反馈）”中的停车制动阀状态、Start、喇叭按键和钥匙挡位由
CAN3 `0x180180D2` 解析；整车 X/Y 倾角由 CAN4 标准帧 `0x111` 解析，
转角编码器由 CAN4 扩展帧 `0x18163011` 解析。倾角按表内一补码备注处理，
编码器按低 12 位 `raw / 4096 * 360°` 换算。
停车制动阀使用 bit0，发布到 `/vehicle/parking_brake/valve_active`
和 `/vehicle/state.parking_brake_valve_active`；它表示阀的实际状态，不等同于
bit13 的“驻车按键”或控制指令中的 `parking_brake_request`。
它不打开 CAN 发送口、不发布指令、不调用解锁服务。

终端 1 运行原有完整节点：

```bash
cd /home/xiaoa/桌面/catkin_ws
source devel/setup.bash
roslaunch vehicle_can can3_can4.launch dry_run:=true
```

终端 2 单独启动界面：

```bash
cd /home/xiaoa/桌面/catkin_ws
source devel/setup.bash
roslaunch vehicle_can vehicle_monitor_ui.launch
```

关闭界面不会关闭或影响原有 CAN 节点。如果运行控制器没有图形桌面，
可在带桌面的笔记本上运行该 UI，通过 ROS 网络订阅控制器的话题。

## 无 CAN 设备的完整虚拟 VCU/反馈测试

`virtual_vehicle_test.launch` 不打开 `can_vcu_3` 或 `can_back_4`。
它根据选择后的 `/vehicle/drive_command/selected` 生成虚拟 CAN3 VCU 帧和 CAN4 控制反馈帧，
再交给原有 `vehicle_parser_node` 和 `vehicle_drive_feedback_node`
解析，最后在 UI 中显示。

终端 1 一键启动虚拟车辆、原有解析、dry-run 发送节点和 UI：

```bash
cd /home/xiaoa/桌面/catkin_ws
catkin_make --pkg vehicle_can
source devel/setup.bash
roslaunch vehicle_can virtual_vehicle_test.launch
```

终端 2 启动 `rqt_publisher`，向 `/vehicle/drive_command` 以 20 Hz
发布指令。例如设置空挡、零油门和 20% 制动后：

- UI 的“当前人可读指令”显示刹车指令 20%；
- “无人驾驶控制反馈”显示刹车反馈 20% 且 `all_valid=True`；
- “VCU 车辆状态”显示制动开关 ON、虚拟制动压力 40 bar。

虚拟车辆会根据挡位、油门和刹车生成简化车速、方向、挡位、
电机转速/扭矩和制动压力，并提供固定的虚拟钥匙挡位、整车倾角和
编码器角度。这些值只用于界面和 ROS/CAN 解析链路测试，
不是实车物理标定值。

严禁同时启动 `virtual_vehicle_test.launch` 和 `can3_can4.launch`，
否则虚拟与实车数据会进入相同话题。

`multi_can_receivers.launch` 也已将物理接口 `can_vcu_3`/`can_back_4`
设为默认启用，但它只启动
接收和通用解析。若使用它，行走控制必须以下方式启动，避免重复打开
`can_back_4` 接收：

```bash
roslaunch vehicle_can multi_can_receivers.launch
roslaunch vehicle_can drive_control.launch enable_receiver:=false dry_run:=true
```
