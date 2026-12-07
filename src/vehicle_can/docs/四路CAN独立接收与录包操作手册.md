# 1～4 路 CAN 接收、解析、检查与录包操作手册

版本：2026-07-29  
适用环境：Ubuntu 20.04、ROS Noetic、SocketCAN、`vehicle_can` 功能包  
工作空间：`/home/xiaoa/桌面/catkin_ws`

> 当前实车拓扑已固定为 `can3=VCU 数据总线`、`can4=无人驾驶总线`。  
> `can4` 同时包含 MCU 转发数据，并用于向 VCU 发送控制指令。  
> 本文后半部的 can0/can1 等内容仅作通用多通道参考；当前车辆请使用 `can3_can4.launch`。  
> 当前消息格式支持经典 CAN（最大 8 字节），不支持 CAN FD 的 64 字节数据帧。

## 1. 当前系统结构

每条物理 CAN 总线由一个独立的 `can_receiver_node` 接收。所有接收节点把原始帧发布到各自的 topic，再由一个 `vehicle_parser_node` 统一解析。

```text
USB-CAN / SocketCAN接口 ──> 独立接收节点 ──> /can/接口名/raw ──┐
USB-CAN / SocketCAN接口 ──> 独立接收节点 ──> /can/接口名/raw ──┼──> vehicle_parser_node
USB-CAN / SocketCAN接口 ──> 独立接收节点 ──> /can/接口名/raw ──┘
                                                               │
                                                               ├──> /vehicle/各信号
                                                               └──> /vehicle/state
```

### 1.1 物理通道和逻辑通道

系统中有两种通道名称：

| 名称 | 含义 | 示例 |
| --- | --- | --- |
| 物理通道 `channel` | Linux 中实际存在的 SocketCAN 网络接口 | `can3`、`can4` |
| 逻辑通道 `frame_channel` | 表示报文所在总线，必须与 YAML 的 `frames.channel` 一致 | `can3`、`can4` |

数据流示例：

```text
物理接口 can3
  -> 接收节点写入逻辑通道 can3
  -> vehicle.yaml 查找 channel: can3
  -> 按 VCU 协议解析
```

修改物理接口名时通常不需要修改 YAML，只需修改 launch 参数。

### 1.2 当前默认通道分配

| 接收槽位 | 默认物理接口 | 默认逻辑通道 | 当前用途 |
| --- | --- | --- | --- |
| can3 槽位 | `can3` | `can3` | VCU 数据 CAN |
| can4 槽位 | `can4` | `can4` | 无人驾驶 CAN、MCU 转发、VCU 控制发送 |

当前现场已识别的接口示例：

| 物理接口 | 建议逻辑通道 | 说明 |
| --- | --- | --- |
| `can3` | `can3` | VCU 数据总线 |
| `can4` | `can4` | 无人驾驶总线，包含 MCU 转发数据 |

## 2. 当前已配置的解析信号

### 2.1 VCU 逻辑通道

| CAN ID | 周期 | 信号 | 独立 ROS topic |
| --- | ---: | --- | --- |
| `0x180180D2` | 100 ms | 减档按键状态 | `/vehicle/shift/down_button` |
| `0x180180D2` | 100 ms | 加档按键状态 | `/vehicle/shift/up_button` |
| `0x180180D2` | 100 ms | 停车制动按钮状态 | `/vehicle/parking_brake/button` |
| `0x180180D2` | 100 ms | 行驶方向档位状态 | `/vehicle/travel_direction` |
| `0x180180D2` | 100 ms | 刹车开关状态 | `/vehicle/brake/active` |
| `0x180180D2` | 100 ms | 当前挡位状态 | `/vehicle/current_gear` |
| `0x180480D2` | 500 ms | 制动踏板压力 | `/vehicle/brake/pressure` |
| `0x180480D2` | 500 ms | 转向泵压力 | `/vehicle/steering/pump_pressure` |
| `0x180E80D2` | 50 ms | 车速 | `/vehicle/speed` |

行驶方向值：`0=N`、`1=F`、`2=R`、`3=INVALID`。

当前挡位值：`0=N`、`1=1挡`、`2=2挡`、`3=3挡`、`4=4挡`，`5~7=INVALID`。

### 2.2 MCU 逻辑通道

| CAN ID | 周期 | 信号 | 独立 ROS topic |
| --- | ---: | --- | --- |
| `0x18FF41F0` | 10 ms | 电机转速 | `/vehicle/motor/speed` |
| `0x18FF41F0` | 10 ms | 电机扭矩 | `/vehicle/motor/torque` |

所有解析结果同时汇总到：

```text
/vehicle/state
```

消息类型为 `vehicle_can/VehicleState`。使用数值时应同时检查相应的 `*_valid` 字段。

## 3. 上车前安全检查

1. 确认每个 USB-CAN 分别连接到正确的 CAN-H、CAN-L 和参考地。
2. 不要把不同车辆 CAN 总线的 CAN-H/CAN-L 相互连接。
3. 确认每条总线的真实波特率，示例中的 `250000` 不能代替实车确认。
4. 并联监听已有车辆总线时，不要随意增加第三个 120 Ω 终端电阻。
5. 车辆断电后测量 CAN-H 与 CAN-L，已有两个 120 Ω 终端时通常约为 60 Ω。
6. 若要求严格被动监听，确认适配器和驱动支持 `listen-only`。
7. `listen-only` 关闭时，程序虽然不发送业务帧，但 CAN 控制器仍可能参与 ACK。
8. 确认设备是经典 CAN；当前 `CanFrame.msg` 不支持 CAN FD 的 64 字节载荷。

## 4. 识别 USB-CAN 接口

插入设备后执行：

```bash
ip -details link show type can
```

当前现场示例可能显示：

```text
can_vcu_3
can_back_4
```

这些才是 launch 中物理 `channel` 参数使用的名称。扩展坞插口上的标签只有在系统通过 udev/systemd 等规则映射成 SocketCAN 名称后才有效。

辅助检查：

```bash
ip -br link show
lsusb
dmesg --follow
```

如果拔插或重启后名称变化，应根据 USB-CAN 的序列号建立固定命名规则，避免 VCU 和 MCU 接反。

## 5. 配置并启动 SocketCAN

下面以 `can_vcu_3`、`can_back_4` 均为 250 kbit/s 为例。必须按实车协议替换波特率。

```bash
sudo ip link set can_vcu_3 down
sudo ip link set can_vcu_3 type can bitrate 250000 restart-ms 100
sudo ip link set can_vcu_3 up

sudo ip link set can_back_4 down
sudo ip link set can_back_4 type can bitrate 250000 restart-ms 100
sudo ip link set can_back_4 up
```

如果必须使用只监听模式：

```bash
sudo ip link set can_vcu_3 down
sudo ip link set can_vcu_3 type can bitrate 250000 listen-only on
sudo ip link set can_vcu_3 up
```

接口检查：

```bash
ip -details -statistics link show can_vcu_3
ip -details -statistics link show can_back_4
```

正常时重点确认：

- 网络接口显示 `UP`；
- CAN 状态通常是 `ERROR-ACTIVE`；
- 波特率正确；
- RX 数据包数量持续增加；
- `bus-errors`、`error-pass`、`bus-off`、`overrun` 不持续增加。

关闭接口：

```bash
sudo ip link set can_vcu_3 down
sudo ip link set can_back_4 down
```

## 6. 编译并加载 ROS 工作空间

首次使用、修改 `.msg` 或修改代码后执行：

```bash
cd /home/xiaoa/桌面/catkin_ws
catkin_make --pkg vehicle_can
source devel/setup.bash
```

每个新终端都需要执行：

```bash
source /home/xiaoa/桌面/catkin_ws/devel/setup.bash
```

检查消息定义：

```bash
rosmsg show vehicle_can/CanFrame
rosmsg show vehicle_can/VehicleState
```

## 7. 启动 1～4 路接收和统一解析

使用：

```text
vehicle_can/launch/multi_can_receivers.launch
```

解析节点始终监听四个候选 raw topic；未启用的通道没有发布者，不影响已启用通道。

### 7.1 当前现场两路启动

假设 `can_vcu_3` 接 VCU、`can_back_4` 接 MCU：

```bash
roslaunch vehicle_can multi_can_receivers.launch \
  channel_can0:=can_vcu_3 \
  channel_can1:=can_back_4
```

产生：

```text
/can/can_vcu_3/raw
/can/can_back_4/raw
/vehicle/各解析信号
/vehicle/state
```

如果 `can_back_4` 不是 MCU，必须根据实际用途修改 `frame_channel_can1`，并确保 YAML 已有同名协议。

### 7.2 一路启动

```bash
roslaunch vehicle_can multi_can_receivers.launch \
  enable_can1:=false \
  channel_can0:=can_vcu_3
```

### 7.3 三路启动

```bash
roslaunch vehicle_can multi_can_receivers.launch \
  enable_can2:=true \
  channel_can0:=can_vcu_3 \
  channel_can1:=can_back_4 \
  channel_can2:=第三路接口名
```

第三路 YAML 帧默认应使用：

```yaml
channel: can2
```

如果 YAML 使用其他逻辑名，例如 `bms`，启动时增加：

```bash
frame_channel_can2:=bms
```

### 7.4 四路启动

```bash
roslaunch vehicle_can multi_can_receivers.launch \
  enable_can2:=true \
  enable_can3:=true \
  channel_can0:=can_vcu_3 \
  channel_can1:=can_back_4 \
  channel_can2:=第三路接口名 \
  channel_can3:=第四路接口名
```

不要同时使用其他 launch 重复占用相同 SocketCAN 接口。

## 8. 检查原始 CAN 数据

### 8.1 绕过 ROS 检查

每条命令在独立终端运行：

```bash
candump -tz can_vcu_3
candump -tz can_back_4
```

只查看指定 ID：

```bash
candump can_vcu_3,180180D2:1FFFFFFF
candump can_vcu_3,180480D2:1FFFFFFF
candump can_vcu_3,180E80D2:1FFFFFFF
candump can_back_4,18FF41F0:1FFFFFFF
```

也可以快速搜索显示结果：

```bash
candump can_vcu_3 | grep 180E80D2
```

### 8.2 检查 ROS 节点和 topic

```bash
rosnode list
rostopic list
rosnode info /vehicle_parser_node
```

两路现场接口应出现：

```text
/can/can_vcu_3/raw
/can/can_back_4/raw
```

查看一帧原始消息：

```bash
rostopic echo -n 1 /can/can_vcu_3/raw
rostopic echo -n 1 /can/can_back_4/raw
```

查看原始总帧率：

```bash
rostopic hz /can/can_vcu_3/raw
rostopic hz /can/can_back_4/raw
```

查看话题连接：

```bash
rostopic info /can/can_vcu_3/raw
rostopic info /can/can_back_4/raw
```

## 9. 查看解析后的车辆信息

列出所有解析 topic：

```bash
rostopic list | grep '^/vehicle/'
```

常用实时查看：

```bash
rostopic echo /vehicle/speed
rostopic echo /vehicle/travel_direction
rostopic echo /vehicle/current_gear
rostopic echo /vehicle/brake/active
rostopic echo /vehicle/brake/pressure
rostopic echo /vehicle/steering/pump_pressure
rostopic echo /vehicle/motor/speed
rostopic echo /vehicle/motor/torque
```

查看按钮：

```bash
rostopic echo /vehicle/shift/down_button
rostopic echo /vehicle/shift/up_button
rostopic echo /vehicle/parking_brake/button
```

查看整车汇总状态：

```bash
rostopic echo /vehicle/state
```

检查解析频率和类型：

```bash
rostopic hz /vehicle/speed
rostopic hz /vehicle/motor/speed
rostopic type /vehicle/state
rosmsg show vehicle_can/VehicleState
```

说明：

- `/vehicle/state` 包含 `VehicleState.msg` 的全部字段；
- 没收到某项数据或数据超时时，数值一般为 0、布尔值为 false；
- 使用数值前检查 `speed_valid`、`direction_valid`、`brake_valid`、`controls_valid`、`motor_valid`；
- 车速原始报文有数据但 `/vehicle/speed` 无数据时，检查该帧的逻辑通道、CAN ID、扩展帧标志和 YAML；
- topic 名是 `/vehicle/speed`，不是 `/can/speed`。

## 10. ROS bag 录包

### 10.1 录包前检查

```bash
date
df -h /home/xiaoa/桌面/catkin_ws
rostopic hz /can/can_vcu_3/raw
rostopic hz /can/can_back_4/raw
```

创建目录：

```bash
mkdir -p /home/xiaoa/桌面/catkin_ws/bags/can
cd /home/xiaoa/桌面/catkin_ws/bags/can
```

建议记录车辆编号、司机、日期、接口对应关系、波特率、开始/结束时间、测试工况和异常现象。

### 10.2 推荐：记录原始 CAN 和解析结果

两路现场示例：

```bash
rosbag record --lz4 --split --size=2048 --min-space=5G \
  -o vehicle_can \
  /can/can_vcu_3/raw \
  /can/can_back_4/raw \
  /vehicle/state \
  /vehicle/speed \
  /vehicle/travel_direction \
  /vehicle/current_gear \
  /vehicle/brake/active \
  /vehicle/brake/pressure \
  /vehicle/steering/pump_pressure \
  /vehicle/shift/down_button \
  /vehicle/shift/up_button \
  /vehicle/parking_brake/button \
  /vehicle/motor/speed \
  /vehicle/motor/torque \
  /rosout
```

优点：

- raw 数据可在以后按新版 YAML 重新解析；
- 解析 topic 可直接画图和检查；
- `/vehicle/state` 可直接提供整车汇总状态。

不要轻易使用 `rosbag record -a`，否则可能把点云和图像等大流量数据一起录入。

### 10.3 只记录原始 CAN

两路：

```bash
rosbag record --lz4 --split --size=2048 --min-space=5G \
  -o two_can_raw \
  /can/can_vcu_3/raw \
  /can/can_back_4/raw \
  /rosout
```

三路时追加：

```text
/can/第三路接口名/raw
```

四路时再追加：

```text
/can/第四路接口名/raw
```

### 10.4 录制过程检查

在其他终端定期执行：

```bash
df -h /home/xiaoa/桌面/catkin_ws/bags/can
ip -details -statistics link show can_vcu_3
ip -details -statistics link show can_back_4
rostopic hz /can/can_vcu_3/raw
rostopic hz /can/can_back_4/raw
```

### 10.5 正确停止和检查

在 `rosbag record` 终端按一次 `Ctrl+C`，等待索引写完并返回命令提示符。不要直接断电。

```bash
ls -lh
rosbag info 实际文件名.bag
rosbag check 实际文件名.bag
```

确认每个 raw topic 的消息数量都大于 0，并检查起止时间和文件大小。

## 11. bag 回放与离线重新解析

回放前停止实车 CAN 接收，避免真实数据与 bag 数据同时进入相同 topic。

### 11.1 只查看已录制 topic

终端 1：

```bash
roscore
```

终端 2：

```bash
source /home/xiaoa/桌面/catkin_ws/devel/setup.bash
rosparam set use_sim_time true
rosbag play --clock 实际文件名.bag
```

终端 3：

```bash
rostopic echo /vehicle/state
rostopic echo /vehicle/speed
```

### 11.2 用当前 YAML 重新解析 raw bag

终端 1：

```bash
roscore
```

终端 2只启动解析节点，不启动任何 CAN 接收节点：

```bash
source /home/xiaoa/桌面/catkin_ws/devel/setup.bash
roslaunch vehicle_can multi_can_receivers.launch \
  enable_can0:=false \
  enable_can1:=false \
  enable_can2:=false \
  enable_can3:=false \
  channel_can0:=can_vcu_3 \
  channel_can1:=can_back_4
```

终端 3：

```bash
rosparam set use_sim_time true
rosbag play --clock 实际文件名.bag
```

终端 4：

```bash
rostopic echo /vehicle/state
rostopic hz /vehicle/speed
```

结束后：

```bash
rosparam set use_sim_time false
```

### 11.3 修复异常中断的 bag

如果留下 `.bag.active`：

```bash
rosbag reindex 文件名.bag.active
rosbag fix 文件名.bag.active 修复后文件名.bag
```

保留原文件，确认修复后的 bag 可读取且消息数量正确后再处理原文件。

## 12. 常见故障排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| `ip link` 找不到接口 | USB 未识别、驱动未加载、名称变化 | 检查 `lsusb`、`dmesg`、驱动和固定命名规则 |
| 接口为 `DOWN/STOPPED` | 尚未配置或未执行 `ip link set ... up` | 重新配置正确波特率并启动 |
| 接口进入 `BUS-OFF` | 波特率、接线、终端电阻错误 | 停止测试，检查物理层和协议参数 |
| 接收节点反复重启 | launch 中物理接口名错误或接口未 UP | 检查节点日志和 `ip -details link` |
| raw topic 存在但无消息 | 总线无数据、接线或波特率错误 | 用 `candump` 和接口 RX 统计检查 |
| raw 有数据但解析 topic 没数据 | 逻辑通道、CAN ID、扩展帧或 YAML 不匹配 | 检查 `frame.channel`、YAML 和协议表 |
| VCU 数据被当作 MCU | 物理接口与逻辑通道映射错误 | 核对 `channel_canN` 和 `frame_channel_canN` |
| `/vehicle/state` 某字段为 0 | 对应信号未收到或已经超时 | 检查对应 `*_valid` 和独立 topic |
| ROS 消息 MD5/类型不匹配 | 修改 `.msg` 后未重新编译或终端未 source | `catkin_make --pkg vehicle_can` 后重新 source |
| bag 缺少一路 | 录包 topic 名写错或对应接收节点未运行 | 用 `rostopic list/info` 和 `rosbag info` 核对 |
| `overrun/dropped` 增加 | USB/CPU/磁盘负载过高 | 降低负载、检查 USB 拓扑和磁盘速度 |

建议排查顺序：

```text
物理接线
  -> ip link 是否存在、UP、ERROR-ACTIVE
  -> candump 是否有目标 CAN ID
  -> /can/接口名/raw 是否有数据
  -> frame.channel 是否与 YAML 一致
  -> /vehicle/独立信号
  -> /vehicle/state 和有效性标志
```

## 13. 正常停止顺序

1. 在 `rosbag record` 终端按一次 `Ctrl+C` 并等待完成；
2. 检查 `rosbag info`；
3. 在 `roslaunch` 终端按 `Ctrl+C`；
4. 根据现场要求关闭 CAN 接口；
5. 车辆允许后再断开 USB-CAN。

```bash
sudo ip link set can_vcu_3 down
sudo ip link set can_back_4 down
```

## 14. 现场快速操作清单

```bash
# 1. 识别接口
ip -details link show type can

# 2. 配置接口（确认真实波特率）
sudo ip link set can_vcu_3 down
sudo ip link set can_vcu_3 type can bitrate 250000 restart-ms 100
sudo ip link set can_vcu_3 up
sudo ip link set can_back_4 down
sudo ip link set can_back_4 type can bitrate 250000 restart-ms 100
sudo ip link set can_back_4 up

# 3. 检查原始 CAN
candump -tz can_vcu_3
candump -tz can_back_4

# 4. 启动两路接收和解析
cd /home/xiaoa/桌面/catkin_ws
source devel/setup.bash
roslaunch vehicle_can multi_can_receivers.launch \
  channel_can0:=can_vcu_3 \
  channel_can1:=can_back_4

# 5. 新终端查看
source /home/xiaoa/桌面/catkin_ws/devel/setup.bash
rostopic echo /vehicle/state
rostopic echo /vehicle/speed
rostopic echo /vehicle/motor/speed

# 6. 新终端录包
mkdir -p /home/xiaoa/桌面/catkin_ws/bags/can
cd /home/xiaoa/桌面/catkin_ws/bags/can
rosbag record --lz4 --split --size=2048 --min-space=5G \
  -o two_can \
  /can/can_vcu_3/raw \
  /can/can_back_4/raw \
  /vehicle/state \
  /rosout
```

操作人员：____________　车辆编号：____________　日期：____________  
VCU 接口：____________　MCU 接口：____________　其他接口：____________  
波特率：____________　bag 文件：____________　异常记录：____________
