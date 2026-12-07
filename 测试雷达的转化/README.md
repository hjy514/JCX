# 雷达测试文件说明

这个目录用于验证 **CARLA 雷达点云** 和 **实车 Ouster 雷达点云** 是否能正确转换成算法需要的 BEV 输入。

BEV 输入格式统一为：

```text
2 x 256 x 256   单帧
通道 0：高处/障碍物点
通道 1：低处/地面点
```

默认 BEV 范围：

```text
前方 32m
左右各 16m
分辨率 8 px/m
```

---

## 推荐使用的脚本

### experiment_bev_carla_npy.py

用途：读取 CARLA 导出的单帧 `.npy` 雷达点云，并生成 6 张 BEV 检查图。

适用数据：

```text
0006.npy
0013.npy
```

你的 CARLA 雷达配置里有：

```text
yaw = -90
```

所以这个脚本默认使用：

```text
coord_mode = carla_yaw_minus_90
```

也就是：

```text
raw Y = 车体正前方
raw X = 车体左右
raw Z = 高度
```

运行示例：

```bash
cd /home/xiaoa/桌面/catkin_ws/测试雷达的转化
python3 experiment_bev_carla_npy.py 0013.npy --out carla_0013_bev_yaw_minus_90.png
```

如果要处理 `0006.npy`：

```bash
python3 experiment_bev_carla_npy.py 0006.npy --out carla_0006_bev.png
```

主要输出图：

```text
(a) Z 高度分布
(b) 原始点云俯视图，黄色框是车体正前方 BEV 范围
(c) BEV 合成图，人眼查看方向
(d) 使用对比 Z 阈值的 BEV
(e) 障碍物通道
(f) 地面通道，黑底绿色增强显示
```

注意：图里的 BEV 是“人眼查看方向”，方便和相机图对比；模型内部真正输入仍然保持原 BEV 格式。

---

### experiment_bev.py

用途：读取实车 Ouster 的 rosbag，检查实车点云转 BEV 的效果。

默认读取：

```text
/home/xiaoa/桌面/catkin_ws/mine_map_20260630_191534.bag
```

默认话题：

```text
/ouster/points
```

实车 Ouster 坐标假设：

```text
X = 前
Y = 左
Z = 上
```

转换到 BEV：

```text
BEV_X = Y
BEV_Y = -X
BEV_Z = Z
```

运行示例：

```bash
cd /home/xiaoa/桌面/catkin_ws/测试雷达的转化
python3 experiment_bev.py --out experiment_bev.png
```

如果换 bag：

```bash
python3 experiment_bev.py --bag /path/to/your.bag --out experiment_bev.png
```

如果调整实车高度阈值：

```bash
python3 experiment_bev.py --z_thresh -0.6 --out experiment_bev.png
```

实车不要直接用 CARLA 的 `-5.5`，你的实车 Ouster 更适合用实测值，例如 `-0.6` 附近。

---

### check_lidar_coord.py

用途：检查实车 Ouster 点云坐标方向。

它会读取 `/ouster/points` 的前几帧，并画：

```text
XY 俯视图
XZ 侧视图
YZ 前视图
```

输出：

```text
lidar_xyz_check.png
```

这个脚本主要用于确认：

```text
X 是否是前方
Y 是否是左侧
Z 是否是上方
```

---

## 输入数据文件

### 0013.npy

CARLA 单帧雷达数据。

结构：

```text
shape = (2,)
item 0 = 一个整数帧号/时间标识
item 1 = 点云数组，shape = (25866, 4)
```

点云格式：

```text
[x, y, z, intensity]
```

该文件需要按 `carla_yaw_minus_90` 模式处理，因为 CARLA 雷达配置里 `yaw=-90`。

---

### 0006.npy

CARLA 单帧雷达数据。

结构：

```text
shape = (2,)
item 0 = 一个整数帧号/时间标识
item 1 = 点云数组，shape = (21899, 4)
```

点云格式：

```text
[x, y, z, intensity]
```

同样建议用 `experiment_bev_carla_npy.py` 默认模式处理。

---

### 50f1c36a919b347a218b71c1f4121180.jpg

CARLA 相机画面截图，用来和 CARLA 雷达 BEV 图做方向对比。

用途：

```text
确认正前方、左前方、右前方物体在 BEV 中的位置是否合理
```

---

## 输出图片文件

### carla_0013_bev_yaw_minus_90.png

当前最推荐看的 CARLA 0013 可视化结果。

特点：

```text
已考虑 CARLA 雷达 yaw=-90
黄色框框住车体正前方区域
BEV 图按人眼方向显示
```

---

### carla_0006_bev.png

CARLA 0006 单帧点云生成的 BEV 可视化结果。

---

### experiment_bev.png

实车 Ouster rosbag 生成的 BEV 可视化结果。

用于检查：

```text
实车 Ouster 点云是否正确进入 BEV
z_threshold 是否合理
地面/障碍物通道是否正常
```

---

### lidar_xyz_check.png

`check_lidar_coord.py` 输出的实车 Ouster 坐标检查图。

用于确认：

```text
X 前
Y 左
Z 上
```

---

### bev_effect.png

早期实车 BEV 检查脚本 `show_bev_effect.py` 生成的结果图。

现在更推荐看：

```text
experiment_bev.png
```

---

### carla_0013_bev.png

早期 CARLA 0013 可视化结果。

注意：这个图没有最终采用 `carla_yaw_minus_90` 的正确方向处理，只适合作为历史中间结果。

---

### carla_0013_bev_x_forward.png

中间调试结果。

当时假设：

```text
raw X = 车体正前方
raw Y = 左右
```

后来发现不适合你的 CARLA 配置，因为你的雷达 `yaw=-90`。

---

### carla_0013_bev_human.png

中间调试结果。

它把 BEV 图旋成了人眼查看方向，但坐标模式还不是最终的 `carla_yaw_minus_90`。

---

## 旧脚本说明

### show_bev_v2.py

早期实车 Ouster BEV 可视化脚本。

功能和 `experiment_bev.py` 有重叠，现在更推荐使用：

```text
experiment_bev.py
```

---

### show_bev_effect.py

更早期的实车 Ouster BEV 检查脚本。

用于验证点云转 BEV 的基本效果。

现在更推荐使用：

```text
experiment_bev.py
```

---

## 推荐工作流

### CARLA 单帧验证

```bash
cd /home/xiaoa/桌面/catkin_ws/测试雷达的转化
python3 experiment_bev_carla_npy.py 0013.npy --out carla_0013_bev_yaw_minus_90.png
```

重点看：

```text
(b) 黄色框是否框住车体正前方
(c) BEV 合成图里物体位置是否和相机图一致
(e) 障碍物通道是否能看到车辆/摩托/墙体
(f) 地面通道是否有地面扫线
```

### 实车 Ouster 验证

```bash
cd /home/xiaoa/桌面/catkin_ws/测试雷达的转化
python3 experiment_bev.py --z_thresh -0.6 --out experiment_bev.png
```

重点看：

```text
(b) 黄色框是否框住车头正前方
(c) BEV 合成图是否有有效结构
(e) 障碍物通道是否合理
(f) 地面通道是否合理
```

---

## 关键结论

1. CARLA 和实车 Ouster 都可以转成 `2 x 256 x 256` 的 BEV 输入。
2. CARLA 的雷达配置有 `yaw=-90`，所以 CARLA `.npy` 需要按 `carla_yaw_minus_90` 模式处理。
3. 实车 Ouster 当前按 `X=前, Y=左, Z=上` 处理是合理的。
4. CARLA 的 `z_threshold` 可以用 `-5.5`，因为仿真雷达装得高。
5. 实车 Ouster 不要用 `-5.5`，应使用实车数据调出来的阈值，例如 `-0.6` 附近。
6. 后续正式采集建议保存原始 rosbag，同时离线导出每帧 `Nx4 float32` 的 `.npy/.npz`。
