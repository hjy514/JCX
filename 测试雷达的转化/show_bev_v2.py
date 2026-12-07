#!/usr/bin/env python3
"""
从 rosbag 读取 Ouster LiDAR，检查 BEV 直方图效果。
重点：找到正确的 Z 分层阈值（CARLA 的 -5.5m 对你传感器不合适）
"""

import rosbag
import numpy as np
import sensor_msgs.point_cloud2 as pc2
import matplotlib
matplotlib.use('Agg')  # 不需要显示窗口，只保存图片
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

BAG_PATH = "/home/xiaoa/桌面/catkin_ws/mine_map_20260630_191534.bag"


def read_pointcloud(msg):
    points = []
    for p in pc2.read_points(msg, field_names=("x", "y", "z", "intensity"), skip_nans=True):
        points.append([p[0], p[1], p[2], p[3]])
    return np.array(points, dtype=np.float32)


def ouster_xyz_to_interfuser_bev_xyz(lidar_xyz):
    """Ouster X=前,Y=左,Z=上 -> InterFuser BEV dim0=左右, dim1=前方负向."""
    bev_xyz = lidar_xyz.copy()
    bev_xyz[:, 0] = lidar_xyz[:, 1]
    bev_xyz[:, 1] = -lidar_xyz[:, 0]
    return bev_xyz


def lidar_to_histogram_features_custom(lidar, z_threshold=-5.5, x_max=16, y_max=32, pixels_per_meter=8):
    """
    可自定义参数的 BEV 直方图
    lidar: Nx3, 已适配到 InterFuser BEV 坐标 (dim0=左右, dim1=前方负向, dim2=上)
    z_threshold: 分层阈值 (米)，低于此为地面
    """
    hist_max_per_pixel = 5
    grid_size = int(y_max * pixels_per_meter)  # 256 for y_max=32, ppm=8

    def splat_points(point_cloud):
        xbins = np.linspace(-x_max, x_max, int(2 * x_max) * pixels_per_meter + 1)
        ybins = np.linspace(-y_max, 0, grid_size + 1)
        if len(point_cloud) == 0:
            return np.zeros((len(xbins) - 1, len(ybins) - 1), dtype=np.float32)
        hist = np.histogramdd(point_cloud[..., :2], bins=(xbins, ybins))[0]
        hist[hist > hist_max_per_pixel] = hist_max_per_pixel
        return (hist / hist_max_per_pixel).astype(np.float32)

    below = lidar[lidar[..., 2] <= z_threshold]
    above = lidar[lidar[..., 2] > z_threshold]
    below_features = splat_points(below)
    above_features = splat_points(above)
    features = np.stack([above_features, below_features], axis=-1)
    features = np.transpose(features, (2, 0, 1)).astype(np.float32)
    features = np.rot90(features, -1, axes=(1, 2)).copy()
    return features


def main():
    # 1. 读取数据
    bag = rosbag.Bag(BAG_PATH, 'r')
    frames = []
    for topic, msg, t in bag.read_messages(topics=['/ouster/points']):
        pts = read_pointcloud(msg)
        frames.append(pts)
        if len(frames) >= 10:
            break
    bag.close()

    frame = frames[3]  # 第4帧

    print(f"=== 第4帧原始数据 ===")
    print(f"  点数: {frame.shape[0]}")
    print(f"  X(前): [{frame[:, 0].min():.2f}, {frame[:, 0].max():.2f}]")
    print(f"  Y(左): [{frame[:, 1].min():.2f}, {frame[:, 1].max():.2f}]")
    print(f"  Z(上): [{frame[:, 2].min():.2f}, {frame[:, 2].max():.2f}]")
    print(f"  Intensity: [{frame[:, 3].min():.1f}, {frame[:, 3].max():.1f}]")

    # 2. 分析 Z 分布 —— 找到地面在哪里
    z_vals = frame[:, 2]
    z_percentiles = np.percentile(z_vals, [1, 5, 10, 25, 50, 75, 90, 95, 99])
    print(f"\n=== Z 轴分布 (高度, 上为正) ===")
    print(f"  P1={z_percentiles[0]:.2f}  P5={z_percentiles[1]:.2f}  P10={z_percentiles[2]:.2f}")
    print(f"  P25={z_percentiles[3]:.2f}  P50={z_percentiles[4]:.2f}  P75={z_percentiles[5]:.2f}")
    print(f"  P90={z_percentiles[6]:.2f}  P95={z_percentiles[7]:.2f}  P99={z_percentiles[8]:.2f}")

    # 地面大概在 Z 分布的底部（最低的 5-10%）
    ground_z = z_percentiles[1]  # P5, 近地面的点
    print(f"\n  估算地面高度: Z ≈ {ground_z:.2f}m")
    print(f"  建议分层阈值: Z ≈ {ground_z + 0.3:.2f}m (地面以上30cm)")
    print(f"  CARLA默认阈值: Z = -5.5m ← 对你的传感器不适用!")

    # 3. 用不同阈值生成 BEV
    suggested_threshold = ground_z + 0.3

    fig, axes = plt.subplots(2, 3, figsize=(18, 12))

    # (a) Z 分布直方图
    ax = axes[0, 0]
    ax.hist(z_vals, bins=200, color='steelblue', edgecolor='none', alpha=0.8)
    ax.axvline(-5.5, color='red', lw=2, ls='--', label=f'CARLA阈值 -5.5m\n(不适用!)')
    ax.axvline(suggested_threshold, color='green', lw=2, ls='-', label=f'建议阈值 {suggested_threshold:.2f}m')
    ax.set_xlabel('Z (m), 上为正'); ax.set_ylabel('点数')
    ax.set_title('点云 Z 轴（高度）分布 + 分层阈值对比')
    ax.legend(); ax.grid(True, alpha=0.3)

    # (b) 俯视图 XY
    ax = axes[0, 1]
    mask = (np.abs(frame[:, 0]) < 50) & (np.abs(frame[:, 1]) < 50)
    ax.scatter(frame[mask, 1], frame[mask, 0],
               s=0.3, c=frame[mask, 2], cmap='viridis', vmin=-3, vmax=2, alpha=0.6)
    ax.set_xlabel('Y = 左(+) / 右(-)'); ax.set_ylabel('X = 前(+) / 后(-)')
    ax.set_title('原始点云 俯视图')
    ax.axhline(0, color='r', lw=0.5); ax.axvline(0, color='r', lw=0.5)
    ax.add_patch(Rectangle((-16, 0), 32, 32, fill=False, ec='yellow', lw=2, ls='--'))
    ax.set_aspect('equal'); ax.grid(True, alpha=0.3)

    # (c) 侧视图 XZ —— 看 Z=-5.5 在哪
    ax = axes[0, 2]
    ax.scatter(frame[::5, 0], frame[::5, 2], s=0.2, alpha=0.5)
    ax.axhline(-5.5, color='red', lw=2, ls='--', label='CARLA -5.5m')
    ax.axhline(suggested_threshold, color='green', lw=2, ls='-', label=f'建议 {suggested_threshold:.2f}m')
    ax.set_xlabel('X = 前(+)'); ax.set_ylabel('Z = 高(m)')
    ax.set_title('侧视图 XZ: 看分层阈值在哪')
    ax.legend(); ax.grid(True, alpha=0.3)

    # (d) BEV with CARLA threshold (-5.5)
    ax = axes[1, 0]
    bev_xyz = ouster_xyz_to_interfuser_bev_xyz(frame[:, :3])
    bev_carla = lidar_to_histogram_features_custom(bev_xyz, z_threshold=-5.5)
    composite_carla = np.stack([bev_carla[0], bev_carla[1], np.zeros_like(bev_carla[0])], axis=-1)
    ax.imshow(composite_carla, origin='lower')
    ax.set_title('BEV with CARLA阈值=-5.5m (红=障碍物, 绿=地面)')
    ax.set_xlabel('← 左   水平   右 →')
    ax.set_ylabel('← 近   前方   远 →')

    # (e) BEV with suggested threshold
    ax = axes[1, 1]
    bev_suggested = lidar_to_histogram_features_custom(bev_xyz, z_threshold=suggested_threshold)
    composite_sug = np.stack([bev_suggested[0], bev_suggested[1], np.zeros_like(bev_suggested[0])], axis=-1)
    ax.imshow(composite_sug, origin='lower')
    ax.set_title(f'BEV with 建议阈值={suggested_threshold:.2f}m (红=障碍物, 绿=地面)')
    ax.set_xlabel('← 左   水平   右 →')
    ax.set_ylabel('← 近   前方   远 →')

    # (f) 障碍物通道单独看
    ax = axes[1, 2]
    ax.imshow(bev_suggested[0], cmap='hot', origin='lower', vmin=0, vmax=1)
    ax.set_title(f'BEV 障碍物通道 (Z>{suggested_threshold:.2f}m)')
    ax.set_xlabel('← 左   水平   右 →')
    ax.set_ylabel('← 近   前方   远 →')

    for i in range(2):
        for j in range(3):
            pass  # all axes already set

    plt.tight_layout()
    out_path = '/home/xiaoa/桌面/catkin_ws/bev_effect_v2.png'
    plt.savefig(out_path, dpi=150)
    print(f"\n✅ 图片已保存到: {out_path}")

    # 总结
    print(f"\n{'='*60}")
    print(f"关键发现:")
    print(f"{'='*60}")
    print(f"1. CARLA LiDAR 安装在 z=6.9m 高处，Z=-5.5m 用于分离地面/障碍物")
    print(f"2. 你的 Ouster Z 范围 [{frame[:,2].min():.1f}, {frame[:,2].max():.1f}]，")
    print(f"   地面约在 Z≈{ground_z:.1f}m，所以 -5.5m 阈值完全无效（全在'上方'）")
    print(f"3. 建议阈值: Z ≈ {suggested_threshold:.2f}m")
    print(f"4. CARLA点距地面6.9m → 阈值比地面高~1.4m")
    print(f"   你的Ouster → 阈值应比地面高~0.3m")
    print(f"{'='*60}")
    print(f"\n部署时需要修改 data.py 中的硬编码阈值 -5.5 → 你的实际阈值")


if __name__ == "__main__":
    main()
