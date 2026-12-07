#!/usr/bin/env python3
"""
从 rosbag 读取 Ouster LiDAR，转换成 InterFuser 的 BEV 直方图，可视化对比。

Ouster 坐标系: X=前, Y=左, Z=上.
InterFuser BEV 函数内部: dim0=左右, dim1=前方负向.
"""

import sys
import rosbag
import numpy as np
import sensor_msgs.point_cloud2 as pc2
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle


# === 直接从 InterFuser data.py 复制，避免安装依赖 ===
def lidar_to_histogram_features(lidar):
    """
    Convert LiDAR point cloud into 2-bin histogram over 256x256 grid.
    输入: Nx3, 已适配到 InterFuser BEV 坐标 (dim0=左右, dim1=前方负向, dim2=上)
    输出: (2, 256, 256) 上方障碍物 + 下方地面
    """
    def splat_points(point_cloud):
        pixels_per_meter = 8
        hist_max_per_pixel = 5
        x_meters_max = 16
        y_meters_max = 32
        xbins = np.linspace(-x_meters_max, x_meters_max, 32 * pixels_per_meter + 1)
        ybins = np.linspace(-y_meters_max, 0, 32 * pixels_per_meter + 1)
        hist = np.histogramdd(point_cloud[..., :2], bins=(xbins, ybins))[0]
        hist[hist > hist_max_per_pixel] = hist_max_per_pixel
        overhead_splat = hist / hist_max_per_pixel
        return overhead_splat

    below = lidar[lidar[..., 2] <= -5.5]
    above = lidar[lidar[..., 2] > -5.5]
    below_features = splat_points(below)
    above_features = splat_points(above)
    features = np.stack([above_features, below_features], axis=-1)
    features = np.transpose(features, (2, 0, 1)).astype(np.float32)
    features = np.rot90(features, -1, axes=(1, 2)).copy()
    return features

BAG_PATH = "/home/xiaoa/桌面/catkin_ws/mine_map_20260630_191534.bag"
FRAME_IDX = 3  # 取第几帧


def read_pointcloud(msg):
    """从 PointCloud2 消息提取 XYZI 数组 (N x 4)"""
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


def main():
    # 1. 从 rosbag 提取一帧
    bag = rosbag.Bag(BAG_PATH, 'r')
    frames = []
    for topic, msg, t in bag.read_messages(topics=['/ouster/points']):
        pts = read_pointcloud(msg)
        frames.append(pts)
    bag.close()

    frame = frames[FRAME_IDX]
    print(f"=== 第 {FRAME_IDX+1} 帧 ===")
    print(f"  原始点数: {frame.shape[0]}")
    print(f"  X range: [{frame[:, 0].min():.2f}, {frame[:, 0].max():.2f}]  (前 → 后)")
    print(f"  Y range: [{frame[:, 1].min():.2f}, {frame[:, 1].max():.2f}]  (左 → 右)")
    print(f"  Z range: [{frame[:, 2].min():.2f}, {frame[:, 2].max():.2f}]  (下 → 上)")

    # 2. 取 XYZ
    lidar_xyz = frame[:, :3].copy()
    bev_xyz = ouster_xyz_to_interfuser_bev_xyz(lidar_xyz)

    # 3. 转 BEV 直方图
    print("\n=== 转换 BEV ===")
    bev = lidar_to_histogram_features(bev_xyz)
    print(f"  BEV shape: {bev.shape}  (2通道 × 256 × 256)")
    print(f"  BEV dtype: {bev.dtype}")
    print(f"  BEV range: [{bev.min():.4f}, {bev.max():.4f}]")
    print(f"  通道0 (上方障碍物) 非零比例: {(bev[0] > 0).mean():.2%}")
    print(f"  通道1 (地面)         非零比例: {(bev[1] > 0).mean():.2%}")
    print(f"  网格含义:")
    print(f"    水平轴(256列): 车辆左右方向  -16m(左) ~ +16m(右), 8px/m")
    print(f"    垂直轴(256行): 车辆前方方向    0m(车头) ~ -32m(前), 8px/m")
    print(f"    通道0: Z > -5.5m 的障碍物点")
    print(f"    通道1: Z <= -5.5m 的地面点")

    # 4. 可视化
    fig, axes = plt.subplots(2, 3, figsize=(18, 12))

    # ---- 俯视图 (XY) ----
    ax = axes[0, 0]
    mask = (np.abs(lidar_xyz[:, 0]) < 50) & (np.abs(lidar_xyz[:, 1]) < 50)
    ax.scatter(lidar_xyz[mask, 1], lidar_xyz[mask, 0],
               s=0.3, c=lidar_xyz[mask, 2], cmap='viridis', alpha=0.6)
    ax.set_xlabel('Y = 左(+) / 右(-)'); ax.set_ylabel('X = 前(+) / 后(-)')
    ax.set_title('原始点云 俯视图 (X向前, Y向左)')
    ax.axhline(0, color='red', lw=0.5); ax.axvline(0, color='red', lw=0.5)
    ax.set_aspect('equal'); ax.grid(True, alpha=0.3)

    # 画 BEV 裁剪范围
    ax.add_patch(Rectangle((-16, 0), 32, 32, fill=False, edgecolor='yellow', lw=2, ls='--'))
    ax.text(-15, 31, 'BEV范围\n32m×32m', color='yellow', fontsize=8)

    # ---- BEV 通道0 (上方障碍物) ----
    ax = axes[0, 1]
    im0 = ax.imshow(bev[0], cmap='hot', origin='lower', vmin=0, vmax=1)
    ax.set_title('BEV 通道0: 障碍物 (Z > -5.5m)')
    ax.set_xlabel('水平像素 (左右)'); ax.set_ylabel('垂直像素 (前后)')
    plt.colorbar(im0, ax=ax, fraction=0.046)

    # ---- BEV 通道1 (地面) ----
    ax = axes[0, 2]
    im1 = ax.imshow(bev[1], cmap='Greens', origin='lower', vmin=0, vmax=1)
    ax.set_title('BEV 通道1: 地面 (Z <= -5.5m)')
    ax.set_xlabel('水平像素 (左右)'); ax.set_ylabel('垂直像素 (前后)')
    plt.colorbar(im1, ax=ax, fraction=0.046)

    # ---- BEV 合成 (2通道 RGB) ----
    ax = axes[1, 0]
    composite = np.stack([bev[0], bev[1], np.zeros_like(bev[0])], axis=-1)
    ax.imshow(composite, origin='lower')
    ax.set_title('BEV 合成: 红=障碍物, 绿=地面')
    ax.set_xlabel('水平像素 (左右)'); ax.set_ylabel('垂直像素 (前后)')

    # ---- 侧视图 XZ ----
    ax = axes[1, 1]
    mask_z = np.abs(lidar_xyz[:, 2]) < 10
    ax.scatter(lidar_xyz[mask_z, 0], lidar_xyz[mask_z, 2],
               s=0.3, alpha=0.5)
    ax.axhline(-5.5, color='red', ls='--', lw=1, label='Z=-5.5m 分层线')
    ax.set_xlabel('X = 前(+) / 后(-)'); ax.set_ylabel('Z = 高')
    ax.set_title('侧视图 (XZ): 前-后 vs 高度')
    ax.legend(); ax.grid(True, alpha=0.3)

    # ---- 裁剪后 BEV 范围内的点 ----
    ax = axes[1, 2]
    in_range = (bev_xyz[:, 0] > -16) & (bev_xyz[:, 0] < 16) & \
               (bev_xyz[:, 1] > -32) & (bev_xyz[:, 1] < 0)
    pts_cropped = lidar_xyz[in_range]
    above = pts_cropped[pts_cropped[:, 2] > -5.5]
    below = pts_cropped[pts_cropped[:, 2] <= -5.5]
    ax.scatter(pts_cropped[::10, 1], pts_cropped[::10, 0],
               s=0.2, c='gray', alpha=0.3, label='全部裁剪点')
    ax.scatter(above[::10, 1], above[::10, 0],
               s=0.3, c='red', alpha=0.5, label=f'上方障碍物 (N={len(above)})')
    ax.scatter(below[::10, 1], below[::10, 0],
               s=0.3, c='green', alpha=0.5, label=f'下方地面 (N={len(below)})')
    ax.set_xlim(-16, 16); ax.set_ylim(0, 32)
    ax.set_xlabel('Y = 左/右'); ax.set_ylabel('X = 前')
    ax.set_title('BEV范围内点云 (X-Y视图)')
    ax.legend(fontsize=7); ax.set_aspect('equal'); ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('/home/xiaoa/桌面/catkin_ws/bev_effect.png', dpi=150)
    print("\n✅ 图片已保存到: /home/xiaoa/桌面/catkin_ws/bev_effect.png")
    plt.show()


if __name__ == "__main__":
    main()
