#!/usr/bin/env python3
"""
InterFuser BEV 转换实验脚本 —— 不修改源文件，所有函数都内联。
可以调整参数，实时看效果。

用法:
  python3 experiment_bev.py          # 默认参数
  python3 experiment_bev.py --help   # 查看可调参数
"""

import rosbag
import numpy as np
import sensor_msgs.point_cloud2 as pc2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import argparse


# ============================================================
# 从 InterFuser data.py 复制的函数（不修改源文件）
# ============================================================

def lidar_to_histogram_features(lidar, z_threshold=-5.5, x_meters_max=16, y_meters_max=32,
                                 pixels_per_meter=8, hist_max_per_pixel=5):
    """
    Convert LiDAR point cloud into 2-bin histogram over grid.
    直接复制自 data.py 并加了可调参数。

    参数:
      lidar: Nx3, 已适配到 InterFuser BEV 坐标 (dim0=左右, dim1=前方负向, dim2=上)
      z_threshold: Z分层阈值，低于此为"地面"，高于为"障碍物"
      x_meters_max: 左右范围 ±16m
      y_meters_max: 前方范围 32m
      pixels_per_meter: 每米像素数 8px/m
      hist_max_per_pixel: 每格最大截断点数
    返回:
      (2, H, W) float32  [通道0=障碍物, 通道1=地面]
      H = y_meters_max * pixels_per_meter = 256
      W = 2 * x_meters_max * pixels_per_meter = 256
    """

    def splat_points(point_cloud):
        if len(point_cloud) == 0:
            h = int(y_meters_max * pixels_per_meter)
            w = int(2 * x_meters_max * pixels_per_meter)
            return np.zeros((w, h), dtype=np.float32)

        xbins = np.linspace(-x_meters_max, x_meters_max, int(2 * x_meters_max) * pixels_per_meter + 1)
        ybins = np.linspace(-y_meters_max, 0, int(y_meters_max) * pixels_per_meter + 1)
        hist = np.histogramdd(point_cloud[..., :2], bins=(xbins, ybins))[0]
        hist[hist > hist_max_per_pixel] = hist_max_per_pixel
        overhead_splat = hist / hist_max_per_pixel
        return overhead_splat.astype(np.float32)

    # 按 Z 高度分层
    below = lidar[lidar[..., 2] <= z_threshold]
    above = lidar[lidar[..., 2] > z_threshold]

    below_features = splat_points(below)
    above_features = splat_points(above)

    # 堆叠为 (H, W, 2) → (2, H, W)
    features = np.stack([above_features, below_features], axis=-1)
    features = np.transpose(features, (2, 0, 1)).astype(np.float32)
    # 旋转对齐（和原版一致）
    features = np.rot90(features, -1, axes=(1, 2)).copy()
    return features


# ============================================================
# 数据读取
# ============================================================

def read_pointcloud(msg):
    """从 PointCloud2 消息提取 XYZI (N x 4)"""
    points = []
    for p in pc2.read_points(msg, field_names=("x", "y", "z", "intensity"), skip_nans=True):
        points.append([p[0], p[1], p[2], p[3]])
    return np.array(points, dtype=np.float32)


def ouster_xyz_to_interfuser_bev_xyz(lidar_xyz):
    """
    Ouster/ROS: X=前, Y=左, Z=上.
    InterFuser BEV 函数: dim0=左右[-x_max,x_max], dim1=前方[-y_max,0].
    """
    bev_xyz = lidar_xyz.copy()
    bev_xyz[:, 0] = lidar_xyz[:, 1]
    bev_xyz[:, 1] = -lidar_xyz[:, 0]
    return bev_xyz


def load_frames(bag_path, max_frames=10):
    bag = rosbag.Bag(bag_path, 'r')
    frames = []
    for topic, msg, t in bag.read_messages(topics=['/ouster/points']):
        frames.append(read_pointcloud(msg))
        if len(frames) >= max_frames:
            break
    bag.close()
    return frames


# ============================================================
# 可视化
# ============================================================

def plot_all(frame, z_threshold, x_max, y_max, ppm, out_path):
    """画 6 张图，全面展示 BEV 转换效果"""

    lidar_xyz_raw = frame[:, :3].copy()
    lidar_xyz = ouster_xyz_to_interfuser_bev_xyz(lidar_xyz_raw)
    H = int(y_max * ppm)  # 256
    W = int(2 * x_max * ppm)  # 256

    # 生成 BEV
    bev = lidar_to_histogram_features(lidar_xyz, z_threshold=z_threshold,
                                       x_meters_max=x_max, y_meters_max=y_max,
                                       pixels_per_meter=ppm)

    # 同时用 CARLA 默认 -5.5 做对比
    bev_carla = lidar_to_histogram_features(lidar_xyz, z_threshold=-5.5,
                                              x_meters_max=x_max, y_meters_max=y_max,
                                              pixels_per_meter=ppm)

    n_above = (lidar_xyz[:, 2] > z_threshold).sum()
    n_below = (lidar_xyz[:, 2] <= z_threshold).sum()

    fig, axes = plt.subplots(2, 3, figsize=(20, 13))
    fig.suptitle(f'InterFuser BEV 转换实验\n'
                 f'z_threshold={z_threshold:.1f}m, 前方{y_max}m, 左右{x_max}m, {ppm}px/m\n'
                 f'障碍物(上方)={n_above}点  地面(下方)={n_below}点',
                 fontsize=12)

    # ============================
    # (a) Z 高度直方图 — 看分层阈值合不合理
    # ============================
    ax = axes[0, 0]
    z_vals = lidar_xyz[:, 2]
    ax.hist(z_vals, bins=200, color='steelblue', edgecolor='none', alpha=0.8)
    # 标注关键线
    z_p5 = np.percentile(z_vals, 5)
    z_p50 = np.percentile(z_vals, 50)
    ax.axvline(-5.5, color='red', lw=2.5, ls='--', label='CARLA: z=-5.5m')
    ax.axvline(z_threshold, color='green', lw=2.5, ls='-', label=f'当前: z={z_threshold:.1f}m')
    ax.axvline(z_p5, color='orange', lw=1, ls=':', label=f'P5={z_p5:.2f}m (近地面)')
    ax.axvline(z_p50, color='gray', lw=1, ls=':', label=f'P50={z_p50:.2f}m (中位)')
    ax.set_xlabel('Z (m) up+'); ax.set_ylabel('Count')
    ax.set_title('(a) Z高度分布 + 分层阈值')
    ax.legend(fontsize=7); ax.grid(True, alpha=0.3)

    # ============================
    # (b) 原始点云俯视图
    # ============================
    ax = axes[0, 1]
    mask = (np.abs(lidar_xyz_raw[:, 0]) < 50) & (np.abs(lidar_xyz_raw[:, 1]) < 50)
    ax.scatter(lidar_xyz_raw[mask, 1], lidar_xyz_raw[mask, 0],
               s=0.3, c=lidar_xyz_raw[mask, 2], cmap='viridis', vmin=-3, vmax=2, alpha=0.5)
    ax.add_patch(Rectangle((-x_max, 0), 2*x_max, y_max, fill=False, ec='yellow', lw=2, ls='--'))
    ax.text(-x_max+1, y_max-2, f'BEV range\n{y_max}m x {2*x_max}m', color='yellow', fontsize=8)
    ax.set_xlabel('Y (m) left+'); ax.set_ylabel('X (m) forward+')
    ax.set_title('(b) 原始点云俯视图 (XY)')
    ax.axhline(0, color='r', lw=0.5); ax.axvline(0, color='r', lw=0.5)
    ax.set_aspect('equal'); ax.grid(True, alpha=0.3)

    # ============================
    # (c) BEV 两通道合成图 (当前阈值)
    # ============================
    ax = axes[0, 2]
    composite = np.stack([bev[0], bev[1], np.zeros_like(bev[0])], axis=-1)
    ax.imshow(composite, origin='lower')
    ax.set_xlabel('grid column (left → right)')
    ax.set_ylabel('grid row (near → far)')
    ax.set_title(f'(c) BEV合成 (红=障碍物, 绿=地面)\n当前阈值={z_threshold:.1f}m')

    # ============================
    # (d) BEV 用 CARLA 阈值 — 看为什么不适用
    # ============================
    ax = axes[1, 0]
    composite_carla = np.stack([bev_carla[0], bev_carla[1], np.zeros_like(bev_carla[0])], axis=-1)
    ax.imshow(composite_carla, origin='lower')
    n_above_c = (lidar_xyz[:, 2] > -5.5).sum()
    n_below_c = (lidar_xyz[:, 2] <= -5.5).sum()
    ax.set_xlabel('grid column (left → right)')
    ax.set_ylabel('grid row (near → far)')
    ax.set_title(f'(d) BEV with CARLA阈值=-5.5m\n上方={n_above_c} 下方={n_below_c} (地面全空)')

    # ============================
    # (e) 障碍物通道（热度图）
    # ============================
    ax = axes[1, 1]
    im = ax.imshow(bev[0], cmap='hot', origin='lower', vmin=0, vmax=1)
    ax.set_xlabel('grid column (left → right)')
    ax.set_ylabel('grid row (near → far)')
    ax.set_title(f'(e) BEV通道0: 障碍物热度\nZ > {z_threshold:.1f}m, darker=emptier, brighter=denser')
    plt.colorbar(im, ax=ax, fraction=0.046, shrink=0.8)

    # ============================
    # (f) 地面通道（热度图）
    # ============================
    ax = axes[1, 2]
    im2 = ax.imshow(bev[1], cmap='Greens', origin='lower', vmin=0, vmax=1)
    ax.set_xlabel('grid column (left → right)')
    ax.set_ylabel('grid row (near → far)')
    ax.set_title(f'(f) BEV通道1: 地面热度\nZ <= {z_threshold:.1f}m, darker=emptier, brighter=denser')
    plt.colorbar(im2, ax=ax, fraction=0.046, shrink=0.8)

    plt.tight_layout()
    plt.savefig(out_path, dpi=150)
    print(f"✅ 图片已保存: {out_path}")

    # 统计
    print(f"\n=== BEV 统计 ===")
    print(f"  通道0 (障碍物): 非零网格 {(bev[0]>0).mean():.2%}, 最大活跃值 {bev[0].max():.3f}")
    print(f"  通道1 (地面):   非零网格 {(bev[1]>0).mean():.2%}, 最大活跃值 {bev[1].max():.3f}")
    print(f"  CARLA阈值通道1: 非零网格 {(bev_carla[1]>0).mean():.2%} (应该接近0)")
    return bev


def main():
    parser = argparse.ArgumentParser(description='InterFuser BEV 实验')
    parser.add_argument('--bag', default='/home/xiaoa/桌面/catkin_ws/mine_map_20260630_191534.bag')
    parser.add_argument('--frame', type=int, default=3, help='用第几帧 (0-index)')
    parser.add_argument('--z_thresh', type=float, default=-0.6, help='Z轴分层阈值 (m)')
    parser.add_argument('--x_max', type=float, default=16, help='左右范围 (m)')
    parser.add_argument('--y_max', type=float, default=32, help='前方范围 (m)')
    parser.add_argument('--ppm', type=int, default=8, help='每米像素数')
    parser.add_argument('--out', default='/home/xiaoa/桌面/catkin_ws/experiment_bev.png')
    args = parser.parse_args()

    print("=" * 60)
    print("InterFuser BEV 转换实验")
    print("=" * 60)
    print(f"Bag: {args.bag}")
    print(f"帧: #{args.frame}")
    print(f"Z阈值: {args.z_thresh}m")
    print(f"BEV范围: 前{args.y_max}m × 左右±{args.x_max}m")
    print(f"分辨率: {args.ppm}px/m")
    print(f"BEV尺寸: {int(args.y_max*args.ppm)}×{int(2*args.x_max*args.ppm)}")

    frames = load_frames(args.bag)
    print(f"\n加载了 {len(frames)} 帧")

    frame = frames[args.frame]
    print(f"第{args.frame}帧: {frame.shape[0]}个点")
    print(f"XYZ range: X[{frame[:,0].min():.1f},{frame[:,0].max():.1f}] "
          f"Y[{frame[:,1].min():.1f},{frame[:,1].max():.1f}] "
          f"Z[{frame[:,2].min():.1f},{frame[:,2].max():.1f}]")

    plot_all(frame, args.z_thresh, args.x_max, args.y_max, args.ppm, args.out)

    print(f"\n用法示例:")
    print(f"  # 换帧")
    print(f"  python3 experiment_bev.py --frame 5")
    print(f"  # 调整Z阈值")
    print(f"  python3 experiment_bev.py --z_thresh -0.3")
    print(f"  # 调整BEV范围")
    print(f"  python3 experiment_bev.py --x_max 20 --y_max 40")
    print(f"  # 组合")
    print(f"  python3 experiment_bev.py --frame 0 --z_thresh -0.5 --ppm 4")


if __name__ == "__main__":
    main()
