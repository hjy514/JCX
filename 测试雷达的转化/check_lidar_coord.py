#!/usr/bin/env python3
"""分析 Ouster LiDAR 点云坐标系"""
import rosbag
import numpy as np
import sensor_msgs.point_cloud2 as pc2
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import struct

BAG_PATH = "/home/xiaoa/桌面/catkin_ws/mine_map_20260630_191534.bag"

def read_pointcloud(msg):
    """从 PointCloud2 消息提取 XYZ 数组 (N x 3)"""
    points = []
    for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
        points.append([p[0], p[1], p[2]])
    return np.array(points, dtype=np.float32)

def main():
    bag = rosbag.Bag(BAG_PATH, 'r')
    count = 0
    frames = []

    for topic, msg, t in bag.read_messages(topics=['/ouster/points']):
        pts = read_pointcloud(msg)
        frames.append(pts)
        count += 1
        if count >= 5:  # 只取前5帧
            break

    bag.close()

    print(f"提取了 {len(frames)} 帧数据")
    for i, pts in enumerate(frames):
        print(f"\n=== 第 {i+1} 帧 ===")
        print(f"  点数: {pts.shape[0]}")
        print(f"  X range: [{pts[:, 0].min():.2f}, {pts[:, 0].max():.2f}]")
        print(f"  Y range: [{pts[:, 1].min():.2f}, {pts[:, 1].max():.2f}]")
        print(f"  Z range: [{pts[:, 2].min():.2f}, {pts[:, 2].max():.2f}]")

    if not frames:
        raise RuntimeError("bag 中没有读到 /ouster/points 点云")

    # 用第1帧做可视化
    pts = frames[0]

    # 降采样以加速绘图
    if len(pts) > 50000:
        idx = np.random.choice(len(pts), 50000, replace=False)
        pts_sample = pts[idx]
    else:
        pts_sample = pts

    fig, axes = plt.subplots(1, 3, figsize=(16, 5))

    # XY 俯视图
    ax = axes[0]
    # 过滤掉太远的点
    mask = (np.abs(pts_sample[:, 0]) < 50) & (np.abs(pts_sample[:, 1]) < 50)
    ax.scatter(pts_sample[mask, 0], pts_sample[mask, 1], s=0.5, c=pts_sample[mask, 2], cmap='viridis', alpha=0.5)
    ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)')
    ax.set_title('Top-down view (XY plane)')
    ax.axhline(0, color='red', linestyle='--', alpha=0.5)
    ax.axvline(0, color='red', linestyle='--', alpha=0.5)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)

    # XZ 侧视图
    ax = axes[1]
    ax.scatter(pts_sample[:, 0], pts_sample[:, 2], s=0.5, alpha=0.5)
    ax.set_xlabel('X (m)'); ax.set_ylabel('Z (m)')
    ax.set_title('Side view (XZ plane)')
    ax.axhline(0, color='red', linestyle='--', alpha=0.5)
    ax.grid(True, alpha=0.3)

    # YZ 前视图
    ax = axes[2]
    ax.scatter(pts_sample[:, 1], pts_sample[:, 2], s=0.5, alpha=0.5)
    ax.set_xlabel('Y (m)'); ax.set_ylabel('Z (m)')
    ax.set_title('Front view (YZ plane)')
    ax.axhline(0, color='red', linestyle='--', alpha=0.5)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('/home/xiaoa/桌面/catkin_ws/lidar_xyz_check.png', dpi=150)
    print("\n图片已保存到: /home/xiaoa/桌面/catkin_ws/lidar_xyz_check.png")

    # 判断主轴方向
    print("\n=== 坐标系推断 ===")
    for i, pts in enumerate(frames):
        front_mask = pts[:, 0] > 2.0
        left_mask = pts[:, 1] > 2.0
        right_mask = pts[:, 1] < -2.0
        print(f"  第{i+1}帧: X>2m(前方) 点数={front_mask.sum()}, "
              f"Y>2m(左侧) 点数={left_mask.sum()}, Y<-2m(右侧) 点数={right_mask.sum()}")

    plt.show()

if __name__ == "__main__":
    main()
