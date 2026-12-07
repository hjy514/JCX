#!/usr/bin/env python3
"""对比有/无 IMU 的定位轨迹"""

import rosbag
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

def extract_pose(bag_path, topic="/odom"):
    timestamps = []
    positions = []
    quaternions = []

    with rosbag.Bag(bag_path, 'r') as bag:
        for topic, msg, t in bag.read_messages(topics=[topic]):
            timestamps.append(msg.header.stamp.to_sec())
            positions.append([msg.pose.pose.position.x,
                              msg.pose.pose.position.y,
                              msg.pose.pose.position.z])
            quaternions.append([msg.pose.pose.orientation.x,
                                msg.pose.pose.orientation.y,
                                msg.pose.pose.orientation.z,
                                msg.pose.pose.orientation.w])

    return np.array(timestamps), np.array(positions), np.array(quaternions)

def quat_to_yaw(quats):
    """四元数转 yaw 角"""
    x, y, z, w = quats[:, 0], quats[:, 1], quats[:, 2], quats[:, 3]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))

def main():
    import sys

    no_imu_bag = sys.argv[1] if len(sys.argv) > 1 else "/home/xiaoa/no_imu_result.bag"
    imu_bag    = sys.argv[2] if len(sys.argv) > 2 else "/home/xiaoa/imu_result.bag"

    print(f"Loading: {no_imu_bag}")
    t_no, pos_no, quat_no = extract_pose(no_imu_bag)
    print(f"Loading: {imu_bag}")
    t_imu, pos_imu, quat_imu = extract_pose(imu_bag)

    yaw_no = quat_to_yaw(quat_no)
    yaw_imu = quat_to_yaw(quat_imu)

    # 时间对齐：用各自起始时间归零
    t0_no = t_no[0] if len(t_no) > 0 else 0
    t0_imu = t_imu[0] if len(t_imu) > 0 else 0

    # ---- 画图 ----
    fig, axes = plt.subplots(2, 3, figsize=(16, 10))

    # (a) XY 轨迹对比
    ax = axes[0, 0]
    ax.plot(pos_no[:, 0], pos_no[:, 1], 'r-', linewidth=1.0, label='No IMU')
    ax.plot(pos_imu[:, 0], pos_imu[:, 1], 'b-', linewidth=1.0, label='With IMU')
    ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)')
    ax.set_title('Trajectory XY'); ax.legend(); ax.axis('equal'); ax.grid(True)

    # (b) 各轴位置随时间
    for i, label in enumerate(['X', 'Y', 'Z']):
        ax = axes[1, i]
        ax.plot(t_no - t0_no, pos_no[:, i], 'r-', linewidth=0.8, label='No IMU')
        ax.plot(t_imu - t0_imu, pos_imu[:, i], 'b-', linewidth=0.8, alpha=0.7, label='With IMU')
        ax.set_xlabel('Time (s)'); ax.set_ylabel(f'{label} (m)')
        ax.set_title(f'Position {label}'); ax.legend(); ax.grid(True)

    # (c) Yaw 角随时间
    ax = axes[0, 1]
    ax.plot(t_no - t0_no, np.rad2deg(yaw_no), 'r-', linewidth=0.8, label='No IMU')
    ax.plot(t_imu - t0_imu, np.rad2deg(yaw_imu), 'b-', linewidth=0.8, alpha=0.7, label='With IMU')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Yaw (deg)')
    ax.set_title('Yaw Angle'); ax.legend(); ax.grid(True)

    # (d) 速度（位置差分）
    dt_no = np.diff(t_no); dt_no = np.clip(dt_no, 1e-6, None)
    dt_imu = np.diff(t_imu); dt_imu = np.clip(dt_imu, 1e-6, None)
    vel_no = np.linalg.norm(np.diff(pos_no, axis=0) / dt_no[:, None], axis=1)
    vel_imu = np.linalg.norm(np.diff(pos_imu, axis=0) / dt_imu[:, None], axis=1)
    ax = axes[0, 2]
    ax.plot(t_no[1:] - t0_no, vel_no, 'r-', linewidth=0.8, label='No IMU')
    ax.plot(t_imu[1:] - t0_imu, vel_imu, 'b-', linewidth=0.8, alpha=0.7, label='With IMU')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Speed (m/s)')
    ax.set_title('Linear Speed'); ax.legend(); ax.grid(True)

    # (e) 角速度（yaw 差分）
    dyaw_no = np.diff(np.unwrap(yaw_no)) / dt_no
    dyaw_imu = np.diff(np.unwrap(yaw_imu)) / dt_imu
    ax = axes[1, 2]
    ax.plot(t_no[1:] - t0_no, np.rad2deg(dyaw_no), 'r-', linewidth=0.8, label='No IMU')
    ax.plot(t_imu[1:] - t0_imu, np.rad2deg(dyaw_imu), 'b-', linewidth=0.8, alpha=0.7, label='With IMU')
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Angular Speed (deg/s)')
    ax.set_title('Angular Speed (yaw)'); ax.legend(); ax.grid(True)

    # 统计指标
    print("\n" + "="*60)
    print(f"{'Metric':<35} {'No IMU':>10} {'With IMU':>10}")
    print("="*60)

    # 位置跳跃（相邻帧位移的标准差，衡量 smoothness）
    jump_no = np.std(vel_no)
    jump_imu = np.std(vel_imu)
    print(f"{'Speed std (m/s, lower=smoother)':<35} {jump_no:10.4f} {jump_imu:10.4f}")

    # 角速度跳跃
    angular_jump_no = np.std(np.rad2deg(dyaw_no))
    angular_jump_imu = np.std(np.rad2deg(dyaw_imu))
    print(f"{'Angular speed std (deg/s)':<35} {angular_jump_no:10.4f} {angular_jump_imu:10.4f}")

    # 总轨迹长度
    length_no = np.sum(np.linalg.norm(np.diff(pos_no, axis=0), axis=1))
    length_imu = np.sum(np.linalg.norm(np.diff(pos_imu, axis=0), axis=1))
    print(f"{'Trajectory length (m)':<35} {length_no:10.2f} {length_imu:10.2f}")

    # 总 yaw 变化量
    total_yaw_no = np.abs(np.unwrap(yaw_no)[-1] - np.unwrap(yaw_no)[0]) if len(yaw_no) > 1 else 0
    total_yaw_imu = np.abs(np.unwrap(yaw_imu)[-1] - np.unwrap(yaw_imu)[0]) if len(yaw_imu) > 1 else 0
    print(f"{'Total yaw change (rad)':<35} {total_yaw_no:10.4f} {total_yaw_imu:10.4f}")

    # 首尾位移
    drift_no = np.linalg.norm(pos_no[-1] - pos_no[0]) if len(pos_no) > 0 else 0
    drift_imu = np.linalg.norm(pos_imu[-1] - pos_imu[0]) if len(pos_imu) > 0 else 0
    print(f"{'Start-end distance (m)':<35} {drift_no:10.4f} {drift_imu:10.4f}")

    print("="*60)
    print("\n结论：")
    print("  - Speed std 更小 → 轨迹更平滑（IMU 预测减少了帧间跳变）")
    print("  - Angular speed std 更小 → 角度估计更稳定")
    print("  - 对比 XY 图，看哪条线更贴近建图时的真实路径")

    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    main()
