#!/usr/bin/env python3
"""Export Ouster PointCloud2 frames from a rosbag into clean Nx4 .npy files."""

import argparse
import csv
from pathlib import Path

import numpy as np
import rosbag
import sensor_msgs.point_cloud2 as pc2


def read_xyzi(msg):
    points = []
    for p in pc2.read_points(msg, field_names=("x", "y", "z", "intensity"), skip_nans=True):
        points.append((p[0], p[1], p[2], p[3]))
    return np.asarray(points, dtype=np.float32)


def main():
    parser = argparse.ArgumentParser(description="Export /ouster/points from rosbag to Nx4 float32 npy frames")
    parser.add_argument("--bag", default="mine_map_20260630_191534.bag", help="input rosbag path")
    parser.add_argument("--topic", default="/ouster/points", help="PointCloud2 topic")
    parser.add_argument("--out", default="mine_lidar_dataset", help="output dataset directory")
    parser.add_argument("--max_frames", type=int, default=0, help="0 means export all frames")
    parser.add_argument("--stride", type=int, default=1, help="export every Nth lidar frame")
    args = parser.parse_args()

    out_dir = Path(args.out)
    lidar_dir = out_dir / "lidar"
    lidar_dir.mkdir(parents=True, exist_ok=True)

    rows = []
    exported = 0
    seen = 0

    with rosbag.Bag(args.bag, "r") as bag:
        for _, msg, bag_time in bag.read_messages(topics=[args.topic]):
            if seen % args.stride != 0:
                seen += 1
                continue

            points = read_xyzi(msg)
            filename = f"{exported:06d}.npy"
            np.save(lidar_dir / filename, points)

            stamp = msg.header.stamp.to_sec()
            rows.append({
                "index": exported,
                "lidar_file": f"lidar/{filename}",
                "lidar_stamp": f"{stamp:.9f}",
                "bag_time": f"{bag_time.to_sec():.9f}",
                "frame_id": msg.header.frame_id,
                "num_points": int(points.shape[0]),
            })

            exported += 1
            seen += 1
            if args.max_frames > 0 and exported >= args.max_frames:
                break

    with open(out_dir / "metadata.csv", "w", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=["index", "lidar_file", "lidar_stamp", "bag_time", "frame_id", "num_points"],
        )
        writer.writeheader()
        writer.writerows(rows)

    with open(out_dir / "meta.yaml", "w") as f:
        f.write(
            "dataset_type: mine_ouster_lidar\n"
            f"source_bag: {args.bag}\n"
            f"lidar_topic: {args.topic}\n"
            "point_format: [x, y, z, intensity]\n"
            "point_dtype: float32\n"
            "coordinate: X=front, Y=left, Z=up\n"
            "bev_x: Y\n"
            "bev_y: -X\n"
            "default_z_threshold: -0.6\n"
            "x_max_left_right_m: 16\n"
            "y_max_front_m: 32\n"
            "pixels_per_meter: 8\n"
            f"num_frames: {exported}\n"
            f"stride: {args.stride}\n"
        )

    print(f"Exported {exported} lidar frames to {out_dir}")
    print(f"Example frame shape: {np.load(lidar_dir / rows[0]['lidar_file'].split('/')[-1]).shape if rows else 'none'}")
    print(f"Metadata: {out_dir / 'metadata.csv'}")
    print(f"Dataset info: {out_dir / 'meta.yaml'}")


if __name__ == "__main__":
    main()
