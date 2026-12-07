#!/usr/bin/env python3
"""
Visualize one CARLA LiDAR .npy frame with the same BEV pipeline as InterFuser.

Expected input: Nx3 or Nx4 numpy array from CARLA sensor.lidar.ray_cast.
CARLA/InterFuser LiDAR convention used here:
  dim0 = lateral left/right for BEV bins
  dim1 = forward negative direction for BEV bins
  dim2 = height
"""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Rectangle
import numpy as np


def lidar_to_histogram_features(lidar, z_threshold=-3, x_meters_max=16,
                                y_meters_max=32, pixels_per_meter=8,
                                hist_max_per_pixel=5):
    """Convert adapted LiDAR XYZ points into 2-channel BEV histogram."""

    def splat_points(point_cloud):
        h = int(y_meters_max * pixels_per_meter)
        w = int(2 * x_meters_max * pixels_per_meter)
        if len(point_cloud) == 0:
            return np.zeros((w, h), dtype=np.float32)

        xbins = np.linspace(-x_meters_max, x_meters_max,
                            int(2 * x_meters_max) * pixels_per_meter + 1)
        ybins = np.linspace(-y_meters_max, 0,
                            int(y_meters_max) * pixels_per_meter + 1)
        hist = np.histogramdd(point_cloud[..., :2], bins=(xbins, ybins))[0]
        hist[hist > hist_max_per_pixel] = hist_max_per_pixel
        return (hist / hist_max_per_pixel).astype(np.float32)

    below = lidar[lidar[..., 2] <= z_threshold]
    above = lidar[lidar[..., 2] > z_threshold]

    below_features = splat_points(below)
    above_features = splat_points(above)
    features = np.stack([above_features, below_features], axis=-1)
    features = np.transpose(features, (2, 0, 1)).astype(np.float32)
    return np.rot90(features, -1, axes=(1, 2)).copy()


def model_bev_to_human_view(bev):
    """
    Convert model-oriented BEV to display coordinates:
      columns: left -> right
      rows: near -> front/far with origin='lower'
    """
    pre_rot = np.rot90(bev, 1, axes=(1, 2))
    return np.transpose(pre_rot[:, :, ::-1], (0, 2, 1))


def load_lidar_npy(path):
    arr = np.load(path, allow_pickle=True)
    if isinstance(arr, np.lib.npyio.NpzFile):
        keys = list(arr.keys())
        if not keys:
            raise ValueError(f"{path} is an empty npz file")
        arr = arr[keys[0]]

    arr = np.asarray(arr)
    if arr.dtype == object:
        candidates = []
        for item in arr.flat:
            item_arr = np.asarray(item)
            if item_arr.ndim >= 2 and item_arr.shape[-1] >= 3:
                candidates.append(item_arr.reshape(-1, item_arr.shape[-1]))
        if not candidates:
            raise ValueError(f"No Nx3/Nx4 point cloud found inside object array {path}")
        arr = max(candidates, key=lambda x: x.shape[0])

    if arr.ndim == 1:
        if arr.size % 4 == 0:
            arr = arr.reshape(-1, 4)
        elif arr.size % 3 == 0:
            arr = arr.reshape(-1, 3)
        else:
            raise ValueError(f"Cannot reshape 1D array with size {arr.size} into Nx3/Nx4")
    elif arr.ndim > 2:
        arr = arr.reshape(-1, arr.shape[-1])

    if arr.shape[1] < 3:
        raise ValueError(f"Expected at least 3 columns for XYZ, got shape {arr.shape}")

    arr = arr[:, :4] if arr.shape[1] >= 4 else arr[:, :3]
    arr = arr.astype(np.float32, copy=False)
    arr = arr[np.isfinite(arr[:, :3]).all(axis=1)]
    return arr


def carla_xyz_to_bev_xyz(lidar_xyz, coord_mode):
    """Convert raw CARLA npy coordinates to the BEV coordinates used by histogram bins."""
    if coord_mode == "interfuser":
        return lidar_xyz.copy()
    if coord_mode == "x_forward":
        bev_xyz = lidar_xyz.copy()
        bev_xyz[:, 0] = lidar_xyz[:, 1]
        bev_xyz[:, 1] = -lidar_xyz[:, 0]
        return bev_xyz
    if coord_mode == "carla_yaw_minus_90":
        # CARLA sensor yaw=-90 deg: raw Y is vehicle-forward, raw X is vehicle-left.
        # For human-readable BEV, use negative lateral for left and positive for right.
        bev_xyz = lidar_xyz.copy()
        bev_xyz[:, 0] = -lidar_xyz[:, 0]
        bev_xyz[:, 1] = -lidar_xyz[:, 1]
        return bev_xyz
    raise ValueError(f"Unknown coord_mode: {coord_mode}")


def plot_all(frame, z_threshold, compare_z_threshold, x_max, y_max, ppm, out_path, coord_mode):
    lidar_xyz_raw = frame[:, :3].copy()
    lidar_xyz = carla_xyz_to_bev_xyz(lidar_xyz_raw, coord_mode)
    bev = lidar_to_histogram_features(lidar_xyz, z_threshold=z_threshold,
                                       x_meters_max=x_max, y_meters_max=y_max,
                                       pixels_per_meter=ppm)
    bev_compare = lidar_to_histogram_features(lidar_xyz, z_threshold=compare_z_threshold,
                                               x_meters_max=x_max, y_meters_max=y_max,
                                               pixels_per_meter=ppm)
    bev_display = model_bev_to_human_view(bev)
    bev_compare_display = model_bev_to_human_view(bev_compare)

    z_vals = lidar_xyz[:, 2]
    n_above = (z_vals > z_threshold).sum()
    n_below = (z_vals <= z_threshold).sum()

    fig, axes = plt.subplots(2, 3, figsize=(20, 13))
    fig.suptitle(
        f"CARLA LiDAR BEV visualization\n"
        f"coord_mode={coord_mode}, z_threshold={z_threshold:.2f}m, "
        f"front={y_max}m, left/right={x_max}m, {ppm}px/m\n"
        f"above={n_above} points  below={n_below} points",
        fontsize=12,
    )

    ax = axes[0, 0]
    percentiles = np.percentile(z_vals, [1, 5, 50, 95, 99])
    ax.hist(z_vals, bins=200, color="steelblue", edgecolor="none", alpha=0.8)
    ax.axvline(z_threshold, color="green", lw=2.5, label=f"current {z_threshold:.2f}m")
    ax.axvline(compare_z_threshold, color="red", lw=2, ls="--",
               label=f"compare {compare_z_threshold:.2f}m")
    ax.axvline(percentiles[1], color="orange", lw=1, ls=":", label=f"P5={percentiles[1]:.2f}m")
    ax.axvline(percentiles[2], color="gray", lw=1, ls=":", label=f"P50={percentiles[2]:.2f}m")
    ax.set_xlabel("Z (m)")
    ax.set_ylabel("Count")
    ax.set_title("(a) Z distribution")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[0, 1]
    if coord_mode == "carla_yaw_minus_90":
        lateral = -lidar_xyz_raw[:, 0]
        forward = lidar_xyz_raw[:, 1]
        mask = (np.abs(lateral) < 50) & (np.abs(forward) < 50)
        ax.scatter(lateral[mask], forward[mask], s=0.3, c=lidar_xyz_raw[mask, 2],
                   cmap="viridis", vmin=-8, vmax=2, alpha=0.5)
        ax.add_patch(Rectangle((-x_max, 0), 2 * x_max, y_max,
                               fill=False, ec="yellow", lw=2, ls="--"))
        ax.text(-x_max + 1, y_max - 2, f"BEV range\n{y_max}m x {2*x_max}m",
                color="yellow", fontsize=8)
        ax.set_xlabel("vehicle lateral (left negative, right positive)")
        ax.set_ylabel("vehicle forward from raw Y (m)")
        ax.set_title("(b) Raw CARLA LiDAR top-down, yaw=-90 corrected")
    elif coord_mode == "x_forward":
        lateral = lidar_xyz_raw[:, 1]
        forward = lidar_xyz_raw[:, 0]
        mask = (np.abs(lateral) < 50) & (np.abs(forward) < 50)
        ax.scatter(lateral[mask], forward[mask], s=0.3, c=lidar_xyz_raw[mask, 2],
                   cmap="viridis", vmin=-8, vmax=2, alpha=0.5)
        ax.add_patch(Rectangle((-x_max, 0), 2 * x_max, y_max,
                               fill=False, ec="yellow", lw=2, ls="--"))
        ax.text(-x_max + 1, y_max - 2, f"BEV range\n{y_max}m x {2*x_max}m",
                color="yellow", fontsize=8)
        ax.set_xlabel("raw Y lateral (left negative, right positive)")
        ax.set_ylabel("raw X forward (m)")
        ax.set_title("(b) Raw CARLA LiDAR top-down, X=forward")
    else:
        lateral = lidar_xyz[:, 0]
        forward_negative = lidar_xyz[:, 1]
        mask = (np.abs(lateral) < 50) & (np.abs(forward_negative) < 50)
        ax.scatter(lateral[mask], forward_negative[mask], s=0.3, c=lidar_xyz[mask, 2],
               cmap="viridis", vmin=-8, vmax=2, alpha=0.5)
        ax.add_patch(Rectangle((-x_max, -y_max), 2 * x_max, y_max,
                               fill=False, ec="yellow", lw=2, ls="--"))
        ax.text(-x_max + 1, -2, f"BEV range\n{y_max}m x {2*x_max}m",
                color="yellow", fontsize=8)
        ax.set_xlabel("lateral x (m)")
        ax.set_ylabel("CARLA/BEV y (front is negative)")
        ax.set_title("(b) Raw CARLA LiDAR top-down in BEV coords")
    ax.axhline(0, color="r", lw=0.5)
    ax.axvline(0, color="r", lw=0.5)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)

    ax = axes[0, 2]
    composite = np.stack([bev_display[0], bev_display[1], np.zeros_like(bev_display[0])], axis=-1)
    ax.imshow(composite, origin="lower")
    ax.set_xlabel("left <- lateral -> right")
    ax.set_ylabel("near -> front/far")
    ax.set_title(f"(c) BEV composite, human view\nred=above, green=below, z={z_threshold:.2f}m")

    ax = axes[1, 0]
    composite_compare = np.stack(
        [bev_compare_display[0], bev_compare_display[1], np.zeros_like(bev_compare_display[0])], axis=-1)
    n_above_cmp = (z_vals > compare_z_threshold).sum()
    n_below_cmp = (z_vals <= compare_z_threshold).sum()
    ax.imshow(composite_compare, origin="lower")
    ax.set_xlabel("left <- lateral -> right")
    ax.set_ylabel("near -> front/far")
    ax.set_title(
        f"(d) BEV with compare threshold={compare_z_threshold:.2f}m\n"
        f"above={n_above_cmp} below={n_below_cmp}"
    )

    ax = axes[1, 1]
    im = ax.imshow(bev_display[0], cmap="hot", origin="lower", vmin=0, vmax=1)
    ax.set_xlabel("left <- lateral -> right")
    ax.set_ylabel("near -> front/far")
    ax.set_title(f"(e) Channel 0: above/obstacles, human view\nZ > {z_threshold:.2f}m")
    plt.colorbar(im, ax=ax, fraction=0.046, shrink=0.8)

    ground_cmap = LinearSegmentedColormap.from_list("black_green", ["black", "lime"])
    ax = axes[1, 2]
    im2 = ax.imshow(bev_display[1], cmap=ground_cmap, origin="lower", vmin=0, vmax=0.4)
    ax.set_xlabel("left <- lateral -> right")
    ax.set_ylabel("near -> front/far")
    ax.set_title(f"(f) Channel 1: below/ground, enhanced view\nZ <= {z_threshold:.2f}m")
    plt.colorbar(im2, ax=ax, fraction=0.046, shrink=0.8)

    plt.tight_layout()
    plt.savefig(out_path, dpi=150)

    print(f"Saved image: {out_path}")
    print("\n=== Input ===")
    print(f"shape: {frame.shape}")
    print(f"raw XYZ range: X[{lidar_xyz_raw[:,0].min():.2f},{lidar_xyz_raw[:,0].max():.2f}] "
          f"Y[{lidar_xyz_raw[:,1].min():.2f},{lidar_xyz_raw[:,1].max():.2f}] "
          f"Z[{lidar_xyz_raw[:,2].min():.2f},{lidar_xyz_raw[:,2].max():.2f}]")
    print(f"BEV XYZ range: X[{lidar_xyz[:,0].min():.2f},{lidar_xyz[:,0].max():.2f}] "
          f"Y[{lidar_xyz[:,1].min():.2f},{lidar_xyz[:,1].max():.2f}] "
          f"Z[{lidar_xyz[:,2].min():.2f},{lidar_xyz[:,2].max():.2f}]")
    print(f"Z percentiles P1/P5/P50/P95/P99: "
          f"{percentiles[0]:.2f}, {percentiles[1]:.2f}, {percentiles[2]:.2f}, "
          f"{percentiles[3]:.2f}, {percentiles[4]:.2f}")
    print("\n=== BEV ===")
    print(f"shape: {bev.shape}")
    print(f"channel 0 nonzero: {(bev[0] > 0).mean():.2%}, max: {bev[0].max():.3f}")
    print(f"channel 1 nonzero: {(bev[1] > 0).mean():.2%}, max: {bev[1].max():.3f}")


def main():
    parser = argparse.ArgumentParser(description="Visualize one CARLA LiDAR .npy frame as BEV")
    parser.add_argument("npy", help="Path to CARLA LiDAR .npy/.npz file")
    parser.add_argument("--z_thresh", type=float, default=-5.5,
                        help="Z split threshold for current BEV")
    parser.add_argument("--compare_z_thresh", type=float, default=-0.6,
                        help="Second threshold used in subplot (d)")
    parser.add_argument("--x_max", type=float, default=16, help="left/right range in meters")
    parser.add_argument("--y_max", type=float, default=32, help="front range in meters")
    parser.add_argument("--ppm", type=int, default=8, help="pixels per meter")
    parser.add_argument("--coord_mode", choices=["carla_yaw_minus_90", "x_forward", "interfuser"],
                        default="carla_yaw_minus_90",
                        help="carla_yaw_minus_90: CARLA sensor yaw=-90; x_forward: raw X is vehicle front; interfuser: npy already uses BEV coords")
    parser.add_argument("--out", default="carla_bev_experiment.png", help="output image path")
    args = parser.parse_args()

    frame = load_lidar_npy(Path(args.npy))
    plot_all(frame, args.z_thresh, args.compare_z_thresh,
             args.x_max, args.y_max, args.ppm, args.out, args.coord_mode)


if __name__ == "__main__":
    main()
