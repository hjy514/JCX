#!/usr/bin/env python3
import argparse
import struct
from pathlib import Path

import numpy as np


def read_binary_pcd(path):
    header = []
    with open(path, "rb") as f:
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError("PCD header ended before DATA line")
            text = line.decode("ascii", errors="ignore").strip()
            header.append(text)
            if text.startswith("DATA"):
                if text != "DATA binary":
                    raise RuntimeError("Only DATA binary PCD is supported")
                break
        payload = f.read()

    fields = next(x for x in header if x.startswith("FIELDS")).split()[1:]
    sizes = [int(x) for x in next(x for x in header if x.startswith("SIZE")).split()[1:]]
    types = next(x for x in header if x.startswith("TYPE")).split()[1:]
    counts = [int(x) for x in next(x for x in header if x.startswith("COUNT")).split()[1:]]
    points = int(next(x for x in header if x.startswith("POINTS")).split()[1])

    if any(size != 4 for size in sizes) or any(t != "F" for t in types) or any(c != 1 for c in counts):
        raise RuntimeError("Only float32 fields with COUNT 1 are supported")

    data = np.frombuffer(payload, dtype="<f4").reshape(points, len(fields)).copy()
    return header, fields, data


def rename_pcd_field(input_path, output_path, old_name, new_name):
    with open(input_path, "rb") as f:
        header_lines = []
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError("PCD header ended before DATA line")
            header_lines.append(line)
            if line.startswith(b"DATA"):
                break
        payload = f.read()

    fields_line_index = None
    for i, line in enumerate(header_lines):
        if line.startswith(b"FIELDS"):
            fields_line_index = i
            break
    if fields_line_index is None:
        raise RuntimeError("PCD FIELDS line was not found")

    fields = header_lines[fields_line_index].decode("ascii").strip().split()
    renamed = [new_name if name == old_name else name for name in fields[1:]]
    if renamed == fields[1:]:
        print(f"warning: field '{old_name}' was not found; writing unchanged header")
    header_lines[fields_line_index] = ("FIELDS " + " ".join(renamed) + "\n").encode("ascii")

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "wb") as f:
        f.writelines(header_lines)
        f.write(payload)


def write_binary_pcd(path, fields, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "# .PCD v0.7 - Point Cloud Data file format",
        "VERSION 0.7",
        "FIELDS " + " ".join(fields),
        "SIZE " + " ".join(["4"] * len(fields)),
        "TYPE " + " ".join(["F"] * len(fields)),
        "COUNT " + " ".join(["1"] * len(fields)),
        f"WIDTH {len(data)}",
        "HEIGHT 1",
        "VIEWPOINT 0 0 0 1 0 0 0",
        f"POINTS {len(data)}",
        "DATA binary",
    ]
    with open(path, "wb") as f:
        f.write(("\n".join(header) + "\n").encode("ascii"))
        f.write(np.asarray(data, dtype="<f4").tobytes())


def write_ascii_ply(path, fields, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    xyz_fields = ["x", "y", "z"]
    intensity_field = "intensity" if "intensity" in fields else None
    output_fields = xyz_fields + ([intensity_field] if intensity_field else [])
    output_idx = [fields.index(name) for name in output_fields]

    with open(path, "w", encoding="ascii") as f:
        f.write("ply\n")
        f.write("format ascii 1.0\n")
        f.write(f"element vertex {len(data)}\n")
        f.write("property float x\n")
        f.write("property float y\n")
        f.write("property float z\n")
        if intensity_field:
            f.write("property float intensity\n")
        f.write("end_header\n")
        for row in data[:, output_idx]:
            f.write(" ".join(f"{float(value):.6f}" for value in row) + "\n")


def write_cloud(path, fields, data):
    suffix = Path(path).suffix.lower()
    if suffix == ".ply":
        write_ascii_ply(path, fields, data)
    else:
        write_binary_pcd(path, fields, data)


def voxel_downsample(points, xyz_idx, leaf):
    if leaf <= 0:
        return points

    xyz = points[:, xyz_idx]
    keys = np.floor(xyz / leaf).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)

    sums = np.zeros((inverse.max() + 1, points.shape[1]), dtype=np.float64)
    counts = np.bincount(inverse)
    np.add.at(sums, inverse, points)
    return (sums / counts[:, None]).astype(np.float32)


def remove_sparse_voxels(points, xyz_idx, leaf, min_neighbors):
    if leaf <= 0 or min_neighbors <= 0 or len(points) == 0:
        return points

    keys = np.floor(points[:, xyz_idx] / leaf).astype(np.int64)
    occupied = {tuple(k) for k in keys}

    keep = np.zeros(len(points), dtype=bool)
    offsets = np.array(
        [(dx, dy, dz) for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)],
        dtype=np.int64,
    )

    for i, key in enumerate(keys):
        neighbors = 0
        for off in offsets:
            if tuple(key + off) in occupied:
                neighbors += 1
        keep[i] = neighbors >= min_neighbors

    return points[keep]


def filter_by_trajectory_distance(points, xyz_idx, trajectory_points, trajectory_xyz_idx, max_distance):
    if max_distance <= 0 or len(points) == 0 or len(trajectory_points) == 0:
        return points

    cell_size = max_distance
    max_dist_sq = max_distance * max_distance
    traj_xy = trajectory_points[:, trajectory_xyz_idx[:2]]
    traj_keys = np.floor(traj_xy / cell_size).astype(np.int64)

    grid = {}
    for i, key in enumerate(traj_keys):
        grid.setdefault((int(key[0]), int(key[1])), []).append(traj_xy[i])

    offsets = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)]
    keep = np.zeros(len(points), dtype=bool)
    point_xy = points[:, xyz_idx[:2]]
    point_keys = np.floor(point_xy / cell_size).astype(np.int64)

    for i, key in enumerate(point_keys):
        candidates = []
        for dx, dy in offsets:
            candidates.extend(grid.get((int(key[0] + dx), int(key[1] + dy)), []))
        if not candidates:
            continue

        candidates = np.asarray(candidates)
        dxy = candidates - point_xy[i]
        keep[i] = np.min(np.sum(dxy * dxy, axis=1)) <= max_dist_sq

    return points[keep]


def main():
    parser = argparse.ArgumentParser(description="Clean LIORF binary PCD maps.")
    parser.add_argument("input", help="Input GlobalMap.pcd")
    parser.add_argument("output", help="Output cleaned PCD")
    parser.add_argument("--rename-field", nargs=2, metavar=("OLD", "NEW"), help="Only rename a PCD field in the header")
    parser.add_argument("--voxel", type=float, default=0.0, help="Optional voxel leaf size in meters")
    parser.add_argument("--sparse-voxel", type=float, default=0.5, help="Voxel size for sparse point removal")
    parser.add_argument("--min-neighbors", type=int, default=4, help="Minimum occupied neighbor voxels in 3x3x3")
    parser.add_argument("--z-min", type=float, default=None, help="Optional minimum z")
    parser.add_argument("--z-max", type=float, default=None, help="Optional maximum z")
    parser.add_argument("--x-min", type=float, default=None, help="Optional minimum x")
    parser.add_argument("--x-max", type=float, default=None, help="Optional maximum x")
    parser.add_argument("--y-min", type=float, default=None, help="Optional minimum y")
    parser.add_argument("--y-max", type=float, default=None, help="Optional maximum y")
    parser.add_argument("--trajectory", default=None, help="Optional trajectory.pcd for corridor filtering")
    parser.add_argument("--max-distance-to-trajectory", type=float, default=0.0, help="Keep points within this XY distance from trajectory")
    args = parser.parse_args()

    if args.rename_field:
        old_name, new_name = args.rename_field
        rename_pcd_field(args.input, args.output, old_name, new_name)
        print(f"saved        : {args.output}")
        return

    _, fields, points = read_binary_pcd(args.input)
    xyz_idx = [fields.index("x"), fields.index("y"), fields.index("z")]
    x_idx = fields.index("x")
    y_idx = fields.index("y")
    z_idx = fields.index("z")

    before = len(points)
    finite = np.isfinite(points[:, xyz_idx]).all(axis=1)
    points = points[finite]

    if args.z_min is not None:
        points = points[points[:, z_idx] >= args.z_min]
    if args.z_max is not None:
        points = points[points[:, z_idx] <= args.z_max]
    if args.x_min is not None:
        points = points[points[:, x_idx] >= args.x_min]
    if args.x_max is not None:
        points = points[points[:, x_idx] <= args.x_max]
    if args.y_min is not None:
        points = points[points[:, y_idx] >= args.y_min]
    if args.y_max is not None:
        points = points[points[:, y_idx] <= args.y_max]

    if args.trajectory and args.max_distance_to_trajectory > 0:
        _, traj_fields, traj_points = read_binary_pcd(args.trajectory)
        traj_xyz_idx = [traj_fields.index("x"), traj_fields.index("y"), traj_fields.index("z")]
        points = filter_by_trajectory_distance(
            points,
            xyz_idx,
            traj_points,
            traj_xyz_idx,
            args.max_distance_to_trajectory,
        )

    points = voxel_downsample(points, xyz_idx, args.voxel)
    points = remove_sparse_voxels(points, xyz_idx, args.sparse_voxel, args.min_neighbors)

    write_cloud(args.output, fields, points)
    print(f"input points : {before}")
    print(f"output points: {len(points)}")
    print(f"saved        : {args.output}")


if __name__ == "__main__":
    main()
