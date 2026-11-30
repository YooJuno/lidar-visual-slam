#!/usr/bin/env python3
"""Compare two recorded KITTI runs on the same graph frames and render their evidence."""

import argparse
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image


MODES = ("Stereo", "Stereo + LiDAR")
COLORS = ("#ad4f27", "#007a83")


def load_poses(path):
    data = np.genfromtxt(path, delimiter=",", names=True, ndmin=1)
    frames = data["frame"].astype(int)
    positions = np.column_stack([data[column] for column in ("x_m", "y_m", "z_m")])
    if len(np.unique(frames)) != len(frames) or not np.isfinite(positions).all():
        raise ValueError(f"Invalid or repeated poses in {path}")
    return dict(zip(frames.tolist(), positions, strict=True))


def align(estimate, truth):
    centered = estimate - estimate.mean(axis=0)
    target = truth - truth.mean(axis=0)
    u, _, vt = np.linalg.svd(centered.T @ target)
    rotation = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    return centered @ rotation + truth.mean(axis=0)


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def read_grid(run):
    path = run / "occupancy.pgm"
    raster = np.asarray(Image.open(path).convert("L"))
    meta = (run / "occupancy.yaml").read_text()
    step = float(re.search(r"^resolution:\s*([^\n]+)", meta, re.M)[1])
    origin = [float(value) for value in re.search(r"^origin:\s*\[([^\]]+)\]", meta, re.M)[1].split(",")]
    h, w = raster.shape
    return raster, (origin[0], origin[0] + w * step, origin[1], origin[1] + h * step), step


def draw_trajectory(path, truth, raw, traces):
    fig, ax = plt.subplots(figsize=(8.3, 5.5), layout="constrained")
    ax.plot(truth[:, 2], truth[:, 0], color="#465566", linestyle="--", label="KITTI reference", lw=1.2)
    ax.plot(raw[:, 2], raw[:, 0], color="#a0a9b6", linestyle=":", label="Shared odometry", lw=1.2)
    for label, color, style, trace in zip(MODES, COLORS, ("-", (0, (5, 2))), traces, strict=True):
        trajectory, rmse = trace
        ax.plot(trajectory[:, 2], trajectory[:, 0], color=color, linestyle=style, lw=1.5,
                label=f"{label} · {rmse:.2f} m")
    ax.set(xlabel="KITTI forward (m)", ylabel="KITTI right (m)", title="Estimated camera trajectory")
    ax.set_aspect("equal")
    ax.grid(alpha=0.16)
    ax.legend(framealpha=0.95)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def draw_grids(path, grids):
    extents = [extent for _, extent, _ in grids]
    left = min(box[0] for box in extents)
    right = max(box[1] for box in extents)
    bottom = min(box[2] for box in extents)
    top = max(box[3] for box in extents)
    fig, axes = plt.subplots(1, 2, figsize=(9.3, 4.7), layout="constrained", facecolor="#f5f7fb")
    for axis, label, (raster, extent, step) in zip(axes, MODES, grids, strict=True):
        axis.set_facecolor("#cdced1")
        axis.imshow(raster, origin="upper", extent=extent, interpolation="nearest", cmap="gray", vmin=0, vmax=255)
        axis.set(xlim=(left, right), ylim=(bottom, top), xlabel="Map X (m)",
                 title=f"{label} · {step:.2f} m/cell")
    axes[0].set_ylabel("Map Y (m)")
    fig.savefig(path, dpi=150)
    plt.close(fig)


def draw_revisit(path, sequence, pair):
    fig, axes = plt.subplots(2, 1, figsize=(8, 5.2), layout="constrained", facecolor="#f5f7fb")
    for axis, title, prefix in zip(axes, ("Earlier", "Revisit"), ("earlier", "revisit"), strict=True):
        frame = int(pair[f"{prefix}_frame"])
        with Image.open(sequence / "image_0" / f"{frame:06d}.png") as image:
            axis.imshow(image.convert("RGB"))
        axis.set_title(f"{title} · {float(pair[f'{prefix}_s']):.2f} s · frame {frame}", loc="left")
        axis.axis("off")
    fig.savefig(path, dpi=140)
    plt.close(fig)


def analyze(sequence, reference, stereo, fusion, output):
    output.mkdir(parents=True, exist_ok=True)
    runs = (stereo, fusion)
    ground_truth = np.loadtxt(reference).reshape(-1, 3, 4)[:, :, 3]
    maps = [load_poses(run / "trajectory.csv") for run in runs]
    odometry = [load_poses(run / "odometry.csv") for run in runs]
    if odometry[0].keys() != odometry[1].keys():
        raise ValueError("The modes tracked different stereo frames")
    same_odometry = max(np.linalg.norm(position - odometry[1][frame]) for frame, position in odometry[0].items())
    if same_odometry > 1e-4:
        raise ValueError(f"The modes did not use identical stereo odometry (max delta {same_odometry:.3f} m)")
    common = sorted(maps[0].keys() & maps[1].keys())
    if len(common) < 3 or common[-1] >= len(ground_truth):
        raise ValueError("Need at least three common graph frames with KITTI reference poses")
    truth = ground_truth[common]
    raw = align(np.asarray([odometry[0][frame] for frame in common]), truth)
    raw_rmse = float(np.sqrt(np.mean(np.sum((raw - truth) ** 2, axis=1))))
    grids = [read_grid(run) for run in runs]
    traces = []
    modes = {}
    longest_loop = None
    loop_pairs = []
    for label, run, poses, (raster, _, step) in zip(MODES, runs, maps, grids, strict=True):
        estimated = align(np.asarray([poses[frame] for frame in common]), truth)
        errors = np.linalg.norm(estimated - truth, axis=1)
        rmse = float(np.sqrt(np.mean(errors ** 2)))
        traces.append((estimated, rmse))
        loops = read_csv(run / "loops.csv")
        loop_pairs.append({(row["earlier_frame"], row["revisit_frame"]) for row in loops})
        status = read_csv(run / "tracking.csv")
        modes[label] = {
            "frames": len(status), "tracked": sum(row["tracked"] == "1" for row in status), "graph_poses": len(poses),
            "loop_edges": len(loops), "ape_rmse_m": rmse, "ape_median_m": float(np.median(errors)),
            "keyframes_with_scan": sum(int(row["scan_points"]) > 0 for row in status),
            "occupancy": {"width": raster.shape[1], "height": raster.shape[0], "resolution_m": step,
                          "free": int(np.count_nonzero(raster == 254)),
                          "occupied": int(np.count_nonzero(raster == 0))}
        }
        if label == MODES[-1] and loops:
            longest_loop = max(loops, key=lambda pair: float(pair["revisit_s"]) - float(pair["earlier_s"]))
    stats = {
        "common_graph_poses": len(common), "first_common_frame": common[0], "last_common_frame": common[-1],
        "max_stereo_odometry_delta_m": float(same_odometry), "raw_ape_rmse_m": raw_rmse,
        "shared_loop_pairs": len(loop_pairs[0] & loop_pairs[1]), "modes": modes,
        "fusion_loop_example": longest_loop
    }
    (output / "metrics.json").write_text(json.dumps(stats, indent=2) + "\n")
    draw_trajectory(output / "trajectory.png", truth, raw, traces)
    draw_grids(output / "occupancy.png", grids)
    if longest_loop:
        draw_revisit(output / "revisit.jpg", sequence, longest_loop)
    print(json.dumps(stats, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequence", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("stereo", type=Path)
    parser.add_argument("fusion", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    analyze(args.sequence, args.reference, args.stereo, args.fusion, args.output)


if __name__ == "__main__":
    main()
