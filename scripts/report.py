#!/usr/bin/env python3
"""Compare recorded KITTI runs and verify loop constraints against reference poses."""

import argparse
import csv
import json
import re
import sqlite3
from contextlib import closing
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image


MODES = ("Stereo", "Stereo + LiDAR")
COLORS = ("#ad4f27", "#007a83")
LIDAR_GRID = "Stereo + LiDAR grid"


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


def loop_errors(run, reference_in_base, loops):
    database = run / "map.db"
    errors = {}
    with closing(sqlite3.connect(database.resolve().as_uri() + "?mode=ro", uri=True)) as connection:
        links = connection.execute(
            """SELECT from_id, to_id, transform FROM Link
               WHERE type = 1 AND from_id < to_id ORDER BY from_id, to_id"""
        )
        for from_id, to_id, blob in links:
            earlier, revisit = from_id - 1, to_id - 1
            transform = np.frombuffer(blob, dtype="<f4").reshape(3, 4)
            truth = np.linalg.solve(reference_in_base[earlier], reference_in_base[revisit])[:3]
            rotation_error = transform[:, :3].T @ truth[:, :3]
            skew = rotation_error - rotation_error.T
            cosine = (np.trace(rotation_error) - 1) / 2
            sine = np.linalg.norm([skew[2, 1], skew[0, 2], skew[1, 0]]) / 2
            errors[(earlier, revisit)] = {
                "reference_translation_m": float(np.linalg.norm(truth[:, 3])),
                "estimated_translation_m": float(np.linalg.norm(transform[:, 3])),
                "translation_error_m": float(np.linalg.norm(transform[:, 3] - truth[:, 3])),
                "rotation_error_deg": float(np.degrees(np.arctan2(sine, cosine))),
            }

    reported = {(int(row["earlier_frame"]), int(row["revisit_frame"])): float(row["translation_m"])
                for row in loops}
    if errors.keys() != reported.keys() or any(
        abs(values["estimated_translation_m"] - reported[pair]) > 1e-4 for pair, values in errors.items()
    ):
        raise ValueError(f"Graph links in {database} differ from the exported loop CSV")
    return errors


def paired_loop_report(output, errors):
    stereo, fused = (errors[label] for label in MODES)
    pairs = sorted(stereo.keys() & fused.keys())
    keys = ("estimated_translation_m", "translation_error_m", "rotation_error_deg")
    fields = ["earlier_frame", "revisit_frame", "reference_translation_m"]
    fields.extend(f"{name}_{key}" for name in ("stereo", "fusion") for key in keys)
    with (output / "paired_loop_errors.csv").open("w") as stream:
        table = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        table.writeheader()
        for earlier, revisit in pairs:
            pair = earlier, revisit
            row = {"earlier_frame": earlier, "revisit_frame": revisit,
                   "reference_translation_m": f"{stereo[pair]['reference_translation_m']:.6f}"}
            for name, mode in (("stereo", stereo), ("fusion", fused)):
                row.update({f"{name}_{key}": f"{mode[pair][key]:.6f}" for key in keys})
            table.writerow(row)
    if not pairs:
        return {"pair_count": 0}
    stats = {"pair_count": len(pairs)}
    for label, mode in zip(MODES, (stereo, fused), strict=True):
        stats[label] = {
            f"median_{key}": float(np.median([mode[pair][key] for pair in pairs]))
            for key in keys[1:]
        }
    stats["pairs_with_lower_fusion_translation_error"] = sum(
        fused[pair]["translation_error_m"] < stereo[pair]["translation_error_m"] for pair in pairs
    )
    return stats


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


def analyze(sequence, reference, stereo, fusion, output, lidar_grid=None):
    output.mkdir(parents=True, exist_ok=True)
    labels = MODES + ((LIDAR_GRID,) if lidar_grid else ())
    runs = (stereo, fusion) + ((lidar_grid,) if lidar_grid else ())
    matrices = np.loadtxt(reference).reshape(-1, 3, 4)
    ground_truth = matrices[:, :, 3]
    reference_in_base = np.broadcast_to(np.eye(4), (len(matrices), 4, 4)).copy()
    reference_in_base[:, :3] = matrices
    # Match Sequence::baseFromOptical in cpp/replay.cpp. Links are stored in the base frame.
    base_from_camera = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 1.65], [0, 0, 0, 1]])
    reference_in_base = reference_in_base @ np.linalg.inv(base_from_camera)
    maps = [load_poses(run / "trajectory.csv") for run in runs]
    odometry = [load_poses(run / "odometry.csv") for run in runs]
    if any(poses.keys() != odometry[0].keys() for poses in odometry[1:]):
        raise ValueError("The modes tracked different stereo frames")
    same_odometry = max(np.linalg.norm(position - poses[frame])
                        for frame, position in odometry[0].items() for poses in odometry[1:])
    if same_odometry > 1e-4:
        raise ValueError(f"The modes did not use identical stereo odometry (max delta {same_odometry:.3f} m)")
    common = sorted(set.intersection(*(set(poses) for poses in maps)))
    if len(common) < 3 or common[-1] >= len(ground_truth):
        raise ValueError("Need at least three common graph frames with KITTI reference poses")
    truth = ground_truth[common]
    raw = align(np.asarray([odometry[0][frame] for frame in common]), truth)
    raw_rmse = float(np.sqrt(np.mean(np.sum((raw - truth) ** 2, axis=1))))
    grids = [read_grid(run) for run in runs]
    traces = []
    modes = {}
    longest_loop = None
    errors_by_mode = {}
    for label, run, poses, (raster, _, step) in zip(labels, runs, maps, grids, strict=True):
        estimated = align(np.asarray([poses[frame] for frame in common]), truth)
        errors = np.linalg.norm(estimated - truth, axis=1)
        rmse = float(np.sqrt(np.mean(errors ** 2)))
        traces.append((estimated, rmse))
        loops = read_csv(run / "loops.csv")
        errors_by_mode[label] = loop_errors(run, reference_in_base, loops)
        status = read_csv(run / "tracking.csv")
        modes[label] = {
            "frames": len(status), "tracked": sum(row["tracked"] == "1" for row in status), "graph_poses": len(poses),
            "loop_edges": len(loops), "ape_rmse_m": rmse, "ape_median_m": float(np.median(errors)),
            "keyframes_with_scan": sum(int(row["scan_points"]) > 0 for row in status),
            "occupancy": {"width": raster.shape[1], "height": raster.shape[0], "resolution_m": step,
                          "free": int(np.count_nonzero(raster == 254)),
                          "occupied": int(np.count_nonzero(raster == 0))}
        }
        if label == MODES[1] and loops:
            longest_loop = max(loops, key=lambda pair: float(pair["revisit_s"]) - float(pair["earlier_s"]))
            pair = int(longest_loop["earlier_frame"]), int(longest_loop["revisit_frame"])
            longest_loop.update(errors_by_mode[label][pair])
    paired_accuracy = paired_loop_report(output, errors_by_mode)
    stats = {
        "common_graph_poses": len(common), "first_common_frame": common[0], "last_common_frame": common[-1],
        "max_stereo_odometry_delta_m": float(same_odometry), "raw_ape_rmse_m": raw_rmse,
        "shared_loop_pairs": paired_accuracy["pair_count"], "modes": modes,
        "paired_loop_accuracy": paired_accuracy,
        "fusion_loop_example": longest_loop
    }
    (output / "metrics.json").write_text(json.dumps(stats, indent=2) + "\n")
    draw_trajectory(output / "trajectory.png", truth, raw, traces[:2])
    draw_grids(output / "occupancy.png", grids[:2])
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
    parser.add_argument("--lidar-grid", type=Path, help="Run with visual loop registration and a LiDAR grid")
    args = parser.parse_args()
    analyze(args.sequence, args.reference, args.stereo, args.fusion, args.output, args.lidar_grid)


if __name__ == "__main__":
    main()
