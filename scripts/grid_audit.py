#!/usr/bin/env python3
"""Compare occupancy grids of the same drive at the original robot poses."""

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from report import read_grid


def count_cells(grid, poses):
    raster, (left, _, bottom, _), resolution = grid
    x, y = np.floor((poses - [left, bottom]) / resolution).astype(int).T
    valid = (x >= 0) & (x < raster.shape[1]) & (y >= 0) & (y < raster.shape[0])
    cells = raster[raster.shape[0] - 1 - y[valid], x[valid]]
    return {
        "keyframes": len(poses),
        "free_on_path": int(np.count_nonzero(cells == 254)),
        "occupied_on_path": int(np.count_nonzero(cells == 0)),
        "unknown_on_path": int(len(poses) - np.count_nonzero((cells == 0) | (cells == 254))),
        "free_cells": int(np.count_nonzero(raster == 254)),
        "occupied_cells": int(np.count_nonzero(raster == 0)),
    }


def draw_detail(output, grids, poses, crop):
    figure, axes = plt.subplots(1, 2, figsize=(9.6, 4.9), layout="constrained", facecolor="#f5f7fb")
    labels = ("Fixed height band", "Normal-based ground segmentation")
    for axis, label, (raster, extent, step) in zip(axes, labels, grids, strict=True):
        axis.set_facecolor("#cdced1")
        axis.imshow(raster, extent=extent, origin="upper", interpolation="nearest", cmap="gray", vmin=0, vmax=255)
        axis.plot(*poses.T, color="#0789d6", linewidth=1.1, alpha=0.8)
        axis.set(xlim=crop[:2], ylim=crop[2:], xlabel="Map X (m)", title=label)
    axes[0].set_ylabel("Map Y (m)")
    figure.savefig(output, dpi=155)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_poses", type=Path, help="RTAB-Map poses exported with --poses_format 11")
    parser.add_argument("original_grid", type=Path)
    parser.add_argument("normal_grid", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--crop", type=float, nargs=4, metavar=("XMIN", "XMAX", "YMIN", "YMAX"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    poses = np.loadtxt(args.robot_poses, usecols=(1, 2), ndmin=2)
    if not len(poses) or not np.isfinite(poses).all():
        raise ValueError("No valid robot poses")
    grids = read_grid(args.original_grid), read_grid(args.normal_grid)
    stats = {label: count_cells(grid, poses) for label, grid in zip(("fixed_height", "ground_normals"), grids, strict=True)}
    (args.output / "grid_quality.json").write_text(json.dumps(stats, indent=2) + "\n")
    if args.crop:
        draw_detail(args.output / "grid_detail.png", grids, poses, args.crop)
    print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    main()
