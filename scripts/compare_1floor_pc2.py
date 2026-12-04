#!/usr/bin/env python3
"""Compare two 1floor localization clouds and their planning graphs."""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import pysqlite3

sys.modules["sqlite3"] = pysqlite3
sys.modules["sqlite3.dbapi2"] = pysqlite3.dbapi2


def load_cloud(path: Path) -> np.ndarray:
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

    cloud = PointCloud2.lcm_decode(path.read_bytes())
    return np.asarray(cloud.points_f32(), dtype=np.float32)[:, :3]


def wall_widths(
    points: np.ndarray,
    *,
    name: str,
    region: tuple[float, float, float, float],
    along: str,
    along_bin: float = 0.25,
    cross_bin: float = 0.05,
) -> list[tuple[str, str, float, float, int]]:
    xmin, xmax, ymin, ymax = region
    roi = points[
        (points[:, 0] >= xmin)
        & (points[:, 0] <= xmax)
        & (points[:, 1] >= ymin)
        & (points[:, 1] <= ymax)
        & (points[:, 2] >= 0.15)
        & (points[:, 2] <= 2.2)
    ]
    longitudinal = roi[:, 1] if along == "y" else roi[:, 0]
    lateral = roi[:, 0] if along == "y" else roi[:, 1]
    start = float(np.floor(longitudinal.min() / along_bin) * along_bin) if len(roi) else 0.0
    stop = float(np.ceil(longitudinal.max() / along_bin) * along_bin) if len(roi) else 0.0
    rows = []
    for lo in np.arange(start, stop, along_bin):
        values = lateral[(longitudinal >= lo) & (longitudinal < lo + along_bin)]
        if len(values) < 80:
            continue
        edges = np.arange(float(lateral.min()) - cross_bin, float(lateral.max()) + 2 * cross_bin, cross_bin)
        counts, _ = np.histogram(values, bins=edges)
        occupied = np.flatnonzero(counts >= max(4, int(np.ceil(counts.max() * 0.12))))
        if len(occupied) < 2:
            continue
        widths = (occupied[-1] - occupied[0] + 1) * cross_bin
        rows.append((name, "y" if along == "y" else "x", lo + along_bin / 2, widths, len(values)))
    return rows


def summarize(rows: list[tuple[str, str, float, float, int]]) -> dict[str, tuple[float, float, int]]:
    result = {}
    for region in sorted({row[0] for row in rows}):
        widths = np.asarray([row[3] for row in rows if row[0] == region], dtype=float)
        result[region] = (
            float(np.median(widths)),
            float(np.percentile(widths, 90)),
            len(widths),
        )
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--old-pc2", type=Path, required=True)
    parser.add_argument("--old-map-db", type=Path, required=True)
    parser.add_argument("--new-pc2", type=Path, required=True)
    parser.add_argument("--new-map-db", type=Path, required=True)
    parser.add_argument("--out-prefix", type=Path, required=True)
    args = parser.parse_args()

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import rerun as rr
    from dimos.navigation.go2.loop_closure.premap import Premap

    old = load_cloud(args.old_pc2)
    new = load_cloud(args.new_pc2)
    print(f"V4 points={len(old):,}; V5 points={len(new):,}", flush=True)

    regions = {
        "start_vertical": ((-1.5, 3.5, -0.5, 6.2), "y"),
        "start_south": ((-2.5, 3.2, -3.5, -0.5), "x"),
    }
    all_rows = []
    summaries = {}
    for version, points in (("V4", old), ("V5", new)):
        rows = []
        for name, (bounds, along) in regions.items():
            rows.extend(wall_widths(points, name=name, region=bounds, along=along))
        all_rows.extend((version, *row) for row in rows)
        summaries[version] = summarize(rows)

    args.out_prefix.parent.mkdir(parents=True, exist_ok=True)
    csv_path = args.out_prefix.with_suffix(".wall_widths.csv")
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("version", "region", "slice_axis", "slice_center_m", "band_width_m", "points"))
        writer.writerows(all_rows)

    fig, axes = plt.subplots(2, 3, figsize=(16, 10), constrained_layout=True)
    colors = {"V4": "#2474b5", "V5": "#d94b32"}
    for col, (version, points) in enumerate((("V4", old), ("V5", new))):
        stride = max(1, len(points) // 350_000)
        axes[0, col].scatter(points[::stride, 0], points[::stride, 1], s=0.08, c=colors[version], alpha=0.35, rasterized=True)
        axes[0, col].set_title(f"{version} loaded_map (.pc2)")
        axes[0, col].set_aspect("equal", adjustable="box")
        axes[0, col].set_xlabel("x (m)")
        axes[0, col].set_ylabel("y (m)")
        axes[0, col].set_xlim(-7, 7)
        axes[0, col].set_ylim(-6, 13)
    overlap_ax = axes[0, 2]
    for version, points in (("V4", old), ("V5", new)):
        stride = max(1, len(points) // 250_000)
        overlap_ax.scatter(points[::stride, 0], points[::stride, 1], s=0.09, c=colors[version], alpha=0.32, label=version, rasterized=True)
    overlap_ax.set_title("V4 / V5 overlay (same map frame)")
    overlap_ax.set_aspect("equal", adjustable="box")
    overlap_ax.set_xlim(-7, 7)
    overlap_ax.set_ylim(-6, 13)
    overlap_ax.legend(markerscale=12)
    overlap_ax.set_xlabel("x (m)")
    overlap_ax.set_ylabel("y (m)")

    for col, region in enumerate(regions):
        ax = axes[1, col]
        for version in ("V4", "V5"):
            profile = [row for row in all_rows if row[0] == version and row[1] == region]
            if profile:
                ax.plot([row[3] for row in profile], [row[4] for row in profile], "o-", ms=3, lw=1.2, color=colors[version], label=version)
            median, p90, count = summaries[version].get(region, (float("nan"), float("nan"), 0))
            print(f"{version} {region}: median={median:.3f}m p90={p90:.3f}m slices={count}")
        ax.set_title(region.replace("_", " "))
        ax.set_xlabel("slice center (m)")
        ax.set_ylabel("dense lateral band width (m)")
        ax.grid(True, alpha=0.3)
        if ax.lines:
            ax.legend()
        old_median = summaries["V4"].get(region, (float("nan"),))[0]
        new_median = summaries["V5"].get(region, (float("nan"),))[0]
        if np.isfinite(old_median) and old_median > 0 and np.isfinite(new_median):
            print(f"{region} median change={(new_median / old_median - 1) * 100:+.1f}%")
    axes[1, 2].set_visible(False)
    fig.suptitle("1floor loaded_map wall-band width: V4 vs V5")
    png_path = args.out_prefix.with_suffix(".comparison.png")
    fig.savefig(png_path, dpi=180)
    plt.close(fig)

    old_map = Premap.load(args.old_map_db)
    new_map = Premap.load(args.new_map_db)
    old_poses = np.asarray([pose[:3, 3] for pose in old_map.poses], dtype=np.float32)
    new_poses = np.asarray([pose[:3, 3] for pose in new_map.poses], dtype=np.float32)
    print(f"V4 map.db keyframes={len(old_poses)} edges={len(old_map.edges)}")
    print(f"V5 map.db keyframes={len(new_poses)} edges={len(new_map.edges)}")

    rrd_path = args.out_prefix.with_suffix(".comparison.rrd")
    rr.init("1floor_v4_v5_compare", spawn=False)
    rr.save(str(rrd_path))
    rr.log("V4/loaded_pc2", rr.Points3D(old, radii=0.015), static=True)
    rr.log("V5/loaded_pc2", rr.Points3D(new, radii=0.015), static=True)
    for version, poses in (("V4", old_poses), ("V5", new_poses)):
        rr.log(f"{version}/planning/keyframes", rr.Points3D(poses, radii=0.07), static=True)
        if len(poses) > 1:
            rr.log(f"{version}/planning/path", rr.LineStrips3D([poses], radii=0.025), static=True)
    print(f"wrote {png_path}")
    print(f"wrote {csv_path}")
    print(f"wrote {rrd_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())