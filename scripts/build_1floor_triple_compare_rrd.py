#!/usr/bin/env python3
"""Log three 1floor layers into one Rerun recording (same map frame).

Layers:
  map/loaded_pc2         — localization cloud from .pc2.lcm (static)
  map/global_keyframes   — Premap keyframe poses (+ sparse scan samples)
  map/cost_skeleton      — keyframe body scans accumulated at Premap poses
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import pysqlite3

sys.modules["sqlite3"] = pysqlite3
sys.modules["sqlite3.dbapi2"] = pysqlite3.dbapi2


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pc2", type=Path, required=True)
    ap.add_argument("--map-db", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--skeleton-voxel", type=float, default=0.08)
    ap.add_argument("--kf-scan-stride", type=int, default=40)
    args = ap.parse_args()

    import numpy as np
    import rerun as rr

    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.navigation.go2.loop_closure.premap import Premap

    pc2 = PointCloud2.lcm_decode(args.pc2.read_bytes())
    loaded = np.asarray(pc2.points_f32(), dtype=np.float32)[:, :3]
    print(f"loaded_pc2 points={len(loaded)} from {args.pc2}", flush=True)

    premap = Premap.load(args.map_db)
    poses = list(premap.poses)
    scans = list(premap.scans)
    n = len(poses)
    print(f"map.db keyframes={n} edges={len(premap.edges)} from {args.map_db}", flush=True)

    kf_xyz = np.asarray([p[:3, 3] for p in poses], dtype=np.float32)

    # Sparse samples from each keyframe scan in map frame (for keyframe layer context).
    kf_scan_pts = []
    for T, scan in zip(poses, scans, strict=True):
        if scan is None or len(scan) == 0:
            continue
        s = np.asarray(scan, dtype=np.float32)[:, :3]
        if args.kf_scan_stride > 1:
            s = s[:: args.kf_scan_stride]
        if len(s) == 0:
            continue
        R, t = T[:3, :3].astype(np.float32), T[:3, 3].astype(np.float32)
        kf_scan_pts.append(s @ R.T + t)
    kf_scan = (
        np.concatenate(kf_scan_pts, axis=0)
        if kf_scan_pts
        else np.zeros((0, 3), dtype=np.float32)
    )

    # Planning geometry: full Premap.cloud(), optionally voxel-downsampled.
    skeleton_cloud = premap.cloud(voxel_size=args.skeleton_voxel)
    skeleton = np.asarray(skeleton_cloud.points_f32(), dtype=np.float32)[:, :3]
    print(
        f"keyframes={len(kf_xyz)} kf_scan_pts={len(kf_scan)} "
        f"cost_skeleton={len(skeleton)} (voxel={args.skeleton_voxel})",
        flush=True,
    )

    args.out.parent.mkdir(parents=True, exist_ok=True)
    rr.init("1floor_triple_compare", spawn=False)
    rr.save(str(args.out))

    # All entities under map/ in the same Cartesian frame (no TF).
    rr.log("map/loaded_pc2", rr.Points3D(loaded, radii=0.015), static=True)
    rr.log(
        "map/global_keyframes",
        rr.Points3D(kf_xyz, radii=0.08, colors=[(40, 160, 255)]),
        static=True,
    )
    if len(kf_scan):
        rr.log(
            "map/global_keyframes/scans",
            rr.Points3D(kf_scan, radii=0.01, colors=[(120, 190, 255)]),
            static=True,
        )
    rr.log(
        "map/cost_skeleton",
        rr.Points3D(skeleton, radii=0.02, colors=[(255, 170, 40)]),
        static=True,
    )
    # Thin trajectory polyline for orientation.
    if len(kf_xyz) >= 2:
        rr.log(
            "map/global_keyframes/path",
            rr.LineStrips3D([kf_xyz], radii=0.02, colors=[(30, 120, 220)]),
            static=True,
        )

    print(f"wrote {args.out} ({args.out.stat().st_size} bytes)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
