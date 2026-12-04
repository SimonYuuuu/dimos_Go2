#!/usr/bin/env python3
"""Make --export write map.db from the same offline PoseGraph as --export-pc2.

Upstream map.py always rebuilds the planning graph with a fresh live PGOMap(),
so pc2 and map.db can accept different loops. Replace that path with a Premap
built from the offline `graph` keyframes + odometry/loop edges.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_EXPORT_SHARED_GRAPH_V1"

OLD = '''    if export:
        from dimos.navigation.go2.loop_closure.pgo_map import PGOMap
        from dimos.navigation.go2.loop_closure.premap import MAP_SUFFIX

        map_path = Path.cwd() / f"{db_path.stem}{MAP_SUFFIX}"
        print(f"exporting PGO graph to {map_path}...")
        # the live mapper over every frame, so a map built here is one the robot would build
        world_map = PGOMap(voxel_size=voxel)
        with progress(total, "pgo graph (keyframes)") as bar:
            for cloud, pose in _world_frames(lidar.tap(bar), register):
                if _skip_lo is not None and _skip_hi is not None and _skip_lo <= float(cloud.ts) < _skip_hi:
                    continue
                world_map.add(cloud, pose)
        premap = world_map.joint_premap()
        world_map.dispose()
        if premap is None:
            print("no keyframes, no graph written")
        else:
            premap.save(map_path)
            print(f"wrote {map_path} ({len(premap)} keyframes, {len(premap.edges)} edges)")
'''

NEW = '''    if export:
        from dimos.navigation.go2.loop_closure.premap import MAP_SUFFIX, Premap

        map_path = Path.cwd() / f"{db_path.stem}{MAP_SUFFIX}"
        print(f"exporting PGO graph to {map_path}...")
        # DIMOS_EXPORT_SHARED_GRAPH_V1 — same optimized graph as the pc2 twopass.
        if graph is None:
            print("no offline PoseGraph; cannot write a shared map.db (pass --pgo)")
        else:
            premap = _premap_from_offline_graph(graph, lidar, register, voxel)
            if premap is None:
                print("no keyframes, no graph written")
            else:
                premap.save(map_path)
                print(
                    f"wrote {map_path} ({len(premap)} keyframes, {len(premap.edges)} edges) "
                    f"[shared offline graph, loops={len(graph.loops)}]"
                )
'''

HELPER = '''
def _premap_from_offline_graph(graph, lidar, register, voxel):
    """Build a Premap from the offline PoseGraph used for --export-pc2.

    DIMOS_EXPORT_SHARED_GRAPH_V1
    """
    import numpy as np

    from dimos.navigation.go2.loop_closure.premap import Premap

    if not graph.keyframes:
        return None

    kfs = list(graph.keyframes)
    stamps = np.asarray([float(kf.ts) for kf in kfs], dtype=np.float64)
    poses = np.stack([kf.optimized.to_matrix() for kf in kfs]).astype(np.float64)

    # Body scans: nearest lidar frame to each keyframe, expressed in the keyframe body.
    scans = [np.zeros((0, 3), dtype=np.float32) for _ in kfs]
    filled = [False] * len(kfs)
    for cloud, pose in _world_frames(lidar, register):
        ts = float(cloud.ts)
        i = int(np.argmin(np.abs(stamps - ts)))
        if filled[i] or abs(stamps[i] - ts) > 0.25:
            continue
        local = kfs[i].local.to_matrix()
        body = np.linalg.inv(local)
        pts = np.asarray(cloud.points_f32(), dtype=np.float64)
        if not len(pts):
            filled[i] = True
            continue
        xyz = (pts[:, :3] @ body[:3, :3].T + body[:3, 3]).astype(np.float32)
        # Light downsample so map.db stays comparable to live Premap size.
        if voxel and voxel > 0 and len(xyz) > 200:
            q = np.floor(xyz / float(voxel)).astype(np.int64)
            _, uniq = np.unique(q, axis=0, return_index=True)
            xyz = xyz[np.sort(uniq)]
        scans[i] = xyz
        filled[i] = True
        if all(filled):
            break

    # Sequential odometry edges in the optimized frame + loop edges.
    edges = []
    edge_poses = []
    cov = np.diag([0.05, 0.05, 0.05, 0.02, 0.02, 0.02]).astype(np.float64)
    for i in range(len(kfs) - 1):
        a, b = poses[i], poses[i + 1]
        rel = np.linalg.inv(a) @ b
        edges.append((i, i + 1))
        edge_poses.append(rel)
    # Loop closures: match by timestamp on the LoopClosure transforms.
    for lc in graph.loops:
        src_ts = float(getattr(lc.source, "ts", 0.0) or 0.0)
        tgt_ts = float(getattr(lc.target, "ts", 0.0) or 0.0)
        if src_ts <= 0 or tgt_ts <= 0:
            # Fall back to nearest optimized pose.
            src_m = lc.source.to_matrix()
            tgt_m = lc.target.to_matrix()
            si = int(np.argmin(np.linalg.norm(poses[:, :3, 3] - src_m[:3, 3], axis=1)))
            ti = int(np.argmin(np.linalg.norm(poses[:, :3, 3] - tgt_m[:3, 3], axis=1)))
        else:
            si = int(np.argmin(np.abs(stamps - src_ts)))
            ti = int(np.argmin(np.abs(stamps - tgt_ts)))
        if si == ti:
            continue
        a, b = min(si, ti), max(si, ti)
        rel = np.linalg.inv(poses[a]) @ poses[b]
        edges.append((a, b))
        edge_poses.append(rel)

    if not edges:
        return None
    return Premap(
        stamps=stamps,
        poses=poses,
        scans=tuple(scans),
        edges=np.asarray(edges, dtype=np.int64).reshape(-1, 2),
        edge_poses=np.asarray(edge_poses, dtype=np.float64).reshape(-1, 4, 4),
        edge_covariances=np.stack([cov] * len(edges)).astype(np.float64),
    )
'''


def main() -> int:
    target = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else Path(__file__).resolve().parents[1]
        / "simulation_legacy/.venv/lib/python3.10/site-packages/dimos/mapping/cli/map.py"
    )
    if not target.is_file():
        # try 3.12 path too
        alt = Path(__file__).resolve().parents[1] / (
            "simulation_legacy/.venv/lib/python3.12/site-packages/dimos/mapping/cli/map.py"
        )
        target = alt if alt.is_file() else target
    if not target.is_file():
        print(f"not found: {target}", file=sys.stderr)
        return 1
    text = target.read_text(encoding="utf-8")
    if MARKER in text and "shared offline graph" in text:
        print(f"already patched: {target}")
        return 0
    if OLD not in text:
        print("expected export block not found (upstream map.py changed?)", file=sys.stderr)
        return 1
    if "_premap_from_offline_graph" not in text:
        # Insert helper before main's export use — after _detect_world is fine.
        anchor = "def _detect_world(tf_buf: Any, cloud_frame: str, ts: float) -> str | None:\n"
        if anchor not in text:
            print("helper anchor not found", file=sys.stderr)
            return 1
        text = text.replace(anchor, HELPER + "\n\n" + anchor, 1)
    text = text.replace(OLD, NEW, 1)
    target.write_text(text, encoding="utf-8")
    print(f"patched {target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
