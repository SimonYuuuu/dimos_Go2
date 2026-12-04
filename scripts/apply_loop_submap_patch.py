#!/usr/bin/env python3
"""Match a loop against three keyframes, and keep the short wall.

The old target stacked this frame and ten on either side. Those extra frames
are outside the lidar view and bury the corner under the long wall. The 0.2 m
voxel then left only a handful of points on the short leg. The target is now
this frame and its two neighbors, and the match cloud is kept at 0.05 m.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_LOOP_SUBMAP_V1"
OLD_RANGE = "    loop_submap_half_range: int = 10\n"
NEW_RANGE = "    loop_submap_half_range: int = 1  # DIMOS_LOOP_SUBMAP_V1 — this frame and one neighbor each side\n"
OLD_VOXEL = "    submap_resolution: float = 0.2\n"
NEW_VOXEL = "    submap_resolution: float = 0.05  # DIMOS_LOOP_SUBMAP_V1 — keep the short wall\n"


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    site = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else repo / "simulation_legacy/.venv/lib/python3.12/site-packages"
    )
    path = site / "dimos/navigation/go2/loop_closure/pgo.py"
    if not path.is_file():
        print(f"not found: {path}", file=sys.stderr)
        return 1
    text = path.read_text(encoding="utf-8")
    if MARKER in text:
        print(f"already patched: {path}")
        return 0
    if text.count(OLD_RANGE) != 1 or text.count(OLD_VOXEL) != 1:
        print(f"{path}: submap range or voxel was not the expected default", file=sys.stderr)
        return 1
    path.write_text(text.replace(OLD_RANGE, NEW_RANGE, 1).replace(OLD_VOXEL, NEW_VOXEL, 1), encoding="utf-8")
    print(f"patched loop target to 3 frames at 0.05 m: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
