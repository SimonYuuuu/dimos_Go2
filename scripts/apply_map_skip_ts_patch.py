#!/usr/bin/env python3
"""Drop lidar frames in [DIMOS_SKIP_TS_LO, DIMOS_SKIP_TS_HI) during map export.

Used with the keyframe-index skip so a bad stretch is neither loop-searched
nor stitched into the .pc2.lcm / map cloud.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_MAP_SKIP_TS_V1"
NEEDLE = "    seen: dict[Any, tuple[Observation[Any], tuple[float, float, float]]] = {}\n    for i, obs in enumerate(lidar):\n        pos = _position(obs)\n"
INSERT = """    seen: dict[Any, tuple[Observation[Any], tuple[float, float, float]]] = {}
    # DIMOS_MAP_SKIP_TS_V1 — omit a wall-clock window from the rebuilt cloud.
    import os as _dimos_skip_ts_os
    _ts_lo = _dimos_skip_ts_os.environ.get("DIMOS_SKIP_TS_LO")
    _ts_hi = _dimos_skip_ts_os.environ.get("DIMOS_SKIP_TS_HI")
    _skip_lo = float(_ts_lo) if _ts_lo not in (None, "") else None
    _skip_hi = float(_ts_hi) if _ts_hi not in (None, "") else None
    for i, obs in enumerate(lidar):
        if _skip_lo is not None and _skip_hi is not None and _skip_lo <= float(obs.ts) < _skip_hi:
            continue
        pos = _position(obs)
"""

WORLD_NEEDLE = "            for cloud, pose in _world_frames(lidar.tap(bar), register):\n                world_map.add(cloud, pose)\n"
WORLD_INSERT = """            for cloud, pose in _world_frames(lidar.tap(bar), register):
                if _skip_lo is not None and _skip_hi is not None and _skip_lo <= float(cloud.ts) < _skip_hi:
                    continue
                world_map.add(cloud, pose)
"""


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    site = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else repo / "simulation_legacy/.venv/lib/python3.12/site-packages"
    )
    path = site / "dimos/mapping/cli/map.py"
    if not path.is_file():
        print(f"not found: {path}", file=sys.stderr)
        return 1
    text = path.read_text(encoding="utf-8")
    if MARKER in text:
        print(f"already patched: {path}")
        return 0
    if text.count(NEEDLE) != 1:
        print(f"{path}: lidar dedup loop not found uniquely", file=sys.stderr)
        return 1
    text = text.replace(NEEDLE, INSERT, 1)
    if text.count(WORLD_NEEDLE) != 1:
        print(f"{path}: world_frames add loop not found uniquely", file=sys.stderr)
        return 1
    path.write_text(text.replace(WORLD_NEEDLE, WORLD_INSERT, 1), encoding="utf-8")
    print(f"patched map export time skip: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
