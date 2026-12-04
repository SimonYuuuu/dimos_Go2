#!/usr/bin/env python3
"""Skip loop search on a keyframe index range.

Set DIMOS_SKIP_KF_LO / DIMOS_SKIP_KF_HI (HI exclusive). Default 220..248.
Those keyframes stay in the pose graph for odometry continuity, but they do
not run ICP. Use with apply_map_skip_ts_patch.py so their lidar is also left
out of the exported cloud.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_LOOP_SKIP_KF_V1"
NEEDLE = "        cur_idx = len(self._key_poses) - 1\n        if cur_idx < 2:\n            return None\n"
INSERT = """        cur_idx = len(self._key_poses) - 1
        if cur_idx < 2:
            return None
        # DIMOS_LOOP_SKIP_KF_V1 — drop a bad stretch (env DIMOS_SKIP_KF_LO/HI, HI exclusive).
        import os as _dimos_skip_os
        _lo = int(_dimos_skip_os.environ.get("DIMOS_SKIP_KF_LO", "220"))
        _hi = int(_dimos_skip_os.environ.get("DIMOS_SKIP_KF_HI", "248"))
        if _lo <= cur_idx < _hi:
            return None
"""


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
    if text.count(NEEDLE) != 1:
        print(f"{path}: cur_idx gate not found uniquely", file=sys.stderr)
        return 1
    path.write_text(text.replace(NEEDLE, INSERT, 1), encoding="utf-8")
    print(f"patched loop keyframe skip range: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
