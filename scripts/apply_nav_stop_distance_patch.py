#!/usr/bin/env python3
"""Stop farther from an obstacle.

The live lidar brake used to ignore anything closer than 0.55 m and only
looked 1.2 m ahead, so the dog was allowed to close to about half a metre
and then the brake let go. Look 1.8 m along the path, and keep braking until
the obstacle is outside that window. The costmap lookahead is set separately
with DIMOS_PATH_LOOKAHEAD_M (1.6 m in start_patrol.sh).
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_NAV_STOP_DISTANCE_V1"


def edit(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    if MARKER in text and "ry, 1.8" in text and "min_ahead=0.40" in text:
        print(f"already patched: {path.name} {MARKER}")
        return
    old_new = [
        (
            "        nearby = world[near < 1.6]\n        near_n = near[near < 1.6]\n",
            "        nearby = world[near < 2.2]\n        near_n = near[near < 2.2]\n",
        ),
        ("(near_n > 0.50)", "(near_n > 0.40)"),
        ("if len(band) < 15:", "if len(band) < 8:"),
        (
            "poly = _path_ahead(path, idx, rx, ry, 1.2)",
            f"poly = _path_ahead(path, idx, rx, ry, 1.8)  # {MARKER}",
        ),
        (
            "radius=0.25, min_ahead=0.55",
            "radius=0.32, min_ahead=0.40",
        ),
        ("return count >= 15", "return count >= 8"),
    ]
    for old, new in old_new:
        count = text.count(old)
        if count != 1:
            raise SystemExit(f"{path.name}: anchor found {count} times: {old[:50]!r}")
        text = text.replace(old, new, 1)
    path.write_text(text, encoding="utf-8")
    print(f"patched {path.name} -> {MARKER}")


def main() -> None:
    default = (
        Path(__file__).resolve().parents[1]
        / "simulation_legacy/.venv/lib/python3.12/site-packages"
        / "dimos/navigation/go2/replanning_a_star"
    )
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else default
    edit(root / "local_planner.py")


if __name__ == "__main__":
    main()
