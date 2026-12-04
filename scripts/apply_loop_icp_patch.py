#!/usr/bin/env python3
"""Stop loop ICP from sliding along a long wall.

A 1.0 m correspondence distance lets points stay matched after the pose has
already drifted past the short leg of an L-corner. Tighten the cutoff and give
the matcher more iterations so the corner can finish locking.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_LOOP_ICP_V1"
OLD_ITERS = "    max_icp_iterations: int = 50\n"
NEW_ITERS = "    max_icp_iterations: int = 80  # DIMOS_LOOP_ICP_V1\n"
OLD_DIST = "    max_icp_correspondence_dist: float = 1.0\n"
NEW_DIST = "    max_icp_correspondence_dist: float = 0.4  # DIMOS_LOOP_ICP_V1 — keep the short wall\n"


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
    if text.count(OLD_ITERS) != 1 or text.count(OLD_DIST) != 1:
        print(f"{path}: ICP iteration or distance was not the expected default", file=sys.stderr)
        return 1
    path.write_text(
        text.replace(OLD_ITERS, NEW_ITERS, 1).replace(OLD_DIST, NEW_DIST, 1),
        encoding="utf-8",
    )
    print(f"patched loop ICP to 80 iters at 0.4 m: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
