#!/usr/bin/env python3
"""Keep loop search inside 2 m.

A 3 m radius let return frames still 2.4 m from the start match the start
corner on parallel walls. 2 m skips that early false loop; the real return
still enters inside 1 m.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

MARKER = "DIMOS_LOOP_RADIUS_V2"
NEW = "    loop_search_radius: float = 2.0  # DIMOS_LOOP_RADIUS_V2 — skip early false loops\n"
LINE_RE = re.compile(r"^    loop_search_radius: float = .+\n", re.M)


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
    if MARKER in text and "loop_search_radius: float = 2.0" in text:
        print(f"already patched: {path}")
        return 0
    matches = LINE_RE.findall(text)
    if len(matches) != 1:
        print(f"{path}: expected one loop_search_radius default, found {len(matches)}", file=sys.stderr)
        return 1
    path.write_text(LINE_RE.sub(NEW, text, count=1), encoding="utf-8")
    print(f"patched loop search radius to 2.0 m: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
