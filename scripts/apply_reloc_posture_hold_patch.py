#!/usr/bin/env python3
"""Do not correct localization from a prone scan during a scheduled wait.

The field tracker also checks PATROL_POSTURE_FILE. This hook returns before
either tracker, so the ICP path stays frozen too while the dog is down or rising.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_RELOC_POSTURE_HOLD_V1"

ANCHOR = """        # DIMOS_RELOC_FIELD_TRACK_V1 — after the first lock, slide the scan over the map's walls.
"""

HOLD = """        # DIMOS_RELOC_POSTURE_HOLD_V1 — a prone scan must not move the confirmed pose.
        _pose_path = os.environ.get("PATROL_POSTURE_FILE", "").strip()
        if _pose_path:
            import json as _json

            try:
                _pose = _json.loads(open(_pose_path, encoding="utf-8").read())
            except (OSError, ValueError):
                _pose = None
            _hold = isinstance(_pose, dict) and (
                _pose.get("request") == "down"
                or (_pose.get("request") == "up" and _pose.get("ready") is not True)
            )
            if _hold:
                _tracker = getattr(self, "_field_tracker", None)
                if _tracker is not None:
                    _tracker.odom = None
                return
"""


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    site = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else repo / "simulation_legacy/.venv/lib/python3.12/site-packages"
    )
    module = site / "dimos/mapping/relocalization/lidar/module.py"
    if not module.is_file():
        print(f"not found: {module}", file=sys.stderr)
        return 1
    text = module.read_text(encoding="utf-8")
    if MARKER in text:
        print(f"already patched: {module}")
        return 0
    if text.count(ANCHOR) != 1:
        print("field-track hook not found once; localization hold was not installed", file=sys.stderr)
        return 1
    module.write_text(text.replace(ANCHOR, HOLD + ANCHOR, 1), encoding="utf-8")
    print(f"patched {module}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
