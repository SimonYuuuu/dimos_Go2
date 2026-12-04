#!/usr/bin/env python3
"""Use the first pose after mapping starts as the map origin.

The Go2 keeps publishing the sport odometry it already had. Mapping reads
that stream with the first valid sample removed, so the first frame is
x = 0, y = 0, yaw = 0, and later frames are relative to it. Patrol does
not set DIMOS_MAP_START_ZERO, so its odometry is unchanged.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_MAP_START_ZERO_V1"

OLD = '''    @simple_mcache
    def odom_stream(self) -> Observable[Pose]:
        return backpressure(
            self.raw_odom_stream().pipe(
                ops.map(
                    Odometry.from_msg,
                ),
                ops.map(time_is_now),
            )
        )
'''

NEW = '''    def _map_start_zero(self, pose: Pose) -> Pose:
        # DIMOS_MAP_START_ZERO_V1 — first valid pose after mapping starts is the origin.
        import os

        flag = os.environ.get("DIMOS_MAP_START_ZERO", "0")
        if flag not in ("1", "true", "TRUE", "yes", "YES"):
            return pose
        if pose.position.is_zero() and pose.orientation.is_zero():
            return pose
        origin = getattr(self, "_map_origin", None)
        if origin is None:
            self._map_origin = pose
            yaw = pose.orientation.to_euler().yaw
            logger.info(
                "Mapping origin locked x=%.2f y=%.2f yaw=%.1f deg",
                pose.position.x,
                pose.position.y,
                yaw * 180.0 / 3.141592653589793,
            )
            origin = pose
        inv = origin.orientation.inverse()
        delta = pose.position - origin.position
        return type(pose)(
            position=inv.rotate_vector(delta),
            orientation=inv * pose.orientation,
            ts=pose.ts,
            frame_id=getattr(pose, "frame_id", "world"),
        )

    @simple_mcache
    def odom_stream(self) -> Observable[Pose]:
        return backpressure(
            self.raw_odom_stream().pipe(
                ops.map(
                    Odometry.from_msg,
                ),
                ops.map(time_is_now),
                ops.map(self._map_start_zero),
            )
        )
'''


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    site = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else repo / "simulation_legacy/.venv/lib/python3.12/site-packages"
    )
    path = site / "dimos/robot/unitree/connection.py"
    if not path.is_file():
        print(f"not found: {path}", file=sys.stderr)
        return 1
    text = path.read_text(encoding="utf-8")
    if MARKER in text:
        print(f"already patched: {path}")
        return 0
    if OLD not in text:
        print(f"{path}: odom stream was not the expected method", file=sys.stderr)
        return 1
    path.write_text(text.replace(OLD, NEW, 1), encoding="utf-8")
    print(f"patched mapping origin to the first pose: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
