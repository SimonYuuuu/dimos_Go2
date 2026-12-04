#!/usr/bin/env python3
"""Print shell exports for the time window covering keyframes [lo, hi)."""

from __future__ import annotations

import sys

from dimos.memory.cli.dataset import open_store
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.navigation.go2.loop_closure.pgo import PGOState, _obs_to_pose3
from dimos.navigation.go2.loop_closure.pgo_map import LIVE_PGO


def main() -> int:
    if len(sys.argv) != 4:
        print("usage: kf_skip_window.py DB LO HI", file=sys.stderr)
        return 2
    db, lo_s, hi_s = sys.argv[1], sys.argv[2], sys.argv[3]
    lo, hi = int(lo_s), int(hi_s)
    PGOState._search_for_loops = lambda self: None  # type: ignore[method-assign]
    state = PGOState(LIVE_PGO)
    for obs in open_store(db).stream("lidar", PointCloud2):
        pose = obs.pose
        if pose is None or pose.position.is_zero() or pose.orientation.is_zero():
            continue
        state.process(_obs_to_pose3(obs), obs.ts, obs.data)
    n = len(state._key_poses)
    if lo < 0 or hi > n or lo >= hi:
        print(f"bad range [{lo},{hi}) for {n} keyframes", file=sys.stderr)
        return 1
    ts_lo = float(state._key_poses[lo].timestamp)
    # exclusive end: use the timestamp of keyframe hi (first kept after the gap)
    ts_hi = float(state._key_poses[hi].timestamp) if hi < n else float(state._key_poses[-1].timestamp) + 1e-3
    print(f'export DIMOS_SKIP_KF_LO={lo}')
    print(f'export DIMOS_SKIP_KF_HI={hi}')
    print(f'export DIMOS_SKIP_TS_LO={ts_lo:.9f}')
    print(f'export DIMOS_SKIP_TS_HI={ts_hi:.9f}')
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
