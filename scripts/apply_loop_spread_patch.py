#!/usr/bin/env python3
"""Share a mapping-loop correction across the whole trajectory.

The 0.30 score is only a coarse filter. A loop needs three consecutive
keyframes that each match the old map, plus one rigid correction that keeps
their odometry relatives and lands all three on those matches (within 0.12 m
and 5 degrees). Confidence weights that correction; it does not pick a frame.
The pose gap is then divided across the keyframes that are not yet fixed.
A match must be more than 20 keyframes earlier; there is no time cooldown.
Another loop must still walk 5 m, and it can move only the keyframes added
since. While a loop is active, a pose within 0.5 m of the earlier trajectory
adds no cloud. Points resume once the robot is farther than that from the
path already in the map.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_LOOP_SHARE_V1"
FIXED_MARKER = "DIMOS_LOOP_FIXED_V1"

WIDE_ICP = """            # DIMOS_LOOP_SPREAD_V1 — a frame inside the 3 m gate must be able to see the old wall.
            max_dist=self._cfg.loop_search_radius,
"""

NARROW_ICP = """            max_dist=self._cfg.max_icp_correspondence_dist,
"""

SHARE_UPDATE = '''    def _smooth_and_update(self, loop: _LoopPair | None) -> None:
        # DIMOS_LOOP_SHARE_V1 / DIMOS_LOOP_FIXED_V1 — share a loop, then freeze those frames.
        if loop is not None:
            self._share_match_over_trajectory(loop)
        has_loop = self._search_premap() or loop is not None
        self._flush(self._cfg.loop_closure_extra_iterations if has_loop else 0)

    def _share_match_over_trajectory(self, loop: _LoopPair) -> None:
        """Move every keyframe by gap/N and keep each odom step at that share.

        The new frame is not pinned. A 3 m gap over 10 frames changes each
        consecutive step by 0.3 m, so a short run of frames still fits.
        """
        gap_m, frames = self._share_loop_drift(loop)
        if frames < 1:
            return
        self._sync_live_edges()
        cfg = self._cfg
        cov = np.diag(
            [
                cfg.odom_rot_var,
                cfg.odom_rot_var,
                cfg.odom_rot_var,
                cfg.odom_trans_var_xy,
                cfg.odom_trans_var_xy,
                cfg.odom_trans_var_z,
            ]
        )
        measured = np.asarray(
            self._key_poses[loop.target]
            .optimized.between(self._key_poses[loop.source].optimized)
            .matrix()
        )
        self._add_edge(
            _Edge(self._p + loop.target, self._p + loop.source, measured, cov, "live")
        )
        logger.info(
            "Loop shared over trajectory",
            source=loop.source,
            target=loop.target,
            gap_m=round(gap_m, 3),
            per_frame_m=round(gap_m / frames, 3) if frames else 0.0,
            frames=frames,
        )
        self._reoptimize_shared()

    def _loop_fixed(self) -> set[int]:
        # DIMOS_LOOP_FIXED_SET_V1 — the set must not share the method name.
        fixed = getattr(self, "_loop_fixed_idxs", None)
        if fixed is None:
            fixed = set()
            self._loop_fixed_idxs = fixed
        return fixed

    def _share_loop_drift(self, loop: _LoopPair) -> tuple[float, int]:
        """Share the gap across keyframes not yet fixed, then mark them fixed.

        A frame a previous loop already moved stays put. The free tail, from
        the last fixed frame to this one, splits the gap evenly.
        """
        gtsam = self._gtsam
        fixed = self._loop_fixed()
        source = loop.source
        anchor = 0
        for i in range(source, -1, -1):
            if i in fixed:
                anchor = i
                break
        span = source - anchor
        if span < 1:
            return 0.0, 0
        refined = self._key_poses[loop.target].optimized.compose(loop.offset)
        current = self._key_poses[source].optimized
        gap_m = float(
            np.linalg.norm(np.asarray(refined.translation()) - np.asarray(current.translation()))
        )
        xi = np.asarray(gtsam.Pose3.Logmap(refined.compose(current.inverse())), dtype=float)
        for i in range(anchor + 1, source + 1):
            alpha = (i - anchor) / span
            self._key_poses[i].optimized = gtsam.Pose3.Expmap(xi * alpha).compose(
                self._key_poses[i].optimized
            )
            fixed.add(i)
        fixed.add(anchor)
        return gap_m, span

    def _sync_live_edges(self) -> None:
        """Store the shared relatives so the solver cannot pull a frame back out."""
        for edge in self._edges:
            if edge.kind != "live":
                continue
            i = edge.a - self._p
            j = edge.b - self._p
            if not (0 <= i < len(self._key_poses) and 0 <= j < len(self._key_poses)):
                continue
            edge.measured = np.asarray(
                self._key_poses[i].optimized.between(self._key_poses[j].optimized).matrix()
            )

    def omit_map_points(self) -> bool:
        # DIMOS_LOOP_OMIT_DIST_V1 — within 0.5 m of the earlier trajectory, add no cloud.
        if self._last_loop_ts is None or len(self._optimized) < 2:
            return False
        here = np.asarray(self._optimized[-1, :2, 3], dtype=float)
        kept = [
            i
            for i, kp in enumerate(self._key_poses[:-1])
            if getattr(kp, "keep_cloud", True)
        ]
        if not kept:
            return False
        pts = self._optimized[np.asarray(kept), :2, 3]
        if float(np.min(np.linalg.norm(pts - here, axis=1))) <= 0.5:
            return True
        for a, b in zip(kept, kept[1:]):
            if b != a + 1:
                continue
            p = self._optimized[a, :2, 3]
            q = self._optimized[b, :2, 3]
            d = q - p
            span = float(d @ d)
            if span < 1e-8:
                continue
            t = float(np.clip(((here - p) @ d) / span, 0.0, 1.0))
            if float(np.linalg.norm(here - (p + t * d))) <= 0.5:
                return True
        return False

    def _reoptimize_shared(self) -> None:
        """Load the shared poses. Measurements already match, so this does not re-pin."""
        gtsam = self._gtsam
        self._isam2 = self._new_isam2()
        self._graph = gtsam.NonlinearFactorGraph()
        self._values = gtsam.Values()
        if self._premap is not None:
            self._graph.add(self._premap_pin())
            for j, pose in enumerate(self._premap_poses):
                self._values.insert(j, gtsam.Pose3(pose))
        elif self._key_poses:
            self._graph.add(self._live_gauge(self._key_poses[0].optimized))
        # DIMOS_LOOP_FIXED_V1 — a frame adjusted by a loop no longer moves.
        pinned = gtsam.noiseModel.Diagonal.Variances(np.full(6, 1e-12))
        for i in sorted(self._loop_fixed()):
            if self._premap is None and i == 0:
                continue
            if not (0 <= i < len(self._key_poses)):
                continue
            self._graph.add(
                gtsam.PriorFactorPose3(self._p + i, self._key_poses[i].optimized, pinned)
            )
        for edge in self._edges:
            self._graph.add(self._factor(edge))
        for i, kp in enumerate(self._key_poses):
            self._values.insert(self._p + i, kp.optimized)
        self._flush(4)
'''


def _replace_methods(text: str) -> str:
    start = text.find("    def _smooth_and_update(")
    end = text.find("    def _flush(", start)
    if start < 0 or end < 0:
        raise RuntimeError("loop update methods were not found")
    return text[:start] + SHARE_UPDATE + "\n" + text[end:]


COOLDOWN_OLD = "min_loop_detect_duration: float = 5.0"
COOLDOWN_NEW = "min_loop_detect_duration: float = 20.0  # DIMOS_LOOP_COOLDOWN_V1"


def _apply_cooldown(text: str) -> str:
    """After a loop, skip further loops for 20 s, about one run of keyframes."""
    if "DIMOS_LOOP_COOLDOWN_V1" in text:
        return text
    if text.count(COOLDOWN_OLD) != 1:
        raise RuntimeError("loop cooldown default was not the expected 5 s")
    return text.replace(COOLDOWN_OLD, COOLDOWN_NEW, 1)


TRAVEL_GATE = """        if (
            self._last_loop_ts is not None
            and cur_ts - self._last_loop_ts < self._cfg.min_loop_detect_duration
        ):
            return None

        cur_idx = len(self._key_poses) - 1
"""

TRAVEL_GATE_NEW = """        if (
            self._last_loop_ts is not None
            and cur_ts - self._last_loop_ts < self._cfg.min_loop_detect_duration
        ):
            return None
        # DIMOS_LOOP_TRAVEL_V1 — also wait until the robot has walked 5 m.
        if self._last_loop_ts is not None and getattr(self, "_travel", 0.0) - getattr(
            self, "_loop_travel_at", 0.0
        ) < 5.0:
            return None

        cur_idx = len(self._key_poses) - 1
"""

TRAVEL_MARK = """        self._last_loop_ts = cur_ts
        logger.info(
            "Loop closure detected",
"""

TRAVEL_MARK_NEW = """        self._last_loop_ts = cur_ts
        self._loop_travel_at = getattr(self, "_travel", 0.0)
        logger.info(
            "Loop closure detected",
"""

TRAVEL_STEP = """        optimized = self._world_correction.compose(local_pose)

        self._values.insert(key, optimized)
"""

TRAVEL_STEP_NEW = """        optimized = self._world_correction.compose(local_pose)
        # DIMOS_LOOP_TRAVEL_V1 — path length since the previous loop.
        if idx == 0:
            self._travel = 0.0
        else:
            step = self._key_poses[-1].local.inverse().compose(local_pose)
            self._travel = getattr(self, "_travel", 0.0) + float(
                np.linalg.norm(np.asarray(step.translation()))
            )

        self._values.insert(key, optimized)
"""

OMIT_OLD = """        body = apply(np.linalg.inv(local[-1]), cloud.points_f32()).astype(np.float32)
        self._buckets[-1].add_frame(PointCloud2.from_numpy(body, timestamp=cloud.ts))
"""

OMIT_NEW = """        body = apply(np.linalg.inv(local[-1]), cloud.points_f32()).astype(np.float32)
        # DIMOS_LOOP_OMIT_V1 — in a loop, keep the pose and do not thicken the map.
        if self.pgo.omit_map_points():
            self.pgo._key_poses[-1].keep_cloud = False
        else:
            self.pgo._key_poses[-1].keep_cloud = True
            self._buckets[-1].add_frame(PointCloud2.from_numpy(body, timestamp=cloud.ts))
"""


TRIO_MARKER = "DIMOS_LOOP_TRIO_V2"

TRIO_SEARCH = '''    def _search_for_loops(self) -> _LoopPair | None:
        # DIMOS_LOOP_TRIO_V1 — 0.30 only filters. Three frames must share one correction.
        if len(self._key_poses) < self._cfg.min_keyframes_for_loop_search:
            return None

        cur_ts = self._key_poses[-1].timestamp
        # DIMOS_LOOP_FRAME_GAP_V1 — no time cooldown. The match must be >20 keyframes back.
        # DIMOS_LOOP_TRAVEL_V1 — also wait until the robot has walked 5 m.
        if self._last_loop_ts is not None and getattr(self, "_travel", 0.0) - getattr(
            self, "_loop_travel_at", 0.0
        ) < 5.0:
            return None

        cur_idx = len(self._key_poses) - 1
        if cur_idx < 2:
            return None
        current = self._match_frame_to_map(cur_idx)
        if current is None:
            return None
        earlier = []
        for idx in (cur_idx - 2, cur_idx - 1):
            hit = self._match_frame_to_map(idx)
            if hit is None:
                logger.info(
                    "Loop trio incomplete",
                    source=cur_idx,
                    score=round(current[3], 4),
                )
                return None
            earlier.append(hit)
        fused = self._fuse_trio([*earlier, current])
        if fused is None:
            return None
        refined, loop_idx, score, residual_m, residual_deg = fused

        offset = self._key_poses[loop_idx].optimized.between(refined)
        self._last_loop_ts = cur_ts
        self._loop_travel_at = getattr(self, "_travel", 0.0)
        logger.info(
            "Loop closure detected",
            source=cur_idx,
            target=loop_idx,
            score=round(score, 4),
            trio_residual_m=round(residual_m, 3),
            trio_residual_deg=round(residual_deg, 2),
        )
        return _LoopPair(source=cur_idx, target=loop_idx, offset=offset, score=score)

    def _match_frame_to_map(self, idx: int) -> tuple | None:
        """Coarse ICP of one keyframe against the nearest older cloud within 3 m."""
        dist = np.linalg.norm(
            self._optimized[:, :3, 3] - self._optimized[idx, :3, 3], axis=1
        )
        # DIMOS_LOOP_FRAME_GAP_V1 — more than 20 keyframes earlier, not 20 seconds.
        far = np.arange(len(dist)) <= idx - 21
        dist[~far | (dist > self._cfg.loop_search_radius)] = np.inf
        if not np.isfinite(dist).any():
            return None
        loop_idx = int(np.argmin(dist))
        icp_tf, fitness = _icp(
            self._get_submap(idx, 0),
            self._get_submap(loop_idx, self._cfg.loop_submap_half_range),
            max_iter=self._cfg.max_icp_iterations,
            max_dist=self._cfg.max_icp_correspondence_dist,
            min_inliers=self._cfg.min_icp_inliers,
        )
        if fitness > self._cfg.loop_score_thresh:
            return None
        refined = _transform_to_pose3(icp_tf).compose(self._key_poses[idx].optimized)
        return idx, loop_idx, refined, float(fitness)

    def _fuse_trio(self, matched: list) -> tuple | None:
        """One correction that keeps the three odom relatives and fits every match.

        Confidence is the weight. A frame is not chosen for having the best score.
        """
        gtsam = self._gtsam
        trans_limit = 0.12  # DIMOS_LOOP_TRIO_V2 — reject marginal 84-style doubles
        rot_limit_deg = 5.0
        corrections = []
        weights = []
        for idx, _target, refined, fitness in matched:
            current = self._key_poses[idx].optimized
            corrections.append(refined.compose(current.inverse()))
            weights.append(1.0 / max(float(fitness), 1e-4))
        mean = corrections[0]
        for _ in range(8):
            acc = np.zeros(6)
            wsum = 0.0
            for correction, weight in zip(corrections, weights, strict=True):
                xi = np.asarray(
                    gtsam.Pose3.Logmap(correction.compose(mean.inverse())), dtype=float
                ).reshape(6)
                acc += weight * xi
                wsum += weight
            step = acc / wsum
            mean = gtsam.Pose3.Expmap(step).compose(mean)
            if float(np.linalg.norm(step)) < 1e-8:
                break
        residual_m = 0.0
        residual_deg = 0.0
        for idx, _target, refined, _fitness in matched:
            predicted = mean.compose(self._key_poses[idx].optimized)
            trans = float(
                np.linalg.norm(
                    np.asarray(refined.translation()) - np.asarray(predicted.translation())
                )
            )
            xi = np.asarray(
                gtsam.Pose3.Logmap(refined.compose(predicted.inverse())), dtype=float
            ).reshape(6)
            rot = float(np.degrees(np.linalg.norm(xi[:3])))
            residual_m = max(residual_m, trans)
            residual_deg = max(residual_deg, rot)
        if residual_m > trans_limit or residual_deg > rot_limit_deg:
            logger.info(
                "Loop trio refused",
                source=matched[-1][0],
                targets=",".join(str(hit[1]) for hit in matched),
                scores=",".join(f"{hit[3]:.4f}" for hit in matched),
                residual_m=round(residual_m, 3),
                residual_deg=round(residual_deg, 2),
            )
            return None
        idx, loop_idx, _refined, _fitness = matched[-1]
        refined = mean.compose(self._key_poses[idx].optimized)
        score = max(hit[3] for hit in matched)
        return refined, loop_idx, score, residual_m, residual_deg

'''


FIXED_SET_OLD = '''    def _loop_fixed(self) -> set[int]:
        fixed = getattr(self, "_loop_fixed", None)
        if fixed is None:
            fixed = set()
            self._loop_fixed = fixed
        return fixed
'''

FIXED_SET_NEW = '''    def _loop_fixed(self) -> set[int]:
        # DIMOS_LOOP_FIXED_SET_V1 — the set must not share the method name.
        fixed = getattr(self, "_loop_fixed_idxs", None)
        if fixed is None:
            fixed = set()
            self._loop_fixed_idxs = fixed
        return fixed
'''


def _apply_fixed_set(text: str) -> str:
    """Keep the fixed-frame set off the method name so the first loop can run."""
    if "DIMOS_LOOP_FIXED_SET_V1" in text:
        return text
    if FIXED_SET_OLD not in text:
        raise RuntimeError("fixed-frame set accessor was not found")
    return text.replace(FIXED_SET_OLD, FIXED_SET_NEW, 1)


def _apply_trio(text: str) -> str:
    """Accept a loop only when three frames agree on one rigid correction."""
    if TRIO_MARKER in text:
        return text
    # Upgrade in place if an older trio block is already patched.
    if "DIMOS_LOOP_TRIO_V1" in text and "trans_limit = 0.15" in text:
        return text.replace("DIMOS_LOOP_TRIO_V1", TRIO_MARKER, 1).replace(
            "trans_limit = 0.15",
            "trans_limit = 0.12  # DIMOS_LOOP_TRIO_V2 — reject marginal 84-style doubles",
            1,
        )
    start = text.find("    def _search_for_loops(")
    end = text.find("    def _smooth_and_update(", start)
    if start < 0 or end < 0:
        raise RuntimeError("loop search method was not found")
    return text[:start] + TRIO_SEARCH + text[end:]


def _apply_travel(text: str) -> str:
    if "DIMOS_LOOP_TRAVEL_V1" in text:
        return text
    if TRAVEL_GATE not in text or TRAVEL_MARK not in text or TRAVEL_STEP not in text:
        raise RuntimeError("loop travel anchors were not found")
    return (
        text.replace(TRAVEL_GATE, TRAVEL_GATE_NEW, 1)
        .replace(TRAVEL_MARK, TRAVEL_MARK_NEW, 1)
        .replace(TRAVEL_STEP, TRAVEL_STEP_NEW, 1)
    )


def _apply_frame_gap(text: str) -> str:
    """Drop the loop time cooldown and require more than 20 keyframes of separation."""
    if "DIMOS_LOOP_FRAME_GAP_V1" in text:
        return text
    old_wait = """        cur_ts = self._key_poses[-1].timestamp
        if (
            self._last_loop_ts is not None
            and cur_ts - self._last_loop_ts < self._cfg.min_loop_detect_duration
        ):
            return None
        # DIMOS_LOOP_TRAVEL_V1 — also wait until the robot has walked 5 m.
"""
    new_wait = """        cur_ts = self._key_poses[-1].timestamp
        # DIMOS_LOOP_FRAME_GAP_V1 — no time cooldown. The match must be >20 keyframes back.
        # DIMOS_LOOP_TRAVEL_V1 — also wait until the robot has walked 5 m.
"""
    old_age = """        cur_ts = self._key_poses[idx].timestamp
        dist = np.linalg.norm(
            self._optimized[:, :3, 3] - self._optimized[idx, :3, 3], axis=1
        )
        old = np.abs(cur_ts - self._stamps) > self._cfg.loop_time_thresh
        dist[~old | (dist > self._cfg.loop_search_radius)] = np.inf
        dist[idx:] = np.inf
"""
    new_age = """        dist = np.linalg.norm(
            self._optimized[:, :3, 3] - self._optimized[idx, :3, 3], axis=1
        )
        # DIMOS_LOOP_FRAME_GAP_V1 — more than 20 keyframes earlier, not 20 seconds.
        far = np.arange(len(dist)) <= idx - 21
        dist[~far | (dist > self._cfg.loop_search_radius)] = np.inf
"""
    if old_wait not in text or old_age not in text:
        raise RuntimeError("loop time gates were not found")
    return text.replace(old_wait, new_wait, 1).replace(old_age, new_age, 1)


def _apply_omit_dist(text: str) -> str:
    """Skip clouds within 0.5 m of the trajectory already in the map."""
    if "DIMOS_LOOP_OMIT_DIST_V1" in text:
        return text
    start = text.find("    def omit_map_points(")
    end = text.find("    def _reoptimize_shared(", start)
    if start < 0 or end < 0:
        raise RuntimeError("map-point omit method was not found")
    method = '''    def omit_map_points(self) -> bool:
        # DIMOS_LOOP_OMIT_DIST_V1 — within 0.5 m of the earlier trajectory, add no cloud.
        if self._last_loop_ts is None or len(self._optimized) < 2:
            return False
        here = np.asarray(self._optimized[-1, :2, 3], dtype=float)
        kept = [
            i
            for i, kp in enumerate(self._key_poses[:-1])
            if getattr(kp, "keep_cloud", True)
        ]
        if not kept:
            return False
        pts = self._optimized[np.asarray(kept), :2, 3]
        if float(np.min(np.linalg.norm(pts - here, axis=1))) <= 0.5:
            return True
        for a, b in zip(kept, kept[1:]):
            if b != a + 1:
                continue
            p = self._optimized[a, :2, 3]
            q = self._optimized[b, :2, 3]
            d = q - p
            span = float(d @ d)
            if span < 1e-8:
                continue
            t = float(np.clip(((here - p) @ d) / span, 0.0, 1.0))
            if float(np.linalg.norm(here - (p + t * d))) <= 0.5:
                return True
        return False

'''
    return text[:start] + method + text[end:]


def _apply_omit(site: Path) -> None:
    path = site / "dimos/navigation/go2/loop_closure/pgo_map.py"
    if not path.is_file():
        raise RuntimeError(f"not found: {path}")
    text = path.read_text(encoding="utf-8")
    if "DIMOS_LOOP_OMIT_V1" in text:
        return
    if OMIT_OLD not in text:
        raise RuntimeError("map point insertion anchor was not found")
    path.write_text(text.replace(OMIT_OLD, OMIT_NEW, 1), encoding="utf-8")
    print(f"patched map to skip points during a loop: {path}")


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
    original = text
    if FIXED_MARKER not in text:
        if "def _smooth_and_update(" not in text:
            print(f"{path}: loop update anchors were not found", file=sys.stderr)
            return 1
        text = _replace_methods(text).replace(WIDE_ICP, NARROW_ICP, 1)
        if MARKER not in text:
            print(f"{path}: share method was not installed", file=sys.stderr)
            return 1
    text = _apply_cooldown(text)
    text = _apply_travel(text)
    text = _apply_trio(text)
    text = _apply_fixed_set(text)
    text = _apply_omit_dist(text)
    text = _apply_frame_gap(text)
    if text != original:
        path.write_text(text, encoding="utf-8")
        print(f"patched loop share, 20 s cooldown, and 5 m travel: {path}")
    else:
        print(f"loop pose graph already patched: {path}")
    _apply_omit(site)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
