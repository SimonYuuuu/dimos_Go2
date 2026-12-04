#!/usr/bin/env python3
"""Start/end densify + corridor-local loop share + early return omit (V5).

V1 full-path share cleaned the corridor but smeared the left wall.
V2/V3 densify+corridor share left residual ~0.25–1 m doubles in .pc2
(loaded_map). Live global_map during patrol looks thin because it is a
fresh accumulation at localized poses — not the offline pc2.

V5:
1) Denser keyframes only at departure / return (0.20 m / 6°).
2) Return-to-start loops detected by *spatial* proximity of the target to
   the first keyframe; movable set = free tail ∪ frames within 10 m of
   start; those frames are unfixed so a prior mid-loop cannot freeze the
   corridor; source is pinned onto the ICP pose.
3) Near the start, omit revisiting clouds earlier on the late return
    (travel-gated), not only after loop detection, so pre-loop return clouds
    cannot paint a second sheet into .pc2.
4) Return-to-start loops with an unusually large source correction are
    ignored to avoid injecting a meter-scale tail pull into the start zone.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

MARKER = "DIMOS_LOOP_DENSE_ENDS_V5"

IS_KF_NEW = '''    def _is_keyframe(self, local_pose: gtsam.Pose3) -> bool:
    # DIMOS_LOOP_DENSE_ENDS_V5 — denser samples at departure and on return only.
        if not self._key_poses:
            return True
        delta = self._key_poses[-1].local.inverse().compose(local_pose)
        delta_trans = float(np.linalg.norm(np.asarray(delta.translation())))
        R = delta.rotation().matrix()
        cos_theta = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
        delta_deg = float(np.degrees(np.arccos(cos_theta)))
        trans_lim = float(self._cfg.key_pose_delta_trans)
        deg_lim = float(self._cfg.key_pose_delta_deg)
        t0 = np.asarray(self._key_poses[0].local.translation(), dtype=float).reshape(3)
        t1 = np.asarray(local_pose.translation(), dtype=float).reshape(3)
        travel = float(getattr(self, "_travel", 0.0))
        step = self._key_poses[-1].local.inverse().compose(local_pose)
        travel_now = travel + float(np.linalg.norm(np.asarray(step.translation())))
        near_start = float(np.linalg.norm(t1[:2] - t0[:2])) < 8.0
        if travel_now < 12.0 or (travel_now > 20.0 and near_start):
            trans_lim = min(trans_lim, 0.20)
            deg_lim = min(deg_lim, 6.0)
        return delta_trans > trans_lim or delta_deg > deg_lim
'''

SHARE_NEW = '''    def _share_loop_drift(self, loop: _LoopPair) -> tuple[float, int]:
        """Share the gap across keyframes not yet fixed, then mark them fixed.

        A frame a previous loop already moved stays put. The free tail, from
        the last fixed frame to this one, splits the gap evenly.

        DIMOS_LOOP_DENSE_ENDS_V5 — return-to-start (target near kf0, source late)
        also moves every frame within 10 m of the start, unfixing them first,
        and pins the source onto the ICP-refined pose. Meter-scale return
        jumps are ignored.
        """
        gtsam = self._gtsam
        fixed = self._loop_fixed()
        source = loop.source
        target = int(loop.target)
        anchor = 0
        for i in range(source, -1, -1):
            if i in fixed:
                anchor = i
                break
        refined = self._key_poses[loop.target].optimized.compose(loop.offset)
        current = self._key_poses[source].optimized
        gap_m = float(
            np.linalg.norm(np.asarray(refined.translation()) - np.asarray(current.translation()))
        )
        xi = np.asarray(gtsam.Pose3.Logmap(refined.compose(current.inverse())), dtype=float)

        n = len(self._key_poses)
        t0 = np.asarray(self._key_poses[0].optimized.translation(), dtype=float).reshape(3)[:2]
        tgt_xy = np.asarray(self._key_poses[target].optimized.translation(), dtype=float).reshape(3)[:2]
        return_to_start = (
            float(np.linalg.norm(tgt_xy - t0)) < 8.0
            and source >= max(target + 30, int(0.65 * n))
        )
        if return_to_start:
            if gap_m > 0.9:
                # Large return jumps tend to thicken the start/end wall.
                return 0.0, 0
            movable: list[int] = []
            for i in range(target + 1, source + 1):
                ti = np.asarray(
                    self._key_poses[i].optimized.translation(), dtype=float
                ).reshape(3)[:2]
                near = float(np.linalg.norm(ti - t0)) < 10.0
                in_free_tail = i > anchor
                if near or in_free_tail:
                    movable.append(i)
                    fixed.discard(i)
            movable = sorted(set(movable))
            if not movable:
                return 0.0, 0
            for k, i in enumerate(movable):
                alpha = (k + 1) / len(movable)
                self._key_poses[i].optimized = gtsam.Pose3.Expmap(xi * alpha).compose(
                    self._key_poses[i].optimized
                )
                fixed.add(i)
            self._key_poses[source].optimized = refined
            fixed.add(source)
            fixed.add(target)
            return gap_m, len(movable)

        span = source - anchor
        if span < 1:
            return 0.0, 0
        for i in range(anchor + 1, source + 1):
            alpha = (i - anchor) / span
            self._key_poses[i].optimized = gtsam.Pose3.Expmap(xi * alpha).compose(
                self._key_poses[i].optimized
            )
            fixed.add(i)
        fixed.add(anchor)
        return gap_m, span
'''

OMIT_OLD_MARKERS = (
    "DIMOS_LOOP_OMIT_DIST_V1",
    "DIMOS_LOOP_OMIT_DIST_V2",
)

OMIT_NEW = '''    def omit_map_points(self) -> bool:
        # DIMOS_LOOP_OMIT_DIST_V3 / DIMOS_LOOP_DENSE_ENDS_V5 —
        # near the start corridor omit within 1.2 m on the late return so a
        # drifted pass cannot paint a second sheet before first loop detect.
        # Elsewhere keep the 0.5 m rule.
        if len(self._optimized) < 2:
            return False
        here = np.asarray(self._optimized[-1, :2, 3], dtype=float)
        t0 = np.asarray(self._key_poses[0].optimized.translation(), dtype=float).reshape(3)[:2]
        dist0 = float(np.linalg.norm(here - t0))
        travel = float(getattr(self, "_travel", 0.0))
        loop_active = self._last_loop_ts is not None
        late_return = travel > 20.0 and dist0 < 12.0
        if not (loop_active or late_return):
            return False
        if dist0 < 10.0:
            thresh = 1.2 if late_return else 1.0
        else:
            thresh = 0.5
        kept = [
            i
            for i, kp in enumerate(self._key_poses[:-1])
            if getattr(kp, "keep_cloud", True)
        ]
        if not kept:
            return False
        pts = self._optimized[np.asarray(kept), :2, 3]
        if float(np.min(np.linalg.norm(pts - here, axis=1))) <= thresh:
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
            if float(np.linalg.norm(here - (p + t * d))) <= thresh:
                return True
        return False
'''


def _replace_method(text: str, method_name: str, new_block: str) -> str | None:
    """Replace a method definition through the next def at the same indent."""
    pat = re.compile(
        rf"(^[ \t]*def {re.escape(method_name)}\(self.*?\n)(?:^[ \t]+.*\n|[ \t]*\n)*?(?=^[ \t]*def |\Z)",
        re.MULTILINE,
    )
    m = pat.search(text)
    if not m:
        return None
    # Ensure new_block ends with a newline
    if not new_block.endswith("\n"):
        new_block += "\n"
    if not new_block.endswith("\n\n"):
        # keep one blank line before next def if original had structure
        pass
    return text[: m.start()] + new_block + ("\n" if not new_block.endswith("\n") else "") + text[m.end() :]


def main() -> int:
    target = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else Path(__file__).resolve().parents[1]
        / "simulation_legacy/.venv/lib/python3.10/site-packages"
        / "dimos/navigation/go2/loop_closure/pgo.py"
    )
    if target.is_dir():
        target = target / "dimos/navigation/go2/loop_closure/pgo.py"
    if not target.is_file():
        print(f"not found: {target}", file=sys.stderr)
        return 1
    text = target.read_text(encoding="utf-8")
    if MARKER in text and "OMIT_DIST_V3" in text and "jumps are ignored" in text:
        print(f"already patched: {target}")
        return 0

    new_text = _replace_method(text, "_is_keyframe", IS_KF_NEW)
    if new_text is None:
        print("_is_keyframe not found", file=sys.stderr)
        return 1
    text = new_text

    new_text = _replace_method(text, "_share_loop_drift", SHARE_NEW)
    if new_text is None:
        print("_share_loop_drift not found", file=sys.stderr)
        return 1
    text = new_text

    new_text = _replace_method(text, "omit_map_points", OMIT_NEW)
    if new_text is None:
        print("omit_map_points not found", file=sys.stderr)
        return 1
    text = new_text

    # Fix accidental missing newline before _sync_live_edges if present
    text = text.replace("return gap_m, span\n    def _sync_live_edges", "return gap_m, span\n\n    def _sync_live_edges")

    for old in (
        "DIMOS_LOOP_DENSE_ENDS_V1",
        "DIMOS_LOOP_DENSE_ENDS_V2",
        "DIMOS_LOOP_DENSE_ENDS_V3",
        "DIMOS_LOOP_DENSE_ENDS_V4",
    ):
        text = text.replace(old, MARKER)
    if MARKER not in text:
        text = text.replace(
            "DIMOS_LOOP_SHARE_V1 / DIMOS_LOOP_FIXED_V1",
            f"{MARKER} / DIMOS_LOOP_SHARE_V1 / DIMOS_LOOP_FIXED_V1",
            1,
        )

    target.write_text(text, encoding="utf-8")
    print(f"patched {target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
