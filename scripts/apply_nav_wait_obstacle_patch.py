#!/usr/bin/env python3
"""Stop on an obstacle and wait. Do not plan a path around it.

When the path ahead is blocked, the planner used to compute a new route around
the obstacle. This keeps the path that was already issued, publishes a stop,
and starts that same path again only after the obstacle has left it.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_NAV_WAIT_OBSTACLE_V1"


def edit(path: Path, pairs: list[tuple[str, str]]) -> None:
    text = path.read_text(encoding="utf-8")
    if MARKER in text:
        print(f"already patched: {path.name} {MARKER}")
        return
    for old, new in pairs:
        count = text.count(old)
        if count != 1:
            raise SystemExit(f"{path.name}: anchor found {count} times: {old[:60]!r}")
        text = text.replace(old, new, 1)
    path.write_text(text, encoding="utf-8")
    print(f"patched {path.name} -> {MARKER}")


def main() -> None:
    default = (
        Path(__file__).resolve().parents[1]
        / "simulation_legacy/.venv/lib/python3.12/site-packages"
    )
    site = Path(sys.argv[1]) if len(sys.argv) > 1 else default
    planner = site / "dimos/navigation/go2/replanning_a_star/global_planner.py"
    edit(
        planner,
        [
            (
                """            # DIMOS_NAV_OBSTACLE_HOLD_V1
            hold_until = getattr(self, "_obstacle_hold_until", 0.0)
            if hold_until and time.perf_counter() >= hold_until:
                self._obstacle_hold_until = 0.0
                with self._lock:  # DIMOS_NAV_HOLD_GUARD_V1
                    held_goal = self._current_goal
                    held_odom = self._current_odom
                if held_goal is not None and held_odom is not None:
                    logger.info("Obstacle hold ended. Planning again.")
                    try:
                        self._replan_path()
                    except Exception:
                        logger.exception("Replan after obstacle hold failed")
                last_stuck_check = time.perf_counter()
                continue
""",
                """            # DIMOS_NAV_WAIT_OBSTACLE_V1 — stay on the path; do not steer around.
            if getattr(self, "_wait_obstacle", False):
                held = getattr(self, "_held_path", None)
                clear = False
                if held is not None:
                    try:
                        from dimos.navigation.go2.replanning_a_star.path_clearance import PathClearance

                        grid = self._navigation_map.binary_costmap
                        if grid is not None and getattr(grid, "grid", None) is not None and grid.grid.size:
                            clearance = PathClearance(self._local_planner._robot_width, held)
                            clearance.update_costmap(grid)
                            clear = not clearance.is_obstacle_ahead()
                    except Exception:
                        clear = False
                now = time.perf_counter()
                if now - getattr(self, "_wait_note_at", 0.0) >= 0.5:
                    self._wait_note_at = now
                    _raw = __import__("os").environ.get("PATROL_PATH_WAIT_FILE", "")
                    if _raw:
                        try:
                            __import__("pathlib").Path(_raw).write_text(
                                __import__("json").dumps({"waiting": not clear, "t": time.time()})
                            )
                        except OSError:
                            pass
                if clear and held is not None:
                    self._wait_obstacle = False
                    logger.info("Obstacle left the path. Continuing the same path.")
                    self.path.on_next(held)
                    self._local_planner.start_planning(held)
                last_stuck_check = time.perf_counter()
                continue
""",
            ),
            (
                """        elif stop_message == "obstacle_found":
            logger.info("Replanning path due to obstacle found.")
            # DIMOS_NAV_OBSTACLE_HOLD_V1
            self._replan_path()  # DIMOS_NAV_SMOOTH_V1: hold only if the new path is blocked
""",
                """        elif stop_message == "obstacle_found":
            # DIMOS_NAV_WAIT_OBSTACLE_V1 — stop; resume this path when it is clear.
            self._wait_obstacle = True
            logger.info("Obstacle on the path. Stopped until it clears.")
""",
            ),
            (
                """        holding = time.perf_counter() < getattr(self, "_obstacle_hold_until", 0.0)
        if blocked:
            if blocked:
                self._obstacle_hold_until = time.perf_counter() + 1.5
            logger.info(
                "Holding: mapped obstacle on the path."
                if blocked
                else "Obstacle hold: staying stopped."
            )
            self.path.on_next(Path())
            return
""",
                """        if blocked:  # DIMOS_NAV_WAIT_OBSTACLE_V1 — keep this path; do not plan around it.
            self._held_path = resampled_path
            self._wait_obstacle = True
            logger.info("Holding: obstacle on the path. Waiting for it to leave.")
            self.path.on_next(Path())
            return
""",
            ),
            (
                """        self.path.on_next(resampled_path)

        self._local_planner.start_planning(resampled_path)
""",
                """        self._held_path = resampled_path  # DIMOS_NAV_WAIT_OBSTACLE_V1
        self._wait_obstacle = False
        self.path.on_next(resampled_path)

        self._local_planner.start_planning(resampled_path)
""",
            ),
        ],
    )


if __name__ == "__main__":
    main()
