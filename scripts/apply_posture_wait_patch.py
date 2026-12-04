#!/usr/bin/env python3
"""Lie down for a scheduled wait, then stand up before the first patrol goal.

DimOS stays up, so the WebRTC link and the confirmed pose stay. Walk commands
are dropped while the dog is down and while it is rising: a Move stream cancels
StandDown the same way it cancels a remote StopMove. The patrol writes
PATROL_POSTURE_FILE; this thread is the only thing that stands the dog back up.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_POSTURE_WAIT_V1"

MOVE_OLD = """        if getattr(self, "_remote_stop", False):  # DIMOS_REMOTE_STOP_V1
            return
"""

MOVE_NEW = """        if getattr(self, "_remote_stop", False):  # DIMOS_REMOTE_STOP_V1
            return
        if getattr(self, "_posture_hold", False):  # DIMOS_POSTURE_WAIT_V1
            return
"""

CALL_OLD = """        if not self._enter_free_walk():  # DIMOS_FREEWALK_V1
            self.connection.balance_stand()

        if self.config.mode == Go2Mode.RAGE:
"""

CALL_NEW = """        if not self._enter_free_walk():  # DIMOS_FREEWALK_V1
            self.connection.balance_stand()

        self._watch_posture()  # DIMOS_POSTURE_WAIT_V1

        if self.config.mode == Go2Mode.RAGE:
"""

METHOD_ANCHOR = """    def _watch_lidar(self) -> None:
"""

METHOD = '''    def _watch_posture(self) -> None:
        """DIMOS_POSTURE_WAIT_V1 — lie down through a scheduled wait, stand when it ends."""
        import json
        import os
        import threading

        path = os.environ.get("PATROL_POSTURE_FILE", "").strip()
        if not path or not isinstance(self.connection, UnitreeWebRTCConnection):
            return
        conn = self.connection

        def hold_moves(hold: bool) -> None:
            conn._posture_hold = hold
            lock = getattr(conn, "_hold_lock", None)
            if lock is None:
                return
            with lock:
                conn._hold_moving = False
                conn._hold_zero_left = 0
                conn._hold_cmd = (0.0, 0.0, 0.0)

        def write(payload: dict) -> None:
            temporary = path + ".tmp"
            with open(temporary, "w", encoding="utf-8") as handle:
                json.dump(payload, handle)
            os.replace(temporary, path)

        def loop() -> None:
            seen = None
            down_at = 0.0
            while not self._camera_info_stop.is_set():
                try:
                    data = json.loads(open(path, encoding="utf-8").read())
                except (OSError, ValueError):
                    data = {}
                if not isinstance(data, dict):
                    data = {}
                request = data.get("request")
                if request == "down":
                    if seen != "down":
                        hold_moves(True)
                        seen = "down"
                        down_at = 0.0
                    if time.monotonic() - down_at >= 5.0:
                        try:
                            conn.sport_command(1003)
                        except Exception:
                            pass
                        try:
                            conn.liedown()
                        except Exception:
                            logger.exception("scheduled lie down failed")
                        down_at = time.monotonic()
                elif request == "up" and seen != "up":
                    hold_moves(True)
                    seen = "up"
                    ok = False
                    try:
                        stand_t0 = time.monotonic()
                        self.standup()
                        stood = bool(conn.wait_standing()) if hasattr(conn, "wait_standing") else True
                        if not stood:
                            logger.warning("scheduled stand: body not reported standing after 10 s")
                        else:
                            time.sleep(max(1.5, 3.0 - (time.monotonic() - stand_t0)))
                            if not self._enter_free_walk():
                                conn.balance_stand()
                            ok = True
                    except Exception:
                        logger.exception("scheduled stand up failed")
                        ok = False
                    if ok:
                        hold_moves(False)
                    write({"request": "up", "ready": ok})
                elif request in (None, "idle") and seen not in (None, "idle"):
                    seen = "idle"
                self._camera_info_stop.wait(0.25)

        threading.Thread(target=loop, name="posture-wait", daemon=True).start()

'''


def _replace_once(path: Path, old: str, new: str) -> None:
    text = path.read_text(encoding="utf-8")
    if MARKER in text and old not in text:
        return
    count = text.count(old)
    if count != 1:
        raise SystemExit(f"{path}: expected one match, found {count}")
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    site = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else repo / "simulation_legacy/.venv/lib/python3.12/site-packages"
    )
    connection = site / "dimos/robot/unitree/connection.py"
    go2 = site / "dimos/robot/unitree/go2/connection.py"
    if not connection.is_file() or not go2.is_file():
        print(f"not found: {connection if not connection.is_file() else go2}", file=sys.stderr)
        return 1
    _replace_once(connection, MOVE_OLD, MOVE_NEW)
    go2_text = go2.read_text(encoding="utf-8")
    if MARKER not in go2_text:
        if go2_text.count(CALL_OLD) != 1 or go2_text.count(METHOD_ANCHOR) != 1:
            print(f"{go2}: standup anchor not found once", file=sys.stderr)
            return 1
        go2_text = go2_text.replace(CALL_OLD, CALL_NEW, 1)
        go2_text = go2_text.replace(METHOD_ANCHOR, METHOD + METHOD_ANCHOR, 1)
        go2.write_text(go2_text, encoding="utf-8")
    print(f"patched posture wait: {connection.name}, {go2.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
