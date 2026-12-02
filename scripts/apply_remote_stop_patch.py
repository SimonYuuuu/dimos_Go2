#!/usr/bin/env python3
"""Let the hand remote stop the dog while a patrol is sending Move.

Sport Move is published many times a second. The remote's stop is a single
StopMove, and the next Move cancels it. Damping still worked because it
changes the motion state and later Move commands are refused. A button press
on the remote now latches: stop publishing Move, send StopMove once, and set
the patrol halt flag so the task ends in place.
"""

from __future__ import annotations

import sys
from pathlib import Path

MARKER = "DIMOS_REMOTE_STOP_V1"


def remote_step(state: dict[str, bool], bits: int) -> bool:
    """True on the second non-zero sample after the buttons have been released."""
    if bits == 0:
        state["idle"] = True
        state["pending"] = False
        return False
    if not state.get("idle"):
        return False
    if not state.get("pending"):
        state["pending"] = True
        return False
    state["idle"] = False
    state["pending"] = False
    return True


NOTE = '''    def _note_remote(self, msg: object) -> None:
        """DIMOS_REMOTE_STOP_V1 — a remote button beats the patrol Move stream."""
        try:
            data = msg["data"] if isinstance(msg, dict) else None  # type: ignore[index]
            if not isinstance(data, dict):
                data = msg if isinstance(msg, dict) else {}
            raw = data.get("wireless_remote")
            keys = data.get("keys")
            if raw is None and keys is None and isinstance(data.get("data"), dict):
                raw = data["data"].get("wireless_remote")
                keys = data["data"].get("keys")
            if keys is not None and raw is None:
                bits = int(keys)
            elif isinstance(raw, str):
                import base64

                decoded = list(base64.b64decode(raw))
                if len(decoded) < 4:
                    return
                bits = (int(decoded[2]) << 8) | int(decoded[3])
            elif raw is not None:
                remote = list(raw)
                if len(remote) < 4:
                    return
                bits = (int(remote[2]) << 8) | int(remote[3])
            else:
                return
        except (KeyError, TypeError, ValueError):
            return
        state = getattr(self, "_remote_edge", None)
        if state is None:
            state = {"idle": False, "pending": False}
            self._remote_edge = state
        if not remote_step(state, bits):
            return
        if getattr(self, "_remote_latched", False):
            return
        self._remote_latched = True
        conn = getattr(self, "connection", None)
        if conn is not None:
            conn._remote_stop = True
            try:
                conn.sport_command(1003)
            except Exception:
                pass
        try:
            import json
            import os

            path = os.environ.get("PATROL_CONTROL_FILE", "").strip()
            if path:
                try:
                    current = json.loads(open(path, encoding="utf-8").read())
                except (OSError, ValueError):
                    current = {}
                if not isinstance(current, dict):
                    current = {}
                current["halt"] = True
                current["remote_stop"] = True
                parent = os.path.dirname(path)
                if parent:
                    os.makedirs(parent, exist_ok=True)
                tmp = path + ".tmp"
                with open(tmp, "w", encoding="utf-8") as handle:
                    json.dump(current, handle)
                os.replace(tmp, path)
        except OSError:
            pass
        try:
            logger.info("Remote button stopped the dog.")
        except Exception:
            pass

'''

# remote_step is not in the robot process. Inline the same rule.
NOTE = NOTE.replace(
    "        if not remote_step(state, bits):\n            return\n",
    """        if bits == 0:
            state["idle"] = True
            state["pending"] = False
            return
        if not state.get("idle"):
            return
        if not state.get("pending"):
            state["pending"] = True
            return
        state["idle"] = False
        state["pending"] = False
""",
)


def _replace_one(path: Path, old: str, new: str) -> None:
    text = path.read_text(encoding="utf-8")
    if MARKER in text and old not in text:
        print(f"already patched: {path.name} {MARKER}")
        return
    count = text.count(old)
    if count != 1:
        raise SystemExit(f"{path.name}: anchor found {count} times: {old[:50]!r}")
    path.write_text(text.replace(old, new, 1), encoding="utf-8")
    print(f"patched {path.name} -> {MARKER}")


def main() -> None:
    root = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else Path(__file__).resolve().parents[1]
        / "simulation_legacy/.venv/lib/python3.12/site-packages"
    )
    module = root / "dimos/robot/unitree/go2/connection.py"
    sport = root / "dimos/robot/unitree/connection.py"
    _replace_one(
        module,
        "        self._latest_lowstate = msg\n        # DIMOS_BATTERY_FILE_V1",
        "        self._latest_lowstate = msg\n"
        "        self._note_remote(msg)  # DIMOS_REMOTE_STOP_V1\n"
        "        # DIMOS_BATTERY_FILE_V1",
    )
    text = module.read_text(encoding="utf-8")
    if "def _note_remote(" not in text:
        anchor = "    def _on_lowstate(self, msg: LowStateMsg) -> None:\n"
        if anchor not in text:
            raise SystemExit("lowstate method missing")
        module.write_text(text.replace(anchor, NOTE + anchor, 1), encoding="utf-8")
    subscribe = "self.register_disposable(self.connection.lowstate_stream().subscribe(self._on_lowstate))\n"
    module_text = module.read_text(encoding="utf-8")
    if "_on_wireless" not in module_text:
        extra = (
            subscribe
            + "        try:  # DIMOS_REMOTE_STOP_V1\n"
            + "            _remote = self.connection.unitree_sub_stream(\n"
            + "                __import__(\n"
            + '                    "unitree_webrtc_connect.constants", fromlist=["RTC_TOPIC"]\n'
            + "                ).RTC_TOPIC[\"WIRELESS_CONTROLLER\"]\n"
            + "            )\n"
            + "            self.register_disposable(_remote.subscribe(self._on_wireless))\n"
            + "        except Exception:\n"
            + "            pass\n"
        )
        if subscribe not in module_text:
            raise SystemExit("lowstate subscribe missing")
        module.write_text(module_text.replace(subscribe, extra, 1), encoding="utf-8")
        module_text = module.read_text(encoding="utf-8")
    if "def _on_wireless(" not in module_text:
        module.write_text(
            module_text.replace(
                "    def _note_remote(self, msg: object) -> None:\n",
                "    def _on_wireless(self, msg: object) -> None:\n"
                "        self._note_remote(msg)\n\n"
                "    def _note_remote(self, msg: object) -> None:\n",
                1,
            ),
            encoding="utf-8",
        )
    _replace_one(
        sport,
        "    def _publish_movement(self, x: float, y: float, yaw: float) -> None:\n"
        "        # DIMOS_CMD_SPEED_CAP_V1",
        "    def _publish_movement(self, x: float, y: float, yaw: float) -> None:\n"
        "        if getattr(self, \"_remote_stop\", False):  # DIMOS_REMOTE_STOP_V1\n"
        "            return\n"
        "        # DIMOS_CMD_SPEED_CAP_V1",
    )


if __name__ == "__main__":
    main()
