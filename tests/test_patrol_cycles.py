import contextlib
import io
import json
import os
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import patch

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "simulation_legacy"))
import waypoint_patrol as patrol  # noqa: E402
from dimos_lcm.std_msgs import Bool  # noqa: E402


class FakeTransport:
    instances = {}
    goals = []
    costmap_available = True
    n = 0
    delay_s = 0.0
    delay_on = 0

    def __init__(self, topic, _message_type):
        self.topic = topic
        self.callbacks = []
        FakeTransport.instances[topic] = self

    def subscribe(self, callback):
        self.callbacks.append(callback)
        if self.topic == "global_costmap" and FakeTransport.costmap_available:
            callback(SimpleNamespace(width=10, height=10, grid=SimpleNamespace(size=100)))
        return callback

    def broadcast(self, _channel, message):
        if self.topic == "goal_request":
            FakeTransport.n += 1
            position = message.position
            FakeTransport.goals.append((round(float(position.x), 2), round(float(position.y), 2)))
            if FakeTransport.delay_s and FakeTransport.n == FakeTransport.delay_on:
                time.sleep(FakeTransport.delay_s)
            for callback in FakeTransport.instances["goal_reached"].callbacks:
                callback(Bool(data=True))


class PatrolCycleTests(unittest.TestCase):
    def run_patrol(self, repeat_enabled, costmap_available=True):
        FakeTransport.instances = {}
        FakeTransport.goals = []
        FakeTransport.costmap_available = costmap_available
        FakeTransport.n = 0
        FakeTransport.delay_s = 0.0
        FakeTransport.delay_on = 0
        with tempfile.TemporaryDirectory() as temp:
            control = Path(temp) / "control.json"
            status = Path(temp) / "status.json"
            control.write_text(json.dumps({"paused": False, "stop_requested": False}))
            with patch.object(patrol, "make_transport", FakeTransport), contextlib.redirect_stdout(io.StringIO()):
                patrol.run_patrol(
                    [(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)],
                    (0.0, 0.0),
                    1.5 if repeat_enabled else 5.0,
                    0.02,
                    status,
                    None,
                    control,
                    repeat_enabled,
                )
            return list(FakeTransport.goals), json.loads(status.read_text())

    def test_continuous_mode_runs_multiple_cycles_without_inter_cycle_home(self):
        goals, status = self.run_patrol(repeat_enabled=True)
        self.assertEqual(goals[0], (0.0, 0.0))
        self.assertEqual(goals[-1], (0.0, 0.0))
        self.assertEqual(goals.count((0.0, 0.0)), 2)
        self.assertGreaterEqual(len(goals), 8)
        self.assertEqual(status["phase"], "completed")

    def test_single_mode_runs_one_cycle_then_returns_home(self):
        goals, status = self.run_patrol(repeat_enabled=False)
        self.assertEqual(goals, [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (0.0, 0.0)])
        self.assertEqual(status["phase"], "completed")

    def test_missing_costmap_sends_no_navigation_goal(self):
        with patch.object(patrol, "COSTMAP_TIMEOUT_S", 0.02):
            goals, status = self.run_patrol(repeat_enabled=False, costmap_available=False)
        self.assertEqual(goals, [])
        self.assertEqual(status["phase"], "error")
        self.assertIn("No valid /global_costmap", status["message"])

    def test_duration_finishes_the_open_round_before_going_home(self):
        FakeTransport.instances = {}
        FakeTransport.goals = []
        FakeTransport.costmap_available = True
        FakeTransport.n = 0
        FakeTransport.delay_s = 0.25
        FakeTransport.delay_on = 2
        with tempfile.TemporaryDirectory() as temp:
            control = Path(temp) / "control.json"
            status_path = Path(temp) / "status.json"
            control.write_text(json.dumps({"paused": False, "stop_requested": False}))
            with patch.object(patrol, "make_transport", FakeTransport), contextlib.redirect_stdout(io.StringIO()):
                patrol.run_patrol(
                    [(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)],
                    (0.0, 0.0),
                    0.05,
                    0.0,
                    status_path,
                    None,
                    control,
                    True,
                )
            goals = list(FakeTransport.goals)
            status = json.loads(status_path.read_text())
        self.assertEqual(goals, [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (0.0, 0.0)])
        self.assertEqual(status["phase"], "completed")
        self.assertIn("本圈", status["message"])

    def test_low_battery_returns_home_without_more_waypoints(self):
        with tempfile.TemporaryDirectory() as temp:
            battery = Path(temp) / "battery.json"
            battery.write_text(json.dumps({"soc": 4, "t": time.time()}))
            control = Path(temp) / "control.json"
            status_path = Path(temp) / "status.json"
            control.write_text(json.dumps({"paused": False, "stop_requested": False}))
            FakeTransport.instances = {}
            FakeTransport.goals = []
            FakeTransport.costmap_available = True
            FakeTransport.n = 0
            FakeTransport.delay_s = 0.0
            with patch.dict(os.environ, {"PATROL_BATTERY_FILE": str(battery)}), patch.object(
                patrol, "make_transport", FakeTransport
            ), contextlib.redirect_stdout(io.StringIO()):
                patrol.run_patrol(
                    [(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)],
                    (0.0, 0.0),
                    30.0,
                    0.0,
                    status_path,
                    None,
                    control,
                    False,
                )
            goals = list(FakeTransport.goals)
            status = json.loads(status_path.read_text())
        self.assertEqual(goals, [(0.0, 0.0), (0.0, 0.0)])
        self.assertIn("5%", status["message"])

    def test_waypoint_photo_is_named_with_time_and_fire_and_logged(self):
        class FakeImage:
            def save(self, path):
                Path(path).write_bytes(b"jpg")
                return True

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            images = root / "patrol_image" / "patrol-test"
            log = root / "task.jsonl"
            control = root / "control.json"
            status_path = root / "status.json"
            control.write_text(json.dumps({"paused": False, "stop_requested": False, "fire_state": "Safe"}))
            patrol._camera_frame["msg"] = FakeImage()
            patrol._camera_frame["at"] = time.monotonic()
            try:
                FakeTransport.instances = {}
                FakeTransport.goals = []
                FakeTransport.costmap_available = True
                FakeTransport.n = 0
                env = {"PATROL_IMAGE_DIR": str(images), "PATROL_TASK_LOG": str(log)}
                with patch.dict(os.environ, env), patch.object(
                    patrol, "make_transport", FakeTransport
                ), contextlib.redirect_stdout(io.StringIO()):
                    patrol.run_patrol(
                        [(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)],
                        (0.0, 0.0),
                        5.0,
                        0.0,
                        status_path,
                        None,
                        control,
                        False,
                    )
                names = sorted(path.name for path in images.glob("*.jpg"))
                reached = [
                    json.loads(line)
                    for line in log.read_text(encoding="utf-8").splitlines()
                    if json.loads(line)["event"] == "reached"
                ]
            finally:
                patrol._camera_frame["msg"] = None
        self.assertEqual(len(names), 2)
        self.assertTrue(all(name.endswith("_wp1_Safe.jpg") or name.endswith("_wp2_Safe.jpg") for name in names))
        self.assertEqual(sorted(row["image"] for row in reached), names)

    def test_link_loss_stops_then_continues_the_same_goal(self):
        class HoldTransport(FakeTransport):
            hold = True

            def broadcast(self, _channel, message):
                if self.topic != "goal_request":
                    return
                FakeTransport.n += 1
                position = message.position
                FakeTransport.goals.append((round(float(position.x), 2), round(float(position.y), 2)))
                if HoldTransport.hold:
                    return
                for callback in FakeTransport.instances["goal_reached"].callbacks:
                    callback(Bool(data=True))

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            beat = root / "heartbeat.json"
            log = root / "task.jsonl"
            beat.write_text(json.dumps({"t": time.time()}))
            control = root / "control.json"
            status_path = root / "status.json"
            control.write_text(json.dumps({"paused": False, "stop_requested": False}))
            patrol._link_seen = False
            HoldTransport.hold = True
            started = time.monotonic()

            def drop_then_restore():
                for _ in range(80):
                    if FakeTransport.n >= 1:
                        break
                    time.sleep(0.05)
                beat.write_text(json.dumps({"t": time.time() - 30}))
                time.sleep(0.3)
                beat.write_text(json.dumps({"t": time.time()}))
                time.sleep(0.25)
                HoldTransport.hold = False
                reached = FakeTransport.instances.get("goal_reached")
                if reached is not None:
                    for callback in reached.callbacks:
                        callback(Bool(data=True))

            try:
                FakeTransport.instances = {}
                FakeTransport.goals = []
                FakeTransport.costmap_available = True
                FakeTransport.n = 0
                threading.Thread(target=drop_then_restore, daemon=True).start()
                env = {
                    "PATROL_CONSOLE_HEARTBEAT": str(beat),
                    "PATROL_TASK_LOG": str(log),
                }
                with patch.dict(os.environ, env), patch.object(
                    patrol, "make_transport", HoldTransport
                ), contextlib.redirect_stdout(io.StringIO()):
                    patrol.run_patrol(
                        [(1.0, 0.0, 0.0)],
                        (0.0, 0.0),
                        5.0,
                        0.0,
                        status_path,
                        None,
                        control,
                        False,
                    )
                events = [json.loads(line)["event"] for line in log.read_text(encoding="utf-8").splitlines()]
                phase = json.loads(status_path.read_text())["phase"]
            finally:
                patrol._link_seen = False
                HoldTransport.hold = False
        self.assertGreaterEqual(time.monotonic() - started, 0.5)
        self.assertIn("link_lost", events)
        self.assertIn("link_back", events)
        self.assertEqual(phase, "completed")

    def test_stale_heartbeat_before_any_contact_does_not_stop_patrol(self):
        patrol._link_seen = False
        with tempfile.TemporaryDirectory() as temp:
            beat = Path(temp) / "heartbeat.json"
            beat.write_text(json.dumps({"t": time.time() - 100}))
            with patch.dict(os.environ, {"PATROL_CONSOLE_HEARTBEAT": str(beat)}):
                self.assertFalse(patrol.console_link_down())
            beat.write_text(json.dumps({"t": time.time()}))
            with patch.dict(os.environ, {"PATROL_CONSOLE_HEARTBEAT": str(beat)}):
                self.assertFalse(patrol.console_link_down())
            beat.write_text(json.dumps({"t": time.time() - 30}))
            with patch.dict(os.environ, {"PATROL_CONSOLE_HEARTBEAT": str(beat)}):
                self.assertTrue(patrol.console_link_down())
        patrol._link_seen = False

    def test_scheduled_wait_lies_down_and_stands_before_any_goal(self):
        real = patrol.datetime

        class Clock:
            current = real(2026, 12, 2, 9, 59, 58)

            @classmethod
            def now(cls, tz=None):
                return cls.current

            strptime = staticmethod(real.strptime)
            combine = staticmethod(real.combine)

        with tempfile.TemporaryDirectory() as temp:
            posture = Path(temp) / "posture.json"
            status = Path(temp) / "status.json"
            control = Path(temp) / "control.json"
            control.write_text("{}")

            def fake_sleep(seconds):
                Clock.current += patrol.timedelta(seconds=seconds)
                if not posture.is_file():
                    return
                pose = json.loads(posture.read_text(encoding="utf-8"))
                if pose.get("request") == "up" and "ready" not in pose:
                    posture.write_text(json.dumps({"request": "up", "ready": True}))

            with patch.dict(os.environ, {"PATROL_POSTURE_FILE": str(posture)}), patch.object(
                patrol, "datetime", Clock
            ), patch.object(patrol.time, "sleep", fake_sleep), patch.object(
                patrol, "SCHEDULE_SETTLE_S", 0.0
            ):
                started = patrol.wait_until("10:00", True, status, control)
            pose = json.loads(posture.read_text(encoding="utf-8"))
            state = json.loads(status.read_text(encoding="utf-8"))
        self.assertTrue(started)
        self.assertEqual(pose.get("request"), "up")
        self.assertTrue(pose.get("ready"))
        self.assertIn("已站稳", state["message"])

    def test_scheduled_wait_does_not_start_when_stand_fails(self):
        real = patrol.datetime

        class Clock:
            current = real(2026, 12, 2, 9, 59, 59)

            @classmethod
            def now(cls, tz=None):
                return cls.current

            strptime = staticmethod(real.strptime)
            combine = staticmethod(real.combine)

        with tempfile.TemporaryDirectory() as temp:
            posture = Path(temp) / "posture.json"
            status = Path(temp) / "status.json"
            control = Path(temp) / "control.json"
            control.write_text("{}")

            def fake_sleep(seconds):
                Clock.current += patrol.timedelta(seconds=1)
                if posture.is_file():
                    pose = json.loads(posture.read_text(encoding="utf-8"))
                    if pose.get("request") == "up" and "ready" not in pose:
                        posture.write_text(json.dumps({"request": "up", "ready": False}))

            with patch.dict(os.environ, {"PATROL_POSTURE_FILE": str(posture)}), patch.object(
                patrol, "datetime", Clock
            ), patch.object(patrol.time, "sleep", fake_sleep):
                started = patrol.wait_until("09:00", True, status, control)
            state = json.loads(status.read_text(encoding="utf-8"))
        self.assertFalse(started)
        self.assertEqual(state["phase"], "error")
        self.assertIn("没能站稳", state["message"])

    def test_path_wait_file_reports_a_fresh_stop(self):
        with tempfile.TemporaryDirectory() as temp:
            wait = Path(temp) / "path-wait.json"
            wait.write_text(json.dumps({"waiting": True, "t": time.time()}))
            with patch.dict(os.environ, {"PATROL_PATH_WAIT_FILE": str(wait)}):
                self.assertTrue(patrol.path_waiting())
            wait.write_text(json.dumps({"waiting": True, "t": time.time() - 10}))
            with patch.dict(os.environ, {"PATROL_PATH_WAIT_FILE": str(wait)}):
                self.assertFalse(patrol.path_waiting())


if __name__ == "__main__":
    unittest.main()
