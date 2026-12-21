"""Verify halt ordering without opening ROS or starting any processes."""
import importlib.util
import threading
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

spec = importlib.util.spec_from_file_location("body", Path(__file__).with_name("spade_body.py"))
body = importlib.util.module_from_spec(spec)
stubs = {name: MagicMock() for name in (
    "rclpy", "rclpy.node", "std_msgs.msg", "geometry_msgs.msg", "action_msgs.srv")}
stubs["rclpy.node"].Node = object
with patch.dict("sys.modules", stubs), patch("builtins.open", side_effect=FileNotFoundError):
    spec.loader.exec_module(body)


class HaltTests(unittest.TestCase):
    @patch.object(body.time, "sleep")
    def test_brake_and_cancel_before_waiting_on_child(self, sleep):
        robot = body.Body.__new__(body.Body)
        robot.lock = threading.Lock()
        robot.job = {"proc": object(), "id": "drive", "action": "dock"}
        events = []
        for name in ("publish_zero", "voice", "cancel_nav", "kill", "ack"):
            setattr(robot, name, lambda *args, op=name: events.append(op))
        robot.stop_all("Stop requested")
        self.assertIsNone(robot.job)
        self.assertEqual(events[:5], ["publish_zero", "voice", "cancel_nav", "kill", "cancel_nav"])
        self.assertEqual(events[5:], ["publish_zero"] * 5 + ["ack"])


if __name__ == "__main__":
    unittest.main()
