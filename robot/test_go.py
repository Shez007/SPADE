"""Run the actual planner offline with ROS message interfaces stubbed."""
import importlib.util
import threading
import numpy  # load outside the temporary ROS module registry
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, patch

spec = importlib.util.spec_from_file_location("go", Path(__file__).with_name("spade_go.py"))
go = importlib.util.module_from_spec(spec)
stubs = {name: MagicMock() for name in (
    "rclpy", "rclpy.action", "rclpy.node", "rclpy.qos", "rclpy.time",
    "geometry_msgs.msg", "nav_msgs.msg", "nav2_msgs.action", "sensor_msgs.msg", "tf2_ros")}
stubs["rclpy.node"].Node = object
with patch.dict("sys.modules", stubs):
    spec.loader.exec_module(go)


class GoTests(unittest.TestCase):
    def setUp(self):
        n = self.node = go.SpadeGo.__new__(go.SpadeGo)
        n.where = lambda: (0.5, 0.5, 0)
        n.costmap = NS(info=NS(width=4, height=4, resolution=1,
                         origin=NS(position=NS(x=0,y=0))), data=[0]*16)
        n.stop_motors = MagicMock()
        n.target, n.arrived, n.idle = True, False, threading.Event()

    def test_corner_and_blocked_goal(self):
        n = self.node
        n.costmap.data[1] = 100
        n.costmap.data[4] = -1
        self.assertIsNone(n.plan(2,2))
        self.assertIsNone(n.plan(1,0))
        self.assertIsNone(n.plan(-0.1,0))

    def test_live_block_and_clear(self):
        n = self.node
        pts = n.plan(3,3)
        self.assertTrue(n.path_clear(pts))
        n.costmap.data[1] = 100
        self.assertFalse(n.path_clear(pts))
        n.costmap.data[1] = 0
        n.costmap.data[5] = 100
        self.assertFalse(n.path_clear(pts))
        self.assertNotIn((1.5,1.5), n.plan(3,3))
        n.costmap.data[5] = 0
        self.assertTrue(n.path_clear(pts))

    @patch.object(go.time, "sleep")
    def test_retry_budget(self, sleep):
        n = self.node
        n.ready = lambda: True
        n.plan = MagicMock(return_value=None)
        n.drive_path = MagicMock()
        n.run_to(3,3,"blocked")
        self.assertEqual(n.plan.call_count,3)
        self.assertEqual(sleep.call_count,2)
        n.drive_path.assert_not_called()
        self.assertFalse(n.arrived)
        self.assertTrue(n.idle.is_set())

    def test_reset_never_defaults_to_map_origin(self):
        n = self.node
        n.target = None
        n.go = MagicMock()
        n.refresh_for_home = MagicMock(return_value=False)
        with patch.object(go, "load_places", return_value={}):
            go.handle(n, "reset-home")
            n.refresh_for_home.assert_not_called()
        with patch.object(go, "load_places", return_value={"home":[1,2,0]}):
            go.handle(n, "reset-home")
            n.go.assert_not_called()
            n.refresh_for_home.return_value = True
            go.handle(n, "reset-home")
            n.go.assert_called_once_with(1,2,"home")

    @patch.object(go.time, "sleep")
    def test_controller_spin_cancels_without_retry(self, sleep):
        n = self.node
        n.ready = lambda: True
        n.follow = MagicMock()
        n.path_pub = MagicMock()
        n.get_clock = MagicMock()
        n.where = MagicMock(side_effect=[(.5,.5,0),(.5,.5,0),(.5,.5,.7)])
        handle = n.follow.send_goal_async.return_value.result.return_value
        result = handle.get_result_async.return_value
        result.done.side_effect = [False,False,False,True,True]
        self.assertFalse(n.drive_path([(.5,.5),(1.5,.5)], 30))
        self.assertIsNone(n.target)
        handle.cancel_goal_async.assert_called_once()

    def test_monitor_disconnected_or_duplicated(self):
        n = self.node
        monitor = NS(node_name="collision_monitor")
        n.get_publishers_info_by_topic = MagicMock(return_value=[NS(node_name="spade_body")])
        n.get_subscriptions_info_by_topic = MagicMock(return_value=[])
        self.assertFalse(n.guard_online())
        n.get_publishers_info_by_topic.return_value.append(monitor)
        self.assertFalse(n.guard_online())
        n.get_subscriptions_info_by_topic.return_value.append(monitor)
        self.assertTrue(n.guard_online())
        n.get_publishers_info_by_topic.return_value.append(monitor)
        self.assertFalse(n.guard_online())

    def test_bad_scan_and_stale_stop(self):
        n = self.node
        n.on_scan(NS(header=NS(frame_id="laser"), ranges=[float("nan"),float("inf"),0],range_min=0,range_max=8))
        self.assertFalse(n.ready())
        n.scan = NS(stamp=1)
        n.get_clock = MagicMock()
        n.get_clock().now.return_value.__sub__.return_value.nanoseconds = 351000000
        self.assertFalse(n.ready())
        n.run_to(3,3,"stale")
        n.stop_motors.assert_called_once()
        self.assertFalse(n.arrived)


if __name__ == "__main__": unittest.main()
