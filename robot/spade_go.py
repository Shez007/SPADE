#!/usr/bin/env python3
"""spade_go.py - drive Spade to home / saved spots. Plan on the global costmap, then use FollowPath only.
Stop on missing sensor data or exhausted retries.

  python3 ~/spade_go.py home | save <name> | go <name> | xy <x> <y> | list | where
  python3 ~/spade_go.py            (interactive: same commands + stop / quit)
Stop the explorer first. Saved spots: ~/spade_places.json (only valid on the same map).
"""
import heapq, json, math, os, sys, threading, time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import FollowPath
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

PLACES_FILE = os.path.expanduser('~/spade_places.json')
BASE_FRAMES = ('base_link', 'base_footprint')
ARRIVE_M = 0.35
PASSABLE = 70          # costmap cells below this (0-100 scale) are drivable; walls/inflation core are 99-100


def load_places():
    try:
        with open(PLACES_FILE) as f: return json.load(f)
    except (OSError, ValueError): return {}


def save_places(p):
    with open(PLACES_FILE, 'w') as f: json.dump(p, f, indent=2)


class SpadeGo(Node):
    def __init__(self):
        super().__init__('spade_go')
        self.tf_buffer = Buffer(); self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.costmap = self.scan = None
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, qos)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, 'spade_route', 1)
        self.follow = ActionClient(self, FollowPath, 'follow_path')
        self.target, self.goal_h, self.worker, self.arrived = None, None, None, False
        self.idle = threading.Event(); self.idle.set()

    # ---------- sensing ----------
    def on_scan(self, m):
        valid = any(math.isfinite(r) and r > 0 and m.range_min <= r <= m.range_max for r in m.ranges)
        self.scan = m.header if valid and m.header.frame_id else None

    def on_costmap(self, grid):
        self.costmap = grid if grid.header.frame_id == 'map' else None

    def fresh(self, header, limit):
        if header is None: return False
        age = (self.get_clock().now() - Time.from_msg(header.stamp)).nanoseconds
        return 0 <= age <= limit * 1e9

    def ready(self):
        grid = self.costmap
        return (self.fresh(self.scan, 0.35) and grid is not None
                and self.fresh(grid.header, 1.5)
                and self.guard_online())

    def guard_online(self):
        # Never fall back to driving around the monitor if Nav2 disappears.
        pubs = self.get_publishers_info_by_topic('/cmd_vel')
        inputs = self.get_subscriptions_info_by_topic('/scan')
        return (sum(p.node_name == 'collision_monitor' for p in pubs) == 1
                and any(sub.node_name == 'collision_monitor' for sub in inputs))

    def where(self):
        for f in BASE_FRAMES:
            try:
                tf = self.tf_buffer.lookup_transform('map', f, Time())
                if not self.fresh(tf.header, 0.5): continue
                t = tf.transform
            except Exception: continue
            q = t.transform.rotation
            return t.transform.translation.x, t.transform.translation.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return None

    def stop_motors(self):
        for _ in range(5):
            zero = TwistStamped()
            zero.header.stamp = self.get_clock().now().to_msg()
            zero.header.frame_id = 'base_link'
            self.cmd_pub.publish(zero)
            time.sleep(0.05)

    # ---------- own planner (A* on the global costmap) ----------
    def plan(self, gx, gy):
        g, p = self.costmap, self.where()
        if g is None or p is None: return None
        res, ox, oy, w, h = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y, g.info.width, g.info.height
        c = np.asarray(g.data, dtype=np.int16).reshape(h, w)
        ok = (c >= 0) & (c < PASSABLE)
        def cell(x, y): return math.floor((x - ox) / res), math.floor((y - oy) / res)
        s, e = cell(*p[:2]), cell(gx, gy)
        if any(not (0 <= i < w and 0 <= j < h and ok[j, i]) for i, j in (s, e)): return None
        weight = 1.0 + c.clip(0, 100) / 15.0                     # prefer the middle of corridors (longer is fine)
        INF = float('inf'); dist = {s: 0.0}; prev = {}; pq = [(0.0, s)]
        nb = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        while pq:
            f, (i, j) = heapq.heappop(pq)
            if (i, j) == e: break
            d0 = dist[(i, j)]
            for di, dj, step in nb:
                ii, jj = i + di, j + dj
                if not (0 <= ii < w and 0 <= jj < h) or not ok[jj, ii]: continue
                if di and dj and not (ok[j, ii] and ok[jj, i]): continue
                nd = d0 + step * weight[jj, ii]
                if nd < dist.get((ii, jj), INF):
                    dist[(ii, jj)] = nd; prev[(ii, jj)] = (i, j)
                    heapq.heappush(pq, (nd + math.hypot(ii - e[0], jj - e[1]), (ii, jj)))
        if e not in dist: return None
        cells, k = [e], e
        while k != s: k = prev[k]; cells.append(k)
        cells.reverse()
        pts = [(ox + (i + 0.5) * res, oy + (j + 0.5) * res) for i, j in cells]
        return pts  # retain every bend, including one-cell detours

    def path_clear(self, pts):
        g = self.costmap
        o, res = g.info.origin.position, g.info.resolution
        previous = None
        for x, y in pts:
            i, j = math.floor((x-o.x)/res), math.floor((y-o.y)/res)
            if not (0 <= i < g.info.width and 0 <= j < g.info.height): return False
            if not 0 <= g.data[j*g.info.width+i] < PASSABLE: return False
            if previous:
                a, b = previous
                if abs(a-i)>1 or abs(b-j)>1: return False
                if a != i and b != j and not (0 <= g.data[b*g.info.width+i] < PASSABLE and
                                               0 <= g.data[j*g.info.width+a] < PASSABLE): return False
            previous = i, j
        return True

    def drive_path(self, pts, timeout):
        if not self.follow.wait_for_server(timeout_sec=3.0):
            print('  Nav2 controller not running'); return False
        path = Path(); path.header.frame_id = 'map'; path.header.stamp = self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(pts):
            nx, ny = pts[min(i + 1, len(pts) - 1)]
            yaw = math.atan2(ny - y, nx - x) if i < len(pts) - 1 else math.atan2(y - pts[i - 1][1], x - pts[i - 1][0])
            ps = PoseStamped(); ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(ps)
        pose = self.where()
        if (not self.target or not self.ready() or not pose or
                math.dist(pose[:2], pts[0]) > 0.15 or not self.path_clear(pts)): return False
        goal = FollowPath.Goal(); goal.path = path
        fut = self.follow.send_goal_async(goal)
        deadline = time.monotonic() + 5
        while not fut.done():
            if not self.ready() or not self.where(): self.target = None
            if not self.target: self.stop_motors()
            if time.monotonic() >= deadline:
                # The body supervisor also cancels outstanding actions on process failure.
                self.target = None
                return False
            time.sleep(0.05)
        handle = fut.result()
        if not handle.accepted: return False
        self.goal_h = handle
        result = handle.get_result_async()
        start = moved = time.monotonic()
        last = self.where()
        cursor = 0
        previous_yaw = last[2] if last else 0.0
        swept = 0.0
        all_poses = list(path.poses)
        try:
            while not result.done():
                now, pose = time.monotonic(), self.where()
                if not self.target or not self.ready() or not pose or not last:
                    self.target = None
                    break
                swept += abs(math.remainder(pose[2] - previous_yaw, math.tau))
                previous_yaw = pose[2]
                if math.dist(last[:2], pose[:2]) > 0.05:
                    swept = 0.0
                    moved, last = now, pose
                if swept > math.radians(35):
                    # A controller can rotate without invoking the Nav2 Spin action.
                    self.target = None
                    break
                if now - moved > 6 or now - start > timeout: break
                # Revalidate the remaining route, including both sides of every diagonal.
                cursor = min(range(cursor, min(cursor + 6, len(pts))),
                             key=lambda i: math.dist(pts[i], pose[:2]))
                if not self.path_clear(pts[cursor:]): break
                path.poses = all_poses[cursor:]
                path.header.stamp = self.get_clock().now().to_msg()
                self.path_pub.publish(path)
                time.sleep(0.1)
            return result.done() and result.result().status == 4
        finally:
            if not result.done():
                handle.cancel_goal_async()
                deadline = time.monotonic() + 1
                while not result.done() and time.monotonic() < deadline: self.stop_motors()
                if not result.done(): self.target = None
            self.goal_h = None
            self.path_pub.publish(Path())

    def refresh_for_home(self):
        # Explicit reset only. Never edit /map, publish /initialpose or clear during a retry.
        from nav2_msgs.srv import ClearEntireCostmap
        if not self.ready() or not self.where(): return False
        clients = [self.create_client(ClearEntireCostmap, f'/{side}_costmap/clear_entirely_{side}_costmap')
                   for side in ('local','global')]
        if not all(c.wait_for_service(timeout_sec=1) for c in clients): return False
        calls = [c.call_async(ClearEntireCostmap.Request()) for c in clients]
        deadline = time.monotonic() + 3
        while not all(f.done() for f in calls):
            if time.monotonic() > deadline: return False
            time.sleep(0.05)
        if any(f.result() is None for f in calls): return False
        # Require repopulation after the clear, including a new scan and full global grid.
        time.sleep(1)
        since = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if self.ready() and self.where() and all(Time.from_msg(h.stamp).nanoseconds > since
                    for h in (self.scan, self.costmap.header)): return True
            time.sleep(0.05)
        return False

    def run_to(self, x, y, name):
        try:
            for attempt in range(3):
                if not self.target: break
                if attempt:
                    self.stop_motors()
                    time.sleep(1)
                if not self.target or not self.ready(): break
                pose = self.where()
                if not pose: break
                if math.dist(pose[:2], (x, y)) < ARRIVE_M:
                    self.arrived = True
                    break
                pts = self.plan(x, y)
                if not pts or len(pts) < 2: continue
                length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
                self.drive_path(pts, timeout=max(30, length / 0.08))
                pose = self.where()
                if self.target and self.ready() and pose and math.dist(pose[:2], (x, y)) < ARRIVE_M:
                    self.arrived = True
                    break
        finally:
            self.target = None
            self.stop_motors()
            self.idle.set()
            print(f'{name}: {"arrived" if self.arrived else "stopped before arrival"}', flush=True)

    def go(self, x, y, name):
        self.stop()
        if self.worker and self.worker.is_alive(): return
        self.arrived = False
        self.target = (x, y, name); self.idle.clear()
        print(f'Driving to {name} ({x:.2f}, {y:.2f})...')
        self.worker = threading.Thread(target=self.run_to, args=(x, y, name), daemon=True); self.worker.start()

    def stop(self):
        was = self.target is not None
        self.target = None
        if self.goal_h is not None: self.goal_h.cancel_goal_async()
        if self.worker and self.worker.is_alive(): self.worker.join(timeout=7.0)
        self.stop_motors()
        return was


def handle(node, line):
    parts = line.strip().split(maxsplit=1)
    if not parts: return True
    cmd, arg = parts[0].lower(), (parts[1].strip().lower() if len(parts) > 1 else '')
    places = load_places()
    if cmd in ('quit', 'exit', 'q'): node.stop(); return False
    if cmd == 'reset-home':
        home = places.get('home') if isinstance(places, dict) else None
        if (not isinstance(home, list) or len(home) < 2 or node.target or
                not all(type(x) in (int, float) and math.isfinite(x) for x in home[:2]) or
                not node.refresh_for_home()): return True
        node.go(*home[:2], 'home')
    elif cmd == 'home':
        if not isinstance(places, dict) or "home" not in places:
            print("Save Home before driving there."); return True
        node.go(*places["home"][:2], 'home')
    elif cmd == 'go' and arg:
        if arg not in places: print(f'No spot called "{arg}". Saved: {", ".join(places) or "none"}')
        else: node.go(places[arg][0], places[arg][1], arg)
    elif cmd == 'xy' and arg:
        try: x, y = (float(v) for v in arg.split()[:2]); node.go(x, y, f'({x:.2f}, {y:.2f})')
        except ValueError: print('Use: xy <x> <y>')
    elif cmd == 'save' and arg:
        p = node.where()
        if p is None: print('Cannot see the robot on the map yet.')
        else: places[arg] = [round(v, 3) for v in p]; save_places(places); print(f'Saved {arg} at ({p[0]:.2f}, {p[1]:.2f}).')
    elif cmd == 'list':
        print('\n'.join(f'  {k}: ({v[0]:.2f}, {v[1]:.2f})' for k, v in places.items()) or 'No saved spots.')
    elif cmd == 'where':
        p = node.where(); print('Unknown.' if p is None else f'At ({p[0]:.2f}, {p[1]:.2f}), facing {math.degrees(p[2]):.0f} deg.')
    elif cmd == 'stop': print('Stopping.' if node.stop() else 'Not driving anywhere.')
    else: print('Commands: home | save <name> | go <name> | list | where | stop | quit')
    return True


def main():
    # Let Ctrl+C cancel the action before ROS tears down the publisher.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SpadeGo()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        time.sleep(1.5)
        if len(sys.argv) > 1:
            handle(node, ' '.join(sys.argv[1:]))
            while not node.idle.wait(0.5): pass
        else:
            print('Spade ready. Type: home | save <name> | go <name> | list | where | stop | quit')
            while True:
                try: line = input('spade> ')
                except EOFError: break
                if not handle(node, line): break
    except KeyboardInterrupt:
        print('\nStopping.'); node.stop()
    sys.stdout.flush()
    os._exit(0 if node.arrived or len(sys.argv) <= 1 else 1)   # one-shot: 0 = arrived, 1 = stopped / failed


if __name__ == '__main__':
    main()
