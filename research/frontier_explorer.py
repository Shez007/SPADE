# Frontier Explorer
import math, time, os, subprocess
from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy import ndimage as ndi, sparse

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from map_msgs.msg import OccupancyGridUpdate
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from tf2_ros import Buffer, TransformListener
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data

COSTMAP_TOPIC = '/global_costmap/costmap'
GLOBAL_FRAME, ROBOT_FRAME = 'map', 'base_link'
FREE_THRESHOLD = 99  # Nav2 occupancy costs: 99 inscribed, 100 lethal, -1 unknown.
GOAL_COST_LIMIT, OBSTACLE_COST_LIMIT = 60, 85  # RRC ROBOT TUNING
GOAL_BAND_M, MIN_CLEARANCE_M, TINY_CLEARANCE_M = 0.6, 0.32, 0.26  # NO TIGHT SPOTS: only aim where there is room
HANDOFF_DISTANCE_M, HANDOFF_MIN_DRIVE_S, HANDOFF_MIN_JUMP_M = 1.0, 2.5, 0.75
STALL_TIMEOUT_S, STATIONARY_LIMIT_S = 6.0, 25.0  # SPADE FAST RECOVERY
NO_ROUTE_PROGRESS_S, INITIAL_TURN_GRACE_S = 7.0, 9.0
FAILED_COOLDOWN_S, COMPLETE_MIN_RUNTIME_S = 30.0, 10.0
VISIT_COOLDOWN_S, VISIT_RADIUS_M = 45.0, 0.65
SIZE_WEIGHT, DIST_WEIGHT, ANGLE_WEIGHT = 3.0, -6.5, 9.0
CONTINUITY_WEIGHT, REVERSAL_PENALTY = 5.0, 20.0
PIXEL_PATCH_M2, SLIVER_DEPTH_M, FINISH_COVERAGE = 0.04, 0.075, 0.999
LOCAL_SWEEP_M, LOCAL_FRONTIER_CELLS = 3.0, 8
# --- SPADE CLUTTER v1: give up on spots that keep failing (chair legs, under furniture) ---
GIVEUP_FAILS, GIVEUP_CELL_M, GIVEUP_RADIUS_M = 3, 0.75, 0.9
# --- SPADE FINISH v1: stop when the map stops growing, save it, go home ---
FINISH_NO_GROWTH_S, FINISH_GROWTH_M2 = 300.0, 0.5
FINISH_MIN_RUNTIME_S, FINISH_MAX_RUNTIME_S = 120.0, 3600.0
MAP_SAVE_PATH = os.path.expanduser('~/maps/house')

# --- LASER ESCAPE v1 + SPADE UNSTICK v1 + SPADE CLUTTER v1: spin on the spot + creep out of tight spots, using the live LiDAR ---
LE_LASER_X, LE_LASER_YAW = 0.20, math.pi
LE_FOOT_X, LE_FOOT_Y = (-0.10, 0.40), 0.14
LE_MARGIN, LE_SPIN_W, LE_CREEP_V = 0.03, 0.75, 0.15
LE_DRIVE_M, LE_TIMEOUT_S, LE_NOPATH_TRIGGER = 0.6, 15.0, 2

def _le_inside(x, y, m):
    return LE_FOOT_X[0]-m <= x <= LE_FOOT_X[1]+m and -LE_FOOT_Y-m <= y <= LE_FOOT_Y+m

def _le_rot(pts, a):
    c, s = math.cos(a), math.sin(a)
    return [(c*x+s*y, -s*x+c*y) for x, y in pts]

def _le_can_spin(pts, ang):
    n = max(2, int(abs(ang)/math.radians(5)))
    return not any(any(_le_inside(x, y, LE_MARGIN) for x, y in _le_rot(pts, ang*k/n)) for k in range(1, n+1))

def _le_run(pts, ang, back=False):
    r, d = _le_rot(pts, ang), 0.0
    while d < 2.0:
        d += 0.05; s = -d if back else d
        if any(_le_inside(x-s, y, LE_MARGIN) for x, y in r): return d-0.05
    return d

def _le_plan(pts):
    best = None
    for deg in range(-60, 61, 10):   # NO BIG SPINS: escape turns are limited to 60 deg; straight back/forward preferred
        a = math.radians(deg)
        if deg != 0 and not _le_can_spin(pts, a): continue
        run = _le_run(pts, a)
        score = min(run, 2.0)-0.45*abs(a)
        if run >= 0.15 and (best is None or score > best[0]): best = (score, a, run, 1)
    rb = _le_run(pts, 0.0, back=True)
    if rb >= 0.15 and (best is None or min(rb, 2.0)-0.05 > best[0]): best = (min(rb, 2.0)-0.05, 0.0, rb, -1)
    return best

@dataclass
class Candidate:
    x: float
    y: float
    size: int
    gain: int
    clearance: float
    distance: float
    route: float = 0.0
    pose: object = None
    frontier_x: object = None
    frontier_y: object = None
    departure: object = None
    arrival: object = None
    committed: bool = False
    footprint: object = None
    pocket: bool = False
    key: object = None
    entry: bool = False
    retry_after: float = 0.0

class FrontierExplorer(BasicNavigator):
    def __init__(self):
        super().__init__(node_name='frontier_explorer')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, COSTMAP_TOPIC, self._map, qos)
        self.create_subscription(OccupancyGridUpdate, COSTMAP_TOPIC+'_updates', self._update, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.grid, self.revision = None, 0
        self.current = self.travel_heading = self.destination = None
        self.blocked, self.view_attempts = deque(maxlen=100), {}
        self.failed_regions = deque(maxlen=30)
        self.failed_views = deque(maxlen=50)
        self.failed_exits = deque(maxlen=20)
        self.escape_blocked = deque(maxlen=12)
        self.started, self.finished = time.monotonic(), None
        self.goal_number, self.recovery_stage, self.recovery_cancel_sent, self.recovery_turn = 0, None, False, 1.0
        self.next_plan, self.last_handoff_scan = 0.0, -1
        self.empty_scans, self.empty_since, self.frontier_count = 0, None, 0
        self.home = None
        self.info('Frontier Explorer XIE XIE!!')
        self.le_pts, self.le_tries, self.nopath_n, self.nopath_at = None, {}, 0, None
        self.le_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self._le_scan, qos_profile_sensor_data)

    def _log(self, message, warning=False):
        if '->' not in message and not message.startswith(('complete:', 'Recovery', 'Blacklist')): return
        seconds = max(0, int((self.finished or time.monotonic()) - self.started))
        clock = f'{seconds // 3600:02d}:{seconds // 60 % 60:02d}:{seconds % 60:02d}'
        (self.warn if warning else self.info)(f'[{clock}] {message if message.startswith(("Recovery", "Blacklist")) else "Goal "+message}')

    def info(self, message):
        if message.startswith('[') or message == 'Frontier Explorer XIE XIE!!': super().info(message)

    def _map(self, message):
        self.grid, self.revision = message, self.revision+1

    def _update(self, message):
        grid, (x,y,w,h) = self.grid, (message.x,message.y,message.width,message.height)
        if grid is None or message.header.frame_id not in ('',grid.header.frame_id): return
        if w <= 0 or h <= 0 or x < 0 or y < 0 or x+w > grid.info.width or y+h > grid.info.height or len(message.data) != w*h: return
        raw = np.array(grid.data,dtype=np.int8).reshape(grid.info.height,grid.info.width)
        raw[y:y+h,x:x+w] = np.asarray(message.data,dtype=np.int8).reshape(h,w)
        grid.data = raw.ravel().tolist()
        self.revision += 1

    def _robot(self):
        try:
            t = self.tf_buffer.lookup_transform(GLOBAL_FRAME, ROBOT_FRAME, rclpy.time.Time())
            q = t.transform.rotation
            return t.transform.translation.x, t.transform.translation.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        except Exception: return None

    def _pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = GLOBAL_FRAME, self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return pose

    def _is_blocked(self, x, y):
        now = time.monotonic()
        return self._given_up(x, y) or any(expiry > now and math.hypot(x-bx, y-by) < radius for bx, by, expiry, radius in self.blocked)

    def _remember(self, candidate):
        if candidate.key is not None: self.view_attempts[candidate.key] = self.view_attempts.get(candidate.key,0)+1

    def _blacklist(self, x, y, seconds, radius, reason):
        self.blocked.append((x,y,time.monotonic()+seconds,radius))
        self._log(f'Blacklist: ({x:.2f}, {y:.2f}); {seconds:.0f}s; {reason}')
        self._note_fail(x, y)

    def _note_fail(self, x, y):
        self.fail_counts = getattr(self, 'fail_counts', {})
        k = (round(x/GIVEUP_CELL_M), round(y/GIVEUP_CELL_M))
        n = self.fail_counts[k] = self.fail_counts.get(k, 0)+1
        if n == GIVEUP_FAILS:
            self.given_up = getattr(self, 'given_up', [])
            self.given_up.append((x, y))
            self._log(f'Blacklist: giving up on ({x:.2f}, {y:.2f}) for this run - failed {n} times (clutter)')

    def _given_up(self, x, y):
        return any(math.hypot(x-gx, y-gy) < GIVEUP_RADIUS_M for gx, gy in getattr(self, 'given_up', ()))

    def _spin_guard(self, robot):
        # SPIN GUARD: never let it turn on the spot forever. 330 deg of turning without moving 0.3 m = stop, skip that goal, replan.
        now = time.monotonic()
        if not hasattr(self, 'sg_yaw'): self.sg_yaw, self.sg_turn, self.sg_pos, self.sg_t = robot[2], 0.0, (robot[0], robot[1]), now
        self.sg_turn += abs((robot[2]-self.sg_yaw+math.pi) % (2*math.pi) - math.pi); self.sg_yaw = robot[2]
        if math.hypot(robot[0]-self.sg_pos[0], robot[1]-self.sg_pos[1]) > 0.3 or now-self.sg_t > 15.0:
            self.sg_turn, self.sg_pos, self.sg_t = 0.0, (robot[0], robot[1]), now
            return False
        if self.sg_turn < math.radians(200): return False
        self._log('Recovery: spin guard - turned more than half a circle without moving; stopping and picking another way', True)
        if self.recovery_stage == 'laser':
            try: self._le_done('spin guard')
            except Exception: pass
        try: self.cancelTask()
        except Exception: pass
        for _ in range(3): self._le_cmd(0.0, 0.0)
        if self.current is not None:
            try: self._blacklist(self.current.x, self.current.y, 90.0, 0.6, 'spin guard')
            except Exception: pass
        self.current, self.recovery_stage, self.next_plan = None, None, now+1.5
        self.sg_turn, self.sg_pos, self.sg_t = 0.0, (robot[0], robot[1]), now
        return True

    def _finish_check(self, now):
        if now < getattr(self, 'fin_next', 0.0): return False
        self.fin_next = now+2.0
        area = int(np.count_nonzero(np.asarray(self.grid.data, dtype=np.int8) >= 0))*self.grid.info.resolution**2
        if area > getattr(self, 'fin_best', 0.0)+FINISH_GROWTH_M2: self.fin_best, self.fin_since = area, now
        run, reason = now-self.started, None
        if run >= FINISH_MAX_RUNTIME_S: reason = f'time limit {FINISH_MAX_RUNTIME_S/60:.0f} min reached'
        elif run >= FINISH_MIN_RUNTIME_S and now-getattr(self, 'fin_since', now) >= FINISH_NO_GROWTH_S: reason = f'map stopped growing for {FINISH_NO_GROWTH_S/60:.0f} min'
        if reason is None: return False
        self.finished = now
        try: self.cancelTask()
        except Exception: pass
        try: self._le_cmd(0.0, 0.0)
        except Exception: pass
        self.current, self.recovery_stage = None, None
        self._log(f'complete: {self.goal_number} goals; {reason}; mapped {getattr(self, "fin_best", 0.0):.1f} m2')
        return True

    def _region_matches(self, key):
        now = time.monotonic()
        return [(count,until) for old,count,until in getattr(self,'failed_regions',())
                if until>now-300 and len(old & key)>=0.75*max(len(old),len(key))]

    def _region_failed(self, candidate):
        self.failed_views = getattr(self,'failed_views',deque(maxlen=50))
        self.failed_views.append((candidate.x,candidate.y,time.monotonic()+180.0))
        if not candidate.key: return
        count = 1+max((n for n,_ in self._region_matches(candidate.key)),default=0)
        delay = min(240.0,120.0*max(1,count-1))
        self.failed_regions = getattr(self,'failed_regions',deque(maxlen=30))
        self.failed_regions.append((candidate.key,count,time.monotonic()+delay))
        if count>=2: self._log(f'Blacklist: cluster={candidate.size}; other areas first for {delay:.0f}s; repeated failure')

    def _exit_retry(self, robot, heading):
        return max((until for x,y,angle,until in getattr(self,'failed_exits',())
                    if until>time.monotonic() and math.hypot(robot[0]-x,robot[1]-y)<0.75 and math.cos(heading-angle)>0.7),default=0.0)

    def _scan(self, robot, previous=None):
        grid = self.grid
        raw = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)
        unknown, res = raw == -1, grid.info.resolution
        regions, _ = ndi.label(unknown, structure=np.ones((3,3)))
        region_sizes, outside = np.bincount(regions.ravel()), np.unique(np.r_[regions[0],regions[-1],regions[:,0],regions[:,-1]])
        self.free = (raw >= 0) & (raw < FREE_THRESHOLD)
        self.clearance = ndi.distance_transform_edt(np.pad((raw>=0)&(raw<OBSTACLE_COST_LIMIT),1))[1:-1,1:-1]*res
        # Cleanup may approach unknown cells, but keeps the same margin from known obstacles.
        obstacle_clearance = ndi.distance_transform_edt(np.pad(raw<OBSTACLE_COST_LIMIT,1))[1:-1,1:-1]*res
        self._connected_space(robot)
        frontier = unknown & ndi.binary_dilation(self.free, structure=np.ones((3, 3)))
        self.frontier_count = int(frontier.sum())
        labels, count = ndi.label(frontier, structure=np.ones((3, 3)))
        slices, sizes = ndi.find_objects(labels), np.bincount(labels.ravel(), minlength=count + 1)
        self.waiting = not bool(np.any(self.connected))
        active_regions = np.unique(regions[unknown & ndi.binary_dilation(self.connected,structure=np.ones((3,3)))])
        remaining, known = int(region_sizes[active_regions].sum()), int(self.connected.sum())
        self.coverage, self.residual_pixels = known/max(1,known+remaining), remaining
        # The percentage scales with the map; whole components protect rooms behind tiny doorways.
        pixel_regions = region_sizes*res*res<=PIXEL_PATCH_M2+1e-9
        if self.coverage>=FINISH_COVERAGE and res<=SLIVER_DEPTH_M and not np.all(pixel_regions[active_regions]):
            depth = ndi.distance_transform_edt(np.pad(unknown,1))[1:-1,1:-1]*res
            region_depth = np.zeros(len(region_sizes))
            np.maximum.at(region_depth,regions.ravel(),depth.ravel())
            pixel_regions |= region_depth<=SLIVER_DEPTH_M+1e-9
        self.pixel_done = bool(not self.waiting and remaining and self.coverage>=FINISH_COVERAGE
            and np.all(pixel_regions[active_regions])
            and time.monotonic()-getattr(self,'started',time.monotonic())>=COMPLETE_MIN_RUNTIME_S)
        if self.pixel_done: return []
        band_cells, radius = max(1, math.ceil(GOAL_BAND_M / res)), max(1, int(1.0 / res))
        ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
        candidates, destination = [], getattr(self, 'destination', None)
        remembered = np.zeros_like(unknown)
        if destination is not None and destination.footprint is not None:
            cells = np.floor((destination.footprint-np.array([ox,oy]))/res).astype(int)
            cells = cells[(cells[:,0]>=0)&(cells[:,0]<raw.shape[1])&(cells[:,1]>=0)&(cells[:,1]<raw.shape[0])]
            remembered[cells[:,1],cells[:,0]] = True
        remembered = ndi.binary_dilation(remembered,iterations=max(1,math.ceil(0.2/res)))
        self.pending_cells = int(np.count_nonzero(frontier & remembered))
        for label_id, region in enumerate(slices, start=1):
            rs, cs = region
            r0, r1, c0, c1 = max(0, rs.start-band_cells), min(raw.shape[0], rs.stop+band_cells), max(0, cs.start-band_cells), min(raw.shape[1], cs.stop+band_cells)
            cluster = labels[r0:r1, c0:c1] == label_id
            band = ndi.binary_dilation(cluster) & self.free[r0:r1, c0:c1]
            for _ in range(band_cells-1):
                band = ndi.binary_dilation(band) & self.free[r0:r1, c0:c1]
            (rows, cols), (frontier_rows, frontier_cols) = np.where(band), np.where(cluster)
            rows, cols = rows+r0, cols+c0
            xs, ys = ox+(cols+0.5)*res, oy+(rows+0.5)*res
            distances, clear = np.hypot(xs-robot[0], ys-robot[1]), self.clearance[rows, cols]
            minimum = TINY_CLEARANCE_M if sizes[label_id] <= 12 else MIN_CLEARANCE_M
            centre_x,centre_y = ox+(float(frontier_cols.mean())+c0+0.5)*res,oy+(float(frontier_rows.mean())+r0+0.5)*res
            committed = bool(np.any(remembered[frontier_rows+r0,frontier_cols+c0]))
            region_id = regions[frontier_rows[0]+r0,frontier_cols[0]+c0]
            entry = region_sizes[region_id]*res*res >= 0.16 and region_sizes[region_id] > sizes[label_id]
            pocket = region_id not in outside and entry
            patch_rows,patch_cols = np.where(regions == region_id) if pocket else np.where(labels[rs,cs] == label_id)
            footprint = np.column_stack((ox+(patch_cols+(0 if pocket else cs.start)+0.5)*res,oy+(patch_rows+(0 if pocket else rs.start)+0.5)*res))
            if pocket: centre_x,centre_y = footprint.mean(axis=0)
            quality = -1.5*np.hypot(xs-centre_x, ys-centre_y) + 2.8*np.minimum(clear,0.25) - 0.5*self.routes[rows,cols]
            for bx,by,until in getattr(self,'failed_views',()):
                if until>time.monotonic(): quality -= 4.0*np.exp(-((xs-bx)**2+(ys-by)**2)/0.18)
            inward = math.atan2(centre_y-robot[1],centre_x-robot[0])
            if pocket: quality -= 0.75*np.abs((xs-robot[0])*math.sin(inward)-(ys-robot[1])*math.cos(inward))
            key = frozenset(map(tuple,np.floor(footprint/res+1e-6).astype(int)))
            retry_after = max((until for n,until in self._region_matches(key) if n>=2),default=0.0)
            if getattr(self,'view_attempts',{}).get(key,0) >= (3 if len(key)*res*res<=0.04+1e-9 else 6): continue
            direction = robot[2] if self.travel_heading is None else self.travel_heading
            if committed: quality += (0.0 if pocket else 4.0)*np.cos(np.arctan2(ys-robot[1],xs-robot[0])-direction)
            reachable = (clear >= minimum) & (obstacle_clearance[rows,cols]>=MIN_CLEARANCE_M) & (raw[rows,cols]<GOAL_COST_LIMIT) & self.connected[rows,cols] & (distances >= 0.18)
            unblocked = np.array([not self._is_blocked(x,y) for x,y in zip(xs,ys)],dtype=bool)
            gaveup = np.array([self._given_up(x,y) for x,y in zip(xs,ys)],dtype=bool) if getattr(self,'given_up',None) else np.zeros(len(xs),dtype=bool)
            self.waiting |= bool(np.any(reachable & ~unblocked & ~gaveup))
            viable = reachable & unblocked
            if previous is not None:
                forward = previous.arrival if previous.arrival is not None else robot[2]
                advance = (xs-previous.x)*math.cos(forward)+(ys-previous.y)*math.sin(forward)
                viable &= (np.hypot(xs-previous.x,ys-previous.y) >= HANDOFF_MIN_JUMP_M) & (advance >= 0.35)
            min_distance, visible = 0.18 if sizes[label_id] <= 12 else 0.35, np.zeros(len(rows))
            if pocket:
                indices = np.flatnonzero(viable & (distances >= min_distance))
                if not len(indices): continue
                indices = np.unique(np.r_[indices[np.linspace(0,len(indices)-1,min(64,len(indices))).astype(int)],indices[np.argsort(quality[indices])[-32:]]])
                visible[indices] = self._visibility(raw,rows[indices],cols[indices],frontier_rows+r0,frontier_cols+c0)
                viable &= visible > 0
                quality += 0.5*visible/max(1.0,float(visible.max()))
            for index in np.argsort(quality)[::-1]:
                x, y = float(xs[index]), float(ys[index])
                if not viable[index] or distances[index] < min_distance: continue
                row, col = int(rows[index]), int(cols[index])
                offsets = (frontier_rows+r0-row)**2 + (frontier_cols+c0-col)**2
                gain = max(1,int(visible[index])) if pocket else int(np.count_nonzero(offsets<=radius*radius))
                nearest = int(np.argmin(offsets))
                fx, fy = ox+(frontier_cols[nearest]+c0+0.5)*res, oy+(frontier_rows[nearest]+r0+0.5)*res
                departure, arrival = self._route_headings(row, col, robot)
                route_retry = max(retry_after,self._exit_retry(robot,departure))
                candidates.append(Candidate(x, y, int(sizes[label_id]), gain,
                    float(clear[index]), float(distances[index]), route=float(self.routes[row,col]),
                    frontier_x=float(fx), frontier_y=float(fy), departure=departure, arrival=arrival, committed=committed,footprint=footprint,pocket=pocket,key=key,entry=bool(entry),retry_after=route_retry))
                break  # One representative approach per cluster, not its cheapest edge.
        self.cleanup = (getattr(self,'goal_number',0)>=12 and self.frontier_count<=140) or (bool(candidates) and not any(c.size>=16 and not c.pocket for c in candidates))
        return candidates

    def _connected_space(self, robot):
        res, origin = self.grid.info.resolution, self.grid.info.origin.position
        row, col = math.floor((robot[1]-origin.y)/res), math.floor((robot[0]-origin.x)/res)
        self.connected, self.routes = np.zeros_like(self.free), np.full(self.free.shape, math.inf)
        if not (0 <= row < self.free.shape[0] and 0 <= col < self.free.shape[1]): return
        if not self.free[row, col]:
            radius = max(1, math.ceil(0.2/res))
            r0, c0 = max(0, row-radius), max(0, col-radius)
            rows, cols = np.where(self.free[r0:row+radius+1, c0:col+radius+1])
            if not rows.size: return
            index = np.argmin((rows+r0-row)**2 + (cols+c0-col)**2)
            row, col = int(rows[index]+r0), int(cols[index]+c0)
        if getattr(self, 'graph_revision', -1) != self.revision:
            self.graph_cells = np.column_stack(np.where(self.free))
            self.graph_ids = np.full(self.free.shape, -1, dtype=np.int32)
            self.graph_ids[self.free] = np.arange(len(self.graph_cells))
            right, down = self.free[:,:-1] & self.free[:,1:], self.free[:-1,:] & self.free[1:,:]
            a = np.concatenate((self.graph_ids[:,:-1][right], self.graph_ids[:-1,:][down]))
            b = np.concatenate((self.graph_ids[:,1:][right], self.graph_ids[1:,:][down]))
            weights = np.full(a.size, res)
            for left, right_col in ((slice(None,-1), slice(1,None)), (slice(1,None), slice(None,-1))):
                diagonal = self.free[:-1,left] & self.free[1:,right_col] & self.free[1:,left] & self.free[:-1,right_col]
                a, b = np.r_[a,self.graph_ids[:-1,left][diagonal]], np.r_[b,self.graph_ids[1:,right_col][diagonal]]
                weights = np.r_[weights,np.full(int(diagonal.sum()),res*math.sqrt(2))]
            n = len(self.graph_cells)
            self.graph = sparse.coo_matrix((weights, (a,b)), shape=(n,n)).tocsr()
            self.graph_revision = self.revision
        self.route_costs, self.predecessors = sparse.csgraph.dijkstra(self.graph, directed=False, indices=int(self.graph_ids[row,col]), return_predecessors=True)
        self.routes[self.free] = self.route_costs
        self.connected = np.isfinite(self.routes)

    def _route_headings(self, row, col, robot):
        node = tail = int(self.graph_ids[row,col])
        previous = int(self.predecessors[node])
        while self.predecessors[tail] >= 0 and self.route_costs[node]-self.route_costs[tail] < 0.35:
            tail = int(self.predecessors[tail])
        arrival = math.atan2(row-self.graph_cells[tail,0], col-self.graph_cells[tail,1]) if tail != node else robot[2]
        while previous >= 0 and self.route_costs[node] > 0.5:
            node, previous = previous, int(self.predecessors[previous])
        r, c = self.graph_cells[node]
        origin, res = self.grid.info.origin.position, self.grid.info.resolution
        departure = math.atan2(origin.y+(r+0.5)*res-robot[1], origin.x+(c+0.5)*res-robot[0])
        return departure, arrival

    def _score(self, candidate, robot):
        heading = candidate.departure if candidate.departure is not None else math.atan2(candidate.y-robot[1], candidate.x-robot[0])
        alignment = math.cos(heading-robot[2])
        continuity = alignment if self.travel_heading is None else math.cos(heading-self.travel_heading)
        return (SIZE_WEIGHT*math.sqrt(candidate.size) + math.log1p(candidate.gain) + DIST_WEIGHT*candidate.route + ANGLE_WEIGHT*max(0.0, alignment)
                + CONTINUITY_WEIGHT*continuity - REVERSAL_PENALTY*max(0.0, -continuity) + 4.0*min(candidate.clearance, 0.4))

    def _select(self, candidates, robot):
        if not candidates: return None
        ready = [c for c in candidates if c.retry_after<=time.monotonic()]
        if any(c.size>=LOCAL_FRONTIER_CELLS or c.pocket or c.entry for c in ready): candidates = ready
        # With no useful alternative, try a fresh endpoint instead of waiting minutes.
        normal = [c for c in candidates if c.size >= 16 or c.pocket or c.entry]
        cleanup = getattr(self,'cleanup',False)
        # Collect nearby remnants together instead of repeatedly crossing the map by cluster size.
        available = candidates if cleanup else normal or candidates
        largest = max(c.size for c in available)
        productive = [c for c in candidates if c.pocket or c.entry or c.size>=LOCAL_FRONTIER_CELLS]
        sweep_limit = max(LOCAL_SWEEP_M,min(4.5,min((c.route for c in productive),default=0.0)+1.0))
        local = [c for c in productive if c.route<=sweep_limit]
        local_limit = max(LOCAL_SWEEP_M,min(c.route for c in local or available)+1.5)
        committed = [c for c in available if c.committed and c.route<=local_limit and (c.pocket or (not cleanup and (not normal or c.size>=0.2*largest)))]
        destination = getattr(self, 'destination', None)
        if committed and destination is not None and destination.frontier_x is not None: committed = [min(committed,key=lambda c: math.hypot(c.frontier_x-destination.frontier_x,c.frontier_y-destination.frontier_y))]
        pool = committed or local or [c for c in available if c.size >= 0.75*largest or (c.route<=local_limit and c.size>=0.2*largest)]
        if cleanup:
            nearest = min(c.route for c in candidates)
            # Bound cleanup detours before comparing gain; do not cross the maze for a few more pixels.
            nearby = [c for c in candidates if c.route<=nearest+max(1.0,0.2*nearest)]
            pool = [c for c in committed if any(c is other for other in nearby)] or nearby
        selected = max(pool,key=lambda c: math.log1p(c.gain)/(c.route+0.75) if cleanup else self._score(c,robot)) if normal or local else min(candidates,key=lambda c:(c.route,-c.gain))
        self._aim(selected, robot)
        return selected

    def _visibility(self, raw, rows, cols, frontier_rows, frontier_cols):
        sample = np.linspace(0,len(frontier_rows)-1,min(64,len(frontier_rows))).astype(int)
        fr,fc,counts = frontier_rows[sample],frontier_cols[sample],np.zeros(len(rows))
        for start in range(0,len(rows),16):
            rr,cc = rows[start:start+16,None],cols[start:start+16,None]
            dr,dc = fr[None,:]-rr,fc[None,:]-cc
            steps = np.maximum(abs(dr),abs(dc))
            along = np.arange(int(steps.max())+1)
            fraction = np.minimum(along[None,None,:]/np.maximum(steps[:,:,None],1),1)
            ray_rows, ray_cols = np.rint(rr[:,:,None]+dr[:,:,None]*fraction).astype(int), np.rint(cc[:,:,None]+dc[:,:,None]*fraction).astype(int)
            cells, before_frontier = raw[ray_rows,ray_cols], along[None,None,:] < steps[:,:,None]
            blocked = ((cells < 0)|(cells >= FREE_THRESHOLD)) & before_frontier
            counts[start:start+16] = (~blocked.any(axis=2)).sum(axis=1)*len(frontier_rows)/len(sample)
        return counts

    def _aim(self, candidate, robot):
        if candidate.arrival is not None: yaw = candidate.arrival
        elif candidate.size <= 12 and candidate.frontier_x is not None and candidate.frontier_y is not None: yaw = math.atan2(candidate.frontier_y-candidate.y, candidate.frontier_x-candidate.x)
        else: yaw = math.atan2(candidate.y-robot[1], candidate.x-robot[0])
        candidate.pose = self._pose(candidate.x, candidate.y, yaw)

    def _start(self, candidate, robot):
        self.active_path, self.goal_origin = None, robot
        if getattr(self,'current',None) is None:
            self.last_warn = ''
            try: path = self.getPath(self._pose(*robot),candidate.pose,use_start=True)
            except Exception: path = None
            if path is None and self._start_blocked(robot): return False
            if path is None or not path.poses or (len(path.poses)==1 and candidate.distance>0.25):
                self._blacklist(candidate.x,candidate.y,12.0,0.25,'no path')
                self._region_failed(candidate)
                self._remember(candidate)
                self._log('Recovery: goal approach blocked; choosing a safer point')
                at = self.nopath_at
                self.nopath_n = self.nopath_n+1 if at is not None and math.hypot(robot[0]-at[0],robot[1]-at[1]) < 0.3 else 1
                self.nopath_at = robot
                if self.nopath_n >= LE_NOPATH_TRIGGER: self._le_start(f'{self.nopath_n} goals in a row have no path from here')
                return False
            try: self.active_path = np.array([(p.pose.position.x,p.pose.position.y) for p in path.poses],dtype=float)
            except (AttributeError,TypeError,ValueError): pass
            # MAKE ROOM: if the route starts in a very different direction and there is no room to pivot here,
            # back straight out first (no turning) so Nav2 has space to line up instead of grinding round in a tight spot.
            try:
                ap = self.active_path
                if ap is not None and len(ap) >= 2 and self.le_pts is not None:
                    seg = np.r_[0.0, np.cumsum(np.hypot(np.diff(ap[:,0]), np.diff(ap[:,1])))]
                    k = min(len(ap)-1, int(np.searchsorted(seg, 0.4)))
                    turn = (math.atan2(ap[k,1]-robot[1], ap[k,0]-robot[0])-robot[2]+math.pi) % (2*math.pi) - math.pi
                    for _ in range(2):
                        if abs(turn) < math.radians(60) or _le_can_spin(self.le_pts, turn): break
                        if self._free_run(True) >= 0.1: self.nudge_dir = -1
                        moved = self._nudge(0.35)
                        self._log(f'Recovery: no room to turn {math.degrees(turn):.0f} deg here; backed straight out {moved:.2f} m first')
                        r2 = self._robot()
                        if moved < 0.05 or r2 is None: break
                        turn = (math.atan2(ap[k,1]-r2[1], ap[k,0]-r2[0])-r2[2]+math.pi) % (2*math.pi) - math.pi
            except Exception:
                pass
        try: accepted = self.goToPose(candidate.pose)
        except Exception: accepted = False
        if not accepted:
            self._blacklist(candidate.x,candidate.y,30.0,0.3,'goal rejected')
            self._region_failed(candidate)
            self._remember(candidate)
            return False
        self.current = self.destination = candidate
        self.goal_number += 1
        self.nopath_n = 0
        self.startocc_n, self.nudge_dir = 0, 0
        self.goal_started = self.last_motion = time.monotonic()
        self.motion_pose, self.travel_heading = robot, candidate.departure if candidate.departure is not None else math.atan2(candidate.y-robot[1], candidate.x-robot[0])
        self.best_remaining, self.progress_source, self.last_route_progress = math.inf, None, self.goal_started
        self._log(f'{self.goal_number} -> ({candidate.x:.2f}, {candidate.y:.2f}), cluster={candidate.size}')
        return True

    def _handoff(self, robot):
        old = self.current
        if self.revision == self.last_handoff_scan or old.size <= 12 or old.pocket or (old.entry and old.size<16): return False
        self.last_handoff_scan = self.revision
        forward = old.arrival if old.arrival is not None else robot[2]
        candidates = self._scan(robot, previous=old)
        if not candidates: return False
        selected = self._select(candidates, robot)
        if getattr(self,'pending_cells',0)>=max(4,0.25*old.size) and not selected.committed and math.hypot(old.x-robot[0],old.y-robot[1])>0.35: return False
        heading = selected.departure if selected.departure is not None else math.atan2(selected.y-robot[1],selected.x-robot[0])
        if selected.size < 3 or math.hypot(selected.x-old.x,selected.y-old.y) < HANDOFF_MIN_JUMP_M or math.cos(heading-forward) <= 0.35:
            return False
        if self._start(selected, robot):
            self.blocked.append((old.x, old.y, time.monotonic()+VISIT_COOLDOWN_S, VISIT_RADIUS_M))
            return True
        return False

    def _monitor(self, robot):
        now = time.monotonic()
        if self.recovery_stage is not None: return self._recovery_tick()
        if self.isTaskComplete():
            if self.getResult() != TaskResult.SUCCEEDED:
                return self._begin_recovery('Nav2 failed', stopped=True)
            self._remember(self.current)
            self.blocked.append((self.current.x, self.current.y,
                now+(5.0 if self.current.size <= 12 else VISIT_COOLDOWN_S), 0.15 if self.current.size <= 12 or self.current.pocket else VISIT_RADIUS_M))
            self.arrival_revision, self.settle_deadline, self.next_plan = self.revision, now+1.0, now+0.15
            self.current, self.travel_heading = None, robot[2]
            return
        distance = math.hypot(self.current.x-robot[0], self.current.y-robot[1])
        feedback = getattr(self.getFeedback(),'distance_remaining',math.nan)
        valid = math.isfinite(feedback) and feedback >= 0 and (feedback > 0 or distance <= 0.35)
        source = 'path' if valid else (self.progress_source or 'position')
        remaining = float(feedback) if valid else self.best_remaining if source == 'path' else distance
        if source != self.progress_source:
            self.progress_source, self.best_remaining, self.last_route_progress = source, remaining, now
        if remaining < self.best_remaining-0.08:
            self.best_remaining, self.last_route_progress = remaining, now
        elif remaining > self.best_remaining+0.5:
            self.best_remaining = remaining
        px, py, _ = self.motion_pose
        if math.hypot(robot[0]-px, robot[1]-py) >= 0.05:
            self.motion_pose, self.last_motion = robot, now
        if (distance <= HANDOFF_DISTANCE_M and remaining <= HANDOFF_DISTANCE_M+0.4
                and self.current.distance-distance >= 0.25 and now-self.last_motion <= 2.0
                and now-self.goal_started >= HANDOFF_MIN_DRIVE_S and self._handoff(robot)):
            return
        motion_idle, route_idle = now-self.last_motion, now-self.last_route_progress
        if now-self.goal_started >= INITIAL_TURN_GRACE_S and motion_idle >= STALL_TIMEOUT_S:
            if route_idle >= NO_ROUTE_PROGRESS_S or motion_idle >= STATIONARY_LIMIT_S:
                self._begin_recovery(f'no movement {motion_idle:.0f}s, no route progress {route_idle:.0f}s')

    def _begin_recovery(self, reason, stopped=False):
        if self.recovery_stage is not None: return
        robot = self._robot()
        if reason == 'Nav2 failed' and robot is not None and self._wall_retry(robot): return
        location = f' at ({robot[0]:.2f}, {robot[1]:.2f}), {math.hypot(self.current.x-robot[0],self.current.y-robot[1]):.1f} m from goal' if robot is not None else ''
        self._log(f'Recovery: {reason}{location}; stopping goal {self.goal_number}', True)
        self.recovery_spun = False
        if robot is not None and reason.startswith('no movement'):
            path, heading = getattr(self,'active_path',None), None
            if path is not None and len(path)>=2 and np.isfinite(path).all():
                distances = np.hypot(path[:,0]-robot[0],path[:,1]-robot[1])
                index = int(np.argmin(distances))
                if distances[index]<=0.6:
                    steps = np.r_[0.0,np.linalg.norm(np.diff(path[index:],axis=0),axis=1).cumsum()]
                    point = path[min(len(path)-1,index+int(np.searchsorted(steps,0.4)))]
                    if np.linalg.norm(point-np.array(robot[:2]))>=0.15: heading = math.atan2(point[1]-robot[1],point[0]-robot[0])
            elif math.hypot(robot[0]-getattr(self,'goal_origin',robot)[0],robot[1]-getattr(self,'goal_origin',robot)[1])<0.75:
                heading = self.current.departure
            if heading is not None:
                self.failed_exits = getattr(self,'failed_exits',deque(maxlen=20))
                self.failed_exits.append((robot[0],robot[1],heading,time.monotonic()+60.0))
                self._log(f'Blacklist: exit at ({robot[0]:.2f}, {robot[1]:.2f}); other directions first for 60s')
        anchor = getattr(self,'recovery_anchor',None)
        if robot is not None and (anchor is None or math.hypot(robot[0]-anchor[0],robot[1]-anchor[1])>=0.75):
            self.recovery_anchor, self.stagnant_recoveries = robot, 0
        self.recovery_origin, self.stagnant_recoveries = robot, getattr(self,'stagnant_recoveries',0)+1
        if robot is not None:
            side = math.sin(math.atan2(self.current.y-robot[1],self.current.x-robot[0])-robot[2])
            if abs(side)>0.25: self.recovery_turn = -1.0 if side>0 else 1.0
        self.destination = None
        self._remember(self.current)
        self._blacklist(self.current.x,self.current.y,FAILED_COOLDOWN_S,0.65,'navigation failed')
        self._region_failed(self.current)
        # LASER FIRST: on the logs Nav2 back-up/spin failed every time while the LiDAR escape got out ~8 in 10,
        # so try the LiDAR escape straight away; Nav2's recoveries are only the fallback (4 escapes per spot max).
        if self._le_start('stuck - fast LiDAR escape'): return
        self.recovery_stage, self.recovery_deadline, self.recovery_cancel_sent = 'stop', time.monotonic()+2.0, False
        if stopped: self._recovery_tick()
        else: self.cancelTask()

    def _recovery_action(self, stage):
        self.recovery_stage, self.recovery_deadline, self.recovery_cancel_sent = stage, time.monotonic()+4.5, False
        try:
            if stage == 'backup':
                self._log('Recovery: backing up 0.15 m slowly')
                accepted = self.backup(backup_dist=0.20, backup_speed=0.15, time_allowance=3)
            else:
                self.recovery_spun = True       # NO BIG SPINS: Nav2 spin recovery removed (it never got the robot out)
                accepted = False
            if not accepted:
                self._log(f'Recovery: {stage} rejected', True)
                self.recovery_stage = 'skip_'+stage
        except Exception as error:
            self._log(f'Recovery: {stage} error: {error}', True)
            self.cancelTask()
            self.recovery_cancel_sent = True

    def _escape(self):
        robot, grid = self._robot(), getattr(self,'grid',None)
        if robot is None or grid is None: return False
        raw, res, origin = np.asarray(grid.data,dtype=np.int8).reshape(grid.info.height,grid.info.width), grid.info.resolution, grid.info.origin.position
        known = (raw>=0)&(raw<GOAL_COST_LIMIT)
        clear = ndi.distance_transform_edt(np.pad(known,1))[1:-1,1:-1]*res
        self.free = (raw>=0)&(raw<FREE_THRESHOLD)
        self._connected_space(robot)
        rows, cols = np.where(known & self.connected & (clear>=MIN_CLEARANCE_M))
        xs, ys = origin.x+(cols+0.5)*res, origin.y+(rows+0.5)*res
        distances, headings = np.hypot(xs-robot[0],ys-robot[1]), np.arctan2(ys-robot[1],xs-robot[0])
        forward = np.cos(headings-robot[2])
        viable = (distances>=0.3)&(distances<=0.7)&(self.routes[rows,cols]<=1.0)&(forward>=0)
        now = time.monotonic()
        options = np.array([i for i in np.flatnonzero(viable) if not any(until>now and math.hypot(xs[i]-bx,ys[i]-by)<0.2 for bx,by,until in getattr(self,'escape_blocked',()))],dtype=int)
        quality = 2*forward[options]+4*np.minimum(clear[rows[options],cols[options]],0.35)-abs(distances[options]-0.5)
        attempted = []
        for index in options[np.argsort(quality)[::-1]]:
            x, y = float(xs[index]), float(ys[index])
            if any(math.hypot(x-ax,y-ay)<0.2 for ax,ay in attempted): continue
            if len(attempted)>=3: break
            attempted.append((x,y))
            pose = self._pose(x,y,float(headings[index]))
            try:
                path = self.getPath(self._pose(*robot),pose,use_start=True)
                if path is None or len(path.poses)<2: continue
                positions = np.array([(p.pose.position.x,p.pose.position.y) for p in path.poses])
                if np.linalg.norm(np.diff(positions,axis=0),axis=1).sum()>1.2: continue
            except Exception: continue
            self.escape_point, self.recovery_stage, self.recovery_deadline, self.recovery_cancel_sent = (x,y), 'escape', time.monotonic()+12, False
            try:
                if not self.goToPose(pose): continue
            except Exception:
                self.cancelTask()
                self.recovery_cancel_sent = True
            self._log(f'Recovery: local escape -> ({x:.2f}, {y:.2f})')
            return True
        return False

    def _recovery_tick(self):
        stage = self.recovery_stage
        if not stage.startswith('skip_') and not self.isTaskComplete():
            if time.monotonic() >= self.recovery_deadline and not self.recovery_cancel_sent:
                self._log(f'Recovery: {stage} timed out; waiting for it to stop', True)
                self.cancelTask()
                self.recovery_cancel_sent = True
            return  # Never start the next action while an old action is running.
        if stage in ('backup', 'spin', 'escape') and self.getResult() != TaskResult.SUCCEEDED: self._log(f'Recovery: {stage} ended without success', True)
        if stage == 'stop':
            self._log('Recovery: clearing stale obstacle costs')
            try: self.clearAllCostmaps()
            except Exception as error: self._log(f'Recovery: costmap clear failed: {error}',True)
            if self.stagnant_recoveries>=2 and self._escape(): return
            self._recovery_action('backup')
            return
        robot, origin = self._robot(), getattr(self,'recovery_origin',None)
        moved = math.hypot(robot[0]-origin[0],robot[1]-origin[1]) if robot is not None and origin is not None else 0.0
        if stage in ('backup','skip_backup') and moved<0.1:
            if self._escape(): return
            return self._recovery_action('spin')
        if stage == 'escape' and moved<0.1:
            self.escape_blocked = getattr(self,'escape_blocked',deque(maxlen=12))
            self.escape_blocked.append((*self.escape_point,time.monotonic()+30))
            self._log(f'Blacklist: escape ({self.escape_point[0]:.2f}, {self.escape_point[1]:.2f}); 30s; no movement')
            if not getattr(self,'recovery_spun',False): return self._recovery_action('spin')
        elif stage in ('spin','skip_spin') and moved<0.1 and self.stagnant_recoveries>=2:
            if self._escape(): return
        if moved<0.1 and self.stagnant_recoveries>=2 and self._le_start('Nav2 recoveries could not move the robot'):
            return
        if moved<0.1 and self.stagnant_recoveries>=2:
            self.finished = time.monotonic()
            self._log('Recovery: stopped; robot cannot make safe motion; exploration incomplete',True)
        else:
            self._log(f'Recovery: moved {moved:.2f} m; selecting a new approach' if moved>=0.1 else 'Recovery: no translation confirmed; allowing one retry')
        self.recovery_stage = self.current = None
        self.next_plan = time.monotonic()+0.15

    def _le_scan(self, m):
        pts, a, self_hits = [], m.angle_min, 0
        for r in m.ranges:
            if m.range_min < r < min(m.range_max, 4.0) and math.isfinite(r):
                x = LE_LASER_X+r*math.cos(a+LE_LASER_YAW); y = r*math.sin(a+LE_LASER_YAW)
                # DOOR FIX: only returns right at the LiDAR housing (< 12 cm) are the robot itself. Anything further away,
                # even inside the outline, is a real obstacle touching the robot (a door, a chair leg) and must block escapes.
                if r >= 0.12: pts.append((x, y))
                if _le_inside(x, y, 0.04) and r >= 0.12: self_hits += 1
            a += m.angle_increment
        self.le_pts = pts
        if self_hits >= 3 and time.monotonic()-getattr(self, 'selfhit_t', 0.0) > 30.0:
            self.selfhit_t = time.monotonic()
            self._log(f'Recovery: {self_hits} LiDAR points touching the robot outline - something is right against it', True)

    def _le_cmd(self, v, w):
        t = TwistStamped(); t.header.stamp = self.get_clock().now().to_msg(); t.header.frame_id = 'base_link'
        t.twist.linear.x, t.twist.angular.z = float(v), float(w); self.le_pub.publish(t)

    def _le_start(self, reason):
        robot = self._robot()
        if robot is None or self.le_pts is None: return False
        key = (round(robot[0]/0.5), round(robot[1]/0.5))
        if self.le_tries.get(key, 0) >= 4: return False
        self.le_tries[key] = self.le_tries.get(key, 0)+1
        try: self.cancelTask()
        except Exception: pass
        self._log(f'Recovery: {reason}; spinning to find open space (laser escape)', True)
        self.recovery_stage, self.current, self.destination = 'laser', None, None
        self.le_state, self.le_t0, self.le_start_pos = 'plan', time.monotonic(), robot
        return True

    def _le_done(self, msg):
        self._le_cmd(0.0, 0.0)
        self._log('Recovery: laser escape '+msg)
        try: self.clearAllCostmaps()
        except Exception: pass
        self.recovery_stage = self.current = None
        self.nopath_n, self.next_plan = 0, time.monotonic()+0.8

    def _le_tick(self, robot):
        pts = self.le_pts
        if pts is None: return
        if time.monotonic()-self.le_t0 > LE_TIMEOUT_S: return self._le_done('timed out')
        if self.le_state == 'plan':
            b = _le_plan(pts)
            if b is None:
                moved = self._nudge(0.25)
                if moved < 0.05: moved = self._retrace(0.5)
                return self._le_done(f'tight squeeze: nudged {moved:.2f} m straight' if moved >= 0.05 else 'found no safe direction - please help me')
            _, a, run, d = b
            self.le_goal, self.le_dir = robot[2]+a, d
            self._log(f'Recovery: laser escape turn {math.degrees(a):+.0f} deg, then {"forward" if d > 0 else "reverse"} (up to {min(run, LE_DRIVE_M):.2f} m)')
            self.le_state = 'spin' if abs(a) > math.radians(3) else 'creep'
            self.le_start_pos = robot
        elif self.le_state == 'spin':
            err = math.atan2(math.sin(self.le_goal-robot[2]), math.cos(self.le_goal-robot[2]))
            if abs(err) < math.radians(4): self._le_cmd(0.0, 0.0); self.le_state = 'creep'; self.le_start_pos = robot; return
            if not _le_can_spin(pts, math.copysign(math.radians(4), err)): self._le_cmd(0.0, 0.0); self.le_state = 'plan'; return
            self._le_cmd(0.0, math.copysign(min(LE_SPIN_W, 0.5+abs(err)), err))
        elif self.le_state == 'creep':
            moved = math.hypot(robot[0]-self.le_start_pos[0], robot[1]-self.le_start_pos[1])
            if moved >= LE_DRIVE_M: return self._le_done(f'done: out by {moved:.2f} m, exploring again')
            if any(_le_inside(x-0.06*self.le_dir, y, LE_MARGIN) for x, y in pts):
                if moved >= 0.15: return self._le_done(f'done: moved {moved:.2f} m, exploring again')
                self._le_cmd(0.0, 0.0); self.le_state = 'plan'; return
            self._le_cmd(LE_CREEP_V*self.le_dir, 0.0)

    # --- SPADE UNSTICK v1 ---
    def warn(self, message):
        self.last_warn = str(message)
        super().warn(message)

    def _cell_cost(self, x, y):
        g = self.grid
        if g is None: return -1
        i = int((x-g.info.origin.position.x)/g.info.resolution); j = int((y-g.info.origin.position.y)/g.info.resolution)
        return g.data[j*g.info.width+i] if 0 <= i < g.info.width and 0 <= j < g.info.height else -1

    def _free_run(self, back):
        pts, d = self.le_pts or [], 0.0
        while d < 0.6:
            sh = -(d+0.03) if back else d+0.03
            if any(_le_inside(x-sh, y, 0.01) for x, y in pts): break
            d += 0.03
        return d

    def _nudge(self, dist):
        """Drive straight (forward or reverse, whichever the LiDAR says is free) up to dist metres."""
        start = self._robot()
        if start is None or self.le_pts is None: return 0.0
        f, b = self._free_run(False), self._free_run(True)
        d = self.nudge_dir if getattr(self, 'nudge_dir', 0) and (f if self.nudge_dir > 0 else b) >= 0.06 else (1 if f >= b else -1)
        if (f if d > 0 else b) < 0.05: return 0.0
        self.nudge_dir, t0, moved = d, time.monotonic(), 0.0
        while rclpy.ok() and time.monotonic()-t0 < dist/0.10+3.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            robot = self._robot()
            if robot is None: continue
            moved = math.hypot(robot[0]-start[0], robot[1]-start[1])
            if moved >= dist or any(_le_inside(x-0.04*d, y, 0.01) for x, y in (self.le_pts or [])): break
            self._le_cmd(0.16*d, 0.0)
        for _ in range(3): self._le_cmd(0.0, 0.0); rclpy.spin_once(self, timeout_sec=0.05)
        return moved

    def _retrace(self, dist):
        # back out along the trail we drove in on - it was free a moment ago
        trail, start = list(getattr(self, 'trail', ())), self._robot()
        if start is None or len(trail) < 3: return 0.0
        acc, target = 0.0, trail[0]
        for i in range(len(trail)-1, 0, -1):
            acc += math.hypot(trail[i][0]-trail[i-1][0], trail[i][1]-trail[i-1][1])
            if acc >= dist: target = trail[i-1]; break
        if math.hypot(target[0]-start[0], target[1]-start[1]) < 0.1: return 0.0
        self._log(f'Recovery: boxed in; backing out the way I came ({dist:.1f} m)', True)
        t0, moved = time.monotonic(), 0.0
        while rclpy.ok() and time.monotonic()-t0 < 12.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            r = self._robot()
            if r is None: continue
            moved = math.hypot(r[0]-start[0], r[1]-start[1])
            dx, dy = target[0]-r[0], target[1]-r[1]
            if math.hypot(dx, dy) < 0.08: break
            err = math.atan2(dy, dx)-(r[2]+math.pi)
            err = math.atan2(math.sin(err), math.cos(err))
            pts = [(x, y) for x, y in (self.le_pts or []) if not _le_inside(x, y, 0.06)]
            if any(_le_inside(x+0.05, y, 0.0) for x, y in pts): break
            self._le_cmd(-0.14 if abs(err) < 0.8 else 0.0, max(-0.9, min(0.9, 1.5*err)))
        for _ in range(3): self._le_cmd(0.0, 0.0); rclpy.spin_once(self, timeout_sec=0.05)
        while self.trail and math.hypot(self.trail[-1][0]-target[0], self.trail[-1][1]-target[1]) > 0.08: self.trail.pop()
        return moved

    def _start_blocked(self, robot):
        w, now = getattr(self, 'last_warn', ''), time.monotonic()
        if 'error code:207' in w or 'timed out waiting' in w:          # costmap hiccup: just wait, blame nobody
            self.next_plan = now+1.0
            return True
        if 'error code:205' not in w and 'Start occupied' not in w and self._cell_cost(robot[0], robot[1]) < 100: return False
        self.startocc_n = getattr(self, 'startocc_n', 0)+1
        moved = self._nudge(min(0.15+0.10*(self.startocc_n-1), 0.45))
        if moved < 0.05: moved = self._retrace(0.5)
        if moved >= 0.05:
            self._log(f'Recovery: map marks the spot under me as a wall (ghost wall); nudged {moved:.2f} m, replanning', True)
            self.next_plan = time.monotonic()+0.5
        elif not self._le_start('map marks the spot under me as a wall'):
            if self.startocc_n % 8 == 1: self._log('Recovery: boxed in - give me a small push or say "back up"', True)
            self.next_plan = time.monotonic()+3.0
        return True

    def _wall_retry(self, robot):
        if self.current is None or self._cell_cost(robot[0], robot[1]) < 100: return False
        k = self.goal_number
        self.wall_retries = getattr(self, 'wall_retries', {})
        if self.wall_retries.get(k, 0) >= 3: return False
        self.wall_retries[k] = self.wall_retries.get(k, 0)+1
        moved = self._nudge(0.20)
        self._log(f'Recovery: Nav2 stopped on a ghost wall; nudged {moved:.2f} m, resuming goal {k}', True)
        try: ok = self.goToPose(self.current.pose)
        except Exception: ok = False
        if not ok: return False
        now = time.monotonic()
        self.goal_started = self.last_motion = self.last_route_progress = now
        self.motion_pose = self._robot() or robot
        return True

    def run(self):
        while rclpy.ok() and self.finished is None:
            rclpy.spin_once(self, timeout_sec=0.05)
            robot = self._robot()
            if robot is None or self.grid is None: continue
            if self.home is None: self.home = robot
            if self._finish_check(time.monotonic()): break
            if self._spin_guard(robot): continue
            tr = getattr(self, 'trail', None)
            if tr is None: tr = self.trail = deque(maxlen=400)
            if not tr or math.hypot(robot[0]-tr[-1][0], robot[1]-tr[-1][1]) > 0.05: tr.append((robot[0], robot[1]))
            if self.recovery_stage == 'laser':
                self._le_tick(robot)
                continue
            if self.current is not None:
                self._monitor(robot)
                continue
            now = time.monotonic()
            if now < self.next_plan: continue
            if self.revision == getattr(self,'arrival_revision',-1) and now < getattr(self,'settle_deadline',0.0): continue
            self.next_plan = now+0.35
            candidates = self._scan(robot)
            if candidates or self.waiting:
                self.empty_scans, self.empty_since = 0, None
            elif now-self.started >= COMPLETE_MIN_RUNTIME_S:
                self.empty_scans += 1
                self.empty_since = self.empty_since or now
                if self.empty_scans >= 4 and now-self.empty_since >= 2.5:
                    if self.frontier_count > 40 and now-self.started < FINISH_MIN_RUNTIME_S+FINISH_NO_GROWTH_S:  # SPADE FINISH v2: don't quit early
                        self.empty_scans, self.empty_since = 0, None
                        self.blocked.clear(); self.failed_exits.clear()
                        if not self._le_start('no reachable frontier yet'): self.next_plan = now+5.0
                        continue
                    self.finished = now
                    detail = f'{FINISH_COVERAGE*100:g}%+ reachable-area estimate; {self.residual_pixels} pixel cells left' if getattr(self,'pixel_done',False) else 'full reachable frontier cleared' if not self.frontier_count else f'stopped with {self.frontier_count} unresolved frontier cells; no productive safe approach remains'
                    self._log(f'complete: {self.goal_number} goals; '+detail+(f'; skipped {len(self.given_up)} cluttered spot(s)' if getattr(self,'given_up',None) else ''))
                    break
            selected = self._select(candidates, robot)
            if selected is not None: self._start(selected, robot)

def save_map(explorer, label):
    os.makedirs(os.path.dirname(MAP_SAVE_PATH), exist_ok=True)
    ok = True
    for cmd in (['ros2','service','call','/slam_toolbox/serialize_map','slam_toolbox/srv/SerializePoseGraph',"{filename: '%s'}" % MAP_SAVE_PATH],
                ['ros2','run','nav2_map_server','map_saver_cli','-f',MAP_SAVE_PATH,'--ros-args','-p','save_map_timeout:=10.0']):
        try: ok = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=40).returncode == 0 and ok
        except Exception: ok = False
    explorer._log(f'Recovery: map {"saved" if ok else "SAVE FAILED"} ({label}) -> {MAP_SAVE_PATH}', not ok)

def main(args=None):
    rclpy.init(args=args)
    explorer = FrontierExplorer()
    try:
        explorer.run()
        if explorer.finished is not None: save_map(explorer, 'before going home')
        if explorer.home is not None:
            explorer._log('Recovery: exploration done; returning home')
            home_ok = False
            for attempt in range(4):
                explorer.goToPose(explorer._pose(*explorer.home))
                while rclpy.ok() and not explorer.isTaskComplete(): rclpy.spin_once(explorer, timeout_sec=0.1)
                robot = explorer._robot()
                if explorer.getResult() == TaskResult.SUCCEEDED or (robot is not None and math.hypot(robot[0]-explorer.home[0], robot[1]-explorer.home[1]) < 0.35):
                    home_ok = True; break
                moved = explorer._retrace(0.5)
                if moved < 0.05: moved = explorer._nudge(0.15+0.10*attempt)
                explorer._log(f'Recovery: home attempt {attempt+1} failed; nudged {moved:.2f} m, trying again')
                for _ in range(20): rclpy.spin_once(explorer, timeout_sec=0.05)
            explorer._log('Recovery: home reached' if home_ok else 'Recovery: could not reach home')
            if explorer.finished is not None: save_map(explorer, 'final')
    except KeyboardInterrupt: pass
    finally:
        try: explorer.cancelTask()
        except Exception: pass
        explorer.destroyNode()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()

# SPADE UPDATE 2
# SPADE UPDATE 3
