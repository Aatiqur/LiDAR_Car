#!/usr/bin/env python3
"""Click-to-goal web interface for the robot. Open http://<pi>:8080 in a browser on the same network.
A click only previews a plan. The robot moves only after Go. Stop cancels the goal and sends zero velocity."""
import csv, json, math, os, statistics, threading, time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import Int64MultiArray, String
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

MAP_YAML = os.path.expanduser(os.environ.get('ROBOT_MAP', '~/maps/room_map_s308.yaml'))
CSV_PATH = os.path.expanduser('~/claude_logs/web_runs.csv')
PORT = int(os.environ.get('ROBOT_WEB_PORT', '8080'))
TIME_LIMIT = 120.0
EXTRA_TRAVEL = 2.5
WALL_WARN = 0.30
NEW_OBSTACLE_DIST = 0.15   # laser point this far from any map wall counts as not in the map
PLANNERS = [
    dict(id='GridBased', name='A*', note='Grid search with a goal heuristic (NavFn).'),
    dict(id='Dijkstra', name='Dijkstra', note='Grid search with no heuristic (NavFn).'),
    dict(id='ThetaStar', name='Theta*', note='Any-angle grid search, straighter paths.'),
    dict(id='HybridAStar', name='Hybrid A*', note='Searches with a turning radius (Smac). Forward arcs only here.'),
    dict(id='RRT', name='RRT', note='Random tree. Custom plugin, shortened after search. Path differs each time.'),
    dict(id='RRTStar', name='RRT*', note='RRT that keeps improving and rewires. Custom plugin. Path differs each time.'),
]
PLANNER_IDS = [p['id'] for p in PLANNERS]
PLANNER_NAME = {p['id']: p['name'] for p in PLANNERS}
MANUAL_TIMEOUT = 0.3
FRONT_BLOCK = 0.25


def load_map(path):
    meta = {}
    for line in open(path):
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    data = open(os.path.join(os.path.dirname(path), meta['image']), 'rb').read()
    pos, vals = 0, []
    while len(vals) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            while data[pos:pos + 1] != b'\n':
                pos += 1
            continue
        s = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        vals.append(data[s:pos])
    pos += 1
    assert vals[0] == b'P5', 'expected binary PGM'
    w, h = int(vals[1]), int(vals[2])
    raw = data[pos:pos + w * h]
    cells = []  # row 0 = top of image; 0 free, 1 occupied, 2 unknown
    for b in raw:
        cells.append(0 if b >= 250 else (1 if b <= 50 else 2))
    return dict(w=w, h=h, res=res, ox=ox, oy=oy, cells=cells)


class App(Node):
    def __init__(self):
        super().__init__('robot_map_web')
        g = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        self.map = load_map(MAP_YAML)
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.t_scan = 0.0
        self.t_odom = 0.0
        self.odom_xy = None
        self.travel = 0.0
        self.scan_points = []
        self.trail = []
        self.plan = []
        self.plan_info = None
        self.goal = None
        self.goal_h = None
        self.state = 'idle'
        self.message = 'Click the map to choose a goal.'
        self.nav = None
        self.last = None
        self.history = []
        self.planner = 'GridBased'
        self.compare = []
        self.new_points = []
        self.nearest_new = None
        self.nearest_any = None
        self.front = None
        self.v = self.w = 0.0
        self.ticks = None
        self.tick_rate = None
        self.t_ticks = None
        self.cmd = (0.0, 0.0)
        self.cov = None
        self.t_amcl = 0.0
        self.cm_state = None
        self.fb = None
        self.scan_times = deque(maxlen=40)
        self.odom_times = deque(maxlen=60)
        self.costmaps = {}
        self.manual = None
        self.min_new_during = None
        self.wall_cache = self.build_wall_field()
        self.create_subscription(Odometry, '/odom', self.on_odom, 20, callback_group=g)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data, callback_group=g)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.nav_ac = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=g)
        self.plan_ac = ActionClient(self, ComputePathToPose, 'compute_path_to_pose', callback_group=g)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.sel_pub = self.create_publisher(String, 'planner_selector', latched)
        self.create_subscription(Int64MultiArray, '/encoder', self.on_ticks, 20, callback_group=g)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', (m.linear.x, m.angular.z)), 10, callback_group=g)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 5, callback_group=g)
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state', lambda m: setattr(self, 'cm_state', (m.action_type, m.polygon_name)), 10, callback_group=g)
        for name in ('global', 'local'):
            self.create_subscription(OccupancyGrid, f'/{name}_costmap/costmap', lambda m, k=name: self.on_costmap(k, m),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE), callback_group=g)
        self.create_timer(0.1, self.tick, callback_group=g)
        self.select_planner('GridBased')

    # ---------- sensors ----------
    def on_odom(self, m):
        p = m.pose.pose.position
        with self.lock:
            self.t_odom = time.time()
            self.odom_times.append(self.t_odom)
            self.v, self.w = m.twist.twist.linear.x, m.twist.twist.angular.z
            if self.odom_xy is not None:
                self.travel += math.hypot(p.x - self.odom_xy[0], p.y - self.odom_xy[1])
            self.odom_xy = (p.x, p.y)

    def on_scan(self, m):
        self.t_scan = time.time()
        self.scan_times.append(self.t_scan)
        try:
            t = self.buf.lookup_transform('map', m.header.frame_id, rclpy.time.Time())
        except Exception:
            return
        q = t.transform.rotation
        yaw = 2 * math.atan2(q.z, q.w)
        tx, ty = t.transform.translation.x, t.transform.translation.y
        pts, new = [], []
        near_new, near_any, front = None, None, None
        for i in range(0, len(m.ranges), 2):
            r = m.ranges[i]
            if not math.isfinite(r) or r < 0.12 or r > 8.0:
                continue
            al = m.angle_min + i * m.angle_increment
            a = al + yaw
            px, py = round(tx + r * math.cos(a), 3), round(ty + r * math.sin(a), 3)
            near_any = r if near_any is None else min(near_any, r)
            # The laser faces backward on this robot: robot-forward is laser angle +-180 deg.
            if abs(math.remainder(al + math.pi, 2 * math.pi)) < math.radians(25):
                front = r if front is None else min(front, r)
            if self.wall_field(px, py) > NEW_OBSTACLE_DIST:
                new.append((px, py))
                near_new = r if near_new is None else min(near_new, r)
            else:
                pts.append((px, py))
        with self.lock:
            self.scan_points, self.new_points = pts, new
            self.nearest_new, self.nearest_any, self.front = near_new, near_any, front
            if self.nav and near_new is not None:
                self.min_new_during = near_new if self.min_new_during is None else min(self.min_new_during, near_new)

    def on_ticks(self, m):
        now = time.time()
        d = list(m.data)
        with self.lock:
            if self.ticks is not None and self.t_ticks and now > self.t_ticks:
                dt = now - self.t_ticks
                self.tick_rate = ((d[0] - self.ticks[0]) / dt, (d[1] - self.ticks[1]) / dt)
            self.ticks, self.t_ticks = d, now

    def on_amcl(self, m):
        c = m.pose.covariance
        with self.lock:
            self.cov = (math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.degrees(math.sqrt(max(c[35], 0))))
            self.t_amcl = time.time()

    def on_costmap(self, name, m):
        i = m.info
        with self.lock:
            self.costmaps[name] = dict(w=i.width, h=i.height, res=i.resolution, ox=i.origin.position.x, oy=i.origin.position.y, d=[int(v) for v in m.data], t=time.time())

    def build_wall_field(self):
        m = self.map
        w, h = m['w'], m['h']
        inf = 10 ** 6
        d = [0 if c == 1 else inf for c in m['cells']]
        for r in range(h):
            for c in range(w):
                i = r * w + c
                if r: d[i] = min(d[i], d[i - w] + 1)
                if c: d[i] = min(d[i], d[i - 1] + 1)
        for r in range(h - 1, -1, -1):
            for c in range(w - 1, -1, -1):
                i = r * w + c
                if r < h - 1: d[i] = min(d[i], d[i + w] + 1)
                if c < w - 1: d[i] = min(d[i], d[i + 1] + 1)
        return d

    def wall_field(self, x, y):
        m = self.map
        c = int((x - m['ox']) / m['res'])
        r = m['h'] - 1 - int((y - m['oy']) / m['res'])
        if not (0 <= c < m['w'] and 0 <= r < m['h']):
            return 9.9
        return self.wall_cache[r * m['w'] + c] * m['res']

    def rate(self, q):
        if len(q) < 2 or time.time() - q[-1] > 1.5:
            return 0.0
        return round((len(q) - 1) / max(q[-1] - q[0], 1e-3), 1)

    # ---------- planner choice ----------
    def select_planner(self, pid):
        if pid not in PLANNER_IDS:
            return dict(ok=False, message='Unknown planner.')
        with self.lock:
            if self.nav:
                return dict(ok=False, message='Robot is moving. Press Stop first.')
            self.planner = pid
            if self.state == 'planned':
                self.state = 'idle'
                self.plan, self.plan_info = [], None
            self.message = f'{PLANNER_NAME[pid]} selected. Click a goal.'
        self.sel_pub.publish(String(data=pid))
        return dict(ok=True, message=self.message)

    def plan_once(self, pid, x, y, yaw):
        q = ComputePathToPose.Goal()
        q.goal = self.ps(x, y, yaw)
        q.use_start = False
        q.planner_id = pid
        h = self.wait(self.plan_ac.send_goal_async(q), 5.0)
        if h is None or not h.accepted:
            return None
        r = self.wait(h.get_result_async(), 8.0)
        if r is None:
            return None
        path = [(round(p.pose.position.x, 3), round(p.pose.position.y, 3)) for p in r.result.path.poses]
        if len(path) < 2:
            return dict(path=[], ms=None, length=None)
        length = sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]) for i in range(len(path) - 1))
        ms = r.result.planning_time.sec * 1000 + r.result.planning_time.nanosec / 1e6
        return dict(path=path, ms=ms, length=length)

    def do_compare(self, x, y, repeats=5):
        with self.lock:
            if self.nav or self.manual:
                return dict(ok=False, message='Robot is moving. Press Stop first.')
        pose = self.pose()
        if pose is None or not self.plan_ac.wait_for_server(timeout_sec=2.0):
            return dict(ok=False, message='Robot position or planner not available.')
        yaw = math.atan2(y - pose[1], x - pose[0])
        out = []
        for p in PLANNERS:
            ms, lens, path = [], [], []
            for k in range(repeats):
                # The RRT plugin reuses a path for an identical goal. A 1.2 cm shift forces a fresh search.
                gx = x + (0.012 * (1 if k % 2 else -1) if p['id'].startswith('RRT') else 0.0)
                r = self.plan_once(p['id'], gx, y, yaw)
                if r and r['path']:
                    ms.append(r['ms'])
                    lens.append(r['length'])
                    path = r['path']
            out.append(dict(id=p['id'], name=p['name'], ok=len(ms), tries=repeats, ms=round(statistics.median(ms), 2) if ms else None,
                            length=round(statistics.median(lens), 2) if lens else None,
                            len_min=round(min(lens), 2) if lens else None, len_max=round(max(lens), 2) if lens else None, path=path))
        with self.lock:
            self.compare = out
        self.select_planner(self.planner)
        return dict(ok=True, message='Planners compared. The robot did not move.')

    def clear_compare(self):
        with self.lock:
            self.compare = []
        return dict(ok=True, message='Comparison cleared.')

    # ---------- manual drive ----------
    def do_drive(self, lin, ang):
        with self.lock:
            if self.nav:
                return dict(ok=False, message='Robot is on a goal. Press Stop first.')
            if lin > 0.0 and self.front is not None and self.front < FRONT_BLOCK:
                self.manual = None
                self.zero_burst()
                return dict(ok=False, message=f'Forward blocked: laser sees something {self.front*100:.0f} cm ahead.')
            self.manual = dict(lin=max(-0.2, min(0.25, lin)), ang=max(-1.5, min(1.5, ang)), t=time.time())
        return dict(ok=True)

    def stop_manual(self):
        with self.lock:
            was = self.manual
            self.manual = None
        if was:
            self.zero_burst()
        return dict(ok=True)

    def pose(self):
        try:
            t = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(q.z, q.w))

    def fresh(self):
        now = time.time()
        return now - self.t_scan < 1.0 and now - self.t_odom < 1.0

    # ---------- helpers ----------
    def ps(self, x, y, yaw=0.0):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation.z = math.sin(yaw / 2)
        p.pose.orientation.w = math.cos(yaw / 2)
        return p

    @staticmethod
    def wait(fut, sec):
        end = time.time() + sec
        while not fut.done():
            if time.time() > end:
                return None
            time.sleep(0.01)
        return fut.result()

    def wall_distance(self, x, y):
        m = self.map
        c0 = int((x - m['ox']) / m['res'])
        r0 = m['h'] - 1 - int((y - m['oy']) / m['res'])
        best = 9.9
        span = int(1.0 / m['res'])
        for r in range(max(0, r0 - span), min(m['h'], r0 + span + 1)):
            for c in range(max(0, c0 - span), min(m['w'], c0 + span + 1)):
                if m['cells'][r * m['w'] + c] == 1:
                    best = min(best, math.hypot(c - c0, r - r0) * m['res'])
        return best

    def zero_burst(self):
        def run():
            for _ in range(10):
                self.stop_pub.publish(Twist())
                time.sleep(0.05)
        threading.Thread(target=run, daemon=True).start()

    # ---------- actions from the web page ----------
    def do_plan(self, x, y, yaw):
        with self.lock:
            if self.state == 'moving':
                return dict(ok=False, message='Robot is moving. Press Stop first.')
        pose = self.pose()
        if pose is None:
            return dict(ok=False, message='Robot position not known. Is AMCL running? Set the robot position.')
        if not self.plan_ac.wait_for_server(timeout_sec=2.0):
            return dict(ok=False, message='Nav2 planner is not running.')
        if yaw is None:
            yaw = math.atan2(y - pose[1], x - pose[0])
        with self.lock:
            pid = self.planner
        r = self.plan_once(pid, x, y, yaw)
        if r is None:
            return dict(ok=False, message='Planner did not answer.')
        path = r['path']
        wall = self.wall_distance(x, y)
        with self.lock:
            self.goal = dict(x=x, y=y, yaw=yaw)
            self.plan = path
            self.trail = []
            if len(path) < 2:
                self.plan_info = None
                self.state = 'idle'
                self.message = f'{PLANNER_NAME[pid]} found no path to this point. Choose another spot or planner.'
                return dict(ok=False, message=self.message)
            length, ms = r['length'], r['ms']
            self.plan_info = dict(length=round(length, 2), ms=round(ms, 2), wall=round(wall, 2))
            self.state = 'planned'
            self.message = f'{PLANNER_NAME[pid]} path found: {length:.2f} m. Press Go to drive.'
            if wall < WALL_WARN:
                self.message += f' Warning: only {wall*100:.0f} cm from a wall in the map, the robot may get stuck.'
        return dict(ok=True, message=self.message)

    def do_go(self):
        with self.lock:
            if self.state != 'planned' or not self.goal:
                return dict(ok=False, message='Choose a goal with a valid path first.')
            self.manual = None
            if not self.fresh():
                return dict(ok=False, message='Scan or odometry is not updating. Not moving.')
            goal = dict(self.goal)
            length = self.plan_info['length']
        if not self.nav_ac.wait_for_server(timeout_sec=2.0):
            return dict(ok=False, message='Nav2 is not running.')
        start = self.pose()
        g = NavigateToPose.Goal(pose=self.ps(goal['x'], goal['y'], goal['yaw']))
        self.sel_pub.publish(String(data=self.planner))
        h = self.wait(self.nav_ac.send_goal_async(g, feedback_callback=self.on_fb), 5.0)
        if h is None or not h.accepted:
            return dict(ok=False, message='Nav2 did not accept the goal.')
        with self.lock:
            self.goal_h = h
            self.state = 'moving'
            self.trail = []
            self.fb = None
            self.min_new_during = None
            self.nav = dict(planner=self.planner, plan_ms=self.plan_info['ms'] if self.plan_info else None, t0=time.time(), travel0=self.travel, cap=length + EXTRA_TRAVEL, plan=length, start=start, goal=goal, why=None)
            self.message = 'Driving to the goal.'
        h.get_result_async().add_done_callback(self.on_result)
        return dict(ok=True, message=self.message)

    def on_fb(self, msg):
        f = msg.feedback
        with self.lock:
            self.fb = dict(remaining=round(f.distance_remaining, 2), recoveries=f.number_of_recoveries,
                           eta=round(f.estimated_time_remaining.sec + f.estimated_time_remaining.nanosec / 1e9, 1))

    def finish(self, label):
        with self.lock:
            if self.nav is None:
                return
            nav, self.nav = self.nav, None
            self.goal_h = None
            pose = self.pose()
            g = nav['goal']
            err = math.hypot(pose[0] - g['x'], pose[1] - g['y']) if pose else None
            row = dict(time=time.strftime('%Y-%m-%d %H:%M:%S'), planner=PLANNER_NAME.get(nav['planner'], nav['planner']), plan_ms=nav['plan_ms'],
                       recoveries=self.fb['recoveries'] if self.fb else '', nearest_new_cm=round(self.min_new_during * 100, 1) if self.min_new_during else '',
                       result=label, goal_x=round(g['x'], 3), goal_y=round(g['y'], 3),
                       seconds=round(time.time() - nav['t0'], 1), plan_m=nav['plan'], odom_m=round(self.travel - nav['travel0'], 2),
                       error_cm=round(err * 100, 1) if err is not None else '')
            self.last = row
            self.history.insert(0, row)
            del self.history[20:]
            self.state = 'idle'
            self.message = f"{label}. {row['seconds']} s, error {row['error_cm']} cm (AMCL estimate)."
        try:
            new = not os.path.exists(CSV_PATH)
            with open(CSV_PATH, 'a', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(row.keys()))
                if new:
                    w.writeheader()
                w.writerow(row)
        except OSError as e:
            self.get_logger().warning(f'CSV write failed: {e}')
        self.zero_burst()

    def on_result(self, fut):
        status = fut.result().status
        with self.lock:
            why = self.nav['why'] if self.nav else None
        if why:
            self.finish(why)
        elif status == GoalStatus.STATUS_SUCCEEDED:
            self.finish('Reached goal')
        elif status == GoalStatus.STATUS_CANCELED:
            self.finish('Cancelled')
        else:
            self.finish('Nav2 failed')

    def do_stop(self, why='Stopped by user'):
        with self.lock:
            self.manual = None
            h = self.goal_h
            if self.nav:
                self.nav['why'] = why
        if h is not None:
            try:
                h.cancel_goal_async()
            except Exception as e:
                self.get_logger().warning(f'cancel failed: {e}')
        self.zero_burst()
        with self.lock:
            if self.nav is None:
                self.state = 'idle'
                self.message = 'Stop sent.'
        return dict(ok=True, message=why)

    def do_initialpose(self, x, y, yaw):
        with self.lock:
            if self.state == 'moving':
                return dict(ok=False, message='Robot is moving. Press Stop first.')
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x = x
        m.pose.pose.position.y = y
        m.pose.pose.orientation.z = math.sin(yaw / 2)
        m.pose.pose.orientation.w = math.cos(yaw / 2)
        m.pose.covariance[0] = 0.01
        m.pose.covariance[7] = 0.01
        m.pose.covariance[35] = 0.02
        self.init_pub.publish(m)
        with self.lock:
            self.plan, self.plan_info, self.goal, self.trail = [], None, None, []
            self.state = 'idle'
            self.message = 'Robot position set. Check that blue laser dots sit on the walls.'
        return dict(ok=True, message=self.message)

    # ---------- watchdog ----------
    def tick(self):
        pose = self.pose()
        why = None
        with self.lock:
            mn = self.manual
            if mn and time.time() - mn['t'] > MANUAL_TIMEOUT:
                self.manual = None
                mn = 'stop'
            elif mn and mn['lin'] > 0 and self.front is not None and self.front < FRONT_BLOCK:
                self.manual = None
                mn = 'stop'
        if mn == 'stop':
            self.zero_burst()
        elif mn:
            t = Twist()
            t.linear.x, t.angular.z = float(mn['lin']), float(mn['ang'])
            self.stop_pub.publish(t)
        with self.lock:
            if self.state == 'moving' and pose:
                if not self.trail or math.hypot(pose[0] - self.trail[-1][0], pose[1] - self.trail[-1][1]) > 0.02:
                    self.trail.append((round(pose[0], 3), round(pose[1], 3)))
            if self.nav and not self.nav['why']:
                if not self.fresh():
                    why = 'Stopped: sensors not updating'
                elif time.time() - self.nav['t0'] > TIME_LIMIT:
                    why = f'Stopped: over {TIME_LIMIT:.0f} s limit'
                elif self.travel - self.nav['travel0'] > self.nav['cap']:
                    why = 'Stopped: travelled too far'
        if why:
            self.do_stop(why)

    def snapshot(self):
        pose = self.pose()
        with self.lock:
            try:
                temp = round(int(open('/sys/class/thermal/thermal_zone0/temp').read()) / 1000, 1)
            except (OSError, ValueError):
                temp = None
            cmname = {0: 'none', 1: 'stop', 2: 'slowdown', 3: 'approach', 4: 'limit'}
            details = dict(v=round(self.v, 3), w=round(self.w, 3), cmd=[round(self.cmd[0], 3), round(self.cmd[1], 3)], ticks=self.ticks,
                           tick_rate=[round(v) for v in self.tick_rate] if self.tick_rate else None, cov=[round(v, 3) for v in self.cov] if self.cov else None,
                           amcl_age=round(time.time() - self.t_amcl, 1) if self.t_amcl else None, scan_hz=self.rate(self.scan_times), odom_hz=self.rate(self.odom_times),
                           nearest=round(self.nearest_any, 2) if self.nearest_any else None, front=round(self.front, 2) if self.front else None,
                           nearest_new=round(self.nearest_new, 2) if self.nearest_new else None, new_count=len(self.new_points),
                           collision=cmname.get(self.cm_state[0], self.cm_state[0]) if self.cm_state else None, fb=self.fb,
                           nav_ready=self.nav_ac.server_is_ready(), plan_ready=self.plan_ac.server_is_ready(), load=round(os.getloadavg()[0], 2), temp=temp, manual=bool(self.manual))
            return dict(details=details, planner=self.planner, new_points=self.new_points, compare=self.compare, pose=pose, scan=self.scan_points, plan=self.plan, plan_info=self.plan_info, trail=self.trail, goal=self.goal,
                        state=self.state, message=self.message, last=self.last, history=self.history,
                        sensors_ok=self.fresh(), elapsed=round(time.time() - self.nav['t0'], 1) if self.nav else None,
                        limit=TIME_LIMIT)


PAGE = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'robot_map.html'), 'rb').read()
app = None


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send_json(self, obj, code=200):
        b = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        if self.path == '/' or self.path.startswith('/index'):
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(PAGE)))
            self.end_headers()
            self.wfile.write(PAGE)
        elif self.path == '/map.json':
            self.send_json(app.map)
        elif self.path == '/state.json':
            self.send_json(app.snapshot())
        elif self.path == '/planners.json':
            self.send_json(PLANNERS)
        elif self.path == '/costmap/global' or self.path == '/costmap/local':
            name = self.path.split('/')[-1]
            with app.lock:
                c = dict(app.costmaps.get(name) or {})
            if c and name == 'local':   # the local costmap is in the odom frame; give the page its place on the map
                try:
                    t = app.buf.lookup_transform('map', 'odom', rclpy.time.Time())
                    q = t.transform.rotation
                    c['tf'] = [t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(q.z, q.w)]
                except Exception:
                    c = {}
            self.send_json(c)
        else:
            self.send_error(404)

    def do_POST(self):
        n = int(self.headers.get('Content-Length', '0') or 0)
        try:
            d = json.loads(self.rfile.read(n) or b'{}')
            if self.path == '/plan':
                self.send_json(app.do_plan(float(d['x']), float(d['y']), None if d.get('yaw') is None else float(d['yaw'])))
            elif self.path == '/go':
                self.send_json(app.do_go())
            elif self.path == '/stop':
                self.send_json(app.do_stop())
            elif self.path == '/planner':
                self.send_json(app.select_planner(str(d['id'])))
            elif self.path == '/compare':
                self.send_json(app.do_compare(float(d['x']), float(d['y'])))
            elif self.path == '/compare/clear':
                self.send_json(app.clear_compare())
            elif self.path == '/drive':
                self.send_json(app.do_drive(float(d['lin']), float(d['ang'])))
            elif self.path == '/drive/stop':
                self.send_json(app.stop_manual())
            elif self.path == '/initialpose':
                self.send_json(app.do_initialpose(float(d['x']), float(d['y']), float(d['yaw'])))
            else:
                self.send_error(404)
        except (KeyError, ValueError, TypeError) as e:
            self.send_json(dict(ok=False, message=f'Bad request: {e}'), 400)


def main():
    global app
    rclpy.init()
    app = App()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(app)
    threading.Thread(target=ex.spin, daemon=True).start()
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), H)
    print(f'Robot map on port {PORT}', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.do_stop('Server stopped')
        time.sleep(0.6)
        ex.shutdown()


if __name__ == '__main__':
    main()
