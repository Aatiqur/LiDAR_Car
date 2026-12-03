#!/usr/bin/env python3
"""Real-time ROS 2 SLAM web server with Autopilot (Auto-Explore & Click-to-Goal) and Manual Control.

Open http://shourv-pi.local:8080 (or http://<pi-ip>:8080) in a browser on the same network.
"""

import base64
import heapq
import json
import math
import os
import re
import signal
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64MultiArray, Int64MultiArray
from tf2_ros import Buffer, TransformListener

try:
    from slam_toolbox.srv import Reset as SlamReset
except ImportError:
    SlamReset = None

PORT = int(os.environ.get('ROBOT_WEB_PORT', '8080'))
MAPS_DIR = os.path.expanduser(os.environ.get('ROBOT_MAPS_DIR', '~/maps'))
LOGS_DIR = os.path.expanduser(os.environ.get('ROBOT_LOGS_DIR', '~/claude_logs'))
HTML_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'slam_live.html')
LOG_FILES = {
    'bridge': 'bridge.log',
    'slam': 'slam_live.log',
    'lidar': 'lidar.log',
    'web': 'slam_web.log',
    'odomtf': 'odomtf.log',
    'lasertf': 'lasertf.log',
}

# Robot footprint from nav2_params_multi.yaml:
# [[0.235, 0.135], [0.235, -0.135], [-0.04, -0.135], [-0.04, 0.135]]
FOOTPRINT_FRONT = 0.235
FOOTPRINT_BACK = 0.040
FOOTPRINT_HALF_W = 0.135
ROBOT_INFLATION_M = 0.14

MANUAL_TIMEOUT = 0.45
FRONT_GUARD_M = 0.14
AUTO_STOP_M = 0.14
AUTO_BACK_M = 0.08
GOAL_TOLERANCE_M = 0.20


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def tail_log(key, max_lines=120):
    fname = LOG_FILES.get(key)
    if not fname:
        return dict(ok=False, file=key, text='Unknown log file.', lines=0, files=list(LOG_FILES.keys()))
    path = os.path.join(LOGS_DIR, fname)
    if not os.path.isfile(path):
        return dict(ok=True, file=key, path=path, text=f'(waiting for {fname}...)', lines=0, size=0, files=list(LOG_FILES.keys()))
    try:
        st = os.stat(path)
        with open(path, 'rb') as f:
            if st.st_size > 32768:
                f.seek(st.st_size - 32768)
                f.readline()  # discard partial leading line
            raw = f.read().decode('utf-8', errors='replace')
        rows = raw.splitlines()[-max_lines:]
        return dict(
            ok=True,
            file=key,
            filename=fname,
            path=path,
            text='\n'.join(rows),
            lines=len(rows),
            size=st.st_size,
            mtime=round(st.st_mtime, 1),
            files=list(LOG_FILES.keys()),
        )
    except OSError as e:
        return dict(ok=False, file=key, text=str(e), lines=0, files=list(LOG_FILES.keys()))


class GridMap:
    """Lightweight OccupancyGrid wrapper for A* planning, frontier detection, and PGM saving."""

    def __init__(self, msg: OccupancyGrid, version: int):
        self.version = version
        self.w = int(msg.info.width)
        self.h = int(msg.info.height)
        self.res = float(msg.info.resolution)
        self.ox = float(msg.info.origin.position.x)
        self.oy = float(msg.info.origin.position.y)
        self.raw = list(msg.data)
        # Compact cell classification: 0=free, 1=occupied, 2=unknown
        self.cells = bytes(
            0 if (0 <= v < 50) else (1 if v >= 50 else 2)
            for v in self.raw
        )
        self._inflated = None
        self._inflated_cells = 0

    def world_to_grid(self, x, y):
        gx = int(math.floor((x - self.ox) / self.res))
        gy = int(math.floor((y - self.oy) / self.res))
        return gx, gy

    def grid_to_world(self, gx, gy):
        return (
            self.ox + (gx + 0.5) * self.res,
            self.oy + (gy + 0.5) * self.res,
        )

    def in_bounds(self, gx, gy):
        return 0 <= gx < self.w and 0 <= gy < self.h

    def cell(self, gx, gy):
        return self.cells[gy * self.w + gx]

    def inflated(self, radius_m=ROBOT_INFLATION_M):
        rad = max(1, int(math.ceil(radius_m / self.res - 1e-6)))
        if self._inflated is not None and self._inflated_cells == rad:
            return self._inflated
        w, h, cells = self.w, self.h, self.cells
        blocked = bytearray(w * h)
        offsets = [
            (dx, dy)
            for dy in range(-rad, rad + 1)
            for dx in range(-rad, rad + 1)
            if dx * dx + dy * dy <= rad * rad
        ]
        for gy in range(h):
            row = gy * w
            for gx in range(w):
                if cells[row + gx] == 1:
                    for dx, dy in offsets:
                        nx, ny = gx + dx, gy + dy
                        if 0 <= nx < w and 0 <= ny < h:
                            blocked[ny * w + nx] = 1
        self._inflated = blocked
        self._inflated_cells = rad
        return blocked

    def nearest_passable(self, gx, gy, blocked, max_r=6):
        if self.in_bounds(gx, gy) and not blocked[gy * self.w + gx] and self.cell(gx, gy) == 0:
            return gx, gy
        for r in range(1, max_r + 1):
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    nx, ny = gx + dx, gy + dy
                    if self.in_bounds(nx, ny) and not blocked[ny * self.w + nx] and self.cell(nx, ny) == 0:
                        return nx, ny
        return None

    def plan_astar(self, start_xy, goal_xy, allow_unknown=False, radius_m=ROBOT_INFLATION_M):
        if self.w == 0 or self.h == 0:
            return []
        blocked = self.inflated(radius_m)
        sx, sy = self.world_to_grid(*start_xy)
        gx, gy = self.world_to_grid(*goal_xy)
        if not self.in_bounds(sx, sy) or not self.in_bounds(gx, gy):
            return []

        s_cell = self.nearest_passable(sx, sy, blocked, max_r=5)
        if s_cell is None:
            s_cell = (sx, sy)
        g_cell = self.nearest_passable(gx, gy, blocked, max_r=4)
        if g_cell is None:
            return []

        sx, sy = s_cell
        gx, gy = g_cell
        w, h, cells = self.w, self.h, self.cells
        start_idx = sy * w + sx
        goal_idx = gy * w + gx

        g_score = {start_idx: 0.0}
        came_from = {}
        pq = [(math.hypot(gx - sx, gy - sy), 0.0, start_idx)]
        visited = set()
        neighbors = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (1, 1, 1.4142),
        ]

        expansions = 0
        max_expansions = min(w * h, 60000)
        while pq and expansions < max_expansions:
            _, cur_g, idx = heapq.heappop(pq)
            if idx in visited:
                continue
            visited.add(idx)
            if idx == goal_idx:
                path_cells = []
                cur = idx
                while cur in came_from:
                    path_cells.append((cur % w, cur // w))
                    cur = came_from[cur]
                path_cells.append((sx, sy))
                path_cells.reverse()
                pts = [self.grid_to_world(cx, cy) for cx, cy in path_cells]
                # Thin points to ~0.12m spacing for smooth pursuit
                thinned = [pts[0]]
                for p in pts[1:-1]:
                    if math.hypot(p[0] - thinned[-1][0], p[1] - thinned[-1][1]) >= 0.12:
                        thinned.append(p)
                if len(pts) > 1:
                    thinned.append(pts[-1])
                return thinned

            expansions += 1
            cx, cy = idx % w, idx // w
            for dx, dy, step_cost in neighbors:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                nidx = ny * w + nx
                if nidx in visited or blocked[nidx]:
                    continue
                cval = cells[nidx]
                if cval == 1:
                    continue
                if cval == 2 and not allow_unknown:
                    continue
                extra = 0.5 if cval == 2 else 0.0
                ng = cur_g + step_cost + extra
                if ng < g_score.get(nidx, 1e18):
                    g_score[nidx] = ng
                    came_from[nidx] = idx
                    h_cost = math.hypot(gx - nx, gy - ny)
                    heapq.heappush(pq, (ng + h_cost, ng, nidx))
        return []

    def find_frontiers(self, min_cluster_size=3, radius_m=ROBOT_INFLATION_M):
        """Find frontier centroids (free cells bordering unknown cells, safe from obstacles)."""
        w, h, cells = self.w, self.h, self.cells
        blocked = self.inflated(radius_m)
        is_frontier = bytearray(w * h)
        for gy in range(1, h - 1):
            row = gy * w
            for gx in range(1, w - 1):
                idx = row + gx
                if cells[idx] != 0 or blocked[idx]:
                    continue
                if (
                    cells[idx - 1] == 2
                    or cells[idx + 1] == 2
                    or cells[idx - w] == 2
                    or cells[idx + w] == 2
                ):
                    is_frontier[idx] = 1

        seen = bytearray(w * h)
        clusters = []
        for gy in range(1, h - 1):
            for gx in range(1, w - 1):
                idx = gy * w + gx
                if not is_frontier[idx] or seen[idx]:
                    continue
                q = deque([(gx, gy)])
                seen[idx] = 1
                pts = []
                while q:
                    cx, cy = q.popleft()
                    pts.append((cx, cy))
                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            if dx == 0 and dy == 0:
                                continue
                            nx, ny = cx + dx, cy + dy
                            if 0 <= nx < w and 0 <= ny < h:
                                nidx = ny * w + nx
                                if is_frontier[nidx] and not seen[nidx]:
                                    seen[nidx] = 1
                                    q.append((nx, ny))
                if len(pts) >= min_cluster_size:
                    mx = sum(p[0] for p in pts) / len(pts)
                    my = sum(p[1] for p in pts) / len(pts)
                    best = min(pts, key=lambda p: (p[0] - mx) ** 2 + (p[1] - my) ** 2)
                    wx, wy = self.grid_to_world(best[0], best[1])
                    clusters.append((wx, wy, len(pts)))
        return clusters

    def save_pgm_yaml(self, out_dir, name):
        os.makedirs(out_dir, exist_ok=True)
        pgm_name = f'{name}.pgm'
        yaml_name = f'{name}.yaml'
        pgm_path = os.path.join(out_dir, pgm_name)
        yaml_path = os.path.join(out_dir, yaml_name)

        # PGM P5 expects top-to-bottom rows (gy = h-1 down to 0)
        header = f'P5\n{self.w} {self.h}\n255\n'.encode('ascii')
        out = bytearray(self.w * self.h)
        for gy in range(self.h):
            src_row = (self.h - 1 - gy) * self.w
            dst_row = gy * self.w
            for gx in range(self.w):
                c = self.cells[src_row + gx]
                out[dst_row + gx] = 254 if c == 0 else (0 if c == 1 else 205)

        with open(pgm_path, 'wb') as f:
            f.write(header)
            f.write(out)

        yaml_text = (
            f'image: {pgm_name}\n'
            f'mode: trinary\n'
            f'resolution: {self.res:.3f}\n'
            f'origin: [{self.ox:.3f}, {self.oy:.3f}, 0]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.196\n'
        )
        with open(yaml_path, 'w') as f:
            f.write(yaml_text)
        return pgm_path, yaml_path


class SlamLiveNode(Node):
    def __init__(self):
        super().__init__('slam_live_web')
        cb = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)

        self.map_obj = None
        self.map_version = 0
        self.map_b64 = ''

        self.t_scan = 0.0
        self.t_odom = 0.0
        self.scan_times = deque(maxlen=25)
        self.odom_times = deque(maxlen=35)
        self.scan_points = []
        self.clearances = dict(front=None, left=None, right=None, back=None)
        self.front_pts = []  # (bx, by) in base_link for gap-based obstacle avoidance
        self._avoid_turn_dir = 0  # +1 left, -1 right hysteresis latch
        self._avoid_turn_until = 0.0
        self._avoid_locked = False

        self.odom_pose = None
        self.odom_prev_xy = None
        self.travel = 0.0
        self.v = 0.0
        self.w = 0.0
        self.cmd = (0.0, 0.0)

        self.trail = []
        self.mode = 'idle'  # idle | manual | goal | explore
        self.message = 'Ready. Switch to Manual or start Autopilot.'
        self.manual = None  # dict(lin, ang, t)
        self.guard = True
        self.auto_speed = 0.16
        self.obstacle_range_m = FRONT_GUARD_M

        self.goal = None
        self.plan = []
        self.frontiers = []
        self.last_plan_t = 0.0
        self.goal_start_t = 0.0
        self.blacklist = []  # list of (x, y, expire_t)
        self.explore_spin_until = 0.0

        self.monitor_seq = 0
        self.monitor_feed = deque(maxlen=200)
        self.topic_latest = {}
        self._last_feed_t = {}
        self._last_cmd_logged = None
        self.enc_ticks = None
        self.motor_tune = dict(battery_volts=14.0, pwm_min=42, pwm_kick=67, pwm_limit=72)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tuning_pub = self.create_publisher(Float64MultiArray, '/motor_tuning', 10)
        self.reset_client = (
            self.create_client(SlamReset, '/slam_toolbox/reset', callback_group=cb)
            if SlamReset is not None
            else None
        )

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, '/map', self.on_map, map_qos, callback_group=cb
        )
        self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data, callback_group=cb
        )
        self.create_subscription(
            Odometry, '/odom', self.on_odom, 20, callback_group=cb
        )
        self.create_subscription(
            Int64MultiArray, '/encoder', self.on_encoder, 20, callback_group=cb
        )
        self.create_subscription(
            Imu, '/imu', self.on_imu, 20, callback_group=cb
        )
        self.create_subscription(
            Twist, '/cmd_vel', self.on_cmd_vel, 20, callback_group=cb
        )
        self.create_timer(0.10, self.control_tick, callback_group=cb)

    def _record_topic(self, topic, summary, throttle_s=0.25, force=False):
        now = time.time()
        ts = time.strftime('%H:%M:%S', time.localtime(now)) + f'.{int((now % 1) * 1000):03d}'
        with self.lock:
            prev = self.topic_latest.get(topic)
            count = (prev['count'] + 1) if prev else 1
            self.topic_latest[topic] = dict(ts=ts, t=now, count=count, summary=summary)
            last_t = self._last_feed_t.get(topic, 0.0)
            if force or (now - last_t >= throttle_s):
                self._last_feed_t[topic] = now
                self.monitor_seq += 1
                self.monitor_feed.append(dict(seq=self.monitor_seq, ts=ts, topic=topic, text=summary))

    def on_encoder(self, msg: Int64MultiArray):
        data = list(msg.data)
        with self.lock:
            self.enc_ticks = data
        self._record_topic('/encoder', f'ticks={data}', throttle_s=0.30)

    def on_imu(self, msg: Imu):
        yaw = math.degrees(quat_to_yaw(msg.orientation))
        gz = math.degrees(msg.angular_velocity.z)
        az = msg.linear_acceleration.z
        self._record_topic('/imu', f'yaw={yaw:.1f}deg gz={gz:.2f}deg/s az={az:.2f}', throttle_s=0.40)

    def on_cmd_vel(self, msg: Twist):
        lin = round(float(msg.linear.x), 3)
        ang = round(float(msg.angular.z), 3)
        val = (lin, ang)
        with self.lock:
            changed = (val != self._last_cmd_logged)
            self._last_cmd_logged = val
        self._record_topic('/cmd_vel', f'linear.x={lin:.3f} angular.z={ang:.3f}', throttle_s=0.25, force=changed)

    def send_cmd(self, lin, ang):
        msg = Twist()
        msg.linear.x = float(lin)
        msg.angular.z = float(ang)
        self.cmd_pub.publish(msg)
        with self.lock:
            self.cmd = (float(lin), float(ang))

    def zero_burst(self):
        for _ in range(4):
            self.send_cmd(0.0, 0.0)

    def lookup_2d(self, target_frame, source_frame):
        try:
            tf = self.buf.lookup_transform(target_frame, source_frame, Time())
            tx = tf.transform.translation.x
            ty = tf.transform.translation.y
            yaw = quat_to_yaw(tf.transform.rotation)
            return tx, ty, yaw
        except Exception:
            return None

    def get_pose(self):
        p = self.lookup_2d('map', 'base_link')
        if p is not None:
            return p, 'map'
        p = self.lookup_2d('odom', 'base_link')
        if p is not None:
            return p, 'odom'
        with self.lock:
            if self.odom_pose is not None:
                return self.odom_pose, 'odom'
        return (0.0, 0.0, 0.0), 'base_link'

    def on_map(self, msg: OccupancyGrid):
        if msg.info.width == 0 or msg.info.height == 0:
            return
        with self.lock:
            self.map_version += 1
            grid = GridMap(msg, self.map_version)
            self.map_obj = grid
            self.map_b64 = base64.b64encode(grid.cells).decode('ascii')
            ver = self.map_version
        self._record_topic('/map', f'ver={ver} size={grid.w}x{grid.h} res={grid.res:.2f}', throttle_s=0.0, force=True)

    def on_odom(self, msg: Odometry):
        now = time.time()
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        with self.lock:
            self.t_odom = now
            self.odom_times.append(now)
            self.v = float(msg.twist.twist.linear.x)
            self.w = float(msg.twist.twist.angular.z)
            self.odom_pose = (float(p.x), float(p.y), float(yaw))
            if self.odom_prev_xy is not None:
                d = math.hypot(p.x - self.odom_prev_xy[0], p.y - self.odom_prev_xy[1])
                if d < 0.15:
                    self.travel += d
            self.odom_prev_xy = (float(p.x), float(p.y))
        self._record_topic(
            '/odom',
            f'x={p.x:.3f} y={p.y:.3f} yaw={math.degrees(yaw):.1f}deg v={self.v:.2f} w={self.w:.2f}',
            throttle_s=0.35,
        )

    def on_scan(self, msg: LaserScan):
        now = time.time()
        scan_frame = msg.header.frame_id or 'laser'
        tf_base = self.lookup_2d('base_link', scan_frame)
        if tf_base is None:
            # Known mounting from start_all.sh
            tf_base = (0.10, 0.0, math.pi)
        bx0, by0, byaw = tf_base
        cb, sb = math.cos(byaw), math.sin(byaw)

        tf_world = self.lookup_2d('map', scan_frame)
        if tf_world is None:
            tf_world = self.lookup_2d('odom', scan_frame)
        if tf_world is None:
            # Fallback to base_link so live LiDAR scan renders even before /odom starts
            tf_world = tf_base
        wx0, wy0, wyaw = tf_world
        cw, sw = math.cos(wyaw), math.sin(wyaw)

        front = left = right = back = None
        world_pts = []
        front_pts = []
        n = len(msg.ranges)
        step = max(1, n // 240)
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            ang = msg.angle_min + i * msg.angle_increment
            lx = r * math.cos(ang)
            ly = r * math.sin(ang)

            # Base-link coordinates for rectangular footprint clearance
            bx = bx0 + lx * cb - ly * sb
            by = by0 + lx * sb + ly * cb
            # Ignore self-hits inside or right on the robot chassis
            in_body = (
                -FOOTPRINT_BACK - 0.025 <= bx <= FOOTPRINT_FRONT + 0.025
                and abs(by) <= FOOTPRINT_HALF_W + 0.02
            )
            if not in_body:
                # Forward corridor matches robot width tightly (+0.015m) so doorposts don't trigger false front stops
                if bx > FOOTPRINT_FRONT + 0.015 and abs(by) <= FOOTPRINT_HALF_W + 0.015:
                    g = bx - FOOTPRINT_FRONT
                    if front is None or g < front:
                        front = g
                if bx < -FOOTPRINT_BACK - 0.02 and abs(by) <= FOOTPRINT_HALF_W + 0.02:
                    g = -bx - FOOTPRINT_BACK
                    if back is None or g < back:
                        back = g
                if -FOOTPRINT_BACK <= bx <= FOOTPRINT_FRONT + 0.04:
                    if by > FOOTPRINT_HALF_W + 0.015:
                        g = by - FOOTPRINT_HALF_W
                        if left is None or g < left:
                            left = g
                    elif by < -FOOTPRINT_HALF_W - 0.015:
                        g = -by - FOOTPRINT_HALF_W
                        if right is None or g < right:
                            right = g
                if -0.02 <= bx <= 1.25 and abs(by) <= 1.00:
                    front_pts.append((bx, by))

            if i % step == 0:
                wx = wx0 + lx * cw - ly * sw
                wy = wy0 + lx * sw + ly * cw
                world_pts.append((round(wx, 3), round(wy, 3)))

        with self.lock:
            self.t_scan = now
            self.scan_times.append(now)
            self.scan_points = world_pts
            self.front_pts = front_pts
            self.clearances = dict(front=front, left=left, right=right, back=back)
        f_str = f'{front:.2f}' if front is not None else '-'
        self._record_topic('/scan', f'rays={n} valid_pts={len(world_pts)} front={f_str}m', throttle_s=0.50)

    def _rate(self, dq):
        if len(dq) < 2 or (time.time() - dq[-1] > 2.0):
            return 0.0
        dt = dq[-1] - dq[0]
        return round((len(dq) - 1) / dt, 1) if dt > 0.05 else 0.0

    def sensors_ok(self):
        now = time.time()
        with self.lock:
            return (now - self.t_scan < 2.0) and (now - self.t_odom < 2.0)

    def do_stop(self, msg='Stopped.'):
        with self.lock:
            self.mode = 'idle'
            self.manual = None
            self.goal = None
            self.plan = []
            self._avoid_locked = False
            self._avoid_turn_dir = 0
            self.message = msg
        self.zero_burst()
        return dict(ok=True, message=msg)

    def _nav_radii(self):
        with self.lock:
            obs = clamp(float(self.obstacle_range_m), 0.05, 0.50)
        infl = clamp(obs, 0.10, 0.24)
        back = clamp(obs * 0.55, 0.05, 0.16)
        return infl, obs, obs, back

    def do_drive(self, lin, ang):
        lin = clamp(float(lin), -0.25, 0.25)
        ang = clamp(float(ang), -1.5, 1.5)
        _, guard_m, _, _ = self._nav_radii()
        with self.lock:
            if self.guard and lin > 0:
                fg = self.clearances['front']
                if fg is not None and fg < guard_m:
                    self.manual = None
                    self.mode = 'idle'
                    self.message = f'Blocked ahead ({fg:.2f} m < {guard_m:.2f} m). Turn or reverse.'
                    self.zero_burst()
                    return dict(ok=False, message=self.message)
            self.goal = None
            self.plan = []
            self.mode = 'manual'
            self.manual = dict(lin=lin, ang=ang, t=time.monotonic())
            self.message = f'Manual: v={lin:.2f} m/s, w={ang:.2f} rad/s'
        self.send_cmd(lin, ang)
        return dict(ok=True, message=self.message)

    def do_plan_preview(self, x, y):
        pose, _ = self.get_pose()
        if pose is None:
            return dict(ok=False, message='Waiting for robot pose (/odom or TF).')
        infl_m, _, _, _ = self._nav_radii()
        with self.lock:
            grid = self.map_obj
        if grid is None:
            return dict(ok=False, message='Waiting for live SLAM /map first.')
        path = grid.plan_astar((pose[0], pose[1]), (float(x), float(y)), radius_m=infl_m)
        if not path and infl_m > 0.12:
            path = grid.plan_astar((pose[0], pose[1]), (float(x), float(y)), radius_m=0.12)
        if not path:
            return dict(ok=False, message='No safe path to that point on current map.')
        with self.lock:
            self.plan = path
            self.goal = dict(x=round(float(x), 3), y=round(float(y), 3))
            self.message = f'Path preview ready ({len(path)} waypoints). Click Go to Goal.'
        return dict(ok=True, message=self.message, plan=path)

    def do_autopilot_goal(self, x, y):
        pose, _ = self.get_pose()
        if pose is None:
            return dict(ok=False, message='No robot pose yet.')
        infl_m, _, _, _ = self._nav_radii()
        with self.lock:
            grid = self.map_obj
            self.manual = None
            self.goal = dict(x=float(x), y=float(y))
            self.mode = 'goal'
            self._avoid_locked = False
            self._avoid_turn_dir = 0
            self.last_plan_t = 0.0
            self.goal_start_t = time.monotonic()
            if grid is not None:
                path = grid.plan_astar((pose[0], pose[1]), (float(x), float(y)), radius_m=infl_m)
                if not path and infl_m > 0.12:
                    path = grid.plan_astar((pose[0], pose[1]), (float(x), float(y)), radius_m=0.12)
                self.plan = path
            self.message = f'Autopilot -> goal ({float(x):.2f}, {float(y):.2f})'
        return dict(ok=True, message=self.message)

    def do_autopilot_explore(self):
        if not self.sensors_ok():
            return dict(ok=False, message='Sensors (/scan or /odom) are not active yet.')
        with self.lock:
            self.manual = None
            self.goal = None
            self.plan = []
            self.blacklist = []
            self._avoid_locked = False
            self._avoid_turn_dir = 0
            self.last_plan_t = 0.0
            self.goal_start_t = time.monotonic()
            self.mode = 'explore'
            if self.map_obj is None:
                self.explore_spin_until = time.monotonic() + 5.0
                self.message = 'Autopilot Explore: scanning 360° to initialize map...'
            else:
                self.explore_spin_until = 0.0
                self.message = 'Autopilot Explore: mapping room frontiers...'
        return dict(ok=True, message=self.message)

    def do_save_map(self, raw_name):
        name = re.sub(r'[^A-Za-z0-9_-]+', '_', (raw_name or '').strip()).strip('_')
        if not name:
            name = time.strftime('room_%Y%m%d_%H%M%S')
        with self.lock:
            grid = self.map_obj
        if grid is None:
            return dict(ok=False, message='No live /map received yet — nothing to save.')
        pgm_path, yaml_path = grid.save_pgm_yaml(MAPS_DIR, name)
        return dict(
            ok=True,
            message=f'Saved map to {yaml_path}',
            yaml=yaml_path,
            pgm=pgm_path,
            name=name,
        )

    def _search_frontiers(self, grid: GridMap, pose, radius_m, min_cluster_size, bl):
        clusters = grid.find_frontiers(min_cluster_size=min_cluster_size, radius_m=radius_m)
        if not clusters:
            return None, [], []
        px, py, pyaw = pose
        scored = []
        for fx, fy, size in clusters:
            if any(math.hypot(fx - bx, fy - by) < 0.35 for bx, by, _ in bl):
                continue
            dist = math.hypot(fx - px, fy - py)
            if dist < 0.25:
                continue
            ang_diff = abs(wrap_angle(math.atan2(fy - py, fx - px) - pyaw))
            score = dist + 0.35 * ang_diff - 0.02 * min(size, 25)
            scored.append((score, fx, fy))
        scored.sort()
        for _, fx, fy in scored[:40]:
            path = grid.plan_astar((px, py), (fx, fy), radius_m=radius_m)
            if path:
                return (fx, fy), path, clusters
        return None, [], clusters

    def _pick_frontier(self, grid: GridMap, pose):
        now = time.monotonic()
        infl_m, _, _, _ = self._nav_radii()
        with self.lock:
            self.blacklist = [b for b in self.blacklist if b[2] > now]
            bl = list(self.blacklist)

        # Pass 1: standard configured inflation radius
        nxt, path, clusters = self._search_frontiers(grid, pose, infl_m, 3, bl)
        # Pass 2: narrow doorway rescue (tighter inflation & smaller clusters so 2nd rooms stay reachable)
        if nxt is None:
            tight_r = min(infl_m, 0.12)
            nxt, path, clusters2 = self._search_frontiers(grid, pose, tight_r, 2, bl)
            if clusters2:
                clusters = clusters2
        # Pass 3: if blacklist masked remaining doorway, retry once without blacklist
        if nxt is None and bl:
            tight_r = min(infl_m, 0.10)
            nxt, path, clusters3 = self._search_frontiers(grid, pose, tight_r, 2, [])
            if nxt is not None:
                with self.lock:
                    self.blacklist = []
            if clusters3:
                clusters = clusters3

        with self.lock:
            self.frontiers = [[round(c[0], 2), round(c[1], 2), c[2]] for c in (clusters or [])[:30]]
        return nxt, path

    def _gap_steer(self, front_pts, desired_err, min_clear_m):
        """Follow-the-Gap steering in base_link so narrow doorways stay centered without oscillation."""
        if not front_pts:
            return clamp(desired_err, -1.3, 1.3), None
        corridor_hw = FOOTPRINT_HALF_W + 0.015
        best_th = None
        best_cost = 1e9
        best_side_th = 0.0
        best_side_clear = -1.0

        for deg in range(-85, 90, 5):
            th = math.radians(deg)
            ct, st = math.cos(th), math.sin(th)
            cmin = 1.25
            for bx, by in front_pts:
                rx = bx * ct + by * st
                ry = -bx * st + by * ct
                if rx > 0.04 and abs(ry) <= corridor_hw:
                    g = rx - FOOTPRINT_FRONT
                    if g < cmin:
                        cmin = g
            if cmin > best_side_clear:
                best_side_clear = cmin
                best_side_th = th
            if cmin >= min_clear_m:
                # Prefer headings aligned with A* path, lightly rewarding deeper open gaps
                cost = abs(wrap_angle(th - desired_err)) - 0.18 * min(cmin, 1.0)
                if cost < best_cost:
                    best_cost = cost
                    best_th = th

        if best_th is not None:
            return best_th, best_side_clear
        return None, best_side_clear

    def _follow_path(self, pose, path, clearances, max_lin):
        px, py, pyaw = pose
        fg = clearances['front']
        lg = clearances['left']
        rg = clearances['right']
        _, _, auto_stop_m, auto_back_m = self._nav_radii()

        with self.lock:
            front_pts = list(self.front_pts)
            locked = self._avoid_locked
            turn_dir = self._avoid_turn_dir

        # Pick lookahead waypoint ~0.40m ahead along the path
        target = path[-1]
        for wx, wy in path:
            if math.hypot(wx - px, wy - py) >= 0.40:
                target = (wx, wy)
                break

        dx = target[0] - px
        dy = target[1] - py
        desired_yaw = math.atan2(dy, dx)
        path_err = wrap_angle(desired_yaw - pyaw)

        # Hysteresis check: stay committed to avoidance turn until front clears +6cm margin
        clear_thresh = auto_stop_m + (0.06 if locked else 0.0)
        if fg is not None and fg < auto_back_m:
            if not turn_dir:
                turn_dir = 1 if (lg or 0.0) >= (rg or 0.0) else -1
            with self.lock:
                self._avoid_locked = True
                self._avoid_turn_dir = turn_dir
            return -0.08, 0.75 * turn_dir, f'Backing clear ({fg:.2f} m)'

        if fg is not None and fg < clear_thresh:
            # Check if a nearby open gap (doorway!) exists slightly left/right before spinning in place
            gap_th, _ = self._gap_steer(front_pts, path_err, auto_stop_m + 0.05)
            if gap_th is not None and abs(gap_th) <= 0.65 and not locked:
                ang = clamp(1.25 * gap_th, -0.85, 0.85)
                lin = clamp(max_lin * 0.65, 0.07, max_lin)
                return lin, ang, f'Steering through gap ({math.degrees(gap_th):+.0f}°)'
            if not turn_dir:
                turn_dir = 1 if (lg or 0.0) >= (rg or 0.0) else -1
            with self.lock:
                self._avoid_locked = True
                self._avoid_turn_dir = turn_dir
            return 0.0, 0.85 * turn_dir, f'Turning clear ({fg:.2f} m < {auto_stop_m:.2f} m)'

        if locked:
            with self.lock:
                self._avoid_locked = False
                self._avoid_turn_dir = 0

        # Use gap steering when path heading is near obstacles (doorways / corners)
        gap_th, _ = self._gap_steer(front_pts, path_err, max(auto_stop_m + 0.06, 0.22))
        steer_err = gap_th if (gap_th is not None and abs(path_err) < 1.35) else path_err

        in_tight_door = (lg is not None and lg < 0.26) and (rg is not None and rg < 0.26)
        spin_thresh = 1.05 if in_tight_door else 0.85

        if abs(steer_err) > spin_thresh:
            lin = 0.0
            ang = clamp(1.15 * steer_err, -0.95, 0.95)
        else:
            gain = 1.10 if in_tight_door else 1.35
            ang = clamp(gain * steer_err, -0.95, 0.95)
            slow = 1.0 - 0.55 * (abs(steer_err) / spin_thresh)
            slow_band = auto_stop_m + 0.18
            if fg is not None and fg < slow_band:
                slow = min(slow, clamp((fg - auto_stop_m) / 0.18, 0.35, 1.0))
            if in_tight_door:
                slow = max(slow, 0.55)
            lin = clamp(max_lin * slow, 0.08, max_lin)

            # Smooth proportional corridor centering (deadband +-3cm avoids door oscillation!)
            if lg is not None and rg is not None and (lg < 0.32 or rg < 0.32):
                diff = lg - rg
                if abs(diff) > 0.03:
                    ang += clamp(diff * 1.1, -0.20, 0.20)
            elif lg is not None and lg < 0.10:
                ang -= clamp((0.10 - lg) * 1.5, 0.0, 0.18)
            elif rg is not None and rg < 0.10:
                ang += clamp((0.10 - rg) * 1.5, 0.0, 0.18)

        return lin, clamp(ang, -1.05, 1.05), None

    def control_tick(self):
        pose, _ = self.get_pose()
        with self.lock:
            mode = self.mode
            mn = dict(self.manual) if self.manual else None
            grid = self.map_obj
            goal = dict(self.goal) if self.goal else None
            plan = list(self.plan)
            clearances = dict(self.clearances)
            guard = self.guard
            max_lin = self.auto_speed
            last_plan_t = self.last_plan_t
            goal_start_t = self.goal_start_t
            spin_until = self.explore_spin_until

        if pose is not None:
            with self.lock:
                if not self.trail or math.hypot(pose[0] - self.trail[-1][0], pose[1] - self.trail[-1][1]) > 0.04:
                    self.trail.append([round(pose[0], 3), round(pose[1], 3)])
                    if len(self.trail) > 1200:
                        self.trail = self.trail[-1200:]

        if mode == 'idle':
            return

        if mode == 'manual':
            _, guard_m, _, _ = self._nav_radii()
            if not mn or (time.monotonic() - mn['t'] > MANUAL_TIMEOUT):
                with self.lock:
                    self.manual = None
                    self.mode = 'idle'
                    self.message = 'Manual idle.'
                self.zero_burst()
                return
            if guard and mn['lin'] > 0 and clearances['front'] is not None and clearances['front'] < guard_m:
                with self.lock:
                    self.manual = None
                    self.mode = 'idle'
                    self.message = f'Guard stop ({clearances["front"]:.2f} m < {guard_m:.2f} m).'
                self.zero_burst()
                return
            self.send_cmd(mn['lin'], mn['ang'])
            return

        # Autopilot modes require active sensors & pose
        if not self.sensors_ok() or pose is None:
            self.do_stop('Autopilot stopped: waiting for /scan and /odom.')
            return

        now = time.monotonic()
        infl_m, _, _, _ = self._nav_radii()

        if mode == 'goal':
            if goal is None:
                self.do_stop('Goal cleared.')
                return
            dist = math.hypot(goal['x'] - pose[0], goal['y'] - pose[1])
            if dist <= GOAL_TOLERANCE_M:
                self.do_stop(f'Arrived at goal ({goal["x"]:.2f}, {goal["y"]:.2f}).')
                return
            if now - goal_start_t > 90.0:
                self.do_stop('Autopilot stopped: goal timeout (90 s).')
                return
            if grid is not None and (not plan or now - last_plan_t > 1.5):
                new_plan = grid.plan_astar((pose[0], pose[1]), (goal['x'], goal['y']), radius_m=infl_m)
                if not new_plan and infl_m > 0.12:
                    new_plan = grid.plan_astar((pose[0], pose[1]), (goal['x'], goal['y']), radius_m=0.12)
                with self.lock:
                    self.last_plan_t = now
                    if new_plan:
                        plan = new_plan
                        self.plan = new_plan
            if not plan:
                plan = [(pose[0], pose[1]), (goal['x'], goal['y'])]
            lin, ang, note = self._follow_path(pose, plan, clearances, max_lin)
            with self.lock:
                self.message = note or f'Autopilot -> goal ({dist:.2f} m left)'
            self.send_cmd(lin, ang)
            return

        if mode == 'explore':
            if grid is None:
                if now < spin_until:
                    self.send_cmd(0.0, 0.55)
                    return
                self.do_stop('Waiting for slam_toolbox to publish /map.')
                return

            # Reached current frontier or timed out -> pick next frontier
            need_new = False
            if goal is None or not plan:
                need_new = True
            else:
                d_goal = math.hypot(goal['x'] - pose[0], goal['y'] - pose[1])
                if d_goal <= 0.28:
                    need_new = True
                elif now - goal_start_t > 22.0:
                    with self.lock:
                        self.blacklist.append((goal['x'], goal['y'], now + 45.0))
                    need_new = True
                elif now - last_plan_t > 2.0:
                    refreshed = grid.plan_astar((pose[0], pose[1]), (goal['x'], goal['y']), radius_m=infl_m)
                    if not refreshed and infl_m > 0.12:
                        refreshed = grid.plan_astar((pose[0], pose[1]), (goal['x'], goal['y']), radius_m=0.12)
                    with self.lock:
                        self.last_plan_t = now
                    if refreshed:
                        plan = refreshed
                        with self.lock:
                            self.plan = refreshed
                    else:
                        with self.lock:
                            self.blacklist.append((goal['x'], goal['y'], now + 45.0))
                        need_new = True

            if need_new:
                nxt, new_plan = self._pick_frontier(grid, pose)
                if nxt is None:
                    self.do_stop('Room exploration complete — no reachable frontiers left!')
                    return
                goal = dict(x=nxt[0], y=nxt[1])
                plan = new_plan
                with self.lock:
                    self.goal = goal
                    self.plan = new_plan
                    self.last_plan_t = now
                    self.goal_start_t = now

            lin, ang, note = self._follow_path(pose, plan, clearances, max_lin)
            d_goal = math.hypot(goal['x'] - pose[0], goal['y'] - pose[1])
            with self.lock:
                self.message = note or f'Auto-Explore -> frontier ({d_goal:.2f} m away)'
            self.send_cmd(lin, ang)

    def do_motor_tune(self, body):
        bv_raw = body.get('battery_volts')
        pmin_raw = body.get('pwm_min')
        pkick_raw = body.get('pwm_kick')
        plim_raw = body.get('pwm_limit')

        with self.lock:
            bv = float(bv_raw) if bv_raw is not None else self.motor_tune['battery_volts']
            bv = clamp(bv, 5.0, 20.0)
            if bv_raw is not None and pmin_raw is None and pkick_raw is None and plim_raw is None:
                v_scale = 8.4 / bv
                pmin = int(clamp(round(70 * v_scale), 10, 255))
                pkick = int(clamp(round(112 * v_scale), 10, 255))
                plim = int(clamp(round(120 * v_scale), 20, 255))
            else:
                pmin = int(clamp(float(pmin_raw if pmin_raw is not None else self.motor_tune['pwm_min']), 10, 255))
                pkick = int(clamp(float(pkick_raw if pkick_raw is not None else self.motor_tune['pwm_kick']), 10, 255))
                plim = int(clamp(float(plim_raw if plim_raw is not None else self.motor_tune['pwm_limit']), 20, 255))
            if plim < pmin:
                plim = pmin
            if pkick > plim:
                pkick = plim
            self.motor_tune = dict(
                battery_volts=round(bv, 1),
                pwm_min=pmin,
                pwm_kick=pkick,
                pwm_limit=plim,
            )
            self.message = f'Motor PWM updated: min={pmin}, kick={pkick}, limit={plim} (V={bv:.1f})'

        msg = Float64MultiArray()
        msg.data = [float(bv), float(pmin), float(pkick), float(plim)]
        self.tuning_pub.publish(msg)
        self._record_topic('/motor_tuning', f'V={bv:.1f} min={pmin} kick={pkick} limit={plim}', throttle_s=0.0, force=True)
        return dict(ok=True, message=self.message, motor_tune=self.motor_tune)

    def do_clear_map(self):
        self.zero_burst()
        with self.lock:
            self.mode = 'idle'
            self.manual = None
            self.goal = None
            self.plan = []
            self.frontiers = []
            self.blacklist = []
            self.trail = []
            self.map_obj = None
            self.map_b64 = ''
            self.message = 'Clearing whole SLAM map...'

        slam_ok = False
        err = None
        if self.reset_client is not None:
            if self.reset_client.wait_for_service(timeout_sec=1.5):
                req = SlamReset.Request()
                req.pause_new_measurements = False
                done = threading.Event()
                fut = self.reset_client.call_async(req)
                fut.add_done_callback(lambda _f: done.set())
                if done.wait(timeout=3.0):
                    try:
                        res = fut.result()
                        slam_ok = (res is not None and res.result == 0)
                        if not slam_ok and res is not None:
                            err = f'reset code {res.result}'
                    except Exception as exc:
                        err = str(exc)
                else:
                    err = 'reset timeout'
            else:
                err = '/slam_toolbox/reset unavailable'
        else:
            err = 'slam_toolbox.srv.Reset not installed'

        with self.lock:
            self.map_obj = None
            self.map_b64 = ''
            self.trail = []
            self.plan = []
            self.goal = None
            self.frontiers = []
            self.blacklist = []
            self.message = (
                'Whole map cleared (SLAM reset).'
                if slam_ok
                else f'Local map cleared (SLAM reset: {err}).'
            )
            out_msg = self.message

        self._record_topic('/map', 'CLEARED (/slam_toolbox/reset)' if slam_ok else f'CLEARED local ({err})', throttle_s=0.0, force=True)
        return dict(ok=True, slam_reset=slam_ok, message=out_msg)

    def monitor_payload(self, since=0, topic='all'):
        now = time.time()
        with self.lock:
            topics = {}
            for k, v in self.topic_latest.items():
                topics[k] = dict(
                    ts=v['ts'],
                    age=round(now - v['t'], 1),
                    count=v['count'],
                    summary=v['summary'],
                )
            events = [
                ev for ev in self.monitor_feed
                if ev['seq'] > since and (topic == 'all' or ev['topic'] == topic)
            ]
            return dict(seq=self.monitor_seq, topics=topics, events=events)

    def map_payload(self):
        with self.lock:
            if self.map_obj is None:
                return dict(available=False, version=0)
            g = self.map_obj
            return dict(
                available=True,
                version=g.version,
                w=g.w,
                h=g.h,
                res=g.res,
                ox=g.ox,
                oy=g.oy,
                data_b64=self.map_b64,
            )

    def state_payload(self):
        pose, pose_frame = self.get_pose()
        try:
            temp = round(int(open('/sys/class/thermal/thermal_zone0/temp').read()) / 1000.0, 1)
        except OSError:
            temp = None
        saved = []
        if os.path.isdir(MAPS_DIR):
            saved = sorted(f[:-5] for f in os.listdir(MAPS_DIR) if f.endswith('.yaml'))
        with self.lock:
            g = self.map_obj
            map_meta = (
                dict(available=True, version=g.version, w=g.w, h=g.h, res=g.res, ox=g.ox, oy=g.oy)
                if g is not None
                else dict(available=False, version=0)
            )
            cl = {k: (round(v, 2) if v is not None else None) for k, v in self.clearances.items()}
            return dict(
                mode=self.mode,
                message=self.message,
                pose=[round(pose[0], 3), round(pose[1], 3), round(pose[2], 3)] if pose else None,
                pose_frame=pose_frame,
                scan=self.scan_points,
                plan=[[round(p[0], 3), round(p[1], 3)] for p in self.plan],
                trail=self.trail,
                goal=self.goal,
                frontiers=self.frontiers,
                map_meta=map_meta,
                sensors_ok=self.sensors_ok(),
                details=dict(
                    v=round(self.v, 3),
                    w=round(self.w, 3),
                    cmd=[round(self.cmd[0], 3), round(self.cmd[1], 3)],
                    scan_hz=self._rate(self.scan_times),
                    odom_hz=self._rate(self.odom_times),
                    travel=round(self.travel, 2),
                    clearances=cl,
                    guard=self.guard,
                    auto_speed=self.auto_speed,
                    obstacle_range=round(self.obstacle_range_m, 2),
                    motor_tune=self.motor_tune,
                    temp=temp,
                    load=round(os.getloadavg()[0], 2),
                    saved_maps=saved,
                ),
            )


app: SlamLiveNode = None
PAGE = open(HTML_PATH, 'rb').read()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        return

    def _send(self, code, body, ctype='application/json'):
        if isinstance(body, str):
            body = body.encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0')
        self.send_header('Pragma', 'no-cache')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        qs = parse_qs(parsed.query)
        if path in ('/', '/index.html'):
            self._send(200, PAGE, 'text/html; charset=utf-8')
        elif path == '/state.json':
            self._send(200, json.dumps(app.state_payload()))
        elif path == '/map.json':
            self._send(200, json.dumps(app.map_payload()))
        elif path == '/monitor.json':
            try:
                since = int(qs.get('since', ['0'])[0])
            except ValueError:
                since = 0
            topic = qs.get('topic', ['all'])[0]
            self._send(200, json.dumps(app.monitor_payload(since=since, topic=topic)))
        elif path == '/logs.json':
            fkey = qs.get('file', ['bridge'])[0]
            try:
                lines = int(clamp(int(qs.get('lines', ['120'])[0]), 10, 400))
            except ValueError:
                lines = 120
            self._send(200, json.dumps(tail_log(fkey, lines)))
        else:
            self._send(404, json.dumps(dict(ok=False, message='Not found')))

    def do_POST(self):
        length = int(self.headers.get('Content-Length') or 0)
        raw = self.rfile.read(length) if length > 0 else b'{}'
        try:
            body = json.loads(raw.decode('utf-8') or '{}')
        except ValueError:
            body = {}

        if self.path == '/drive':
            res = app.do_drive(body.get('lin', 0.0), body.get('ang', 0.0))
        elif self.path == '/stop':
            res = app.do_stop('Emergency stop sent.')
        elif self.path == '/autopilot/explore':
            res = app.do_autopilot_explore()
        elif self.path == '/autopilot/goal':
            res = app.do_autopilot_goal(body.get('x', 0.0), body.get('y', 0.0))
        elif self.path == '/plan':
            res = app.do_plan_preview(body.get('x', 0.0), body.get('y', 0.0))
        elif self.path == '/settings':
            with app.lock:
                if 'guard' in body:
                    app.guard = bool(body['guard'])
                if 'auto_speed' in body:
                    app.auto_speed = clamp(float(body['auto_speed']), 0.08, 0.24)
                if 'obstacle_range' in body:
                    app.obstacle_range_m = clamp(float(body['obstacle_range']), 0.05, 0.50)
            res = dict(
                ok=True,
                guard=app.guard,
                auto_speed=app.auto_speed,
                obstacle_range=round(app.obstacle_range_m, 2),
            )
        elif self.path == '/map/save':
            res = app.do_save_map(body.get('name', ''))
        elif self.path == '/map/clear':
            res = app.do_clear_map()
        elif self.path == '/motor/tune':
            res = app.do_motor_tune(body)
        elif self.path == '/trail/clear':
            with app.lock:
                app.trail = []
            res = dict(ok=True)
        else:
            self._send(404, json.dumps(dict(ok=False, message='Unknown endpoint')))
            return
        self._send(200, json.dumps(res))


class ReusableHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    global app
    rclpy.init()
    app = SlamLiveNode()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(app)
    threading.Thread(target=ex.spin, daemon=True).start()
    srv = ReusableHTTPServer(('0.0.0.0', PORT), Handler)

    def handle_sigterm(signum, frame):
        threading.Thread(target=srv.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, handle_sigterm)
    app.get_logger().info(f'SLAM Live Web Server listening on http://0.0.0.0:{PORT}')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.zero_burst()
        srv.server_close()
        app.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
