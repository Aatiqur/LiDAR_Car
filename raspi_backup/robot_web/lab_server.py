#!/usr/bin/env python3
"""Paper Lab: execution-aware global planner selection experiments.
Runs the normal robot page at / and the experiment page at /lab on the same port.
Every trial is logged: candidate plans from all planners with their risk features,
the chosen planner, a 10 Hz trajectory, outcome metrics and the operator's tape measurements."""
import csv, io, json, math, os, random, re, threading, time, zipfile
import numpy as np
from scipy import ndimage as ndi
from nav2_msgs.srv import ClearEntireCostmap
from http.server import ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, String
import robot_map_server as rms

DATA = os.path.expanduser('~/paper_data')
TRIAL_DIR = os.path.join(DATA, 'trials')
ARCHIVE_DIR = os.path.join(DATA, 'archives')
TRIALS_CSV = os.path.join(DATA, 'trials.csv')
ROUTES_JSON = os.path.join(DATA, 'routes.json')
QUEUE_JSON = os.path.join(DATA, 'queue.json')
WEIGHTS_JSON = os.path.join(DATA, 'selector_weights.json')
IMU_OFFSETS_JSON = os.path.join(DATA, 'imu_offsets.json')
LAB_PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'paper_lab.html')
SELECTOR_VERSION = 'risk-v0'
DEFAULT_W = dict(clear_ref=0.30, w_clear=3.0, w_highcost=2.0, w_turn=1.0, w_len=1.0, w_time=0.0, rrt_samples=1)
CONDITIONS = ['none', 'static_unmapped', 'moving_obstacle', 'gap']
FAULT_TYPES = ['none', 'symmetry', 'lidar_occlusion', 'kidnapped_robot']
CAUSES = ['', 'none', 'planner_path', 'controller', 'localization', 'motor_battery', 'unmapped_obstacle', 'moving_obstacle', 'operator', 'other']
LANDMARK_S = [('S1', -0.52, 0.33), ('S2', 0.66, 0.77), ('S3', 4.42, 0.43)]
LANDMARK_G = [('G1', 4.75, 1.34), ('G2', 4.24, -0.49), ('G3', 2.11, 1.15), ('G4', -0.90, -0.23), ('G5', 2.24, 0.45), ('W1', -0.95, 1.50)]
LANDMARK_ALL = LANDMARK_S + LANDMARK_G
CSV_FIELDS = ['trial_id', 'time', 'batch', 'route', 'start_label', 'sx', 'sy', 'syaw', 'goal_label', 'gx', 'gy', 'gyaw',
              'condition', 'gap_cm', 'fault_type', 'mode', 'planner', 'selector', 'battery_v', 'pwm_min', 'pwm_kick', 'pwm_limit',
              'result', 'nav_result', 'seconds', 'driven_m', 'plan_m', 'odom_m', 'amcl_err_cm', 'tape_err_cm', 'tape_yaw_err_deg',
              'fit0', 'fit_end', 'cov0_xy', 'cov_end_xy', 'cov0_yaw_deg', 'cov_end_yaw_deg',
              't_fault_injected_s', 'detection_time_s', 'recovery_time_s',
              'recoveries', 'stall_s', 'stalls_over_5s', 'spin_s', 'min_laser_m', 'min_unmapped_m', 'collision_events',
              'chosen_risk', 'chosen_len_m', 'chosen_clear_m', 'chosen_highcost_m', 'chosen_highcost_frac', 'chosen_turn_rad',
              'chosen_sharp_rad', 'chosen_plan_ms', 'n_candidates', 'cause', 'manual_help', 'notes']


def match_landmark(x, y, marks, tol=0.38):
    best_name, best_d = '', tol
    for name, mx, my in marks:
        d = math.hypot(x - mx, y - my)
        if d <= best_d:
            best_d = d
            best_name = name
    return best_name


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def sanitize_folder_name(raw, default='experiment_runs'):
    s = str(raw or '').strip()
    s = s.replace('*', '_star')
    s = re.sub(r'\s+', '_', s)
    s = re.sub(r'[^A-Za-z0-9._-]+', '_', s)
    s = re.sub(r'_+', '_', s).strip('._-')
    return (s[:80] if s else default)


def ensure_dirs():
    os.makedirs(TRIAL_DIR, exist_ok=True)
    os.makedirs(ARCHIVE_DIR, exist_ok=True)


def jload(path, default):
    try:
        return json.load(open(path))
    except (OSError, ValueError):
        return default


def jsave(path, obj):
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(obj, f)
    os.replace(tmp, path)


def plen(p):
    return sum(math.hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]) for i in range(len(p) - 1))


def resample(p, step=0.10):
    if len(p) < 2:
        return list(p)
    out, acc = [p[0]], 0.0
    for i in range(len(p) - 1):
        a, b = p[i], p[i + 1]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        while d > 0 and acc + d >= step:
            t = (step - acc) / d
            a = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            out.append(a)
            d = math.hypot(b[0] - a[0], b[1] - a[1])
            acc = 0.0
        acc += d
    if math.hypot(out[-1][0] - p[-1][0], out[-1][1] - p[-1][1]) > 0.02:
        out.append(p[-1])
    return out


class Lab(rms.App):
    def __init__(self):
        super().__init__()
        ensure_dirs()
        self.routes = jload(ROUTES_JSON, [])
        self.queue = jload(QUEUE_JSON, dict(items=[], pos=0, seed=None))
        self.weights = dict(DEFAULT_W, **jload(WEIGHTS_JSON, {}))
        self.cands = []          # last scored candidates
        self.cand_ctx = None
        self.trial = None        # running trial
        self.pending = None      # finished, waiting for operator form
        self.rows = self.read_rows()
        self.lab_msg = 'Ready.'
        m = self.map
        occ = (np.array(m['cells']).reshape(m['h'], m['w']) == 1)[::-1]   # row 0 = lowest y
        self.dt_map = np.minimum(ndi.distance_transform_edt(~occ) * m['res'], 0.5)
        free = (np.array(m['cells']).reshape(m['h'], m['w']) == 0)[::-1]
        lab, _ = ndi.label(free)
        self.free_cells = free
        self.fit = None
        self.fit_t = 0.0
        self.clear_cli = [self.create_client(ClearEntireCostmap, f'/{n}_costmap/clear_entirely_{n}_costmap') for n in ('global', 'local')]
        self.tuning_pub = self.create_publisher(Float64MultiArray, '/motor_tuning', 10)
        self.imu_cal_pub = self.create_publisher(Float64MultiArray, '/imu/calibrate', 10)
        self.motor_tune = dict(battery_volts=14.0, pwm_min=42, pwm_kick=67, pwm_limit=72)
        self.leg2 = None
        self.leg1_recoveries = 0
        saved_off = jload(IMU_OFFSETS_JSON, None)
        self.imu_cal = dict(active=False, remaining_s=0.0, progress=100 if saved_off else 0,
                            message='Saved offsets loaded.' if saved_off else 'Not calibrated yet.',
                            offsets=saved_off)
        self.odom_pose = None
        self.ekf_pose = None
        self.imu_yaw = None
        self.imu_gz = None
        lg = ReentrantCallbackGroup()
        self.create_subscription(Odometry, '/odom', self._on_odom_full, 20, callback_group=lg)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_ekf_odom, 20, callback_group=lg)
        self.create_subscription(Imu, '/imu', self._on_imu, 20, callback_group=lg)
        self.create_subscription(String, '/imu/cal_status', self._on_imu_cal, 10, callback_group=lg)
        self.create_timer(1.0, self.update_fit)

    def _on_odom_full(self, m):
        p = m.pose.pose.position
        y = quat_yaw(m.pose.pose.orientation)
        with self.lock:
            self.odom_pose = (float(p.x), float(p.y), float(y))

    def _on_ekf_odom(self, m):
        p = m.pose.pose.position
        y = quat_yaw(m.pose.pose.orientation)
        with self.lock:
            self.ekf_pose = (float(p.x), float(p.y), float(y))

    def _on_imu(self, m):
        y = quat_yaw(m.orientation)
        gz = float(m.angular_velocity.z)
        with self.lock:
            self.imu_yaw = float(y)
            self.imu_gz = gz

    def _on_imu_cal(self, m):
        try:
            st = json.loads(m.data)
        except (ValueError, TypeError):
            return
        with self.lock:
            prev_off = self.imu_cal.get('offsets')
            if 'offsets' not in st and prev_off is not None:
                st['offsets'] = prev_off
            self.imu_cal = st
            if st.get('message'):
                self.lab_msg = st['message']

    # ---------------- storage ----------------
    def read_rows(self):
        try:
            return list(csv.DictReader(open(TRIALS_CSV)))
        except OSError:
            return []

    def write_rows(self):
        tmp = TRIALS_CSV + '.tmp'
        with open(tmp, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            w.writeheader()
            for r in self.rows:
                w.writerow({k: r.get(k, '') for k in CSV_FIELDS})
        os.replace(tmp, TRIALS_CSV)

    # ---------------- routes and queue ----------------
    def save_route(self, d):
        name = str(d.get('name') or '').strip()[:40]
        if not name:
            return dict(ok=False, message='Give the route a name.')
        sx, sy, syaw = d.get('sx'), d.get('sy'), d.get('syaw')
        if sx is None:
            p = self.pose()
            if p is None:
                return dict(ok=False, message='Robot position unknown.')
            sx, sy, syaw = p
        r = dict(name=name, sx=round(float(sx), 3), sy=round(float(sy), 3), syaw=round(float(syaw), 4),
                 gx=round(float(d['gx']), 3), gy=round(float(d['gy']), 3), gyaw=None if d.get('gyaw') is None else round(float(d['gyaw']), 4))
        with self.lock:
            self.routes = [x for x in self.routes if x['name'] != name] + [r]
            jsave(ROUTES_JSON, self.routes)
        return dict(ok=True, message=f'Route {name} saved. Start = robot position now.')

    def delete_route(self, name):
        with self.lock:
            self.routes = [x for x in self.routes if x['name'] != name]
            jsave(ROUTES_JSON, self.routes)
        return dict(ok=True, message=f'Route {name} deleted.')

    def make_queue(self, d):
        routes = [r for r in d.get('routes', []) if any(x['name'] == r for x in self.routes)]
        modes = [m for m in d.get('modes', []) if m == 'selector' or m in rms.PLANNER_IDS]
        reps = max(1, min(20, int(d.get('reps', 5))))
        cond = d.get('condition', 'none')
        if not routes or not modes:
            return dict(ok=False, message='Pick at least one route and one mode.')
        seed = int(d.get('seed') or int(time.time()) % 100000)
        items = [dict(route=r, mode=m, condition=cond) for r in routes for m in modes for _ in range(reps)]
        random.Random(seed).shuffle(items)
        with self.lock:
            self.queue = dict(items=items, pos=0, seed=seed)
            jsave(QUEUE_JSON, self.queue)
        return dict(ok=True, message=f'Queue of {len(items)} trials, shuffled with seed {seed}.')

    def skip_queue(self, step):
        with self.lock:
            q = self.queue
            q['pos'] = max(0, min(len(q['items']), q['pos'] + int(step)))
            jsave(QUEUE_JSON, q)
        return dict(ok=True, message='Queue moved.')

    def set_weights(self, d):
        with self.lock:
            for k in DEFAULT_W:
                if k in d:
                    self.weights[k] = float(d[k]) if k != 'rrt_samples' else max(1, min(5, int(d[k])))
            jsave(WEIGHTS_JSON, self.weights)
        return dict(ok=True, message='Selector weights saved.')

    # ---------------- candidate features ----------------
    def cost_at(self, cm, x, y):
        c = int((x - cm['ox']) / cm['res'])
        r = int((y - cm['oy']) / cm['res'])
        if 0 <= c < cm['w'] and 0 <= r < cm['h']:
            return cm['d'][r * cm['w'] + c]
        return 100

    def features(self, path, pose, ms):
        with self.lock:
            cm = self.costmaps.get('global')
            unmapped = list(self.new_points)
        if len(path) < 2:
            return None
        rs = resample(path, 0.05)
        L = plen(path)
        clr_map = min(self.wall_field(x, y) for x, y in rs)
        clr_live = 9.9
        if unmapped:
            for x, y in rs[::2]:
                for ox, oy in unmapped[::2]:
                    d = math.hypot(x - ox, y - oy)
                    if d < clr_live:
                        clr_live = d
        hc_len, max_cost, sum_cost = 0.0, 0, 0
        if cm:
            for i in range(len(rs) - 1):
                c = self.cost_at(cm, rs[i][0], rs[i][1])
                c = 100 if c < 0 else c
                max_cost = max(max_cost, c)
                sum_cost += c
                if c >= 50:
                    hc_len += math.hypot(rs[i + 1][0] - rs[i][0], rs[i + 1][1] - rs[i][1])
        r10 = resample(path, 0.10)
        hd = [math.atan2(r10[i + 1][1] - r10[i][1], r10[i + 1][0] - r10[i][0]) for i in range(len(r10) - 1)]
        turn = sum(abs(math.remainder(hd[i + 1] - hd[i], 2 * math.pi)) for i in range(len(hd) - 1))
        sharp = max([abs(math.remainder(hd[i + 1] - hd[i], 2 * math.pi)) for i in range(len(hd) - 1)] or [0.0])
        init = abs(math.remainder(hd[0] - pose[2], 2 * math.pi)) if hd and pose else 0.0
        return dict(length=round(L, 3), plan_ms=round(ms or 0, 2), clear_map=round(clr_map, 3), clear_live=round(clr_live, 3),
                    clearance=round(min(clr_map, clr_live), 3), highcost_m=round(hc_len, 3), highcost_frac=round(hc_len / L, 3) if L else 0,
                    max_cost=int(max_cost), mean_cost=round(sum_cost / max(1, len(rs) - 1), 1), turn_rad=round(turn, 3),
                    sharpest_rad=round(sharp, 3), initial_turn_rad=round(init, 3))

    def score(self, cands):
        W = self.weights
        ok = [c for c in cands if c['f']]
        if not ok:
            return
        shortest = min(c['f']['length'] for c in ok)
        for c in cands:
            f = c['f']
            if not f:
                c['risk'], c['parts'] = None, None
                continue
            parts = dict(clear=W['w_clear'] * max(0.0, (W['clear_ref'] - f['clearance']) / W['clear_ref']),
                         highcost=W['w_highcost'] * f['highcost_frac'],
                         turn=W['w_turn'] * f['turn_rad'] / math.pi,
                         length=W['w_len'] * (f['length'] / shortest - 1.0),
                         time=W['w_time'] * f['plan_ms'] / 100.0)
            c['parts'] = {k: round(v, 3) for k, v in parts.items()}
            c['risk'] = round(sum(parts.values()), 3)

    def plan_from(self, pid, sx, sy, syaw, gx, gy, gyaw):
        q = ComputePathToPose.Goal()
        q.start = self.ps(sx, sy, syaw)
        q.use_start = True
        q.goal = self.ps(gx, gy, gyaw)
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

    def score_goal(self, gx, gy, gyaw, vx=None, vy=None):
        with self.lock:
            if self.nav or self.manual:
                return dict(ok=False, message='Robot is moving. Stop first.')
        pose = self.pose()
        if pose is None or not self.plan_ac.wait_for_server(timeout_sec=2.0):
            return dict(ok=False, message='Robot position or planner not available.')
        has_via = vx is not None and vy is not None
        if has_via:
            yaw1 = math.atan2(vy - pose[1], vx - pose[0])
            yaw2 = math.atan2(gy - vy, gx - vx) if gyaw is None else gyaw
        else:
            yaw1 = None
            yaw2 = math.atan2(gy - pose[1], gx - pose[0]) if gyaw is None else gyaw
        cands = []
        for p in rms.PLANNERS:
            n = int(self.weights['rrt_samples']) if p['id'].startswith('RRT') else 1
            best = None
            for k in range(n):
                dx = 0.012 * (1 if k % 2 else -1) if p['id'].startswith('RRT') and k else 0.0
                if has_via:
                    r1 = self.plan_once(p['id'], vx + dx, vy, yaw1)
                    if not r1 or not r1['path']:
                        continue
                    r2 = self.plan_from(p['id'], vx + dx, vy, yaw1, gx + dx, gy, yaw2)
                    if not r2 or not r2['path']:
                        continue
                    path = r1['path'][:-1] + r2['path']
                    ms = (r1['ms'] or 0.0) + (r2['ms'] or 0.0)
                else:
                    r = self.plan_once(p['id'], gx + dx, gy, yaw2)
                    if not r or not r['path']:
                        continue
                    path = r['path']
                    ms = r['ms']
                f = self.features(path, pose, ms)
                c = dict(id=p['id'], name=p['name'], f=f, path=path)
                if best is None or (f and f['clearance'] > best['f']['clearance']):
                    best = c
            cands.append(best or dict(id=p['id'], name=p['name'], f=None, path=[]))
        self.score(cands)
        valid = [c for c in cands if c.get('risk') is not None]
        chosen = min(valid, key=lambda c: c['risk'])['id'] if valid else None
        for c in cands:
            c['chosen'] = c['id'] == chosen
        with self.lock:
            self.cands = cands
            self.cand_ctx = dict(gx=gx, gy=gy, gyaw=yaw2, vx=vx, vy=vy, yaw1=yaw1, pose=pose, t=time.time(), chosen=chosen, weights=dict(self.weights))
        self.select_planner(self.planner)
        if not chosen:
            return dict(ok=False, message='No planner found a path.')
        return dict(ok=True, message=f'Selector would choose {rms.PLANNER_NAME[chosen]}. The robot did not move.')

    # ---------------- localization check and auto-localize ----------------
    def scan_rel(self):
        """Laser points relative to the robot centre, rotated into the map frame by the current pose estimate."""
        pose = self.pose()
        with self.lock:
            pts = list(self.scan_points) + list(self.new_points)
        if pose is None or len(pts) < 40:
            return None, None
        P = np.array(pts)
        return pose, P - np.array(pose[:2])

    def match(self, rel, x, y, dth):
        """Mean clipped distance of points to map walls for candidate poses. x, y, dth may be arrays."""
        m = self.map
        c, s = np.cos(dth), np.sin(dth)
        X = np.asarray(x)[..., None] + rel[:, 0] * np.asarray(c)[..., None] - rel[:, 1] * np.asarray(s)[..., None]
        Y = np.asarray(y)[..., None] + rel[:, 0] * np.asarray(s)[..., None] + rel[:, 1] * np.asarray(c)[..., None]
        ci = ((X - m['ox']) / m['res']).astype(int)
        ri = ((Y - m['oy']) / m['res']).astype(int)
        ok = (ci >= 0) & (ci < m['w']) & (ri >= 0) & (ri < m['h'])
        d = np.full(X.shape, 0.5)
        d[ok] = self.dt_map[ri[ok], ci[ok]]
        return d.mean(axis=-1), (d < 0.06).mean(axis=-1)

    def update_fit(self):
        pose, rel = self.scan_rel()
        if pose is None:
            return
        _, f = self.match(rel, pose[0], pose[1], 0.0)
        with self.lock:
            self.fit, self.fit_t = float(f), time.time()

    def auto_localize(self, wide=False):
        with self.lock:
            if self.nav or self.manual or self.trial:
                return dict(ok=False, message='Robot is moving. Stop first.')
        pose, rel = self.scan_rel()
        if pose is None:
            return dict(ok=False, message='No laser scan or no pose yet.')
        m = self.map
        if wide:
            ys, xs = np.nonzero(self.free_cells & (self.dt_map > 0.12))
            xs = m['ox'] + (xs + 0.5) * m['res']
            ys = m['oy'] + (ys + 0.5) * m['res']
            keep = np.arange(0, len(xs), 2)
            xs, ys = xs[keep], ys[keep]
            ths = np.radians(np.arange(-180, 180, 6))
        else:
            g = np.arange(-0.6, 0.61, 0.05)
            xs, ys = np.meshgrid(pose[0] + g, pose[1] + g)
            xs, ys = xs.ravel(), ys.ravel()
            ths = np.radians(np.arange(-60, 61, 3))
        sub = rel[::2]
        best = None
        for th in ths:
            sc, _ = self.match(sub, xs, ys, np.full(len(xs), th))
            i = int(np.argmin(sc))
            if best is None or sc[i] < best[0]:
                best = (float(sc[i]), float(xs[i]), float(ys[i]), float(th))
        _, bx, by, bth = best
        for step, ang in ((0.02, 2.0), (0.01, 0.5)):        # local refinement
            g = np.arange(-3, 4) * step
            X, Y, T = np.meshgrid(bx + g, by + g, bth + np.radians(np.arange(-4, 5) * ang / 2))
            sc, _ = self.match(rel, X.ravel(), Y.ravel(), T.ravel())
            i = int(np.argmin(sc))
            bx, by, bth = float(X.ravel()[i]), float(Y.ravel()[i]), float(T.ravel()[i])
        # rel was rotated with the old yaw, so the true robot point is (bx, by) and true yaw = old yaw + bth
        _, fit = self.match(rel, bx, by, bth)
        fit = float(fit)
        if not wide and fit < 0.72:
            return self.auto_localize(wide=True)
        if fit < 0.55:
            return dict(ok=False, message=f'No good match found (fit {fit*100:.0f}%). Move the robot to an open spot or set the position by hand.')
        yaw = math.remainder(pose[2] + bth, 2 * math.pi)
        self.do_initialpose(bx, by, yaw)
        time.sleep(0.5)
        self.clear_costmaps()
        msg = (f'Position set by laser match: ({bx:.2f}, {by:.2f}), {math.degrees(yaw):.0f} deg, '
               f'moved {math.hypot(bx-pose[0], by-pose[1])*100:.0f} cm and {math.degrees(bth):.0f} deg. Fit {fit*100:.0f}%. Costmaps cleared.')
        with self.lock:
            self.lab_msg = msg
            self.message = msg
        return dict(ok=True, message=msg)

    def clear_costmaps(self):
        n = 0
        for c in self.clear_cli:
            if c.wait_for_service(timeout_sec=1.0):
                c.call_async(ClearEntireCostmap.Request())
                n += 1
        return dict(ok=n == 2, message='Costmaps cleared.' if n == 2 else 'Could not reach a costmap.')

    def snapshot(self):
        s = super().snapshot()
        with self.lock:
            s['details']['fit'] = round(self.fit, 2) if self.fit is not None and time.time() - self.fit_t < 3 else None
        return s

    # ---------------- trials ----------------
    def start_trial(self, d):
        with self.lock:
            if self.nav or self.trial:
                return dict(ok=False, message='Robot is already driving. Press STOP first.')
            if self.imu_cal.get('active'):
                return dict(ok=False, message='IMU calibration in progress. Wait for countdown to finish.')
        try:
            gx, gy = float(d['x']), float(d['y'])
        except (KeyError, TypeError, ValueError):
            return dict(ok=False, message='Tap a goal on the map first.')
        gyaw = None if d.get('yaw') is None else float(d['yaw'])
        vx = None if d.get('vx') in (None, '') else float(d['vx'])
        vy = None if d.get('vy') in (None, '') else float(d['vy'])
        has_via = vx is not None and vy is not None
        mode = d.get('mode')
        if mode != 'selector' and mode not in rms.PLANNER_IDS:
            return dict(ok=False, message='Choose a planner.')
        try:
            batt = float(d.get('battery_v'))
        except (TypeError, ValueError):
            return dict(ok=False, message='Type the battery voltage first.')
        pose = self.pose()
        if pose is None or not self.fresh():
            return dict(ok=False, message='Sensors or position not ready.')
        with self.lock:
            fit, cov = self.fit, self.cov
        if fit is None or fit < 0.6:
            return dict(ok=False, message=f'Robot position is not sure (laser fit {0 if fit is None else fit*100:.0f}%). Press Auto-localize first.')
        res = self.score_goal(gx, gy, gyaw, vx=vx, vy=vy)
        cands = self.cands
        if mode == 'selector':
            chosen = self.cand_ctx['chosen'] if self.cand_ctx else None
            if not chosen:
                return dict(ok=False, message=res['message'])
        else:
            chosen = mode
            c = next(c for c in cands if c['id'] == mode)
            if not c['path']:
                return dict(ok=False, message=f'{rms.PLANNER_NAME[mode]} found no path to this goal. Try another goal or planner.')
        c = next(c for c in cands if c['id'] == chosen)
        gyaw = self.cand_ctx['gyaw']
        yaw1 = self.cand_ctx.get('yaw1')
        tid = time.strftime('%Y%m%d_%H%M%S')
        with self.lock:
            self.planner = chosen
            if has_via:
                self.goal = dict(x=vx, y=vy, yaw=yaw1)
                self.leg2 = dict(x=gx, y=gy, yaw=gyaw, path=list(c['path']), length=c['f']['length'])
            else:
                self.goal = dict(x=gx, y=gy, yaw=gyaw)
                self.leg2 = None
            self.leg1_recoveries = 0
            self.plan = c['path']
            self.plan_info = dict(length=c['f']['length'], ms=c['f']['plan_ms'], wall=c['f']['clear_map'])
            self.state = 'planned'
        self.sel_pub.publish(String(data=chosen))
        r = self.do_go()
        if not r.get('ok'):
            with self.lock:
                self.leg2 = None
            return r
        if has_via:
            with self.lock:
                if self.nav:
                    self.nav['cap'] = c['f']['length'] + rms.EXTRA_TRAVEL
        batch_name = str(d.get('batch') or '').strip()[:60]
        s_lbl = str(d.get('start_label') or '').strip() or match_landmark(pose[0], pose[1], LANDMARK_ALL)
        v_lbl = (str(d.get('via_label') or '').strip() or match_landmark(vx, vy, LANDMARK_ALL)) if has_via else ''
        g_lbl = str(d.get('goal_label') or '').strip() or match_landmark(gx, gy, LANDMARK_ALL)
        rc = str(d.get('route_code') or '').strip()[:12]
        s_part = s_lbl or f'({pose[0]:.2f},{pose[1]:.2f})'
        g_part = g_lbl or f'({gx:.2f},{gy:.2f})'
        base_route = f"{s_part}->{v_lbl or f'({vx:.2f},{vy:.2f})'}->{g_part}" if has_via else f"{s_part}->{g_part}"
        route_label = f"{rc}: {base_route}" if rc else base_route
        route = dict(name=route_label, start_label=s_lbl, via_label=v_lbl, goal_label=g_lbl,
                     sx=round(pose[0], 3), sy=round(pose[1], 3), syaw=round(pose[2], 4),
                     vx=round(vx, 3) if has_via else '', vy=round(vy, 3) if has_via else '',
                     gx=round(gx, 3), gy=round(gy, 3), gyaw=round(gyaw, 4) if gyaw is not None else '')
        fault_type = str(d.get('fault_type') or 'none').strip()
        if fault_type not in FAULT_TYPES:
            fault_type = 'none'
        with self.lock:
            self.home = dict(x=pose[0], y=pose[1], yaw=pose[2])
            self.trial = dict(id=tid, time=time.strftime('%Y-%m-%d %H:%M:%S'), batch=batch_name, route=route, mode=mode, planner=chosen,
                              condition=d.get('condition', 'none'), gap_cm=d.get('gap_cm', ''), fault_type=fault_type,
                              battery_v=batt, motor_tune=dict(self.motor_tune),
                              selector=SELECTOR_VERSION if mode == 'selector' else '', weights=dict(self.weights),
                              start_pose=pose, cov0=cov, fit0=fit, candidates=[dict(id=x['id'], name=x['name'], f=x['f'], risk=x.get('risk'), parts=x.get('parts'),
                                                                                    chosen=x['id'] == chosen, path=x['path']) for x in cands],
                              t0=time.time(), t_fault_in=None, t_fault_det=None, t_fault_rec=None,
                              samples=[], cm_events=0, last_cm='none', ticks0=self.ticks)
            self.lab_msg = f'Driving with {rms.PLANNER_NAME[chosen]}' + (' (chosen by selector)' if mode == 'selector' else '') + '.'
        return dict(ok=True, message=self.lab_msg)

    def go_home(self):
        with self.lock:
            if self.nav or self.trial:
                return dict(ok=False, message='Robot is driving. Press STOP first.')
            if self.pending:
                return dict(ok=False, message='Save or discard the last run first.')
            h = getattr(self, 'home', None)
        if not h:
            return dict(ok=False, message='No start position yet. Run a trial first.')
        with self.lock:
            self.planner = 'GridBased'
        self.sel_pub.publish(String(data='GridBased'))
        r = self.do_plan(h['x'], h['y'], h['yaw'])
        if not r.get('ok'):
            return r
        r = self.do_go()
        if r.get('ok'):
            with self.lock:
                self.lab_msg = 'Returning to the start (A*, not recorded).'
            return dict(ok=True, message=self.lab_msg)
        return r

    def mark_fault(self, action='inject'):
        with self.lock:
            t = self.trial
            if not t:
                return dict(ok=False, message='No active run to mark fault on.')
            dt = round(time.time() - t['t0'], 2)
            if action == 'clear':
                if t['t_fault_rec'] is None:
                    t['t_fault_rec'] = dt
                self.lab_msg = f'Marked fault recovered at t={dt:.2f} s.'
            else:
                if t['t_fault_in'] is None:
                    t['t_fault_in'] = dt
                self.lab_msg = f'Marked localization fault injected at t={dt:.2f} s.'
            return dict(ok=True, t_s=dt, message=self.lab_msg)

    def tick(self):
        super().tick()
        with self.lock:
            t = self.trial
            if not t:
                return
            p = self.pose()
            if p is None:
                return
            dt = round(time.time() - t['t0'], 2)
            cm = {0: 'none', 1: 'stop', 2: 'slowdown', 3: 'approach', 4: 'limit'}.get(self.cm_state[0], '?') if self.cm_state else 'none'
            if cm != 'none' and t['last_cm'] == 'none':
                t['cm_events'] += 1
            t['last_cm'] = cm
            fit_cur = round(self.fit, 3) if self.fit is not None else None
            cov_xy = round(math.hypot(self.cov[0], self.cov[1]), 3) if self.cov else None
            cov_yaw = round(self.cov[2], 2) if self.cov else None
            # Rule-based AMCL failure / recovery detector timestamps
            fault_bad = (fit_cur is not None and fit_cur < 0.60) or (cov_xy is not None and cov_xy > 0.35) or (cov_yaw is not None and cov_yaw > 25.0)
            if t['t_fault_in'] is not None or t.get('fault_type', 'none') != 'none':
                if t['t_fault_det'] is None and fault_bad:
                    t['t_fault_det'] = dt
                elif t['t_fault_det'] is not None and t['t_fault_rec'] is None and (fit_cur is not None and fit_cur >= 0.75) and (cov_xy is None or cov_xy < 0.25):
                    t['t_fault_rec'] = dt
            op = self.odom_pose
            ep = self.ekf_pose
            t['samples'].append([
                dt, round(p[0], 3), round(p[1], 3), round(p[2], 3),
                round(self.cmd[0], 3), round(self.cmd[1], 3), round(self.v, 3), round(self.w, 3),
                round(self.nearest_any, 3) if self.nearest_any else None,
                round(self.nearest_new, 3) if self.nearest_new else None, cm,
                self.fb['recoveries'] if self.fb else 0,
                fit_cur, cov_xy, cov_yaw,
                round(op[0], 3) if op else None, round(op[1], 3) if op else None, round(op[2], 3) if op else None,
                round(self.imu_yaw, 3) if self.imu_yaw is not None else None,
                round(self.imu_gz, 3) if self.imu_gz is not None else None,
                round(ep[0], 3) if ep else None, round(ep[1], 3) if ep else None, round(ep[2], 3) if ep else None,
            ])

    def _start_leg2(self, leg2):
        if not self.nav_ac.wait_for_server(timeout_sec=2.0):
            self.finish('Nav2 failed')
            return
        with self.lock:
            if not self.nav or self.nav.get('why'):
                return
            self.leg1_recoveries += (self.fb.get('recoveries') or 0) if self.fb else 0
            g2 = NavigateToPose.Goal(pose=self.ps(leg2['x'], leg2['y'], leg2['yaw']))
            planner = self.planner
        self.sel_pub.publish(String(data=planner))
        h2 = self.wait(self.nav_ac.send_goal_async(g2, feedback_callback=self.on_fb), 5.0)
        if h2 is None or not h2.accepted:
            self.finish('Nav2 failed')
            return
        with self.lock:
            if not self.nav or self.nav.get('why'):
                try:
                    h2.cancel_goal_async()
                except Exception:
                    pass
                return
            self.goal_h = h2
            self.goal = dict(x=leg2['x'], y=leg2['y'], yaw=leg2['yaw'])
            self.nav['goal'] = self.goal
            self.plan = leg2['path']
            self.fb = None
            self.lab_msg = 'Reached turnaround point; driving final U-turn leg…'
        h2.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        status = fut.result().status
        with self.lock:
            why = self.nav['why'] if self.nav else None
            leg2 = self.leg2 if (status == GoalStatus.STATUS_SUCCEEDED and why is None) else None
            if leg2 is not None:
                self.leg2 = None
        if leg2 is not None:
            threading.Thread(target=self._start_leg2, args=(leg2,), daemon=True).start()
            return
        super().on_result(fut)

    def do_stop(self, why='Stopped by user'):
        with self.lock:
            self.leg2 = None
        return super().do_stop(why)

    def finish(self, label):
        with self.lock:
            nav = self.nav
            if self.leg1_recoveries and self.fb is not None:
                self.fb['recoveries'] = int(self.fb.get('recoveries') or 0) + self.leg1_recoveries
            elif self.leg1_recoveries and self.fb is None:
                self.fb = dict(remaining=0.0, recoveries=self.leg1_recoveries, eta=0.0)
            self.leg2 = None
            self.leg1_recoveries = 0
        super().finish(label)
        with self.lock:
            t, self.trial = self.trial, None
            if not t or nav is None:
                return
            last = self.last or {}
            S = t['samples']
            stall, n5 = 0.0, 0
            i = 0
            moved = next((k for k, s in enumerate(S) if math.hypot(s[1] - S[0][1], s[2] - S[0][2]) > 0.03), None)
            if moved is not None:
                while i < len(S):
                    if i < moved:
                        i += 1
                        continue
                    j = i
                    while j + 1 < len(S) and math.hypot(S[j + 1][1] - S[i][1], S[j + 1][2] - S[i][2]) < 0.03 \
                            and abs(math.remainder(S[j + 1][3] - S[i][3], 2 * math.pi)) < math.radians(5):
                        j += 1
                    dur = S[j][0] - S[i][0]
                    stall = max(stall, dur)
                    if dur > 5:
                        n5 += 1
                    i = j + 1
            spin = sum(S[k + 1][0] - S[k][0] for k in range(len(S) - 1) if abs(S[k][7]) > 0.4 and abs(S[k][6]) < 0.03)
            driven = sum(math.hypot(S[k + 1][1] - S[k][1], S[k + 1][2] - S[k][2]) for k in range(len(S) - 1))
            lasers = [s[8] for s in S if s[8]]
            unm = [s[9] for s in S if s[9]]
            chosen = next((c for c in t['candidates'] if c['chosen']), {})
            cf = chosen.get('f') or {}
            res = 'success' if label == 'Reached goal' else 'fail'
            mt = t.get('motor_tune') or {}
            c0 = t.get('cov0')
            c_end = self.cov
            fit_end = round(self.fit, 3) if self.fit is not None else ''
            t_in = t.get('t_fault_in')
            t_det = t.get('t_fault_det')
            t_rec = t.get('t_fault_rec')
            det_s = round(t_det - t_in, 2) if (t_in is not None and t_det is not None and t_det >= t_in) else (t_det if t_det is not None else '')
            rec_s = round(t_rec - (t_det if t_det is not None else t_in), 2) if (t_rec is not None and (t_det is not None or t_in is not None)) else ''
            rt = t['route']
            row = dict(
                trial_id=t['id'], time=t['time'], batch=t.get('batch', ''), route=rt['name'],
                start_label=rt.get('start_label', ''), sx=rt.get('sx', ''), sy=rt.get('sy', ''), syaw=rt.get('syaw', ''),
                goal_label=rt.get('goal_label', ''), gx=rt.get('gx', ''), gy=rt.get('gy', ''), gyaw=rt.get('gyaw', ''),
                condition=t['condition'], gap_cm=t['gap_cm'], fault_type=t.get('fault_type', 'none'),
                mode=t['mode'], planner=rms.PLANNER_NAME.get(t['planner'], t['planner']), selector=t['selector'],
                battery_v=t['battery_v'], pwm_min=mt.get('pwm_min', ''), pwm_kick=mt.get('pwm_kick', ''), pwm_limit=mt.get('pwm_limit', ''),
                result=res, nav_result=label, seconds=last.get('seconds', ''), driven_m=round(driven, 2),
                plan_m=last.get('plan_m', ''), odom_m=last.get('odom_m', ''), amcl_err_cm=last.get('error_cm', ''),
                tape_err_cm='', tape_yaw_err_deg='',
                fit0=round(t['fit0'], 3) if t.get('fit0') is not None else '', fit_end=fit_end,
                cov0_xy=round(math.hypot(c0[0], c0[1]), 3) if c0 else '', cov_end_xy=round(math.hypot(c_end[0], c_end[1]), 3) if c_end else '',
                cov0_yaw_deg=round(c0[2], 2) if c0 else '', cov_end_yaw_deg=round(c_end[2], 2) if c_end else '',
                t_fault_injected_s=t_in if t_in is not None else '', detection_time_s=det_s, recovery_time_s=rec_s,
                recoveries=last.get('recoveries', ''), stall_s=round(stall, 1), stalls_over_5s=n5, spin_s=round(spin, 1),
                min_laser_m=round(min(lasers), 3) if lasers else '', min_unmapped_m=round(min(unm), 3) if unm else '',
                collision_events=t['cm_events'], chosen_risk=chosen.get('risk', ''),
                chosen_len_m=cf.get('length', ''), chosen_clear_m=cf.get('clearance', ''), chosen_highcost_m=cf.get('highcost_m', ''),
                chosen_highcost_frac=cf.get('highcost_frac', ''), chosen_turn_rad=cf.get('turn_rad', ''),
                chosen_sharp_rad=cf.get('sharpest_rad', ''), chosen_plan_ms=cf.get('plan_ms', ''),
                n_candidates=sum(1 for c in t['candidates'] if c['f']), cause='', manual_help='', notes='',
            )
            t.pop('t0', None)
            t['row'] = row
            t['executed_trail'] = list(self.trail)
            self.pending = t
            self.lab_msg = f"Run ended: {label}. Save it or discard it."

    def save_form(self, d):
        with self.lock:
            t = self.pending
            if not t:
                return dict(ok=False, message='Nothing to save.')
            row = t['row']
            for k in ('batch', 'tape_err_cm', 'tape_yaw_err_deg', 'notes', 'condition', 'gap_cm', 'fault_type', 'cause'):
                if k in d:
                    row[k] = str(d[k])[:300].replace('\n', ' ')
            if d.get('result') in ('success', 'fail'):
                row['result'] = d['result']
            t['row'] = row
            jsave(os.path.join(TRIAL_DIR, t['id'] + '.json'), t)
            self.rows.append(row)
            self.write_rows()
            self.pending = None
            self.lab_msg = f"Saved. {len(self.rows)} trials in the data file."
        return dict(ok=True, message=self.lab_msg)

    def discard(self):
        with self.lock:
            self.pending = None
            self.lab_msg = 'Run discarded, nothing saved.'
        return dict(ok=True, message=self.lab_msg)

    def summary(self):
        groups = {}
        for r in self.rows:
            if r.get('result') == 'void':
                continue
            k = ('', r['condition'], r['mode'] if r['mode'] == 'selector' else r['planner'])
            groups.setdefault(k, []).append(r)

        def med(v):
            nums = []
            for x in v:
                try:
                    if x not in ('', None):
                        nums.append(float(x))
                except (TypeError, ValueError):
                    pass
            nums.sort()
            return round(nums[len(nums) // 2] if len(nums) % 2 else (nums[len(nums) // 2 - 1] + nums[len(nums) // 2]) / 2, 2) if nums else None
        out = []
        for (route, cond, mode), rs in sorted(groups.items()):
            n = len(rs)
            s = sum(1 for r in rs if r['result'] == 'success')
            out.append(dict(route=route, condition=cond, mode=mode, n=n, success=s, rate=round(s / n, 2),
                            time=med([r['seconds'] for r in rs if r['result'] == 'success']), stall=med([r['stall_s'] for r in rs]),
                            tape=med([r['tape_err_cm'] for r in rs]), spin=med([r['spin_s'] for r in rs]), rec=med([r['recoveries'] for r in rs])))
        return out

    def batch_stats(self):
        counts = {}
        order = []
        for r in self.rows:
            if r.get('result') == 'void':
                continue
            b = (r.get('batch') or '').strip() or '(untagged)'
            if b not in counts:
                counts[b] = dict(name=b, n=0, success=0)
                order.append(b)
            counts[b]['n'] += 1
            if r.get('result') == 'success':
                counts[b]['success'] += 1
        return [counts[b] for b in order]

    def export_zip(self, folder_raw='', batch='', scope='batch'):
        folder = sanitize_folder_name(folder_raw or batch or 'robot_trials')
        with self.lock:
            rows = list(self.rows)
        if scope == 'batch' and batch and batch != '__all__':
            target = '' if batch == '(untagged)' else batch.strip()
            selected = [r for r in rows if ((r.get('batch') or '').strip() == target)]
        else:
            selected = [r for r in rows if r.get('result') != 'void']

        buf = io.BytesIO()
        with zipfile.ZipFile(buf, 'w', zipfile.ZIP_DEFLATED) as zf:
            # 1. {folder}/{folder}_trial.csv
            csv_io = io.StringIO()
            fields = ['run_no'] + CSV_FIELDS
            w = csv.DictWriter(csv_io, fieldnames=fields)
            w.writeheader()
            for idx, r in enumerate(selected, 1):
                item = {k: r.get(k, '') for k in CSV_FIELDS}
                item['run_no'] = idx
                w.writerow(item)
            zf.writestr(f'{folder}/{folder}_trial.csv', csv_io.getvalue())

            # 2. {folder}/{folder}_summary.csv
            sum_io = io.StringIO()
            sum_fields = ['planner', 'condition', 'n', 'success', 'success_rate', 'median_s', 'mean_s',
                          'median_driven_m', 'median_amcl_err_cm', 'median_tape_err_cm', 'median_stall_s', 'median_min_laser_m']
            sw = csv.DictWriter(sum_io, fieldnames=sum_fields)
            sw.writeheader()
            groups = {}
            for r in selected:
                k = (r.get('mode') if r.get('mode') == 'selector' else r.get('planner', ''), r.get('condition', 'none'))
                groups.setdefault(k, []).append(r)

            def nums(vals):
                out = []
                for x in vals:
                    try:
                        if x not in ('', None):
                            out.append(float(x))
                    except ValueError:
                        pass
                return sorted(out)

            def med(vals):
                v = nums(vals)
                return round(v[len(v) // 2] if len(v) % 2 else (v[len(v) // 2 - 1] + v[len(v) // 2]) / 2, 3) if v else ''

            def avg(vals):
                v = nums(vals)
                return round(sum(v) / len(v), 3) if v else ''

            for (pl, cond), rs in sorted(groups.items()):
                n = len(rs)
                succ = sum(1 for x in rs if x.get('result') == 'success')
                ok_times = [x.get('seconds') for x in rs if x.get('result') == 'success']
                sw.writerow(dict(
                    planner=pl, condition=cond, n=n, success=succ,
                    success_rate=round(succ / n, 4) if n else 0,
                    median_s=med(ok_times), mean_s=avg(ok_times),
                    median_driven_m=med([x.get('driven_m') for x in rs]),
                    median_amcl_err_cm=med([x.get('amcl_err_cm') for x in rs]),
                    median_tape_err_cm=med([x.get('tape_err_cm') for x in rs]),
                    median_stall_s=med([x.get('stall_s') for x in rs]),
                    median_min_laser_m=med([x.get('min_laser_m') for x in rs]),
                ))
            zf.writestr(f'{folder}/{folder}_summary.csv', sum_io.getvalue())

            # 3. {folder}/{folder}_candidates.csv (all 6 planners' risk features per trial for ML/regression)
            cand_io = io.StringIO()
            cand_fields = ['run_no', 'trial_id', 'batch', 'start_label', 'goal_label', 'condition',
                           'active_mode', 'active_planner', 'trial_result', 'candidate_planner', 'chosen',
                           'plan_ok', 'length_m', 'clearance_m', 'clear_map_m', 'clear_live_m',
                           'highcost_m', 'highcost_frac', 'max_cost', 'mean_cost',
                           'turn_rad', 'sharpest_rad', 'initial_turn_rad', 'plan_ms', 'risk']
            cw = csv.DictWriter(cand_io, fieldnames=cand_fields)
            cw.writeheader()

            # 4. {folder}/{folder}_trace.csv (10 Hz telemetry for ATE / RPE / trajectory figures)
            tr_io = io.StringIO()
            tr_fields = ['run_no', 'trial_id', 't_s', 'map_x', 'map_y', 'map_yaw', 'cmd_v', 'cmd_w',
                         'v', 'w', 'near_laser_m', 'near_new_m', 'cm_state', 'recoveries',
                         'fit', 'cov_xy', 'cov_yaw_deg', 'odom_x', 'odom_y', 'odom_yaw',
                         'imu_yaw', 'imu_gz', 'ekf_x', 'ekf_y', 'ekf_yaw']
            tw = csv.DictWriter(tr_io, fieldnames=tr_fields)
            tw.writeheader()

            for idx, r in enumerate(selected, 1):
                tid = (r.get('trial_id') or '').strip()
                if not tid:
                    continue
                jpath = os.path.join(TRIAL_DIR, tid + '.json')
                if not os.path.isfile(jpath):
                    continue
                zf.write(jpath, f'{folder}/runs/{tid}.json')
                tj = jload(jpath, {})
                for c in tj.get('candidates', []):
                    cf = c.get('f') or {}
                    cw.writerow(dict(
                        run_no=idx, trial_id=tid, batch=r.get('batch', ''),
                        start_label=r.get('start_label', ''), goal_label=r.get('goal_label', ''),
                        condition=r.get('condition', ''), active_mode=r.get('mode', ''),
                        active_planner=r.get('planner', ''), trial_result=r.get('result', ''),
                        candidate_planner=c.get('name', c.get('id', '')), chosen=bool(c.get('chosen')),
                        plan_ok=bool(c.get('f')), length_m=cf.get('length', ''), clearance_m=cf.get('clearance', ''),
                        clear_map_m=cf.get('clear_map', ''), clear_live_m=cf.get('clear_live', ''),
                        highcost_m=cf.get('highcost_m', ''), highcost_frac=cf.get('highcost_frac', ''),
                        max_cost=cf.get('max_cost', ''), mean_cost=cf.get('mean_cost', ''),
                        turn_rad=cf.get('turn_rad', ''), sharpest_rad=cf.get('sharpest_rad', ''),
                        initial_turn_rad=cf.get('initial_turn_rad', ''), plan_ms=cf.get('plan_ms', ''),
                        risk=c.get('risk', ''),
                    ))
                for s in tj.get('samples', []):
                    def sg(pos):
                        return s[pos] if pos < len(s) and s[pos] is not None else ''
                    tw.writerow(dict(
                        run_no=idx, trial_id=tid, t_s=sg(0), map_x=sg(1), map_y=sg(2), map_yaw=sg(3),
                        cmd_v=sg(4), cmd_w=sg(5), v=sg(6), w=sg(7), near_laser_m=sg(8), near_new_m=sg(9),
                        cm_state=sg(10), recoveries=sg(11), fit=sg(12), cov_xy=sg(13), cov_yaw_deg=sg(14),
                        odom_x=sg(15), odom_y=sg(16), odom_yaw=sg(17), imu_yaw=sg(18), imu_gz=sg(19),
                        ekf_x=sg(20), ekf_y=sg(21), ekf_yaw=sg(22),
                    ))

            zf.writestr(f'{folder}/{folder}_candidates.csv', cand_io.getvalue())
            zf.writestr(f'{folder}/{folder}_trace.csv', tr_io.getvalue())

        return folder, buf.getvalue()

    def archive_rows(self, folder_raw='', batch='', scope='all'):
        with self.lock:
            rows = list(self.rows)
            if scope == 'batch' and batch and batch != '__all__':
                target = '' if batch == '(untagged)' else batch.strip()
                to_arch = [r for r in rows if ((r.get('batch') or '').strip() == target)]
                keep = [r for r in rows if ((r.get('batch') or '').strip() != target)]
            else:
                to_arch = rows
                keep = []
            if not to_arch:
                return dict(ok=False, message='No matching trials to archive.')
            ensure_dirs()
            folder = sanitize_folder_name(folder_raw or batch or 'archived_trials')
            ts = time.strftime('%Y%m%d_%H%M%S')
            arch_path = os.path.join(ARCHIVE_DIR, f'{folder}_{ts}_trial.csv')
            with open(arch_path, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
                w.writeheader()
                for r in to_arch:
                    w.writerow({k: r.get(k, '') for k in CSV_FIELDS})
            self.rows = keep
            self.write_rows()
            self.lab_msg = f'Archived {len(to_arch)} run(s) to {os.path.basename(arch_path)}. Active table: {len(keep)}.'
            return dict(ok=True, message=self.lab_msg, archived=len(to_arch), remaining=len(keep))

    def do_motor_tune(self, d):
        def _clamp(v, lo, hi):
            return max(lo, min(hi, v))
        with self.lock:
            bv = float(d.get('battery_volts', self.motor_tune['battery_volts']))
            bv = _clamp(bv, 5.0, 20.0)
            pmin = int(_clamp(float(d.get('pwm_min', self.motor_tune['pwm_min'])), 10, 255))
            pkick = int(_clamp(float(d.get('pwm_kick', self.motor_tune['pwm_kick'])), 10, 255))
            plim = int(_clamp(float(d.get('pwm_limit', self.motor_tune['pwm_limit'])), 20, 255))
            if plim < pmin:
                plim = pmin
            if pkick > plim:
                pkick = plim
            self.motor_tune = dict(battery_volts=round(bv, 1), pwm_min=pmin, pwm_kick=pkick, pwm_limit=plim)
            msg = f'Motor PWM updated: min={pmin}, kick={pkick}, limit={plim} (V={bv:.1f})'
            self.lab_msg = msg
        m = Float64MultiArray()
        m.data = [float(bv), float(pmin), float(pkick), float(plim)]
        self.tuning_pub.publish(m)
        return dict(ok=True, message=msg, motor_tune=self.motor_tune)

    def start_imu_cal(self, seconds=15.0):
        sec = max(3.0, min(60.0, float(seconds)))
        with self.lock:
            if self.nav or self.trial:
                return dict(ok=False, message='Robot is moving. Press STOP before calibrating IMU.')
            if self.imu_cal.get('active'):
                return dict(ok=False, message=f"IMU calibration already running ({self.imu_cal.get('remaining_s', 0)}s left).")
        self.do_stop('Calibrating IMU (15s)')
        with self.lock:
            self.imu_cal = dict(active=True, remaining_s=round(sec, 1), progress=0,
                                message=f'Calibrating IMU ({sec:.0f}s)... keep robot completely still.',
                                offsets=self.imu_cal.get('offsets'))
            self.lab_msg = self.imu_cal['message']
        m = Float64MultiArray()
        m.data = [float(sec)]
        self.imu_cal_pub.publish(m)
        return dict(ok=True, message=self.lab_msg, imu_cal=self.imu_cal)

    def lab_state(self):
        with self.lock:
            t, p = self.trial, self.pending
            pr = None
            if p:
                r = p['row']
                pr = {k: r[k] for k in ('planner', 'mode', 'nav_result', 'result', 'seconds', 'driven_m', 'amcl_err_cm', 'stall_s', 'recoveries', 'min_laser_m')}
            return dict(trial=dict(planner=rms.PLANNER_NAME.get(t['planner']), mode=t['mode']) if t else None, pending=pr,
                        rows=[{k: r.get(k, '') for k in ('trial_id', 'time', 'batch', 'route', 'mode', 'planner', 'result', 'seconds', 'tape_err_cm', 'stall_s')} for r in self.rows[-15:][::-1]],
                        n_rows=len(self.rows), batches=self.batch_stats(), summary=self.summary(), msg=self.lab_msg, home=getattr(self, 'home', None),
                        motor_tune=self.motor_tune, imu_cal=self.imu_cal)


INJECT = b"""<div id="locbar" style="position:fixed;right:12px;bottom:12px;z-index:99;background:#16302d;color:#fff;padding:8px 10px;border-radius:10px;font:13px system-ui;display:flex;gap:8px;align-items:center;box-shadow:0 2px 10px #0004">
<span id="locfit">fit -</span><button onclick="locgo('/localize')">Auto-localize</button><button onclick="locgo('/localize/wide')">Search whole map</button><button onclick="locgo('/clearcost')">Clear red</button><a href="/lab" style="color:#bfe3dd">Lab</a></div>
<script>async function locgo(p){const r=await (await fetch(p,{method:'POST',body:'{}'})).json();alert(r.message)}
setInterval(async()=>{try{const d=(await (await fetch('/state.json')).json()).details;const f=d.fit;const e=document.getElementById('locfit');e.textContent='laser fit '+(f==null?'-':Math.round(f*100)+'%');e.style.color=f==null||f<0.6?'#ff9c8a':'#9be3a8'}catch(e){}},1500)</script>"""


class LabH(rms.H):
    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        qs = parse_qs(parsed.query)
        if path == '/' or path.startswith('/index'):
            b = rms.PAGE.replace(b'</body>', INJECT + b'</body>')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif path in ('/lab', '/lab/'):
            b = open(LAB_PAGE, 'rb').read()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif path == '/lab/state.json':
            self.send_json(rms.app.lab_state())
        elif path == '/lab/trials.csv':
            b = open(TRIALS_CSV, 'rb').read() if os.path.exists(TRIALS_CSV) else b''
            self.send_response(200)
            self.send_header('Content-Type', 'text/csv')
            self.send_header('Content-Disposition', 'attachment; filename="trials.csv"')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif path == '/lab/export.zip':
            folder_raw = qs.get('folder', [''])[0]
            batch = qs.get('batch', [''])[0]
            scope = qs.get('scope', ['batch'])[0]
            folder, data = rms.app.export_zip(folder_raw=folder_raw, batch=batch, scope=scope)
            self.send_response(200)
            self.send_header('Content-Type', 'application/zip')
            self.send_header('Content-Disposition', f'attachment; filename="{folder}.zip"')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif path == '/lab/all.json':
            out = [jload(os.path.join(TRIAL_DIR, f), None) for f in sorted(os.listdir(TRIAL_DIR)) if f.endswith('.json')]
            b = json.dumps(dict(selector=SELECTOR_VERSION, routes=rms.app.routes, trials=out)).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Disposition', 'attachment; filename="paper_trials_all.json"')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif path.startswith('/lab/trial/'):
            tid = os.path.basename(path)
            t = jload(os.path.join(TRIAL_DIR, tid + '.json'), None)
            self.send_json(t) if t else self.send_error(404)
        else:
            super().do_GET()

    def do_POST(self):
        if self.path in ('/localize', '/localize/wide', '/clearcost'):
            self.rfile.read(int(self.headers.get('Content-Length', '0') or 0))
            a = rms.app
            r = a.clear_costmaps() if self.path == '/clearcost' else a.auto_localize(wide=self.path.endswith('wide'))
            return self.send_json(r)
        if not self.path.startswith('/lab/'):
            return super().do_POST()
        n = int(self.headers.get('Content-Length', '0') or 0)
        a = rms.app
        try:
            d = json.loads(self.rfile.read(n) or b'{}')
            p = self.path
            if p == '/lab/score':
                vx = None if d.get('vx') in (None, '') else float(d['vx'])
                vy = None if d.get('vy') in (None, '') else float(d['vy'])
                r = a.score_goal(float(d['x']), float(d['y']), None if d.get('yaw') is None else float(d['yaw']), vx=vx, vy=vy)
            elif p == '/lab/route':
                r = a.save_route(d)
            elif p == '/lab/route/delete':
                r = a.delete_route(str(d['name']))
            elif p == '/lab/queue':
                r = a.make_queue(d)
            elif p == '/lab/queue/skip':
                r = a.skip_queue(d.get('step', 1))
            elif p == '/lab/weights':
                r = a.set_weights(d)
            elif p == '/lab/start':
                r = a.start_trial(d)
            elif p == '/lab/save':
                r = a.save_form(d)
            elif p == '/lab/discard':
                r = a.discard()
            elif p == '/lab/archive':
                r = a.archive_rows(folder_raw=d.get('folder', ''), batch=d.get('batch', ''), scope=d.get('scope', 'all'))
            elif p == '/lab/motor_tune' or p == '/motor/tune':
                r = a.do_motor_tune(d)
            elif p == '/lab/calibrate_imu':
                r = a.start_imu_cal(seconds=float(d.get('seconds', 15.0)))
            elif p == '/lab/fault_mark':
                r = a.mark_fault(action=str(d.get('action', 'inject')))
            elif p == '/lab/return':
                r = a.go_home()
            elif p == '/lab/stop':
                r = a.do_stop('Stopped by user')
            else:
                return self.send_error(404)
            self.send_json(r)
        except (KeyError, ValueError, TypeError) as e:
            self.send_json(dict(ok=False, message=f'Bad request: {e}'), 400)


def main():
    rclpy.init()
    rms.app = Lab()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(rms.app)
    threading.Thread(target=ex.spin, daemon=True).start()
    srv = ThreadingHTTPServer(('0.0.0.0', rms.PORT), LabH)
    print(f'Robot page and Paper Lab on port {rms.PORT}', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        rms.app.do_stop('Server stopped')
        time.sleep(0.6)
        ex.shutdown()


if __name__ == '__main__':
    main()
