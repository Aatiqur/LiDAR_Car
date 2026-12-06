#!/usr/bin/env python3
"""Paper Lab: IEEE RA-L / IROS data-collection & planner-selection server.

Runs the normal teleop/map page at `/` and the experiment console at `/lab` on port 8080.
Records at 6 canonical moments (A-G) into ~/paper_data/:
  A: sessions.csv + session_checks.csv (gated before trials)
  B: pre-trial snapshot (order_idx, queue_seed, battery_v_before, start pose/cov/fit, Pi health, Hz)
  C: planning time t=0 (candidates.csv + plan_costmap.npz + paths/<id>.json)
  D: 10 Hz timeseries/<id>.csv (poses, cmd/meas vel, ticks, pwm, sector lasers, unmapped, costmap, cov, fb, cm, hz, load)
  E: events.csv + optional event local costmap npz (replan, planner_fail, no_progress, mppi_fail, recovery, cm, stall, spin, loc_lost/rec, moving_obs, stop/manual/timeout)
  F: trials.csv (summary + operator tape error, failure cause, manual_help, battery_v_after, void support) + discarded.csv
  G: session audit summary & zip/tar export with SHA-256 manifest
"""
import csv
import datetime
import hashlib
import io
import json
import math
import os
import random
import re
import threading
import time
import zipfile
from collections import deque
from http.server import ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import Log as RosLog
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, Int64MultiArray, String

import paper_recorder as pr
import robot_map_server as rms

DATA = os.path.expanduser('~/paper_data')
TRIAL_DIR = os.path.join(DATA, 'trials')
ARCHIVE_DIR = os.path.join(DATA, 'archives')
TIMESERIES_DIR = os.path.join(DATA, 'timeseries')
PATHS_DIR = os.path.join(DATA, 'paths')
COSTMAPS_DIR = os.path.join(DATA, 'costmaps')
PHOTOS_DIR = os.path.join(DATA, 'photos')

SESSIONS_CSV = os.path.join(DATA, 'sessions.csv')
CHECKS_CSV = os.path.join(DATA, 'session_checks.csv')
TRIALS_CSV = os.path.join(DATA, 'trials.csv')
CANDIDATES_CSV = os.path.join(DATA, 'candidates.csv')
EVENTS_CSV = os.path.join(DATA, 'events.csv')
DISCARDED_CSV = os.path.join(DATA, 'discarded.csv')

ROUTES_JSON = os.path.join(DATA, 'routes.json')
QUEUE_JSON = os.path.join(DATA, 'queue.json')
WEIGHTS_JSON = os.path.join(DATA, 'selector_weights.json')
IMU_OFFSETS_JSON = os.path.join(DATA, 'imu_offsets.json')
TUNE_FREEZE_JSON = os.path.join(DATA, 'tune_freeze.json')
SESSION_JSON = os.path.join(DATA, 'active_session.json')
LAYOUTS_JSON = os.path.join(DATA, 'obstacle_layouts.json')

NAV2_YAML = os.path.expanduser('~/ros2_ws/config/nav2_params_multi.yaml')
BT_XML = os.path.expanduser('~/ros2_ws/config/bt_gap_replan.xml')
BRIDGE_PY = os.path.expanduser('~/ros2_ws/src/esp32_ros_bridge/esp32_ros_bridge/bridge_node.py')
LAB_PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'paper_lab.html')

SELECTOR_VERSION = 'risk-v0'
CLEARANCE_CAP_M = pr.CLEARANCE_CAP_M
DEFAULT_W = dict(clear_ref=0.50, w_clear=3.0, w_highcost=2.0, w_turn=1.0, w_len=1.0, w_time=0.0, rrt_samples=1)
CONDITIONS = ['none', 'static_unmapped', 'moving_obstacle', 'gap']
FAULT_TYPES = ['none', 'symmetry', 'lidar_occlusion', 'kidnapped_robot']
CAUSES = ['', 'none', 'F1_planner_path', 'F2_controller', 'F3_localization', 'F4_motor_battery',
          'F5_unmapped_obstacle', 'F6_moving_obstacle', 'operator', 'other',
          'planner_path', 'controller', 'localization', 'motor_battery', 'unmapped_obstacle', 'moving_obstacle']  # last six: old names, kept so old rows still load

LANDMARK_S = [('S1', 0.09, 0.01), ('S2', 1.39, 0.29), ('S3', 5.09, 0.05)]
LANDMARK_G = [('G1', 5.39, 0.86), ('G2', 4.86, -0.9), ('G3', 2.8, 0.82),
              ('G4', -0.22, -0.61), ('G5', 3.03, -0.01), ('W1', 0.09, 1.18)]
LANDMARK_ALL = LANDMARK_S + LANDMARK_G

# Fixed routes (R1-R8) + held-out selector test routes (H1-H2)
BUILTIN_ROUTES = {
    'R1': dict(id='R1', tag='open', start_label='G2', sx=4.86, sy=-0.9, goal_label='G1', gx=5.39, gy=0.86, condition='none', gap_cm='', heldout=False),
    'R2': dict(id='R2', tag='dual_gap', start_label='G3', sx=2.8, sy=0.82, goal_label='G1', gx=5.39, gy=0.86, condition='gap', gap_cm='40', heldout=False),
    'R3': dict(id='R3', tag='corner', start_label='S3', sx=5.09, sy=0.05, goal_label='G3', gx=2.8, gy=0.82, condition='none', gap_cm='', heldout=False),
    'R4': dict(id='R4', tag='uturn', start_label='G1', sx=5.39, sy=0.86, via_label='G5', vx=3.03, vy=-0.01, goal_label='G2', gx=4.86, gy=-0.9, condition='none', gap_cm='', heldout=False),
    'R5': dict(id='R5', tag='clutter', start_label='S1', sx=0.09, sy=0.01, goal_label='G1', gx=5.39, gy=0.86, condition='static_unmapped', gap_cm='', heldout=False),
    'R6': dict(id='R6', tag='wall', start_label='G4', sx=-0.22, sy=-0.61, goal_label='W1', gx=0.09, gy=1.18, condition='none', gap_cm='', heldout=False),
    'R7': dict(id='R7', tag='door', start_label='S2', sx=1.39, sy=0.29, goal_label='G2', gx=4.86, gy=-0.9, condition='gap', gap_cm='35', heldout=False),
    'R8': dict(id='R8', tag='diagonal', start_label='G4', sx=-0.22, sy=-0.61, goal_label='G3', gx=2.8, gy=0.82, condition='none', gap_cm='', heldout=False),
    'H1': dict(id='H1', tag='heldout_cross', start_label='S1', sx=0.09, sy=0.01, goal_label='G3', gx=2.8, gy=0.82, condition='none', gap_cm='', heldout=True),
    'H2': dict(id='H2', tag='heldout_long', start_label='S2', sx=1.39, sy=0.29, goal_label='W1', gx=0.09, gy=1.18, condition='gap', gap_cm='40', heldout=True),
}

REQUIRED_CHECKS = ('gyro_30s', 'odom_1m', 'spin_360', 'localization')


def match_landmark(x, y, marks, tol=0.38):
    best_name, best_d = '', tol
    for name, mx, my in marks:
        d = math.hypot(x - mx, y - my)
        if d <= best_d:
            best_d, best_name = d, name
    return best_name


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def sanitize_folder_name(raw, default='experiment_runs'):
    s = str(raw or '').strip().replace('*', '_star')
    s = re.sub(r'\s+', '_', s)
    s = re.sub(r'[^A-Za-z0-9._-]+', '_', s)
    s = re.sub(r'_+', '_', s).strip('._-')
    return (s[:80] if s else default)


def ensure_dirs():
    for d in (DATA, TRIAL_DIR, ARCHIVE_DIR, TIMESERIES_DIR, PATHS_DIR, COSTMAPS_DIR, PHOTOS_DIR):
        os.makedirs(d, exist_ok=True)


def jload(path, default):
    try:
        with open(path, 'r') as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def jsave(path, obj):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(obj, f)
    os.replace(tmp, path)


def read_pi_temp():
    for p in ('/sys/class/thermal/thermal_zone0/temp',):
        try:
            with open(p, 'r') as f:
                return round(float(f.read().strip()) / 1000.0, 1)
        except OSError:
            pass
    return ''


def read_hz(dq, window_s=4.0):
    now = time.time()
    pts = [t for t in dq if now - t <= window_s]
    if len(pts) < 2:
        return ''
    dt = pts[-1] - pts[0]
    return round((len(pts) - 1) / dt, 2) if dt > 0.05 else ''


def read_map_pgm_sha256(map_yaml_path):
    try:
        img = ''
        with open(map_yaml_path, 'r') as f:
            for line in f:
                if line.strip().startswith('image:'):
                    img = line.split(':', 1)[1].strip().strip('"\'')
                    break
        if not img:
            return ''
        img_path = img if os.path.isabs(img) else os.path.join(os.path.dirname(os.path.abspath(map_yaml_path)), img)
        return pr.file_sha256(img_path)
    except Exception:
        return ''


def wall_iso():
    return datetime.datetime.now(datetime.timezone.utc).astimezone().isoformat(timespec='milliseconds')


class Lab(rms.App):
    def __init__(self):
        # Pre-initialize attributes referenced inside callbacks before super().__init__() starts ROS timers.
        self._lab_ready = False
        self.trial = None
        self.pending = None
        self.settling = False
        self.laser_sectors = (None, None, None, None)
        self.pwm_lr = (None, None)
        self.ctrl_times = deque(maxlen=60)
        self._spin_check = None
        self._odom_check = None
        self._gyro_check = dict(active=False)

        super().__init__()
        ensure_dirs()
        self.routes = jload(ROUTES_JSON, [])
        self.layouts = jload(LAYOUTS_JSON, {})
        self.queue = jload(QUEUE_JSON, dict(items=[], pos=0, seed=None))
        self.weights = dict(DEFAULT_W, **jload(WEIGHTS_JSON, {}))
        self.session = jload(SESSION_JSON, None)
        self.cands = []
        self.cand_ctx = None
        self.rows = self.read_rows()
        self.checks = self._read_csv_all(CHECKS_CSV)
        self.lab_msg = 'Ready.'
        self.clr_grid = pr.build_clearance_grid(self.map, CLEARANCE_CAP_M)
        self.dt_map = self.clr_grid
        self.fit = None
        self.fit_t = 0.0

        self.clear_cli = [self.create_client(ClearEntireCostmap, f'/{n}_costmap/clear_entirely_{n}_costmap')
                          for n in ('global', 'local')]
        self.tuning_pub = self.create_publisher(Float64MultiArray, '/motor_tuning', 10)
        self.imu_cal_pub = self.create_publisher(Float64MultiArray, '/imu/calibrate', 10)

        freeze_cfg = jload(TUNE_FREEZE_JSON, {})
        self.tune_frozen = bool(freeze_cfg.get('tune_frozen', False))
        self.motor_tune = dict(battery_volts=14.0, pwm_min=42, pwm_kick=67, pwm_limit=72)
        if freeze_cfg.get('motor_tune'):
            self.motor_tune.update(freeze_cfg['motor_tune'])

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
        self.create_subscription(Int64MultiArray, '/motor_pwm', self._on_motor_pwm, 20, callback_group=lg)
        self.create_subscription(Path, '/plan', self._on_plan_msg, 10, callback_group=lg)
        self.create_subscription(RosLog, '/rosout', self._on_rosout, 50, callback_group=lg)
        # /cmd_vel timing for ctrl_hz telemetry (base class also updates self.cmd)
        from geometry_msgs.msg import Twist
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_rate, 20, callback_group=lg)

        self.create_timer(1.0, self.update_fit)
        self._lab_ready = True

    def ros_now_s(self):
        try:
            return round(self.get_clock().now().nanoseconds * 1e-9, 6)
        except Exception:
            return round(time.time(), 6)

    # ---------------- ROS subscriptions (read-only instrumentation) ----------------
    def on_scan(self, m):
        # Delegate standard scan tracking & unmapped points to rms.App, plus 4-sector minima.
        super().on_scan(m)
        if not getattr(self, '_lab_ready', False):
            return
        front = left = right = rear = None
        for i in range(0, len(m.ranges), 2):
            r = m.ranges[i]
            if not math.isfinite(r) or r < 0.12 or r > 8.0:
                continue
            al = m.angle_min + i * m.angle_increment
            # Laser mounted yaw=180 deg in base_link -> robot_angle = remainder(al + pi, 2*pi)
            ang = math.remainder(al + math.pi, 2.0 * math.pi)
            if abs(ang) < math.pi * 0.25:
                front = r if front is None else min(front, r)
            elif math.pi * 0.25 <= ang < math.pi * 0.75:
                left = r if left is None else min(left, r)
            elif -math.pi * 0.75 < ang <= -math.pi * 0.25:
                right = r if right is None else min(right, r)
            else:
                rear = r if rear is None else min(rear, r)
        with self.lock:
            self.laser_sectors = (front, left, right, rear)

    def _on_cmd_rate(self, _m):
        self.ctrl_times.append(time.time())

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
            sc = self._spin_check
            if sc and sc.get('active'):
                if sc.get('prev_imu') is not None:
                    sc['acc_imu'] += math.remainder(y - sc['prev_imu'], 2.0 * math.pi)
                sc['prev_imu'] = y
                p = self.pose()
                if p is not None:
                    if sc.get('prev_amcl') is not None:
                        sc['acc_amcl'] += math.remainder(p[2] - sc['prev_amcl'], 2.0 * math.pi)
                    sc['prev_amcl'] = p[2]

    def _on_motor_pwm(self, m):
        if len(m.data) >= 2:
            with self.lock:
                self.pwm_lr = (int(m.data[0]), int(m.data[1]))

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

    def _on_plan_msg(self, m):
        if not getattr(self, '_lab_ready', False):
            return
        pts = [(round(ps.pose.position.x, 4), round(ps.pose.position.y, 4)) for ps in m.poses]
        if len(pts) < 2:
            return
        with self.lock:
            t = self.trial
            if not t:
                return
            t['plan_msg_count'] += 1
            # First /plan message within 1.5s matches initial ComputePath; subsequent updates count as replans.
            if t['last_live_plan'] is None and (time.time() - t['t0']) < 1.5:
                t['last_live_plan'] = pts
                return
            if t['last_live_plan'] is not None:
                d_mean, d_max = pr.path_deviation(t['last_live_plan'], pts)
                if d_max is not None and d_max < 0.02 and abs(pr.path_length(pts) - pr.path_length(t['last_live_plan'])) < 0.02:
                    return
            else:
                d_mean, d_max = pr.path_deviation(t['initial_plan'], pts)
            t['replan_count'] += 1
            t['last_live_plan'] = pts
            d0_mean, d0_max = pr.path_deviation(t['initial_plan'], pts)
            if d0_mean is not None:
                t['dev_means'].append(d0_mean)
            if d0_max is not None:
                t['dev_max'] = max(t['dev_max'], d0_max)
            self._log_event_locked(
                'replan',
                value_1=round(pr.path_length(pts), 4),
                value_2=d_max if d_max is not None else '',
                details=f"planner={t['planner']} dev_from_init_max_m={d0_max}",
            )

    def _on_rosout(self, m):
        if not getattr(self, '_lab_ready', False):
            return
        name = (m.name or '').lower()
        txt = (m.msg or '').strip()
        if not txt or ('nav' not in name and 'planner' not in name and 'controller' not in name
                       and 'behavior' not in name and 'collision' not in name and 'bt_navigator' not in name):
            return
        low = txt.lower()
        with self.lock:
            t = self.trial
            if not t:
                return
            ev_type = None
            if 'failed to make progress' in low:
                ev_type = 'controller_no_progress'
            elif ('optimizer' in low or 'mppi' in low) and ('fail' in low or 'error' in low or 'abort' in low):
                ev_type = 'mppi_fail'
            elif 'invalid' in low and 'path' in low:
                ev_type = 'path_invalid'
            elif 'computepathtopose' in low and ('fail' in low or 'unable' in low or 'no valid path' in low or 'abort' in low):
                ev_type = 'planner_fail'
            elif 'no valid path' in low or ('planner' in name and ('fail' in low or 'abort' in low)):
                ev_type = 'planner_fail'
            elif 'behavior' in name or 'recovery' in low:
                for b in ('spin', 'backup', 'wait', 'clear'):
                    if b in low:
                        ev_type = 'recovery_log'
                        break
            if ev_type:
                npz = self._maybe_save_event_costmap_locked(t, ev_type) if ev_type in ('controller_no_progress', 'mppi_fail', 'path_invalid', 'planner_fail') else ''
                self._log_event_locked(ev_type, details=txt[:220], costmap_npz=npz)

    # ---------------- storage ----------------
    @staticmethod
    def _read_csv_all(path):
        try:
            with open(path, 'r', newline='') as f:
                return list(csv.DictReader(f))
        except OSError:
            return []

    def read_rows(self):
        return self._read_csv_all(TRIALS_CSV)

    def write_rows(self):
        pr.rewrite_csv_rows(TRIALS_CSV, pr.TRIAL_FIELDS, self.rows)

    def _session_checks_map(self, sid=None):
        sid = sid or (self.session or {}).get('session_id')
        latest = {}
        if not sid:
            return latest
        for r in self.checks:
            if r.get('session_id') == sid:
                latest[r.get('check_type')] = r
        return latest

    def _missing_or_failed_checks(self):
        if not self.session or not self.session.get('session_id'):
            return list(REQUIRED_CHECKS), 'No active session. Fill Session Setup and click Start Session first.'
        latest = self._session_checks_map(self.session['session_id'])
        bad = []
        for ck in REQUIRED_CHECKS:
            rec = latest.get(ck)
            if not rec or str(rec.get('passed')).lower() not in ('true', '1', 'yes'):
                bad.append(ck)
        if bad:
            return bad, f"Required session checks not passed yet: {', '.join(bad)}"
        return [], ''

    # ---------------- Moment A: Session & Checks ----------------
    def start_session(self, d):
        operator = str(d.get('operator') or '').strip()
        room_arena = str(d.get('room_arena') or '').strip()
        floor_type = str(d.get('floor_type') or '').strip()
        lighting = str(d.get('lighting') or '').strip()
        pack_type = str(d.get('battery_pack_type') or '').strip()
        try:
            full_v = round(float(d.get('full_charge_v')), 2)
        except (TypeError, ValueError):
            full_v = ''
        if not operator or not room_arena:
            return dict(ok=False, message='Operator name and Room/Arena description are required.')
        ph16, ph_full, _ = self.compute_param_hash()
        sid = 'sess_' + time.strftime('%Y%m%d_%H%M%S')
        rt_list = []
        for k, v in BUILTIN_ROUTES.items():
            rt_list.append(v)
        rt_list.extend(self.routes)
        with self.lock:
            mt = dict(self.motor_tune)
            if d.get('layouts') and isinstance(d['layouts'], dict):
                self.layouts.update(d['layouts'])
                jsave(LAYOUTS_JSON, self.layouts)
            layouts = dict(self.layouts)
            srow = dict(
                session_id=sid,
                ros_time=self.ros_now_s(),
                wall_time=wall_iso(),
                date=time.strftime('%Y-%m-%d'),
                operator=operator,
                room_arena=room_arena,
                arena_photo=str(d.get('arena_photo') or '').strip(),
                floor_type=floor_type,
                lighting=lighting,
                map_file=rms.MAP_YAML,
                map_yaml_sha256=pr.file_sha256(rms.MAP_YAML),
                map_pgm_sha256=read_map_pgm_sha256(rms.MAP_YAML),
                nav2_yaml_sha256=pr.file_sha256(NAV2_YAML),
                bt_xml_sha256=pr.file_sha256(BT_XML),
                bridge_node_sha256=pr.file_sha256(BRIDGE_PY),
                firmware_version=str(d.get('firmware_version') or 'esp32_ros_bridge_v2').strip(),
                git_commit=pr.git_commit_short(os.path.dirname(os.path.abspath(__file__))),
                footprint_m='[-0.04,0.235]x[-0.135,0.135]',
                wheel_base_m='0.232',
                m_per_tick=str(d.get('m_per_tick') or ''),
                odom_scale='1.0997',
                battery_volts_scale='adc_calibrated',
                pwm_min=mt.get('pwm_min', ''),
                pwm_kick=mt.get('pwm_kick', ''),
                pwm_limit=mt.get('pwm_limit', ''),
                battery_pack_type=pack_type,
                full_charge_v=full_v,
                routes_json=json.dumps(rt_list, separators=(',', ':')),
                obstacle_layouts_json=json.dumps(layouts, separators=(',', ':')),
                param_hash=ph16,
                notes=str(d.get('notes') or '').strip()[:300],
            )
            self.session = srow
            jsave(SESSION_JSON, srow)
            pr.append_csv_row(SESSIONS_CSV, pr.SESSION_FIELDS, srow)
            self.lab_msg = f'Session {sid} started. Complete the 4 session checks before running trials.'
        return dict(ok=True, message=self.lab_msg, session=srow)

    def save_photo(self, d):
        name = sanitize_folder_name(d.get('name') or ('photo_' + time.strftime('%Y%m%d_%H%M%S')), 'photo')
        data_b64 = str(d.get('data_b64') or '')
        if ',' in data_b64:
            data_b64 = data_b64.split(',', 1)[1]
        if not data_b64:
            return dict(ok=False, message='No image data provided.')
        import base64
        ext = str(d.get('ext') or 'jpg').lower().strip('.')
        if ext not in ('jpg', 'jpeg', 'png', 'webp'):
            ext = 'jpg'
        fname = f"{name}.{ext}"
        fpath = os.path.join(PHOTOS_DIR, fname)
        try:
            raw = base64.b64decode(data_b64)
            with open(fpath, 'wb') as f:
                f.write(raw)
        except Exception as e:
            return dict(ok=False, message=f'Photo save failed: {e}')
        layout_id = str(d.get('layout_id') or '').strip()
        if layout_id:
            with self.lock:
                self.layouts[layout_id] = dict(layout_id=layout_id, photo=f'photos/{fname}',
                                               desc=str(d.get('desc') or ''), updated=wall_iso())
                jsave(LAYOUTS_JSON, self.layouts)
        return dict(ok=True, path=f'photos/{fname}', message=f'Saved photo photos/{fname}.')

    def _record_check(self, check_type, passed, measured, reference, threshold, details):
        if not self.session:
            return dict(ok=False, message='Start a Session first.')
        cid = f"chk_{time.strftime('%Y%m%d_%H%M%S')}_{check_type}"
        rec = dict(
            check_id=cid,
            session_id=self.session['session_id'],
            ros_time=self.ros_now_s(),
            wall_time=wall_iso(),
            check_type=check_type,
            passed=bool(passed),
            measured_value=measured,
            reference_value=reference,
            threshold=threshold,
            details_json=json.dumps(details, separators=(',', ':')),
            operator=self.session.get('operator', ''),
        )
        with self.lock:
            self.checks.append(rec)
            pr.append_csv_row(CHECKS_CSV, pr.CHECK_FIELDS, rec)
        return rec

    def check_gyro_start(self, duration_s=30.0):
        with self.lock:
            if not self.session:
                return dict(ok=False, message='Start a Session first.')
            if self.nav or self.trial or self.settling:
                return dict(ok=False, message='Robot must be stationary.')
            if self.imu_yaw is None:
                return dict(ok=False, message='No /imu messages received yet.')
            if self._gyro_check.get('active'):
                return dict(ok=False, message='Gyro 30s check already running.')
            y0 = self.imu_yaw
            sec = max(2.0, min(60.0, float(duration_s)))
            self._gyro_check = dict(active=True, t0=time.time(), sec=sec, y0=y0)
            self.lab_msg = f'Measuring stationary gyro drift ({sec:.0f}s)... keep robot completely still.'

        def _wait_gyro():
            time.sleep(sec)
            with self.lock:
                gc = self._gyro_check
                y1 = self.imu_yaw if self.imu_yaw is not None else gc['y0']
                dy_rad = abs(math.remainder(y1 - gc['y0'], 2.0 * math.pi))
                dy_deg = round(math.degrees(dy_rad), 3)
                passed = dy_deg < 1.0
                self._gyro_check = dict(active=False, last_deg=dy_deg, passed=passed)
            rec = self._record_check(
                'gyro_30s', passed, round(dy_rad, 5), 0.0, round(math.radians(1.0), 5),
                dict(duration_s=sec, yaw_delta_deg=dy_deg, limit_deg=1.0),
            )
            with self.lock:
                self.lab_msg = f"Gyro drift check ({sec:.0f}s): {dy_deg:.3f} deg (<1.0 deg) -> {'PASS' if passed else 'FAIL'}."
            return rec

        threading.Thread(target=_wait_gyro, daemon=True).start()
        return dict(ok=True, message=self.lab_msg)

    def check_odom_start(self):
        with self.lock:
            if not self.session:
                return dict(ok=False, message='Start a Session first.')
            self._odom_check = dict(active=True, travel0=float(self.travel), pose0=self.odom_pose)
            self.lab_msg = 'Odometry check started: drive 1.00 m straight (teleop/hand), then click Finish Odom Check.'
        return dict(ok=True, message=self.lab_msg)

    def check_odom_finish(self, tape_m=1.0):
        try:
            tm = float(tape_m)
        except (TypeError, ValueError):
            return dict(ok=False, message='Enter tape distance in metres (e.g. 1.00).')
        with self.lock:
            oc = self._odom_check
            if not oc or not oc.get('active'):
                return dict(ok=False, message='Click Start Odom Check before finishing.')
            odom_m = round(float(self.travel) - oc['travel0'], 4)
            err_m = round(abs(odom_m - tm), 4)
            passed = err_m <= 0.08
            self._odom_check = None
        self._record_check(
            'odom_1m', passed, odom_m, round(tm, 4), 0.08,
            dict(odom_m=odom_m, tape_m=round(tm, 4), abs_err_m=err_m),
        )
        with self.lock:
            self.lab_msg = f"Odometry check: odom={odom_m:.3f} m vs tape={tm:.3f} m (err={err_m*100:.1f} cm) -> {'PASS' if passed else 'FAIL'}."
        return dict(ok=True, passed=passed, odom_m=odom_m, err_m=err_m, message=self.lab_msg)

    def check_spin_start(self):
        with self.lock:
            if not self.session:
                return dict(ok=False, message='Start a Session first.')
            p = self.pose()
            self._spin_check = dict(
                active=True,
                prev_imu=self.imu_yaw,
                prev_amcl=p[2] if p is not None else None,
                acc_imu=0.0,
                acc_amcl=0.0,
            )
            self.lab_msg = '360 deg spin check started: turn robot 360 deg with teleop, then click Finish 360 Check.'
        return dict(ok=True, message=self.lab_msg)

    def check_spin_finish(self, actual_deg=360.0):
        try:
            act_deg = float(actual_deg)
        except (TypeError, ValueError):
            act_deg = 360.0
        with self.lock:
            sc = self._spin_check
            if not sc or not sc.get('active'):
                return dict(ok=False, message='Click Start 360 Check first.')
            gyro_rad = abs(float(sc['acc_imu']))
            amcl_rad = abs(float(sc['acc_amcl']))
            gyro_deg = round(math.degrees(gyro_rad), 2)
            amcl_deg = round(math.degrees(amcl_rad), 2)
            err_deg = round(abs(gyro_deg - act_deg), 2) if sc.get('prev_imu') is not None else round(abs(amcl_deg - act_deg), 2)
            passed = err_deg <= 15.0
            self._spin_check = None
        act_rad = round(math.radians(act_deg), 4)
        meas_rad = round(gyro_rad if sc.get('prev_imu') is not None else amcl_rad, 4)
        self._record_check(
            'spin_360', passed, meas_rad, act_rad, round(math.radians(15.0), 4),
            dict(gyro_deg=gyro_deg, amcl_deg=amcl_deg, actual_deg=act_deg, err_deg=err_deg),
        )
        with self.lock:
            self.lab_msg = f"360 spin check: gyro={gyro_deg:.1f} deg, AMCL={amcl_deg:.1f} deg vs {act_deg:.1f} deg -> {'PASS' if passed else 'FAIL'}."
        return dict(ok=True, passed=passed, gyro_deg=gyro_deg, amcl_deg=amcl_deg, message=self.lab_msg)

    def check_localization(self):
        if not self.session:
            return dict(ok=False, message='Start a Session first.')
        with self.lock:
            fit = self.fit
        passed = fit is not None and fit >= 0.80
        fit_val = round(float(fit), 4) if fit is not None else ''
        self._record_check(
            'localization', passed, fit_val, 1.0, 0.80,
            dict(laser_fit=fit_val, threshold=0.80),
        )
        with self.lock:
            self.lab_msg = f"Localization check: laser fit={0 if fit is None else round(fit*100,1)}% (>=80%) -> {'PASS' if passed else 'FAIL'}."
        return dict(ok=True, passed=passed, fit=fit_val, message=self.lab_msg)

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
                 gx=round(float(d['gx']), 3), gy=round(float(d['gy']), 3),
                 gyaw=None if d.get('gyaw') is None else round(float(d['gyaw']), 4))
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
        valid_routes = set(BUILTIN_ROUTES.keys()) | {x['name'] for x in self.routes}
        routes = [r for r in d.get('routes', []) if r in valid_routes]
        modes = [m for m in d.get('modes', []) if m == 'selector' or m in rms.PLANNER_IDS]
        allow_pilot = bool(d.get('allow_pilot', False))
        reps_req = int(d.get('reps', 5))
        reps = max(1 if allow_pilot else 5, min(20, reps_req))
        if not routes or not modes:
            return dict(ok=False, message='Pick at least one route and one planner.')
        seed = int(d.get('seed') or int(time.time()) % 100000)
        conds = [c for c in (d.get('conditions') or []) if c in ('none', 'static_unmapped', 'moving_obstacle', 'gap')]
        gap_req = str(d.get('gap_cm') or '').strip()
        rng = random.Random(seed)
        blocks = []
        for c in (conds or [None]):
            block = []
            for r in routes:
                br = BUILTIN_ROUTES.get(r, {})
                cond = c or d.get('condition') or br.get('condition', 'none')
                gap = gap_req if cond == 'gap' and gap_req else br.get('gap_cm', '')
                block.extend([dict(route=r, mode=m, condition=cond, gap_cm=gap) for m in modes for _ in range(reps)])
            rng.shuffle(block)
            blocks.append(block)
        if not d.get('block_by_condition', True):
            items = [it for b in blocks for it in b]
            rng.shuffle(items)
        else:
            rng.shuffle(blocks)          # condition order is random too, but each condition stays together
            items = [it for b in blocks for it in b]
        with self.lock:
            self.queue = dict(items=items, pos=0, seed=seed, reps=reps, routes=routes, modes=modes)
            jsave(QUEUE_JSON, self.queue)
            self.lab_msg = f'Shuffled queue of {len(items)} trials ({reps}/cell, seed={seed}).'
        return dict(ok=True, message=self.lab_msg, queue=self.queue)

    def skip_queue(self, step):
        with self.lock:
            q = self.queue
            q['pos'] = max(0, min(len(q['items']), q['pos'] + int(step)))
            jsave(QUEUE_JSON, q)
        return dict(ok=True, message='Queue moved.', queue=q)

    def compute_param_hash(self):
        snap = dict(
            selector=SELECTOR_VERSION,
            clearance_cap_m=CLEARANCE_CAP_M,
            nav2_yaml_sha256=pr.file_sha256(NAV2_YAML),
            bt_xml_sha256=pr.file_sha256(BT_XML),
            motor_tune=dict(self.motor_tune),
            weights=dict(self.weights),
            imu_calibrated_at=(self.imu_cal.get('offsets') or {}).get('calibrated_at', ''),
            odom_scale=1.0997,
            wheel_base=0.232,
        )
        raw = json.dumps(snap, sort_keys=True, separators=(',', ':')).encode()
        full = hashlib.sha256(raw).hexdigest()
        return full[:16], full, snap

    def set_freeze(self, frozen=True):
        with self.lock:
            self.tune_frozen = bool(frozen)
            ph16, ph_full, snap = self.compute_param_hash()
            jsave(TUNE_FREEZE_JSON, dict(tune_frozen=self.tune_frozen, motor_tune=self.motor_tune,
                                         param_hash=ph_full, snapshot=snap,
                                         updated_at=time.strftime('%Y-%m-%d %H:%M:%S')))
            self.lab_msg = f"{'FROZEN' if self.tune_frozen else 'UNFROZEN'} tune (hash {ph16})."
        return dict(ok=True, tune_frozen=self.tune_frozen, param_hash=ph16,
                    motor_tune=self.motor_tune, message=self.lab_msg)

    def set_weights(self, d):
        with self.lock:
            for k in self.weights:
                if k in d:
                    self.weights[k] = float(d[k])
            self.weights['rrt_samples'] = max(1, min(3, int(self.weights.get('rrt_samples', 1))))
            jsave(WEIGHTS_JSON, self.weights)
            self.lab_msg = 'Selector weights saved.'
        return dict(ok=True, message=self.lab_msg, weights=self.weights)

    # ---------------- planning and risk features (Moment C) ----------------
    def features(self, path, pose, ms, cm=None, unmapped_pts=None):
        with self.lock:
            if cm is None:
                cm = self.costmaps.get('global')
            if unmapped_pts is None:
                unmapped_pts = list(self.new_points)
        f = pr.compute_plan_features(path, pose, ms, self.clr_grid, self.map, cm, unmapped_pts, cap_m=CLEARANCE_CAP_M)
        if f is None:
            return None
        # Add UI display alias fields alongside canonical keys
        f['clear_map_m'] = f['clear_map']
        f['clear_live_m'] = f['clear_live']
        return f

    def score(self, cands):
        with self.lock:
            W = dict(self.weights)
        pr.score_candidates(cands, W)

    def plan_from(self, pid, sx, sy, syaw, gx, gy, gyaw):
        from nav2_msgs.action import ComputePathToPose
        if not self.plan_ac.wait_for_server(timeout_sec=1.5):
            return None, 0.0
        g = ComputePathToPose.Goal()
        g.use_start = True
        g.start = self.ps(sx, sy, syaw)
        g.goal = self.ps(gx, gy, gyaw)
        g.planner_id = pid
        t0 = time.perf_counter()
        h = self.wait(self.plan_ac.send_goal_async(g), 3.0)
        if h is None or not h.accepted:
            return None, (time.perf_counter() - t0) * 1000.0
        res = self.wait(h.get_result_async(), 4.0)
        ms = (time.perf_counter() - t0) * 1000.0
        if res is None or res.status != GoalStatus.STATUS_SUCCEEDED or not res.result.path.poses:
            return None, ms
        return [(round(ps.pose.position.x, 4), round(ps.pose.position.y, 4)) for ps in res.result.path.poses], ms

    def score_goal(self, gx, gy, gyaw, vx=None, vy=None):
        pose = self.pose()
        if pose is None:
            return dict(ok=False, message='Robot position unknown yet.')
        if gyaw is None:
            refx, refy = (vx, vy) if (vx is not None and vy is not None) else (pose[0], pose[1])
            gyaw = math.atan2(gy - refy, gx - refx)
        has_via = vx is not None and vy is not None
        yaw1 = math.atan2(vy - pose[1], vx - pose[0]) if has_via else None

        # Freeze the exact global costmap & unmapped points used for offline recomputation consistency!
        with self.lock:
            n_rrt = int(self.weights.get('rrt_samples', 1))
            cm_snap = json.loads(json.dumps(self.costmaps.get('global'))) if self.costmaps.get('global') else None
            unm_snap = list(self.new_points)

        cands = []
        for pid in rms.PLANNER_IDS:
            runs = n_rrt if pid in ('RRT', 'RRTStar') else 1
            best_path, total_ms, all_runs = None, 0.0, []
            for _ in range(runs):
                if has_via:
                    p1, ms1 = self.plan_from(pid, pose[0], pose[1], pose[2], vx, vy, yaw1)
                    p2, ms2 = self.plan_from(pid, vx, vy, yaw1, gx, gy, gyaw) if p1 else (None, 0.0)
                    p = (p1[:-1] + p2) if (p1 and p2) else None
                    ms = ms1 + ms2
                else:
                    p, ms = self.plan_from(pid, pose[0], pose[1], pose[2], gx, gy, gyaw)
                total_ms += ms
                if p:
                    f = self.features(p, pose, ms, cm=cm_snap, unmapped_pts=unm_snap)
                    all_runs.append((f['length'], f, p))
            if all_runs:
                all_runs.sort(key=lambda x: x[0])
                _, best_f, best_path = all_runs[len(all_runs) // 2]
                best_f['plan_ms'] = round(total_ms, 3)
            else:
                best_f = None
            cands.append(dict(id=pid, name=rms.PLANNER_NAME[pid], f=best_f, path=best_path, chosen=False, chosen_reason=''))

        self.score(cands)
        valid = [c for c in cands if c['f']]
        chosen = min(valid, key=lambda c: c['risk'])['id'] if valid else None
        if chosen:
            best_c = next(c for c in valid if c['id'] == chosen)
            best_c['chosen'] = True
            best_c['chosen_reason'] = f"lowest_risk={best_c['risk']}"
        for c in cands:
            if not c['chosen']:
                c['chosen_reason'] = 'plan_failed' if not c['f'] else f"higher_risk={c['risk']}"

        with self.lock:
            self.cands = cands
            self.cand_ctx = dict(gx=gx, gy=gy, gyaw=gyaw, vx=vx, vy=vy, yaw1=yaw1,
                                 start=pose, unmapped_pts=unm_snap, global_cm=cm_snap, chosen=chosen)
            self.compare = [dict(id=c['id'], name=c['name'], ok=bool(c['f']),
                                 length=c['f']['length'] if c['f'] else None,
                                 ms=c['f']['plan_ms'] if c['f'] else None,
                                 wall=c['f']['clear_map'] if c['f'] else None,
                                 path=c['path'] or []) for c in cands]
            self.lab_msg = f'Scored {len(valid)}/{len(cands)} planners. Selector picks {rms.PLANNER_NAME.get(chosen, "none")}.'
        return dict(ok=bool(chosen), message=self.lab_msg, chosen=chosen, candidates=cands)

    # ---------------- auto localization ----------------
    def scan_rel(self):
        with self.lock:
            pts = list(self.scan_points) + list(self.new_points)
            p = self.pose()
        if not pts or p is None:
            return []
        return [(x - p[0], y - p[1]) for x, y in pts[::2]]

    def match(self, rel, x, y, dth):
        c, s = math.cos(dth), math.sin(dth)
        hit = 0
        for dx, dy in rel:
            if self.wall_field(x + dx * c - dy * s, y + dx * s + dy * c) <= 0.12:
                hit += 1
        return hit / len(rel)

    def update_fit(self):
        p = self.pose()
        rel = self.scan_rel()
        if p and len(rel) >= 10:
            fit = self.match(rel, p[0], p[1], 0.0)
            with self.lock:
                self.fit, self.fit_t = fit, time.time()

    def set_initial_pose(self, x, y, yaw):
        return self.do_initialpose(x, y, yaw)

    def auto_localize(self, wide=False):
        with self.lock:
            if self.nav or self.trial:
                return dict(ok=False, message='Stop the robot before Auto-localizing.')
        rel = self.scan_rel()
        p = self.pose()
        if p is None or len(rel) < 12:
            return dict(ok=False, message='Wait a moment for LiDAR scan before localizing.')
        m = self.map
        best = (-1.0, p[0], p[1], 0.0)
        if wide:
            xs = [m['ox'] + (c + 0.5) * m['res'] for c in range(2, m['w'] - 2, 4)]
            ys = [m['oy'] + (r + 0.5) * m['res'] for r in range(2, m['h'] - 2, 4)]
            rel3 = rel[::3]
            for x in xs:
                for y in ys:
                    c = int((x - m['ox']) / m['res'])
                    r = m['h'] - 1 - int((y - m['oy']) / m['res'])
                    if not (0 <= c < m['w'] and 0 <= r < m['h']) or m['cells'][r * m['w'] + c] != 0:
                        continue
                    for dth in [math.radians(a) for a in range(0, 360, 15)]:
                        s = self.match(rel3, x, y, dth)
                        if s > best[0]:
                            best = (s, x, y, dth)
        xs = [best[1] + dx for dx in (-0.30, -0.15, -0.05, 0.0, 0.05, 0.15, 0.30)]
        ys = [best[2] + dy for dy in (-0.30, -0.15, -0.05, 0.0, 0.05, 0.15, 0.30)]
        ths = [best[3] + math.radians(da) for da in (-15, -8, -4, -2, 0, 2, 4, 8, 15)]
        for x in xs:
            for y in ys:
                for dth in ths:
                    s = self.match(rel, x, y, dth)
                    if s > best[0]:
                        best = (s, x, y, dth)
        yaw = math.atan2(math.sin(p[2] + best[3]), math.cos(p[2] + best[3]))
        if best[0] < 0.45:
            return dict(ok=False, message=f'Low scan match ({best[0]*100:.0f}%). Set Pose manually near the right spot, then Auto-localize.')
        self.set_initial_pose(best[1], best[2], yaw)
        time.sleep(0.4)
        self.update_fit()
        return dict(ok=True, message=f'Localized ({best[0]*100:.0f}% laser match). Fit checked — now run Check Localization if needed.', fit=round(best[0], 2))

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

    # ---------------- Event & costmap helpers (Moment E) ----------------
    def _maybe_save_event_costmap_locked(self, t, tag):
        lcm = self.costmaps.get('local')
        if not lcm or t['event_cm_count'] >= 15:
            return ''
        t['event_cm_count'] += 1
        rel = f"costmaps/{t['id']}/evt_{len(t['events']):03d}_{sanitize_folder_name(tag, 'ev')}.npz"
        ok = pr.save_costmap_npz(os.path.join(DATA, rel), lcm, frame_id='odom', ros_time=self.ros_now_s())
        return rel if ok else ''

    def _log_event_locked(self, event_type, value_1='', value_2='', details='', costmap_npz=''):
        t = self.trial
        if not t:
            return
        p = self.pose()
        ev = dict(
            session_id=t['session_id'],
            trial_id=t['id'],
            ros_time=self.ros_now_s(),
            wall_time=wall_iso(),
            t_trial_s=round(time.time() - t['t0'], 3),
            event_type=event_type,
            map_x_m=round(p[0], 4) if p else '',
            map_y_m=round(p[1], 4) if p else '',
            map_yaw_rad=round(p[2], 4) if p else '',
            value_1=value_1,
            value_2=value_2,
            details=str(details)[:220],
            costmap_npz=costmap_npz,
        )
        t['events'].append(ev)

    # ---------------- trials (Moment B, C, D, E, F) ----------------
    def start_trial(self, d):
        with self.lock:
            if self.nav or self.trial or self.settling:
                return dict(ok=False, message='Robot is already driving or settling to stop.')
            if self.imu_cal.get('active'):
                return dict(ok=False, message='IMU calibration in progress. Wait for countdown to finish.')
            bad_checks, check_msg = self._missing_or_failed_checks()
            if bad_checks and not d.get('allow_unchecked_dryrun'):
                return dict(ok=False, message=check_msg)
            sid = self.session['session_id'] if self.session else 'sess_dryrun'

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
            batt = round(float(d.get('battery_v')), 2)
        except (TypeError, ValueError):
            return dict(ok=False, message='Enter pre-trial battery voltage measured with meter.')
        on_tape = str(d.get('on_tape_mark') or '').strip().lower()
        if on_tape not in ('yes', 'no'):
            return dict(ok=False, message='Confirm On Tape Mark (yes/no) before starting.')

        with self.lock:
            frozen = self.tune_frozen
            cur_bv = self.motor_tune['battery_volts']
        if not frozen and abs(batt - cur_bv) > 0.05:
            self.do_motor_tune({'battery_volts': batt, 'rescale': True})
        elif frozen and abs(batt - cur_bv) > 1.2:
            return dict(ok=False, message=f'Voltage {batt}V differs from FROZEN tune ({cur_bv}V). Unfreeze or recharge battery.')

        pose = self.pose()
        if pose is None or not self.fresh():
            return dict(ok=False, message='Sensors or position not ready.')
        with self.lock:
            fit, cov = self.fit, self.cov
        if fit is None or fit < 0.6:
            return dict(ok=False, message=f'Laser fit {0 if fit is None else fit*100:.0f}% < 60%. Auto-localize first.')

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
                return dict(ok=False, message=f'{rms.PLANNER_NAME[mode]} found no path to this goal.')

        c = next(c for c in cands if c['id'] == chosen)
        gyaw = self.cand_ctx['gyaw']
        yaw1 = self.cand_ctx.get('yaw1')
        tid = time.strftime('%Y%m%d_%H%M%S')
        plan_cm_rel = f"costmaps/{tid}/plan_costmap.npz"
        path_json_rel = f"paths/{tid}.json"
        with self.lock:
            gcm = self.cand_ctx.get('global_cm')
            ros_t0 = self.ros_now_s()
            wall_t0 = wall_iso()
            pr.save_costmap_npz(os.path.join(DATA, plan_cm_rel), gcm, frame_id='map', ros_time=ros_t0)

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
                     sx=round(pose[0], 4), sy=round(pose[1], 4), syaw=round(pose[2], 4),
                     vx=round(vx, 4) if has_via else '', vy=round(vy, 4) if has_via else '',
                     gx=round(gx, 4), gy=round(gy, 4), gyaw=round(gyaw, 4) if gyaw is not None else '')
        fault_type = str(d.get('fault_type') or 'none').strip()
        if fault_type not in FAULT_TYPES:
            fault_type = 'none'
        cond = d.get('condition') or BUILTIN_ROUTES.get(rc, {}).get('condition', 'none')
        gap_raw = d.get('gap_cm', BUILTIN_ROUTES.get(rc, {}).get('gap_cm', ''))
        try:
            gap_width_m = round(float(gap_raw) / 100.0, 3) if str(gap_raw).strip() != '' else ''
        except ValueError:
            gap_width_m = ''
        layout_id = str(d.get('layout_id') or '').strip()[:40]

        with self.lock:
            ph16, _, _ = self.compute_param_hash()
            q = self.queue or {}
            t = dict(
                id=tid,
                session_id=sid,
                ros_time=ros_t0,
                wall_time=wall_t0,
                t0=time.time(),
                batch=batch_name,
                route_code=rc,
                route=route,
                on_tape_mark=on_tape,
                condition=cond,
                gap_width_m=gap_width_m,
                layout_id=layout_id,
                fault_type=fault_type,
                mode=mode,
                planner=chosen,
                selector=SELECTOR_VERSION if mode == 'selector' else '',
                weights_json=json.dumps(self.weights, separators=(',', ':')),
                battery_v_before=batt,
                motor_tune=dict(self.motor_tune),
                tune_frozen=bool(self.tune_frozen),
                param_hash=ph16,
                order_idx=(int(q.get('pos', 0)) + 1) if q.get('items') else '',
                queue_seed=q.get('seed') if q.get('seed') is not None else '',
                fit0=round(fit, 4) if fit is not None else '',
                cov0=cov,
                pi_load_1m_0=round(os.getloadavg()[0], 2),
                pi_temp_c_0=read_pi_temp(),
                scan_hz_0=read_hz(self.scan_times),
                odom_hz_0=read_hz(self.odom_times),
                start_pose=list(self.cand_ctx['start']),
                unmapped_points=list(self.cand_ctx['unmapped_pts']),
                initial_plan=list(c['path']),
                last_live_plan=None,
                plan_cm_npz=plan_cm_rel,
                path_json_rel=path_json_rel,
                plan_msg_count=0,
                replan_count=0,
                dev_means=[],
                dev_max=0.0,
                candidates=[dict(
                    id=x['id'], name=x['name'], chosen=x['chosen'], chosen_reason=x['chosen_reason'],
                    f=x['f'], risk=x['risk'], parts=x['parts'], path=x['path'],
                ) for x in cands],
                samples=[],
                events=[],
                cm_events=0,
                last_cm='none',
                last_rec=0,
                rec_active=False,
                rec_start_s=None,
                stall_active=False,
                stall_anchor=None,
                stall_start_s=None,
                spin_active=False,
                spin_start_s=None,
                loc_lost=False,
                mob_near=False,
                event_cm_count=0,
                t_fault_in=None,
                t_fault_det=None,
                t_fault_rec=None,
            )
            self.trial = t
            self._log_event_locked('trial_start', value_1=chosen, details=f"mode={mode} route={route_label}")
            self.lab_msg = f"Driving {route_label} ({rms.PLANNER_NAME[chosen]})…"
        return dict(ok=True, message=self.lab_msg, trial_id=tid)

    def go_home(self):
        h = getattr(self, 'home', None)
        if not h:
            return dict(ok=False, message='No start mark recorded yet. Start a trial from START first.')
        with self.lock:
            if self.nav or self.trial:
                return dict(ok=False, message='Stop the current drive first.')
            pose = self.pose()
            if pose is None or not self.fresh():
                return dict(ok=False, message='Sensors or position not ready.')
            cands = self.compare
            if not cands:
                self.planner = 'GridBased'
        p, ms = self.plan_from('GridBased', pose[0], pose[1], pose[2], h[0], h[1], h[2])
        if not p:
            return dict(ok=False, message='Could not plan path back to START. Clear obstacles or drive back with arrows.')
        with self.lock:
            self.goal = dict(x=h[0], y=h[1], yaw=h[2])
            self.planner = 'GridBased'
            self.plan = p
            self.plan_info = dict(length=round(pr.path_length(p), 2), ms=round(ms, 1), wall=0.0)
            self.state = 'planned'
        self.sel_pub.publish(String(data='GridBased'))
        return self.do_go()

    def mark_fault(self, action='inject'):
        with self.lock:
            t = self.trial
            if not t:
                return dict(ok=False, message='Start a trial before marking fault / event.')
            dt = round(time.time() - t['t0'], 3)
            if action == 'clear':
                t['t_fault_rec'] = dt
                self._log_event_locked('fault_cleared', value_1=dt)
                self.lab_msg = f'Fault cleared at t={dt:.1f}s.'
            elif action == 'moving_obs_in':
                t['mob_near'] = True
                self._log_event_locked('moving_obs_manual_cue', value_1=dt, details='Operator marked moving obstacle push')
                self.lab_msg = f'Moving obstacle cue logged at t={dt:.1f}s.'
            elif action == 'manual_help':
                t['manual_help_evt'] = True
                self._log_event_locked('manual_help', value_1=dt, details='Operator manual intervention')
                self.lab_msg = f'Manual intervention logged at t={dt:.1f}s.'
            else:
                t['t_fault_in'] = dt
                self._log_event_locked('fault_injected', value_1=dt, details=t.get('fault_type', ''))
                self.lab_msg = f"Fault ({t.get('fault_type','none')}) injected at t={dt:.1f}s."
        return dict(ok=True, message=self.lab_msg, t=dt)

    # ---------------- 10 Hz Time Series & Realtime Event Detection (Moments D & E) ----------------
    def _local_cost_probes_locked(self, mx, my, myaw):
        lcm = self.costmaps.get('local')
        if not lcm:
            return '', ''
        c, s = math.cos(myaw), math.sin(myaw)
        max_c = 0
        # Footprint bounds: x in [-0.04, 0.235], y in [-0.135, 0.135]
        for bx in (-0.04, 0.10, 0.235):
            for by in (-0.135, 0.0, 0.135):
                px, py = mx + c * bx - s * by, my + s * bx + c * by
                v = pr.cost_at(lcm, px, py)
                if v > max_c:
                    max_c = v
        ax, ay = mx + 0.30 * c, my + 0.30 * s
        ahead_c = pr.cost_at(lcm, ax, ay)
        return max_c, ahead_c

    def _record_tick_sample_locked(self, t, p):
        dt = round(time.time() - t['t0'], 3)
        cm = {0: 'none', 1: 'stop', 2: 'slowdown', 3: 'approach', 4: 'limit'}.get(self.cm_state[0], '?') if self.cm_state else 'none'
        if cm != t['last_cm']:
            if cm != 'none':
                t['cm_events'] += 1
            self._log_event_locked('cm_state', value_1=t['last_cm'], value_2=cm)
            t['last_cm'] = cm

        fit_cur = round(self.fit, 4) if self.fit is not None else None
        cov_x = round(self.cov[0], 4) if self.cov else ''
        cov_y = round(self.cov[1], 4) if self.cov else ''
        cov_yaw = round(math.radians(self.cov[2]), 4) if self.cov else ''
        cov_xy = math.hypot(self.cov[0], self.cov[1]) if self.cov else None

        # Localization lost / recovered
        if fit_cur is not None and fit_cur < 0.60 and not t['loc_lost']:
            t['loc_lost'] = True
            npz = self._maybe_save_event_costmap_locked(t, 'loc_lost')
            self._log_event_locked('localization_lost', value_1=fit_cur, costmap_npz=npz)
        elif fit_cur is not None and fit_cur >= 0.75 and t['loc_lost']:
            t['loc_lost'] = False
            self._log_event_locked('localization_recovered', value_1=fit_cur)

        fault_bad = (fit_cur is not None and fit_cur < 0.60) or (cov_xy is not None and cov_xy > 0.35) or (self.cov is not None and self.cov[2] > 25.0)
        if t['t_fault_in'] is not None or t.get('fault_type', 'none') != 'none':
            if t['t_fault_det'] is None and fault_bad:
                t['t_fault_det'] = dt
            elif t['t_fault_det'] is not None and t['t_fault_rec'] is None and (fit_cur is not None and fit_cur >= 0.75) and (cov_xy is None or cov_xy < 0.25):
                t['t_fault_rec'] = dt

        # Recoveries count transition
        recs = int(self.fb.get('recoveries') or 0) if self.fb else 0
        if recs > t['last_rec']:
            npz = self._maybe_save_event_costmap_locked(t, 'recovery')
            self._log_event_locked('recovery_started', value_1=recs, costmap_npz=npz)
            t['rec_active'] = True
            t['rec_start_s'] = dt
            t['last_rec'] = recs
        elif t['rec_active'] and abs(self.v) > 0.05:
            t['rec_active'] = False
            dur = round(dt - (t['rec_start_s'] or dt), 2)
            self._log_event_locked('recovery_ended', value_1=dur)

        # Stall detector: displacement < 3 cm AND rotation < 5 deg for > 2 s
        if not t['stall_active']:
            if t['stall_anchor'] is None:
                t['stall_anchor'] = (p[0], p[1], p[2], dt)
            else:
                dx = math.hypot(p[0] - t['stall_anchor'][0], p[1] - t['stall_anchor'][1])
                dyaw = abs(math.remainder(p[2] - t['stall_anchor'][2], 2.0 * math.pi))
                if dx >= 0.03 or dyaw >= math.radians(5.0):
                    t['stall_anchor'] = (p[0], p[1], p[2], dt)
                elif dt - t['stall_anchor'][3] >= 2.0 and not self.settling and len(t['samples']) > 10:
                    t['stall_active'] = True
                    t['stall_start_s'] = t['stall_anchor'][3]
                    npz = self._maybe_save_event_costmap_locked(t, 'stall')
                    self._log_event_locked('stall_start', value_1=t['stall_start_s'], costmap_npz=npz)
        else:
            dx = math.hypot(p[0] - t['stall_anchor'][0], p[1] - t['stall_anchor'][1])
            dyaw = abs(math.remainder(p[2] - t['stall_anchor'][2], 2.0 * math.pi))
            if dx >= 0.03 or dyaw >= math.radians(5.0):
                t['stall_active'] = False
                self._log_event_locked('stall_end', value_1=round(dt - t['stall_start_s'], 2))
                t['stall_anchor'] = (p[0], p[1], p[2], dt)

        # Spin-in-place detector: |w| > 0.4 and |v| < 0.03
        spinning = abs(self.w) > 0.4 and abs(self.v) < 0.03
        if spinning and not t['spin_active']:
            t['spin_active'] = True
            t['spin_start_s'] = dt
            self._log_event_locked('spin_start', value_1=round(self.w, 3))
        elif not spinning and t['spin_active']:
            t['spin_active'] = False
            self._log_event_locked('spin_end', value_1=round(dt - (t['spin_start_s'] or dt), 2))

        # Moving obstacle within 1.0 m of robot (from unmapped points)
        near_unm = self.nearest_new
        if near_unm is not None and near_unm <= 1.0 and not t['mob_near']:
            t['mob_near'] = True
            self._log_event_locked('moving_obs_enter', value_1=round(near_unm, 3))
        elif (near_unm is None or near_unm > 1.2) and t['mob_near']:
            t['mob_near'] = False
            self._log_event_locked('moving_obs_leave', value_1=round(near_unm, 3) if near_unm else '')

        op = self.odom_pose
        ep = self.ekf_pose
        sf, sl, sr, srear = self.laser_sectors
        fp_c, ah_c = self._local_cost_probes_locked(p[0], p[1], p[2])
        tk_l = self.ticks[0] if (self.ticks and len(self.ticks) >= 2) else ''
        tk_r = self.ticks[1] if (self.ticks and len(self.ticks) >= 2) else ''
        pw_l = self.pwm_lr[0] if self.pwm_lr[0] is not None else ''
        pw_r = self.pwm_lr[1] if self.pwm_lr[1] is not None else ''

        row = dict(
            session_id=t['session_id'],
            trial_id=t['id'],
            t_s=dt,
            ros_time=self.ros_now_s(),
            wall_time=wall_iso(),
            map_x_m=round(p[0], 4),
            map_y_m=round(p[1], 4),
            map_yaw_rad=round(p[2], 4),
            odom_x_m=round(op[0], 4) if op else '',
            odom_y_m=round(op[1], 4) if op else '',
            odom_yaw_rad=round(op[2], 4) if op else '',
            cmd_v_mps=round(self.cmd[0], 4),
            cmd_w_rps=round(self.cmd[1], 4),
            meas_v_mps=round(self.v, 4),
            meas_w_rps=round(self.w, 4),
            ticks_l=tk_l,
            ticks_r=tk_r,
            pwm_l=pw_l,
            pwm_r=pw_r,
            laser_min_m=round(self.nearest_any, 4) if self.nearest_any is not None else '',
            laser_front_m=round(sf, 4) if sf is not None else '',
            laser_left_m=round(sl, 4) if sl is not None else '',
            laser_right_m=round(sr, 4) if sr is not None else '',
            laser_rear_m=round(srear, 4) if srear is not None else '',
            unmapped_min_m=round(self.nearest_new, 4) if self.nearest_new is not None else '',
            unmapped_count=len(self.new_points),
            footprint_max_cost=fp_c,
            ahead_03m_cost=ah_c,
            fit=fit_cur if fit_cur is not None else '',
            cov_x_m=cov_x,
            cov_y_m=cov_y,
            cov_yaw_rad=cov_yaw,
            dist_remaining_m=self.fb.get('remaining', '') if self.fb else '',
            recoveries=recs,
            eta_s=self.fb.get('eta', '') if self.fb else '',
            cm_action=cm,
            ctrl_hz=read_hz(self.ctrl_times, window_s=2.0),
            load_1m=round(os.getloadavg()[0], 2),
            ekf_x_m=round(ep[0], 4) if ep else '',
            ekf_y_m=round(ep[1], 4) if ep else '',
            ekf_yaw_rad=round(ep[2], 4) if ep else '',
            imu_gz_rps=round(self.imu_gz, 4) if self.imu_gz is not None else '',
        )
        t['samples'].append(row)

    def tick(self):
        super().tick()
        if not getattr(self, '_lab_ready', False):
            return
        with self.lock:
            t = self.trial
            if not t:
                return
            p = self.pose()
            if p is None:
                return
            self._record_tick_sample_locked(t, p)

    # ---------------- multi-leg & trial completion ----------------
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
            if self.trial:
                ev = 'timeout' if 'time' in str(why).lower() else 'operator_stop'
                self._log_event_locked(ev, details=why)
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
            has_trial = self.trial is not None and nav is not None
            if has_trial:
                self.settling = True
                if label != 'Reached goal':
                    npz = self._maybe_save_event_costmap_locked(self.trial, 'failure')
                    self._log_event_locked('trial_failed', details=label, costmap_npz=npz)
                else:
                    self._log_event_locked('trial_reached_goal', details=label)
                self.lab_msg = f'Stopping robot to complete trace ({label})…'
        super().finish(label)
        if has_trial:
            threading.Thread(target=self._finalize_after_stop, args=(nav, label), daemon=True).start()

    def _finalize_after_stop(self, nav, label):
        still_since = None
        deadline = time.time() + 2.5
        while time.time() < deadline:
            with self.lock:
                if not self.trial:
                    self.settling = False
                    return
                stopped = abs(self.v) < 0.015 and abs(self.w) < 0.03 and abs(self.cmd[0]) < 0.005 and abs(self.cmd[1]) < 0.005
            now = time.time()
            if stopped:
                if still_since is None:
                    still_since = now
                elif now - still_since >= 0.35:
                    break
            else:
                still_since = None
            time.sleep(0.05)

        with self.lock:
            self.settling = False
            t, self.trial = self.trial, None
            if not t or nav is None:
                return
            S = t['samples']
            last = dict(self.last or {})
            final_pose = self.pose()
            g_fin = nav.get('goal') or dict(x=t['route']['gx'], y=t['route']['gy'], yaw=t['route'].get('gyaw'))
            amcl_pos_err_m = ''
            amcl_yaw_err_rad = ''
            if final_pose and g_fin:
                amcl_pos_err_m = round(math.hypot(final_pose[0] - g_fin['x'], final_pose[1] - g_fin['y']), 4)
                if g_fin.get('yaw') not in (None, ''):
                    amcl_yaw_err_rad = round(abs(math.remainder(final_pose[2] - float(g_fin['yaw']), 2.0 * math.pi)), 4)
                last['odom_m'] = round(self.travel - nav['travel0'], 4)

            # Longest stall & stalls > 5 s from trace
            longest_stall, n5 = 0.0, 0
            if len(S) >= 2:
                moved = next((k for k, s in enumerate(S) if math.hypot(s['map_x_m'] - S[0]['map_x_m'], s['map_y_m'] - S[0]['map_y_m']) > 0.03), None)
                if moved is not None:
                    i = moved
                    while i < len(S):
                        j = i
                        while j + 1 < len(S) \
                                and math.hypot(S[j + 1]['map_x_m'] - S[i]['map_x_m'], S[j + 1]['map_y_m'] - S[i]['map_y_m']) < 0.03 \
                                and abs(math.remainder(S[j + 1]['map_yaw_rad'] - S[i]['map_yaw_rad'], 2.0 * math.pi)) < math.radians(5.0):
                            j += 1
                        dur = float(S[j]['t_s']) - float(S[i]['t_s'])
                        longest_stall = max(longest_stall, dur)
                        if dur > 5.0:
                            n5 += 1
                        i = j + 1

            total_spin = sum(float(S[k + 1]['t_s']) - float(S[k]['t_s'])
                             for k in range(len(S) - 1)
                             if abs(float(S[k]['meas_w_rps'])) > 0.4 and abs(float(S[k]['meas_v_mps'])) < 0.03)
            driven = sum(math.hypot(S[k + 1]['map_x_m'] - S[k]['map_x_m'], S[k + 1]['map_y_m'] - S[k]['map_y_m'])
                         for k in range(len(S) - 1))
            lasers = [s['laser_min_m'] for s in S if s['laser_min_m'] != '']
            unm = [s['unmapped_min_m'] for s in S if s['unmapped_min_m'] != '']
            chosen = next((c for c in t['candidates'] if c['chosen']), {})
            cf = chosen.get('f') or {}
            mt = t.get('motor_tune') or {}
            c0 = t.get('cov0')
            c_end = self.cov
            fit_end = round(self.fit, 4) if self.fit is not None else ''
            t_in = t.get('t_fault_in')
            t_det = t.get('t_fault_det')
            t_rec = t.get('t_fault_rec')
            det_s = round(t_det - t_in, 2) if (t_in is not None and t_det is not None and t_det >= t_in) else (t_det if t_det is not None else '')
            rec_s = round(t_rec - (t_det if t_det is not None else t_in), 2) if (t_rec is not None and (t_det is not None or t_in is not None)) else ''
            rt = t['route']
            rc_key = t.get('route_code') or rt['name']
            cell_done = sum(1 for r0 in self.rows if r0.get('result') != 'void' and r0.get('mode') == t['mode']
                            and (r0.get('route', '').startswith(rc_key + ':') or r0.get('route') == rt['name']))

            dev_means = t.get('dev_means') or []
            row = dict(
                trial_id=t['id'],
                session_id=t['session_id'],
                ros_time=t['ros_time'],
                wall_time=t['wall_time'],
                order_idx=t.get('order_idx', ''),
                queue_seed=t.get('queue_seed', ''),
                cell_run_no=cell_done + 1,
                batch=t.get('batch', ''),
                route=rt['name'],
                route_code=t.get('route_code', ''),
                start_label=rt.get('start_label', ''),
                via_label=rt.get('via_label', ''),
                goal_label=rt.get('goal_label', ''),
                map_start_x_m=rt.get('sx', ''),
                map_start_y_m=rt.get('sy', ''),
                map_start_yaw_rad=rt.get('syaw', ''),
                map_via_x_m=rt.get('vx', ''),
                map_via_y_m=rt.get('vy', ''),
                map_goal_x_m=rt.get('gx', ''),
                map_goal_y_m=rt.get('gy', ''),
                map_goal_yaw_rad=rt.get('gyaw', ''),
                on_tape_mark=t.get('on_tape_mark', ''),
                condition=t['condition'],
                gap_width_m=t.get('gap_width_m', ''),
                layout_id=t.get('layout_id', ''),
                fault_type=t.get('fault_type', 'none'),
                mode=t['mode'],
                planner=rms.PLANNER_NAME.get(t['planner'], t['planner']),
                selector_version=t['selector'],
                selector_weights_json=t.get('weights_json', ''),
                battery_v_before=t['battery_v_before'],
                battery_v_after='',
                pwm_min=mt.get('pwm_min', ''),
                pwm_kick=mt.get('pwm_kick', ''),
                pwm_limit=mt.get('pwm_limit', ''),
                tune_frozen=bool(t.get('tune_frozen', False)),
                param_hash=t.get('param_hash', ''),
                fit0=t.get('fit0', ''),
                cov0_x_m=round(c0[0], 4) if c0 else '',
                cov0_y_m=round(c0[1], 4) if c0 else '',
                cov0_yaw_rad=round(math.radians(c0[2]), 4) if c0 else '',
                pi_load_1m_0=t.get('pi_load_1m_0', ''),
                pi_temp_c_0=t.get('pi_temp_c_0', ''),
                scan_hz_0=t.get('scan_hz_0', ''),
                odom_hz_0=t.get('odom_hz_0', ''),
                result='success' if label == 'Reached goal' else 'fail',
                nav_result=label,
                duration_s=last.get('seconds', ''),
                driven_m=round(driven, 4),
                plan_m=last.get('plan_m', ''),
                odom_m=last.get('odom_m', ''),
                amcl_final_pos_err_m=amcl_pos_err_m,
                amcl_final_yaw_err_rad=amcl_yaw_err_rad,
                tape_err_m='',
                tape_yaw_err_rad='',
                fit_end=fit_end,
                cov_end_x_m=round(c_end[0], 4) if c_end else '',
                cov_end_y_m=round(c_end[1], 4) if c_end else '',
                cov_end_yaw_rad=round(math.radians(c_end[2]), 4) if c_end else '',
                t_fault_injected_s=t_in if t_in is not None else '',
                detection_time_s=det_s,
                recovery_time_s=rec_s,
                recoveries=last.get('recoveries', ''),
                longest_stall_s=round(longest_stall, 2),
                stalls_over_5s=n5,
                total_spin_s=round(total_spin, 2),
                min_laser_m=round(min(lasers), 4) if lasers else '',
                min_unmapped_m=round(min(unm), 4) if unm else '',
                cm_events=t['cm_events'],
                replan_count=t.get('replan_count', 0),
                plan_dev_mean_m=round(sum(dev_means) / len(dev_means), 4) if dev_means else (0.0 if t.get('plan_msg_count') else ''),
                plan_dev_max_m=round(t.get('dev_max', 0.0), 4) if (dev_means or t.get('plan_msg_count')) else '',
                chosen_risk=chosen.get('risk', ''),
                chosen_len_m=cf.get('length', ''),
                chosen_clear_m=cf.get('clearance', ''),
                chosen_clear_mean_m=cf.get('clear_mean', ''),
                chosen_highcost_m=cf.get('highcost_m', ''),
                chosen_highcost_frac=cf.get('highcost_frac', ''),
                chosen_turn_rad=cf.get('turn_rad', ''),
                chosen_sharp_rad=cf.get('sharpest_rad', ''),
                chosen_narrow_cells=cf.get('narrow_cells', ''),
                chosen_plan_ms=cf.get('plan_ms', ''),
                n_candidates=sum(1 for c in t['candidates'] if c['f']),
                cause='',
                manual_help='yes' if t.get('manual_help_evt') else 'no',
                void_reason='',
                notes='',
            )
            t.pop('t0', None)
            t['row'] = row
            t['executed_trail'] = list(self.trail)
            self.pending = t
            self.lab_msg = f"Run ended ({len(S)} trace samples): {label}. Measure tape error, post battery V & save."

    def save_form(self, d):
        with self.lock:
            t = self.pending
            if not t:
                return dict(ok=False, message='Nothing to save.')
            row = dict(t['row'])

            for k in ('batch', 'notes', 'condition', 'fault_type', 'cause', 'layout_id', 'void_reason'):
                if k in d:
                    row[k] = str(d[k]).strip()[:300].replace('\n', ' ')
            if 'gap_cm' in d and str(d['gap_cm']).strip() != '':
                try:
                    row['gap_width_m'] = round(float(d['gap_cm']) / 100.0, 3)
                except ValueError:
                    pass
            if 'battery_v_after' in d:
                raw_b = str(d['battery_v_after']).strip()
                if raw_b == '':
                    return dict(ok=False, message='Enter post-run battery voltage (V) before saving.')
                try:
                    row['battery_v_after'] = round(float(raw_b), 2)
                except ValueError:
                    return dict(ok=False, message='Post-run battery voltage must be numeric.')
            if 'manual_help' in d:
                mh = str(d['manual_help']).strip().lower()
                row['manual_help'] = 'yes' if mh in ('yes', 'true', '1') else 'no'
            manual_help = (row.get('manual_help', 'no') == 'yes')

            if 'tape_err_cm' in d:
                raw_tape = str(d['tape_err_cm']).strip().lower().replace('cm', '').strip()
                if raw_tape == '':
                    if d.get('result') != 'void':
                        return dict(ok=False, message='Tape position error (cm) is required.')
                    row['tape_err_m'] = ''
                else:
                    try:
                        row['tape_err_m'] = round(abs(float(raw_tape)) / 100.0, 4)
                    except ValueError:
                        return dict(ok=False, message='Tape pos error must be a valid number in cm.')
            if 'tape_yaw_err_deg' in d:
                raw_y = str(d['tape_yaw_err_deg']).strip()
                if raw_y == '':
                    row['tape_yaw_err_rad'] = ''
                else:
                    try:
                        row['tape_yaw_err_rad'] = round(math.radians(float(raw_y)), 4)
                    except ValueError:
                        return dict(ok=False, message='Heading error must be numeric (deg).')

            # Enforce pre-registered success definition unless marked void
            if d.get('result') == 'void':
                if not row.get('void_reason'):
                    return dict(ok=False, message='Void trials require a void_reason.')
                row['result'] = 'void'
            else:
                te = row.get('tape_err_m')
                try:
                    te_val = float(te) if te not in ('', None) else None
                except (TypeError, ValueError):
                    te_val = None
                auto_ok = (row.get('nav_result') == 'Reached goal'
                           and te_val is not None
                           and te_val <= pr.SUCCESS_TAPE_ERR_M
                           and not manual_help)
                row['result'] = 'success' if auto_ok else 'fail'
                if row['result'] == 'fail' and not row.get('cause'):
                    return dict(ok=False, message='Failed trial requires a Failure Cause.')
                if row['result'] == 'success' and not row.get('cause'):
                    row['cause'] = 'none'

            # Write Moment D: timeseries/<tid>.csv
            ts_path = os.path.join(TIMESERIES_DIR, t['id'] + '.csv')
            pr.rewrite_csv_rows(ts_path, pr.TIMESERIES_FIELDS, t['samples'])

            # Write Moment E: events.csv
            for ev in t['events']:
                pr.append_csv_row(EVENTS_CSV, pr.EVENT_FIELDS, ev)

            # Write Moment C: candidates.csv (6 rows per trial) + paths/<tid>.json
            pjson_path = os.path.join(DATA, t['path_json_rel'])
            path_bundle = dict(
                trial_id=t['id'],
                session_id=t['session_id'],
                ros_time=t['ros_time'],
                wall_time=t['wall_time'],
                start_pose=t['start_pose'],
                unmapped_points=t['unmapped_points'],
                costmap_npz=t['plan_cm_npz'],
                candidates=[dict(
                    id=c['id'], name=c['name'], chosen=c['chosen'], chosen_reason=c['chosen_reason'],
                    f=c['f'], risk=c['risk'], parts=c['parts'], path=c['path'] or [],
                ) for c in t['candidates']],
                driven_path=[[round(p[0], 4), round(p[1], 4)] for p in (t.get('executed_trail') or [])],
            )
            jsave(pjson_path, path_bundle)

            for c in t['candidates']:
                f = c.get('f') or {}
                parts = c.get('parts') or {}
                crow = dict(
                    session_id=t['session_id'],
                    trial_id=t['id'],
                    ros_time=t['ros_time'],
                    wall_time=t['wall_time'],
                    batch=row.get('batch', ''),
                    param_hash=row.get('param_hash', ''),
                    route=row.get('route', ''),
                    condition=row.get('condition', ''),
                    active_mode=row.get('mode', ''),
                    active_planner=row.get('planner', ''),
                    trial_result=row.get('result', ''),
                    planner_id=c['id'],
                    planner_name=c['name'],
                    chosen=bool(c['chosen']),
                    chosen_reason=c.get('chosen_reason', ''),
                    plan_ok=bool(c.get('f')),
                    plan_ms=f.get('plan_ms', ''),
                    length_m=f.get('length', ''),
                    clear_map_m=f.get('clear_map', ''),
                    clear_live_m=f.get('clear_live', ''),
                    clearance_m=f.get('clearance', ''),
                    clear_mean_m=f.get('clear_mean', ''),
                    highcost_m=f.get('highcost_m', ''),
                    highcost_frac=f.get('highcost_frac', ''),
                    max_cost=f.get('max_cost', ''),
                    mean_cost=f.get('mean_cost', ''),
                    turn_rad=f.get('turn_rad', ''),
                    sharpest_rad=f.get('sharpest_rad', ''),
                    initial_turn_rad=f.get('initial_turn_rad', ''),
                    narrow_cells=f.get('narrow_cells', ''),
                    risk=c['risk'] if c['risk'] is not None else '',
                    r_clear=parts.get('clear', ''),
                    r_highcost=parts.get('highcost', ''),
                    r_turn=parts.get('turn', ''),
                    r_length=parts.get('length', ''),
                    r_time=parts.get('time', ''),
                    costmap_npz=t['plan_cm_npz'],
                    path_json=t['path_json_rel'],
                )
                pr.append_csv_row(CANDIDATES_CSV, pr.CANDIDATE_FIELDS, crow)

            # Backward-compatible full JSON record in trials/<id>.json + master trials.csv
            t['row'] = row
            jsave(os.path.join(TRIAL_DIR, t['id'] + '.json'), t)
            self.rows.append(row)
            self.write_rows()

            q = self.queue or {}
            items = q.get('items') or []
            pos = int(q.get('pos') or 0)
            rc = t.get('route_code') or ''
            if pos < len(items):
                cur = items[pos]
                if cur.get('mode') == row.get('mode') and (not rc or cur.get('route') == rc or row.get('route', '').startswith(cur.get('route', '') + ':')):
                    q['pos'] = pos + 1
                    jsave(QUEUE_JSON, q)
            self.pending = None
            self.lab_msg = f"Saved {t['id']} ({row['result']}, {len(self.rows)} total trials)."
        return dict(ok=True, result=row['result'], message=self.lab_msg)

    def void_trial(self, trial_id, reason):
        reason = str(reason or '').strip()[:300]
        if not reason:
            return dict(ok=False, message='Void reason is required.')
        with self.lock:
            found = None
            for r in self.rows:
                if r.get('trial_id') == trial_id:
                    r['result'] = 'void'
                    r['void_reason'] = reason
                    found = r
                    break
            if not found:
                return dict(ok=False, message=f'Trial {trial_id} not found.')
            self.write_rows()
            self.lab_msg = f'Marked {trial_id} void ({reason}).'
        return dict(ok=True, message=self.lab_msg)

    def discard(self, reason='operator_discard'):
        with self.lock:
            p = self.pending
            if p:
                drow = dict(
                    session_id=p.get('session_id', ''),
                    trial_id=p.get('id', ''),
                    ros_time=p.get('ros_time', ''),
                    wall_time=wall_iso(),
                    mode=p.get('mode', ''),
                    route=(p.get('route') or {}).get('name', ''),
                    reason=str(reason or 'operator_discard').strip()[:300],
                )
                pr.append_csv_row(DISCARDED_CSV, pr.DISCARDED_FIELDS, drow)
            self.pending = None
            self.lab_msg = 'Run discarded and logged to discarded.csv.'
        return dict(ok=True, message=self.lab_msg)

    # ---------------- summaries & Moment G export ----------------
    @staticmethod
    def _num(r, *keys):
        for k in keys:
            v = r.get(k)
            if v not in ('', None):
                try:
                    return float(v)
                except (TypeError, ValueError):
                    pass
        return None

    def summary(self):
        groups = {}
        for r in self.rows:
            if r.get('result') == 'void':
                continue
            k = ('', r.get('condition', ''), r.get('mode') if r.get('mode') == 'selector' else r.get('planner', ''))
            groups.setdefault(k, []).append(r)

        def med(vals):
            xs = sorted(v for v in vals if v is not None)
            if not xs:
                return None
            m = len(xs) // 2
            return round(xs[m] if len(xs) % 2 else (xs[m - 1] + xs[m]) / 2.0, 2)

        out = []
        for (route, cond, mode), rs in sorted(groups.items()):
            n = len(rs)
            s = sum(1 for r in rs if r.get('result') == 'success')
            tape_cm = []
            for r in rs:
                tm = self._num(r, 'tape_err_m')
                if tm is not None:
                    tape_cm.append(round(tm * 100.0, 2))
                else:
                    tc = self._num(r, 'tape_err_cm')
                    if tc is not None:
                        tape_cm.append(tc)
            out.append(dict(
                route=route, condition=cond, mode=mode, n=n, success=s, rate=round(s / n, 2),
                time=med([self._num(r, 'duration_s', 'seconds') for r in rs if r.get('result') == 'success']),
                stall=med([self._num(r, 'longest_stall_s', 'stall_s') for r in rs]),
                tape=med(tape_cm),
                spin=med([self._num(r, 'total_spin_s', 'spin_s') for r in rs]),
                rec=med([self._num(r, 'recoveries') for r in rs]),
            ))
        return out

    def batch_stats(self):
        counts, order = {}, []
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

    def session_audit_summary(self, session_id=None):
        sid = session_id or (self.session or {}).get('session_id')
        rows = [r for r in self.rows if (not sid or r.get('session_id') == sid)]
        counts = {}
        missing_rows = []
        req_fields = ('session_id', 'trial_id', 'route', 'condition', 'mode', 'planner',
                      'battery_v_before', 'battery_v_after', 'result', 'duration_s', 'tape_err_m')
        for r in rows:
            rc = r.get('route_code') or (r.get('route', '').split(':', 1)[0])
            k = f"{rc} | {r.get('condition','')} | {r.get('mode','')}"
            c = counts.setdefault(k, dict(key=k, n=0, success=0, fail=0, void=0))
            c['n'] += 1
            res = r.get('result', '')
            if res in ('success', 'fail', 'void'):
                c[res] += 1
            if res != 'void':
                miss = [f for f in req_fields if r.get(f, '') == '']
                if miss:
                    missing_rows.append(dict(trial_id=r.get('trial_id', ''), missing=miss))
        return dict(session_id=sid, total=len(rows), cells=sorted(counts.values(), key=lambda x: x['key']),
                    missing_fields=missing_rows)

    def export_zip(self, folder_raw='', batch='', scope='all'):
        batch_s = (batch or '').strip()
        scope_s = (scope or 'all').strip().lower()
        default_name = sanitize_folder_name(batch_s, 'paper_data_export') if (scope_s == 'batch' and batch_s) else 'paper_data_export'
        folder = sanitize_folder_name(folder_raw, default_name)

        buf = io.BytesIO()
        manifest = []
        with zipfile.ZipFile(buf, 'w', compression=zipfile.ZIP_DEFLATED) as zf:
            for root, _dirs, files in os.walk(DATA):
                rel_dir = os.path.relpath(root, DATA)
                if rel_dir.startswith('archives'):
                    continue
                for fn in sorted(files):
                    if fn.endswith('.tmp'):
                        continue
                    fp = os.path.join(root, fn)
                    rel = fn if rel_dir == '.' else os.path.join(rel_dir, fn)
                    arc = f"{folder}/{rel}"
                    zf.write(fp, arc)
                    manifest.append(f"{pr.file_sha256(fp)}  {rel}")
            zf.writestr(f"{folder}/SHA256SUMS.txt", ('\n'.join(manifest) + '\n').encode())
            zf.writestr(f"{folder}/session_audit.json", json.dumps(self.session_audit_summary(), indent=2).encode())
        return folder, buf.getvalue()

    def archive_rows(self, folder_raw='', batch='', scope='all'):
        folder, raw_zip = self.export_zip(folder_raw=folder_raw, batch=batch, scope=scope)
        zname = f"{folder}_{time.strftime('%Y%m%d_%H%M%S')}.zip"
        zpath = os.path.join(ARCHIVE_DIR, zname)
        with open(zpath, 'wb') as f:
            f.write(raw_zip)
        return dict(ok=True, message=f'Snapshot saved to ~/paper_data/archives/{zname}', archive=zname)

    def do_motor_tune(self, d):
        def _clamp(v, lo, hi):
            return max(lo, min(hi, v))
        with self.lock:
            if self.tune_frozen:
                return dict(ok=False, message='Tuning is FROZEN for paper runs.', motor_tune=self.motor_tune, tune_frozen=True)
            bv = _clamp(float(d.get('battery_volts', self.motor_tune['battery_volts'])), 5.0, 20.0)
            vscale = 8.4 / bv
            rescale = bool(d.get('rescale', False))
            pmin = int(_clamp(float(d['pwm_min']), 10, 255)) if d.get('pwm_min') is not None else (
                int(_clamp(round(70.0 * vscale), 10, 255)) if rescale else self.motor_tune['pwm_min'])
            pkick = int(_clamp(float(d['pwm_kick']), 10, 255)) if d.get('pwm_kick') is not None else (
                int(_clamp(round(112.0 * vscale), 10, 255)) if rescale else self.motor_tune['pwm_kick'])
            plim = int(_clamp(float(d['pwm_limit']), 20, 255)) if d.get('pwm_limit') is not None else (
                int(_clamp(round(120.0 * vscale), 20, 255)) if rescale else self.motor_tune['pwm_limit'])
            plim = max(plim, pmin)
            pkick = min(pkick, plim)
            self.motor_tune = dict(battery_volts=round(bv, 2), pwm_min=pmin, pwm_kick=pkick, pwm_limit=plim)
            self.lab_msg = f'Motor PWM tuned for {bv:.2f}V: min={pmin}, kick={pkick}, limit={plim}'
        m = Float64MultiArray()
        m.data = [float(bv), float(pmin), float(pkick), float(plim)]
        self.tuning_pub.publish(m)
        return dict(ok=True, message=self.lab_msg, motor_tune=self.motor_tune)

    def start_imu_cal(self, seconds=15.0):
        sec = max(3.0, min(60.0, float(seconds)))
        with self.lock:
            if self.nav or self.trial or self.settling:
                return dict(ok=False, message='Robot must be stopped before calibrating IMU.')
            if self.imu_cal.get('active'):
                return dict(ok=False, message='IMU calibration already running.')
        self.do_stop('Calibrating IMU (15s)')
        with self.lock:
            self.imu_cal = dict(active=True, remaining_s=round(sec, 1), progress=0,
                                message=f'Calibrating IMU ({sec:.0f}s)... keep robot still.',
                                offsets=self.imu_cal.get('offsets'))
            self.lab_msg = self.imu_cal['message']
        m = Float64MultiArray()
        m.data = [float(sec)]
        self.imu_cal_pub.publish(m)
        return dict(ok=True, message=self.lab_msg, imu_cal=self.imu_cal)

    def cell_stats(self):
        counts = {}
        for r in self.rows:
            if r.get('result') == 'void':
                continue
            rc = (r.get('route_code') or '').strip()
            if not rc:
                rt_raw = (r.get('route') or '').strip()
                rc = rt_raw.split(':', 1)[0].strip() if ':' in rt_raw else rt_raw
            m = r.get('mode', '')
            if not rc or not m:
                continue
            counts[(rc, m)] = counts.get((rc, m), 0) + 1
        return [dict(route=k[0], mode=k[1], n=v) for k, v in sorted(counts.items())]

    def lab_state(self):
        with self.lock:
            t, p = self.trial, self.pending
            pr_view = None
            if p:
                r = p['row']
                pr_view = dict(
                    trial_id=r.get('trial_id', ''),
                    planner=r.get('planner', ''),
                    mode=r.get('mode', ''),
                    nav_result=r.get('nav_result', ''),
                    result=r.get('result', ''),
                    seconds=r.get('duration_s', ''),
                    driven_m=r.get('driven_m', ''),
                    amcl_err_cm=round(float(r['amcl_final_pos_err_m']) * 100.0, 1) if r.get('amcl_final_pos_err_m') not in ('', None) else '',
                    stall_s=r.get('longest_stall_s', ''),
                    recoveries=r.get('recoveries', ''),
                    min_laser_m=r.get('min_laser_m', ''),
                    manual_help=r.get('manual_help', 'no'),
                    n_samples=len(p.get('samples') or []),
                )
            ph16, _, _ = self.compute_param_hash()
            q = self.queue or dict(items=[], pos=0, seed=None)
            items = q.get('items') or []
            pos = int(q.get('pos') or 0)
            q_info = dict(total=len(items), pos=pos, seed=q.get('seed'), reps=q.get('reps', 5),
                          next_item=items[pos] if pos < len(items) else None)
            checks_map = self._session_checks_map()
            bad_checks, _ = self._missing_or_failed_checks()
            recent_rows = []
            for r in self.rows[-15:][::-1]:
                tm = self._num(r, 'tape_err_m')
                tc = round(tm * 100.0, 1) if tm is not None else r.get('tape_err_cm', '')
                recent_rows.append(dict(
                    trial_id=r.get('trial_id', ''),
                    time=r.get('wall_time', r.get('time', ''))[:19],
                    batch=r.get('batch', ''),
                    route=r.get('route', ''),
                    mode=r.get('mode', ''),
                    planner=r.get('planner', ''),
                    result=r.get('result', ''),
                    seconds=r.get('duration_s', r.get('seconds', '')),
                    tape_err_cm=tc,
                    stall_s=r.get('longest_stall_s', r.get('stall_s', '')),
                ))
            return dict(
                session=self.session,
                checks=checks_map,
                checks_missing=bad_checks,
                gyro_check=self._gyro_check,
                odom_check_active=bool(self._odom_check and self._odom_check.get('active')),
                spin_check_active=bool(self._spin_check and self._spin_check.get('active')),
                layouts=self.layouts,
                candidates=self.cands,
                trial=dict(id=t['id'], planner=rms.PLANNER_NAME.get(t['planner']), mode=t['mode']) if t else None,
                pending=pr_view,
                settling=self.settling,
                rows=recent_rows,
                n_rows=len(self.rows),
                batches=self.batch_stats(),
                summary=self.summary(),
                audit=self.session_audit_summary(),
                msg=self.lab_msg,
                home=getattr(self, 'home', None),
                motor_tune=self.motor_tune,
                tune_frozen=self.tune_frozen,
                param_hash=ph16,
                imu_cal=self.imu_cal,
                queue=q_info,
                cells=self.cell_stats(),
                weights=self.weights,
                routes=self.routes,
                builtin_routes=BUILTIN_ROUTES,
            )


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
            with open(LAB_PAGE, 'rb') as f:
                b = f.read()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif path == '/lab/state.json':
            self.send_json(rms.app.lab_state())
        elif path == '/lab/audit.json':
            self.send_json(rms.app.session_audit_summary())
        elif path == '/lab/trials.csv':
            b = open(TRIALS_CSV, 'rb').read() if os.path.exists(TRIALS_CSV) else b''
            self.send_response(200)
            self.send_header('Content-Type', 'text/csv')
            self.send_header('Content-Disposition', 'attachment; filename="trials.csv"')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif path == '/lab/export.zip':
            folder, data = rms.app.export_zip(
                folder_raw=qs.get('folder', [''])[0],
                batch=qs.get('batch', [''])[0],
                scope=qs.get('scope', ['all'])[0],
            )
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
            if p == '/lab/session':
                r = a.start_session(d)
            elif p == '/lab/photo':
                r = a.save_photo(d)
            elif p == '/lab/check/gyro':
                r = a.check_gyro_start(duration_s=float(d.get('duration_s', 30.0)))
            elif p == '/lab/check/odom_start':
                r = a.check_odom_start()
            elif p == '/lab/check/odom_finish':
                r = a.check_odom_finish(tape_m=d.get('tape_m', 1.0))
            elif p == '/lab/check/spin_start':
                r = a.check_spin_start()
            elif p == '/lab/check/spin_finish':
                r = a.check_spin_finish(actual_deg=d.get('actual_deg', 360.0))
            elif p == '/lab/check/localization':
                r = a.check_localization()
            elif p == '/lab/score':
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
            elif p == '/lab/void':
                r = a.void_trial(d.get('trial_id', ''), d.get('void_reason', ''))
            elif p == '/lab/discard':
                r = a.discard(reason=d.get('reason', 'operator_discard'))
            elif p == '/lab/archive':
                r = a.archive_rows(folder_raw=d.get('folder', ''), batch=d.get('batch', ''), scope=d.get('scope', 'all'))
            elif p in ('/lab/motor_tune', '/motor/tune'):
                r = a.do_motor_tune(d)
            elif p == '/lab/freeze':
                r = a.set_freeze(bool(d.get('frozen', True)))
            elif p == '/lab/calibrate_imu':
                r = a.start_imu_cal(seconds=float(d.get('seconds', 15.0)))
            elif p in ('/lab/fault_mark', '/lab/event_mark'):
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
