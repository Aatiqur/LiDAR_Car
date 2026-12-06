#!/usr/bin/env python3
"""Shared schema, canonical CSV/NPZ/JSON storage, and candidate-feature math
for the IEEE RA-L / IROS real-robot navigation data collection framework.

Both lab_server.py (online) and scripts/recompute_candidates.py (offline)
import compute_plan_features() and score_candidates() from this module so
candidate features are bit-identical between live trials and offline audits.

Units & conventions:
- Length/position: metres (m)
- Time: seconds (s)
- Angles: radians (rad) in all stored data columns (degrees only in UI display)
- Velocities: m/s, rad/s
- Ratios/probabilities (fit, highcost_frac, rates): 0-1
- Voltage: volts (V)
- Unknown/unavailable scalars: empty string '' (never 0)
"""
import csv
import hashlib
import json
import math
import os
import subprocess
import numpy as np
from scipy import ndimage as ndi

CLEARANCE_CAP_M = 0.50
FOOTPRINT_HALF_WIDTH_M = 0.135
NARROW_CELL_MARGIN_M = 0.05
NARROW_CLEARANCE_THRESH_M = FOOTPRINT_HALF_WIDTH_M + NARROW_CELL_MARGIN_M  # 0.185 m
HIGHCOST_THRESH = 50
SUCCESS_TAPE_ERR_M = 0.12  # 12 cm pre-registered success threshold

SESSION_FIELDS = [
    'session_id', 'ros_time', 'wall_time', 'date', 'operator', 'room_arena',
    'arena_photo', 'floor_type', 'lighting',
    'map_file', 'map_yaml_sha256', 'map_pgm_sha256',
    'nav2_yaml_sha256', 'bt_xml_sha256', 'bridge_node_sha256',
    'firmware_version', 'git_commit',
    'footprint_m', 'wheel_base_m', 'm_per_tick', 'odom_scale',
    'battery_volts_scale', 'pwm_min', 'pwm_kick', 'pwm_limit',
    'battery_pack_type', 'full_charge_v',
    'routes_json', 'obstacle_layouts_json', 'param_hash', 'notes',
]

CHECK_FIELDS = [
    'check_id', 'session_id', 'ros_time', 'wall_time',
    'check_type', 'passed', 'measured_value', 'reference_value',
    'threshold', 'details_json', 'operator',
]

TRIAL_FIELDS = [
    'trial_id', 'session_id', 'ros_time', 'wall_time',
    'order_idx', 'queue_seed', 'cell_run_no', 'batch',
    'route', 'route_code', 'start_label', 'via_label', 'goal_label',
    'map_start_x_m', 'map_start_y_m', 'map_start_yaw_rad',
    'map_via_x_m', 'map_via_y_m',
    'map_goal_x_m', 'map_goal_y_m', 'map_goal_yaw_rad',
    'on_tape_mark', 'condition', 'gap_width_m', 'layout_id', 'fault_type',
    'mode', 'planner', 'selector_version', 'selector_weights_json',
    'battery_v_before', 'battery_v_after',
    'pwm_min', 'pwm_kick', 'pwm_limit', 'tune_frozen', 'param_hash',
    'fit0', 'cov0_x_m', 'cov0_y_m', 'cov0_yaw_rad',
    'pi_load_1m_0', 'pi_temp_c_0', 'scan_hz_0', 'odom_hz_0',
    'result', 'nav_result', 'duration_s', 'driven_m', 'plan_m', 'odom_m',
    'amcl_final_pos_err_m', 'amcl_final_yaw_err_rad',
    'tape_err_m', 'tape_yaw_err_rad',
    'fit_end', 'cov_end_x_m', 'cov_end_y_m', 'cov_end_yaw_rad',
    't_fault_injected_s', 'detection_time_s', 'recovery_time_s',
    'recoveries', 'longest_stall_s', 'stalls_over_5s', 'total_spin_s',
    'min_laser_m', 'min_unmapped_m', 'cm_events', 'replan_count',
    'plan_dev_mean_m', 'plan_dev_max_m',
    'chosen_risk', 'chosen_len_m', 'chosen_clear_m', 'chosen_clear_mean_m',
    'chosen_highcost_m', 'chosen_highcost_frac', 'chosen_turn_rad',
    'chosen_sharp_rad', 'chosen_narrow_cells', 'chosen_plan_ms', 'n_candidates',
    'cause', 'manual_help', 'void_reason', 'notes',
]

CANDIDATE_FIELDS = [
    'session_id', 'trial_id', 'ros_time', 'wall_time',
    'batch', 'param_hash', 'route', 'condition',
    'active_mode', 'active_planner', 'trial_result',
    'planner_id', 'planner_name', 'chosen', 'chosen_reason',
    'plan_ok', 'plan_ms', 'length_m',
    'clear_map_m', 'clear_live_m', 'clearance_m', 'clear_mean_m',
    'highcost_m', 'highcost_frac', 'max_cost', 'mean_cost',
    'turn_rad', 'sharpest_rad', 'initial_turn_rad', 'narrow_cells',
    'risk', 'r_clear', 'r_highcost', 'r_turn', 'r_length', 'r_time',
    'costmap_npz', 'path_json',
]

EVENT_FIELDS = [
    'session_id', 'trial_id', 'ros_time', 'wall_time', 't_trial_s',
    'event_type', 'map_x_m', 'map_y_m', 'map_yaw_rad',
    'value_1', 'value_2', 'details', 'costmap_npz',
]

TIMESERIES_FIELDS = [
    'session_id', 'trial_id', 't_s', 'ros_time', 'wall_time',
    'map_x_m', 'map_y_m', 'map_yaw_rad',
    'odom_x_m', 'odom_y_m', 'odom_yaw_rad',
    'cmd_v_mps', 'cmd_w_rps', 'meas_v_mps', 'meas_w_rps',
    'ticks_l', 'ticks_r', 'pwm_l', 'pwm_r',
    'laser_min_m', 'laser_front_m', 'laser_left_m', 'laser_right_m', 'laser_rear_m',
    'unmapped_min_m', 'unmapped_count',
    'footprint_max_cost', 'ahead_03m_cost',
    'fit', 'cov_x_m', 'cov_y_m', 'cov_yaw_rad',
    'dist_remaining_m', 'recoveries', 'eta_s',
    'cm_action', 'ctrl_hz', 'load_1m',
    'ekf_x_m', 'ekf_y_m', 'ekf_yaw_rad', 'imu_gz_rps',
]

DISCARDED_FIELDS = [
    'session_id', 'trial_id', 'ros_time', 'wall_time', 'mode', 'route', 'reason',
]


def file_sha256(path):
    try:
        with open(path, 'rb') as f:
            return hashlib.sha256(f.read()).hexdigest()
    except OSError:
        return ''


def git_commit_short(repo_hint=None):
    here = repo_hint or os.path.dirname(os.path.abspath(__file__))
    try:
        r = subprocess.run(
            ['git', '-C', here, 'rev-parse', '--short', 'HEAD'],
            capture_output=True, text=True, timeout=2.0
        )
        return r.stdout.strip() if r.returncode == 0 else ''
    except Exception:
        return ''


def append_csv_row(path, fieldnames, row):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    need_hdr = not os.path.exists(path) or os.path.getsize(path) == 0
    if not need_hdr:
        try:
            with open(path, 'r', newline='') as rf:
                cur_hdr = next(csv.reader(rf), [])
            if cur_hdr != list(fieldnames):
                rows = list(csv.DictReader(open(path, 'r', newline='')))
                rewrite_csv_rows(path, fieldnames, rows + [row])
                return
        except OSError:
            pass
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        if need_hdr:
            w.writeheader()
        w.writerow({k: ('' if row.get(k) is None else row.get(k, '')) for k in fieldnames})


def rewrite_csv_rows(path, fieldnames, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in rows:
            w.writerow({k: ('' if r.get(k) is None else r.get(k, '')) for k in fieldnames})
    os.replace(tmp, path)


def build_clearance_grid(map_dict, cap_m=CLEARANCE_CAP_M):
    occ = (np.array(map_dict['cells']).reshape(map_dict['h'], map_dict['w']) == 1)[::-1]
    return np.minimum(ndi.distance_transform_edt(~occ) * map_dict['res'], cap_m)


def path_length(path):
    return sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]) for i in range(len(path) - 1))


def resample_path(path, step=0.05):
    if len(path) < 2:
        return list(path)
    out, acc = [tuple(path[0])], 0.0
    for i in range(len(path) - 1):
        a, b = tuple(path[i]), tuple(path[i + 1])
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        while d > 0 and acc + d >= step:
            t = (step - acc) / d
            a = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            out.append(a)
            d = math.hypot(b[0] - a[0], b[1] - a[1])
            acc = 0.0
        acc += d
    if math.hypot(out[-1][0] - path[-1][0], out[-1][1] - path[-1][1]) > 0.02:
        out.append(tuple(path[-1]))
    return out


def clr_at(clr_grid, map_dict, x, y, cap_m=CLEARANCE_CAP_M):
    c = int((x - map_dict['ox']) / map_dict['res'])
    r = map_dict['h'] - 1 - int((y - map_dict['oy']) / map_dict['res'])
    if 0 <= c < map_dict['w'] and 0 <= r < map_dict['h']:
        return float(clr_grid[r, c])
    return float(cap_m)


def cost_at(cm, x, y):
    c = int((x - cm['ox']) / cm['res'])
    r = int((y - cm['oy']) / cm['res'])
    if 0 <= c < cm['w'] and 0 <= r < cm['h']:
        return int(cm['d'][r * cm['w'] + c])
    return 100


def compute_plan_features(path, start_pose, plan_ms, clr_grid, map_dict, global_costmap,
                          unmapped_pts, cap_m=CLEARANCE_CAP_M):
    """Deterministic pre-drive candidate features. Shared online & offline."""
    if not path or len(path) < 2:
        return None
    rs = resample_path(path, 0.05)
    L = path_length(path)
    clrs_map = [clr_at(clr_grid, map_dict, x, y, cap_m=cap_m) for x, y in rs]
    clr_map = min(clrs_map)
    clr_mean = sum(clrs_map) / len(clrs_map)

    clr_live = float(cap_m)
    if unmapped_pts:
        for x, y in rs[::2]:
            for ox, oy in unmapped_pts[::2]:
                d = math.hypot(x - ox, y - oy)
                if d < clr_live:
                    clr_live = d

    # Narrow cell count: path sample points with clearance < (half-width + 5 cm) = 0.185 m
    narrow_cells = 0
    for idx, (x, y) in enumerate(rs):
        c_pt = clrs_map[idx]
        if unmapped_pts:
            for ox, oy in unmapped_pts[::2]:
                d = math.hypot(x - ox, y - oy)
                if d < c_pt:
                    c_pt = d
        if c_pt < NARROW_CLEARANCE_THRESH_M:
            narrow_cells += 1

    hc_len, max_cost, sum_cost = 0.0, 0, 0
    if global_costmap is not None:
        for i in range(len(rs) - 1):
            c = cost_at(global_costmap, rs[i][0], rs[i][1])
            c = 100 if c < 0 else c
            if c > max_cost:
                max_cost = c
            sum_cost += c
            if c >= HIGHCOST_THRESH:
                hc_len += math.hypot(rs[i + 1][0] - rs[i][0], rs[i + 1][1] - rs[i][1])

    r10 = resample_path(path, 0.10)
    hd = [math.atan2(r10[i + 1][1] - r10[i][1], r10[i + 1][0] - r10[i][0]) for i in range(len(r10) - 1)]
    turn = sum(abs(math.remainder(hd[i + 1] - hd[i], 2 * math.pi)) for i in range(len(hd) - 1))
    sharp = max([abs(math.remainder(hd[i + 1] - hd[i], 2 * math.pi)) for i in range(len(hd) - 1)] or [0.0])
    init = abs(math.remainder(hd[0] - start_pose[2], 2 * math.pi)) if hd and start_pose is not None else 0.0
    mean_c = (sum_cost / max(1, len(rs) - 1)) if global_costmap is not None else ''

    return dict(
        length=round(L, 4),
        plan_ms=round(float(plan_ms or 0.0), 3),
        clear_map=round(clr_map, 4),
        clear_mean=round(clr_mean, 4),
        clear_live=round(clr_live, 4),
        clearance=round(min(clr_map, clr_live), 4),
        highcost_m=round(hc_len, 4),
        highcost_frac=round(hc_len / L, 4) if L else 0.0,
        max_cost=int(max_cost) if global_costmap is not None else '',
        mean_cost=round(mean_c, 2) if mean_c != '' else '',
        turn_rad=round(turn, 4),
        sharpest_rad=round(sharp, 4),
        initial_turn_rad=round(init, 4),
        narrow_cells=int(narrow_cells),
    )


def score_candidates(cands, W):
    """Score valid candidates cleanly with interpretable linear risk."""
    ok = [c for c in cands if c.get('f')]
    if not ok:
        return
    shortest = min(c['f']['length'] for c in ok)
    for c in cands:
        f = c.get('f')
        if not f:
            c['risk'], c['parts'] = None, None
            continue
        parts = dict(
            clear=W['w_clear'] * max(0.0, (W['clear_ref'] - f['clearance']) / W['clear_ref']),
            highcost=W['w_highcost'] * f['highcost_frac'],
            turn=W['w_turn'] * f['turn_rad'] / math.pi,
            length=W['w_len'] * (f['length'] / shortest - 1.0) if shortest > 0 else 0.0,
            time=W['w_time'] * f['plan_ms'] / 100.0,
        )
        c['parts'] = {k: round(v, 4) for k, v in parts.items()}
        c['risk'] = round(sum(parts.values()), 4)


def path_deviation(path_a, path_b):
    """Mean and max point-to-polyline deviation (m) of path_b from path_a."""
    if not path_a or not path_b:
        return None, None
    a = np.asarray(path_a, dtype=float)[:, :2]
    b = np.asarray(path_b, dtype=float)[:, :2]
    # Vectorized point-to-point distance to dense baseline path
    d2 = ((b[:, None, :] - a[None, :, :]) ** 2).sum(axis=2)
    mins = np.sqrt(d2.min(axis=1))
    return round(float(mins.mean()), 4), round(float(mins.max()), 4)


def save_costmap_npz(path, cm, frame_id='map', ros_time=''):
    if not cm:
        return False
    os.makedirs(os.path.dirname(path), exist_ok=True)
    arr = np.asarray(cm['d'], dtype=np.int16).reshape(int(cm['h']), int(cm['w']))
    np.savez_compressed(
        path,
        data=arr,
        w=np.int32(cm['w']),
        h=np.int32(cm['h']),
        res=np.float64(cm['res']),
        ox=np.float64(cm['ox']),
        oy=np.float64(cm['oy']),
        frame_id=np.array(str(frame_id)),
        ros_time=np.array(str(ros_time)),
    )
    return True


def load_costmap_npz(path):
    with np.load(path, allow_pickle=False) as z:
        return dict(
            w=int(z['w']),
            h=int(z['h']),
            res=float(z['res']),
            ox=float(z['ox']),
            oy=float(z['oy']),
            d=z['data'].reshape(-1).tolist(),
        )
