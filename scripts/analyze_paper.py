#!/usr/bin/env python3
"""Offline analysis & figure generator for paper_data/.

Outputs:
  - Missing-field & timestamp/10 Hz health audit
  - Counts per route x condition x mode
  - Success rate with 95% Wilson CI per mode and condition
  - Median time (on successes), stall and spin totals
  - Failure-cause breakdown table
  - Map figure of all driven paths per route (driven_paths_per_route.png)
"""
import argparse
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)


def load_pgm_map(yaml_path):
    meta = {}
    with open(yaml_path, 'r') as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
    with open(img_path, 'rb') as f:
        data = f.read()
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
    w, h = int(vals[1]), int(vals[2])
    raw = data[pos:pos + w * h]
    arr = np.frombuffer(raw, dtype=np.uint8).reshape(h, w)
    return dict(w=w, h=h, res=res, ox=ox, oy=oy, img=arr)


def default_map_path():
    for p in (os.path.join(REPO_ROOT, 'raspi_backup', 'maps', 'room_map_s308.yaml'),
              os.path.expanduser('~/maps/room_map_s308.yaml')):
        if os.path.exists(p):
            return p
    return ''


def wilson_ci(k, n, z=1.95996398454):
    if n <= 0:
        return (0.0, 0.0, 0.0)
    p = k / n
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n)) / denom
    return (p, max(0.0, center - half), min(1.0, center + half))


def fnum(v):
    try:
        return float(v) if v not in ('', None) else None
    except (TypeError, ValueError):
        return None


def median_or_nan(vals):
    xs = sorted(v for v in vals if v is not None)
    if not xs:
        return None
    m = len(xs) // 2
    return xs[m] if len(xs) % 2 else 0.5 * (xs[m - 1] + xs[m])


def analyze(data_dir, map_yaml='', out_fig=''):
    trials_csv = os.path.join(data_dir, 'trials.csv')
    if not os.path.exists(trials_csv):
        print(f'ERROR: missing {trials_csv}', file=sys.stderr)
        return 1

    with open(trials_csv, 'r', newline='') as f:
        all_rows = list(csv.DictReader(f))

    void_rows = [r for r in all_rows if r.get('result') == 'void']
    rows = [r for r in all_rows if r.get('result') != 'void']

    print(f'=== SESSION / DATASET SUMMARY ({data_dir}) ===')
    print(f'Total rows: {len(all_rows)}  |  Valid: {len(rows)}  |  Void: {len(void_rows)}')

    # Missing fields & 10 Hz timeseries rate audit
    req = ('session_id', 'trial_id', 'route', 'condition', 'mode', 'planner',
           'battery_v_before', 'battery_v_after', 'result', 'duration_s', 'tape_err_m')
    missing_report = []
    hz_report = []
    for r in rows:
        tid = r.get('trial_id', '')
        miss = [k for k in req if r.get(k, '') == '']
        if miss:
            missing_report.append((tid, miss))
        ts_path = os.path.join(data_dir, 'timeseries', f'{tid}.csv')
        if os.path.exists(ts_path):
            with open(ts_path, 'r', newline='') as tf:
                ts_rows = list(csv.DictReader(tf))
            if len(ts_rows) >= 3:
                t_vals = [float(x['t_s']) for x in ts_rows]
                dts = [t_vals[i + 1] - t_vals[i] for i in range(len(t_vals) - 1) if t_vals[i + 1] > t_vals[i]]
                if dts:
                    hz_report.append(1.0 / (sum(dts) / len(dts)))

    print(f'Rows with missing required fields: {len(missing_report)}')
    for tid, miss in missing_report[:10]:
        print(f'  missing in {tid}: {miss}')
    if hz_report:
        print(f'Timeseries mean rate across {len(hz_report)} files: {sum(hz_report)/len(hz_report):.2f} Hz '
              f'(min {min(hz_report):.2f} Hz, max {max(hz_report):.2f} Hz)')

    # Matrix counts: route x condition x mode
    print('\n=== TRIAL COUNTS PER ROUTE x CONDITION x MODE ===')
    cells = {}
    for r in rows:
        rc = r.get('route_code') or r.get('route', '').split(':', 1)[0]
        key = (rc, r.get('condition', ''), r.get('mode', ''))
        cells.setdefault(key, []).append(r)
    for (rc, cond, mode), rs in sorted(cells.items()):
        succ = sum(1 for x in rs if x.get('result') == 'success')
        print(f'  {rc:10s} | {cond:16s} | {mode:12s} | n={len(rs):2d} | ok={succ:2d}')

    # Success rate + 95% Wilson CI per mode x condition + median time, stalls, spins
    print('\n=== PERFORMANCE BY MODE x CONDITION (95% Wilson CI) ===')
    hdr = f"{'Mode':14s} {'Condition':16s} {'k/n':>7s} {'Rate':>7s} {'95% CI':>16s} {'Med t(s)':>9s} {'Stall(s)':>9s} {'Spin(s)':>8s}"
    print(hdr)
    print('-' * len(hdr))
    mc_groups = {}
    for r in rows:
        mc_groups.setdefault((r.get('mode', ''), r.get('condition', '')), []).append(r)
    for (mode, cond), rs in sorted(mc_groups.items()):
        n = len(rs)
        k = sum(1 for x in rs if x.get('result') == 'success')
        p, lo, hi = wilson_ci(k, n)
        med_t = median_or_nan([fnum(x.get('duration_s') or x.get('seconds')) for x in rs if x.get('result') == 'success'])
        tot_stall = sum((fnum(x.get('longest_stall_s') or x.get('stall_s')) or 0.0) for x in rs)
        tot_spin = sum((fnum(x.get('total_spin_s') or x.get('spin_s')) or 0.0) for x in rs)
        med_str = f'{med_t:9.2f}' if med_t is not None else f"{'-':>9s}"
        print(f"{mode:14s} {cond:16s} {f'{k}/{n}':>7s} {p*100:6.1f}% [{lo*100:5.1f}%,{hi*100:5.1f}%] "
              f"{med_str} {tot_stall:9.2f} {tot_spin:8.2f}")

    # Failure cause table
    print('\n=== FAILURE CAUSES ===')
    causes = {}
    for r in rows:
        if r.get('result') != 'fail':
            continue
        c = r.get('cause') or '(unspecified)'
        m = r.get('mode', '')
        causes.setdefault(c, {}).setdefault(m, 0)
        causes[c][m] += 1
    if not causes:
        print('  (no failed trials in dataset)')
    else:
        for c, by_m in sorted(causes.items()):
            tot = sum(by_m.values())
            detail = ', '.join(f'{m}:{v}' for m, v in sorted(by_m.items()))
            print(f'  {c:20s}: total={tot:2d}  ({detail})')

    # Map figure of all driven paths per route
    if not out_fig:
        out_fig = os.path.join(data_dir, 'driven_paths_per_route.png')
    route_paths = {}
    for r in rows:
        tid = r.get('trial_id', '')
        rc = r.get('route_code') or r.get('route', '').split(':', 1)[0] or 'custom'
        pjson = os.path.join(data_dir, 'paths', f'{tid}.json')
        pts = []
        if os.path.exists(pjson):
            with open(pjson, 'r') as pf:
                pb = json.load(pf)
            pts = pb.get('driven_path') or []
        if not pts:
            ts_path = os.path.join(data_dir, 'timeseries', f'{tid}.csv')
            if os.path.exists(ts_path):
                with open(ts_path, 'r', newline='') as tf:
                    pts = [[float(x['map_x_m']), float(x['map_y_m'])] for x in csv.DictReader(tf)
                           if x.get('map_x_m') not in ('', None) and x.get('map_y_m') not in ('', None)]
        if pts:
            route_paths.setdefault(rc, []).append((r.get('mode', ''), r.get('result', ''), pts))

    if route_paths:
        n_routes = len(route_paths)
        cols = min(3, n_routes)
        nrows = math.ceil(n_routes / cols)
        fig, axes = plt.subplots(nrows, cols, figsize=(5.2 * cols, 4.0 * nrows), squeeze=False)
        map_info = load_pgm_map(map_yaml) if (map_yaml and os.path.exists(map_yaml)) else None
        palette = {
            'selector': '#0f766e', 'GridBased': '#2563eb', 'Dijkstra': '#7c3aed',
            'ThetaStar': '#d97706', 'HybridAStar': '#db2777', 'RRT': '#dc2626', 'RRTStar': '#16a34a',
        }
        for idx, (rc, items) in enumerate(sorted(route_paths.items())):
            ax = axes[idx // cols][idx % cols]
            if map_info:
                ex = [map_info['ox'], map_info['ox'] + map_info['w'] * map_info['res'],
                      map_info['oy'], map_info['oy'] + map_info['h'] * map_info['res']]
                ax.imshow(map_info['img'], cmap='gray', origin='upper', extent=ex, alpha=0.88)
            seen_labels = set()
            for mode, result, pts in items:
                arr = np.asarray(pts, dtype=float)
                col = palette.get(mode, '#374151')
                ls = '-' if result == 'success' else '--'
                lbl = mode if mode not in seen_labels else None
                seen_labels.add(mode)
                ax.plot(arr[:, 0], arr[:, 1], color=col, linestyle=ls, linewidth=1.8, label=lbl, alpha=0.9)
                ax.scatter([arr[-1, 0]], [arr[-1, 1]], color=col, marker='o' if result == 'success' else 'x', s=28)
            ax.set_title(f'Route {rc} (n={len(items)})')
            ax.set_xlabel('map x (m)')
            ax.set_ylabel('map y (m)')
            ax.set_aspect('equal')
            ax.legend(fontsize=7, loc='best')
        for idx in range(n_routes, nrows * cols):
            axes[idx // cols][idx % cols].axis('off')
        fig.suptitle('Driven Trajectories per Route (solid=success, dashed=fail)', fontsize=12, fontweight='bold')
        fig.tight_layout()
        fig.savefig(out_fig, dpi=160)
        plt.close(fig)
        print(f'\nSaved route trajectory figure: {out_fig}')
    return 0


def main():
    ap = argparse.ArgumentParser(description='Analyze paper_data/ trials and plot driven paths per route.')
    ap.add_argument('data_dir', help='Path to paper_data folder')
    ap.add_argument('--map', default=default_map_path(), help='Path to room map YAML')
    ap.add_argument('--out', default='', help='Output PNG path for driven paths figure')
    args = ap.parse_args()
    sys.exit(analyze(args.data_dir, map_yaml=args.map, out_fig=args.out))


if __name__ == '__main__':
    main()
