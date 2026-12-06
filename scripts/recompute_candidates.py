#!/usr/bin/env python3
"""Offline verifier: recomputes candidates.csv features identically from paths/*.json + costmaps/*/*.npz.

Usage:
    python3 scripts/recompute_candidates.py ~/paper_data --map raspi_backup/maps/room_map_s308.yaml
"""
import argparse
import csv
import json
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)
sys.path.insert(0, os.path.join(REPO_ROOT, 'raspi_backup', 'robot_web'))

import paper_recorder as pr  # noqa: E402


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
    assert vals[0] == b'P5', 'Expected binary P5 PGM'
    w, h = int(vals[1]), int(vals[2])
    raw = data[pos:pos + w * h]
    cells = [0 if b >= 250 else (1 if b <= 50 else 2) for b in raw]
    return dict(w=w, h=h, res=res, ox=ox, oy=oy, cells=cells)


def default_map_path():
    candidates = [
        os.path.join(REPO_ROOT, 'raspi_backup', 'maps', 'room_map_s308.yaml'),
        os.path.expanduser('~/maps/room_map_s308.yaml'),
    ]
    for p in candidates:
        if os.path.exists(p):
            return p
    return candidates[0]


def verify_candidates(data_dir, map_yaml, tol=1e-4):
    cand_csv = os.path.join(data_dir, 'candidates.csv')
    trials_csv = os.path.join(data_dir, 'trials.csv')
    if not os.path.exists(cand_csv):
        print(f'ERROR: missing {cand_csv}', file=sys.stderr)
        return 1

    map_dict = load_pgm_map(map_yaml)
    clr_grid = pr.build_clearance_grid(map_dict, pr.CLEARANCE_CAP_M)

    trial_weights = {}
    if os.path.exists(trials_csv):
        with open(trials_csv, 'r', newline='') as f:
            for r in csv.DictReader(f):
                try:
                    w = json.loads(r.get('selector_weights_json') or '{}')
                except ValueError:
                    w = {}
                if w:
                    trial_weights[r['trial_id']] = w

    with open(cand_csv, 'r', newline='') as f:
        cand_rows = list(csv.DictReader(f))

    by_trial = {}
    for row in cand_rows:
        by_trial.setdefault(row['trial_id'], []).append(row)

    total_checked = 0
    mismatches = []
    cm_cache = {}

    feat_map = [
        ('length_m', 'length'),
        ('clear_map_m', 'clear_map'),
        ('clear_live_m', 'clear_live'),
        ('clearance_m', 'clearance'),
        ('clear_mean_m', 'clear_mean'),
        ('highcost_m', 'highcost_m'),
        ('highcost_frac', 'highcost_frac'),
        ('max_cost', 'max_cost'),
        ('mean_cost', 'mean_cost'),
        ('turn_rad', 'turn_rad'),
        ('sharpest_rad', 'sharpest_rad'),
        ('initial_turn_rad', 'initial_turn_rad'),
        ('narrow_cells', 'narrow_cells'),
    ]

    for tid, trows in sorted(by_trial.items()):
        pjson_rel = trows[0].get('path_json') or f'paths/{tid}.json'
        pjson_path = os.path.join(data_dir, pjson_rel)
        if not os.path.exists(pjson_path):
            mismatches.append(f'{tid}: missing {pjson_rel}')
            continue
        with open(pjson_path, 'r') as f:
            pb = json.load(f)

        cm_rel = pb.get('costmap_npz') or trows[0].get('costmap_npz') or ''
        cm = None
        if cm_rel:
            cm_path = os.path.join(data_dir, cm_rel)
            if os.path.exists(cm_path):
                if cm_path not in cm_cache:
                    cm_cache[cm_path] = pr.load_costmap_npz(cm_path)
                cm = cm_cache[cm_path]
            else:
                mismatches.append(f'{tid}: missing costmap {cm_rel}')

        start_pose = pb.get('start_pose')
        unm_pts = pb.get('unmapped_points') or []
        cands_by_id = {c['id']: c for c in pb.get('candidates') or []}

        # Recompute deterministic feature dict per candidate
        recomputed = []
        for row in trows:
            pid = row['planner_id']
            cb = cands_by_id.get(pid, {})
            path = cb.get('path') or []
            pms = float(row['plan_ms']) if row.get('plan_ms') not in ('', None) else 0.0
            fdict = pr.compute_plan_features(path, start_pose, pms, clr_grid, map_dict, cm, unm_pts)
            recomputed.append((row, dict(id=pid, f=fdict)))

        W = trial_weights.get(tid)
        if W:
            pr.score_candidates([x[1] for x in recomputed], W)

        for row, rc in recomputed:
            total_checked += 1
            pid = row['planner_id']
            fdict = rc['f']
            if str(row['plan_ok']).lower() in ('false', '0', ''):
                if fdict is not None:
                    mismatches.append(f'{tid}/{pid}: CSV says failed, recompute succeeded')
                continue
            if fdict is None:
                mismatches.append(f'{tid}/{pid}: CSV says plan_ok, recompute returned None')
                continue
            for csv_k, rec_k in feat_map:
                cv_raw = row.get(csv_k, '')
                rv_raw = fdict.get(rec_k, '')
                if cv_raw in ('', None) and rv_raw in ('', None):
                    continue
                try:
                    if abs(float(cv_raw) - float(rv_raw)) > tol:
                        mismatches.append(f'{tid}/{pid}.{csv_k}: csv={cv_raw} vs recomputed={rv_raw}')
                except (TypeError, ValueError):
                    if str(cv_raw) != str(rv_raw):
                        mismatches.append(f'{tid}/{pid}.{csv_k}: csv={cv_raw} vs recomputed={rv_raw}')
            if W and row.get('risk') not in ('', None) and rc.get('risk') is not None:
                if abs(float(row['risk']) - float(rc['risk'])) > tol:
                    mismatches.append(f"{tid}/{pid}.risk: csv={row['risk']} vs recomputed={rc['risk']}")

    print(f'Checked {total_checked} candidate rows across {len(by_trial)} trials.')
    if mismatches:
        print(f'FAIL: {len(mismatches)} mismatches found:', file=sys.stderr)
        for m in mismatches[:30]:
            print('  -', m, file=sys.stderr)
        return 1
    print('PASS: 100% of candidate features and risk scores recompute identically.')
    return 0


def main():
    ap = argparse.ArgumentParser(description='Verify offline recomputation of candidates.csv.')
    ap.add_argument('data_dir', help='Path to paper_data folder')
    ap.add_argument('--map', default=default_map_path(), help='Path to room map YAML')
    ap.add_argument('--tol', type=float, default=1e-4, help='Numeric tolerance')
    args = ap.parse_args()
    sys.exit(verify_candidates(args.data_dir, args.map, tol=args.tol))


if __name__ == '__main__':
    main()
