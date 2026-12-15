#!/usr/bin/env python3
"""results/qc_table.csv + summary of all runs of the study (valid runs, reruns in runs/_invalid, load, lag, IMU delivery)."""
import csv
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from t4lib import T4  # noqa: E402

rows = []
for p in sorted(glob.glob(f'{T4}/runs/**/qc.json', recursive=True)):
    q = json.load(open(p))
    rel = os.path.relpath(os.path.dirname(p), f'{T4}/runs')
    stage = rel.split('/')[0]
    rows.append(dict(run=rel, stage=stage, seq=q['seq'], rate=q['rate'], load_start=q['load_start'].split()[0], load_end=q['load_end'].split()[0],
                     n_img=q['n_img'], exp_img=q['exp_img'], n_imu=q['n_imu'], exp_imu=q['exp_imu'], imu_seen=round(q.get('imu_seen', float('nan')), 5),
                     lag_p95=round(q.get('lag_p95', float('nan')), 4), lag_max=round(q.get('lag_max', float('nan')), 3), valid=q['valid']))
os.makedirs(f'{T4}/results', exist_ok=True)
with open(f'{T4}/results/qc_table.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
inv = glob.glob(f'{T4}/runs/_invalid/*')
print(f'{len(rows)} runs with qc; {len(inv)} discarded attempts in runs/_invalid')
for st in sorted({r['stage'] for r in rows}):
    rr = [r for r in rows if r['stage'] == st]
    print(f"{st:12s} n={len(rr):3d} valid={sum(r['valid'] for r in rr):3d} rate={sorted({r['rate'] for r in rr})} "
          f"load_start max {max(float(r['load_start']) for r in rr):5.1f} imu_seen min {min(r['imu_seen'] for r in rr):.4f} lag_p95 max {np.nanmax([r['lag_p95'] for r in rr]):.3f}")
