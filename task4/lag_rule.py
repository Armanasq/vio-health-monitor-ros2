#!/usr/bin/env python3
"""Lag rule (PREREG_TASK4.md section 6): threshold = 1.5 x max(L95 over clean controls) + 0.05 s, applied to every run.
usage: lag_rule.py  -> results/lag_rule.json ; then every runs/**/qc.json is re-evaluated (ok_lag, valid)."""
import glob
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from t4lib import T4  # noqa: E402

clean = [json.load(open(p)) for p in glob.glob(f'{T4}/runs/clean/*/*/qc.json')]
clean = [q for q in clean if q.get('ok_counts') and q.get('ok_output') and 'lag_p95' in q]
thr = 1.5 * max(q['lag_p95'] for q in clean) + 0.05
json.dump({'threshold': thr, 'n_clean_controls': len(clean), 'max_clean_L95': max(q['lag_p95'] for q in clean),
           'clean_L95': sorted(round(q['lag_p95'], 4) for q in clean)}, open(f'{T4}/results/lag_rule.json', 'w'), indent=1)
bad = []
for p in glob.glob(f'{T4}/runs/**/qc.json', recursive=True):
    if '_invalid' in p or '/passthrough/' in p or '/diag/' in p or '/dev/' in p:
        continue
    q = json.load(open(p))
    q['lag_threshold'] = thr
    q['ok_lag'] = bool(q.get('lag_p95', 1e9) <= thr)
    q['valid'] = bool(q['ok_counts'] and q['ok_output'] and q['ok_lag'] and q.get('ok_imu_seen', True))
    json.dump(q, open(p, 'w'), indent=1)
    if not q['valid']:
        bad.append(q['run'])
print('threshold %.3f s from %d clean controls (max L95 %.3f); invalid now: %d' % (thr, len(clean), max(q['lag_p95'] for q in clean), len(bad)))
for b in bad:
    print('  invalid:', b)
