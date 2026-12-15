#!/usr/bin/env python3
"""Event table (one row per injected event, all sets) from the evaluation JSON files -> results/event_table_t4.csv"""
import csv
import json
import os
import sys

T4 = os.path.dirname(os.path.abspath(__file__))
cols = ['set', 'run', 'seq', 'id', 'type', 't_start', 'duration', 'dt_ms', 'angle_deg', 'mode', 'band', 'length_px', 'contaminated', 'excluded', 'degrading', 'diverges', 'max_verr',
        'n_win', 'align_ok', 'rho_p', 'rho_p_c', 'ratio_p', 'rho_pf', 'rho_pf_c', 'rho_v0', 'rho_v0_c', 'rho_v1', 'rho_v2', 'rho_v2_c', 'ratio_v2', 'nees_p', 'nees_p_c', 'nees_v2', 'nees_v2_c', 'clean_fail']
rows = []
for p in sys.argv[1:]:
    for name, r in json.load(open(p)).items():
        if name == 'test_supp':   # duplicate of test + supp
            continue
        for e in r['event_rows']:
            rows.append(dict(e, set=name))
with open(f'{T4}/results/event_table_t4.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
    w.writeheader()
    for r in rows:
        w.writerow({k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items() if k in cols})
print(len(rows), 'events ->', f'{T4}/results/event_table_t4.csv')
