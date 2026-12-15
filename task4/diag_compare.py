#!/usr/bin/env python3
"""Exploratory diagnosis of the pass-through difference: ATE and aligned median position differences between runs (see PREREG amendment)."""
import json, os, subprocess, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/scripts')
from passthrough_check import aligned_diff  # noqa: E402
from runio import read_rec  # noqa: E402
from t4lib import R, T4  # noqa: E402

PY = f'{R}/.venv/bin/python'
sets = {'MH_05_difficult': ('MH05', {'old': f'{R}/runs/clean/MH_05_difficult', 'old_rep': f'{R}/runs/clean_rep/MH_05_difficult', 'new_r05': f'{T4}/runs/passthrough/MH_05_difficult',
        'hop_r1': f'{T4}/runs/diag/MH05_hop_r1', 'nohop_r05': f'{T4}/runs/diag/MH05_nohop_r05', 'hop_r05_rep': f'{T4}/runs/diag/MH05_hop_r05_rep'}),
        'V1_01_easy': ('V101', {'old': f'{R}/runs/clean/V1_01_easy', 'old_rep': f'{R}/runs/clean_rep/V1_01_easy', 'new_r05': f'{T4}/runs/passthrough/V1_01_easy',
        'hop_r1': f'{T4}/runs/diag/V101_hop_r1', 'nohop_r05': f'{T4}/runs/diag/V101_nohop_r05', 'hop_r05_rep': f'{T4}/runs/diag/V101_hop_r05_rep'})}
for seq, (_, runs) in sets.items():
    od, ate = {}, {}
    for k, r in runs.items():
        if not os.path.exists(f'{r}/rec') or not os.path.exists(f'{r}/run.json'):
            continue
        if not os.path.exists(f'{r}/ate.json'):
            subprocess.run(['bash', '-c', f'source {R}/env.sh && {PY} {R}/scripts/eval_ate.py {r} {seq}'], capture_output=True)
        ate[k] = json.load(open(f'{r}/ate.json')).get('posyaw_ate_m')
        od[k] = read_rec(r)['odom']
    print(seq, 'ATE', {k: round(v, 3) for k, v in ate.items() if v})
    ks = list(od)
    print('  median aligned |dp| (row run vs column run) [m]:')
    print('  ' + ' ' * 12 + ' '.join(f'{k:>11s}' for k in ks))
    for a in ks:
        print('  ' + f'{a:12s}' + ' '.join(f'{aligned_diff(od[a][::10], od[b]):11.3f}' if a != b else f'{"-":>11s}' for b in ks))
