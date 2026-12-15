#!/usr/bin/env python3
"""Pass-through control (PREREG_TASK4.md section 6): new harness, empty schedule (runs/passthrough/<seq>) vs the earlier
clean and clean_rep runs (runs/clean, runs/clean_rep; 1x, no IMU hop).  -> results/passthrough_check.json"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f'{os.path.dirname(os.path.dirname(os.path.abspath(__file__)))}/scripts')
from runio import read_rec  # noqa: E402
from t4lib import R, T4, read_table  # noqa: E402

SEQS = ['MH_01_easy', 'MH_02_easy', 'MH_03_medium', 'MH_04_difficult', 'MH_05_difficult', 'V1_01_easy', 'V1_02_medium', 'V1_03_difficult']


def aligned_diff(a, b):
    """Median 3D distance between two odometry position series after a 4-DoF (yaw+translation) fit of a onto b, at a's times."""
    i = np.clip(np.searchsorted(b[:, 0], a[:, 0]), 1, len(b) - 1)
    i = np.where(np.abs(b[i - 1, 0] - a[:, 0]) < np.abs(b[i, 0] - a[:, 0]), i - 1, i)
    ok = np.abs(b[i, 0] - a[:, 0]) < 0.01
    pa, pb = a[ok, 1:4], b[i[ok], 1:4]
    x, y = pa - pa.mean(0), pb - pb.mean(0)
    th = np.arctan2(np.sum(x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]), np.sum(x[:, 0] * y[:, 0] + x[:, 1] * y[:, 1]))
    c, s = np.cos(th), np.sin(th)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return float(np.median(np.linalg.norm(x @ Rz.T - y, axis=1)))


def ate(run):
    return json.load(open(f'{run}/ate.json'))['posyaw_ate_m']


def main():
    rows, passes = [], 0
    for s in SEQS:
        new, o1, o2 = f'{T4}/runs/clean/a/{s}', f'{R}/runs/clean/{s}', f'{R}/runs/clean_rep/{s}'
        if not os.path.exists(f'{new}/qc.json'):
            rows.append({'seq': s, 'missing': True}); continue
        an, a1, a2 = ate(new), ate(o1), ate(o2)
        on, od1, od2 = (read_rec(r)['odom'] for r in (new, o1, o2))
        d_old = aligned_diff(od1[::10], od2)
        d_new = min(aligned_diff(on[::10], od1), aligned_diff(on[::10], od2))
        cv = {k: float(np.median(read_table(r)['cov_v'])) for k, r in (('new', new), ('old', o1), ('old_rep', o2))}
        ratio = cv['new'] / np.mean([cv['old'], cv['old_rep']])
        a_ok = abs(an - (a1 + a2) / 2) <= max(0.05, 2 * abs(a1 - a2))
        p_ok = d_new <= max(0.05, 2 * d_old)
        c_ok = 0.8 <= ratio <= 1.25
        rows.append({'seq': s, 'ate_new': an, 'ate_old': a1, 'ate_old_rep': a2, 'pos_diff_new_old': d_new, 'pos_diff_old_old_rep': d_old,
                     'cov_v_ratio': ratio, 'ok_ate': bool(a_ok), 'ok_pos': bool(p_ok), 'ok_cov': bool(c_ok), 'ok_all': bool(a_ok and p_ok and c_ok)})
    n_ok = sum(r.get('ok_all', False) for r in rows)
    res = {'new_run': 'runs/clean/a (final harness, rate 0.33)', 'rows': rows, 'n_ok': n_ok, 'n': sum(not r.get('missing') for r in rows), 'passes': bool(n_ok >= 7)}
    json.dump(res, open(f'{T4}/results/passthrough_check.json', 'w'), indent=1)
    for r in rows:
        print(r)
    print('pass-through control:', 'PASS' if res['passes'] else 'FAIL', f'({n_ok}/{res["n"]})')


if __name__ == '__main__':
    main()
