#!/usr/bin/env python3
"""Per-run label/signal table on a common 10 Hz grid (0.1 s windows, as Lanegger et al.).
Labels from GT (no trajectory alignment needed):
  verr   body-frame velocity error |v_est - R_gt^T v_gt| [m/s] at the window end
  rpe1   1-s relative translation error |R_gt(t-1)^T dp_gt - R_est(t-1)^T dp_est| [m]
  tilt_est_gt  estimator tilt error vs GT [deg] (the 'oracle' tilt signal)
Signals: the monitor's online log (nearest row at or before the grid time = causal), plus causal derived signals
(computed from past samples only):
  dcov_p   log(cov_p(t) / cov_p(t-1 s))      covariance growth
  tiltx_<ref>  tilt_<ref>(t) - median(tilt_<ref> over [t-20 s, t-1 s])  baseline-removed tilt disagreement
  neg_nfeat_slam, neg_nfeat_msckf  (fewer features = worse)
Injection label: inj = 1 while an injected event is active, with event id/type.
usage: labels.py RUN_DIR SEQ  -> RUN_DIR/table.csv"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ws', 'src', 'estimator_health', 'estimator_health'))
from attitude import tilt_err_deg  # noqa: E402
from monitor import quat_to_R  # noqa: E402
from runio import read_csv, read_rec, load_schedule  # noqa: E402

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GRID = 0.1


def gt_full(seq):
    import json
    m = json.load(open(f'{R}/config/sequences.json'))[seq]
    g = np.loadtxt(f'{R}/{m["gt_file"]}', delimiter=',', comments='#')
    return g[:, 0] * 1e-9, g[:, 1:4], g[:, 4:8], g[:, 8:11]


def nearest(tq, t):
    i = np.clip(np.searchsorted(tq, t), 1, len(tq) - 1)
    return np.where(np.abs(tq[i - 1] - t) < np.abs(tq[i] - t), i - 1, i)


def causal_idx(tq, t):
    return np.searchsorted(tq, t + 1e-6, side='right') - 1  # last sample at or before t


def build(run, seq, mon_path=None, out_path=None):
    rec = read_rec(run)
    od = rec['odom']
    mon = read_csv(mon_path or os.path.join(run, 'monitor_log.csv'))
    sched = load_schedule(run)
    tg, pg, qg, vg = gt_full(seq)
    to = od[:, 0]
    import json
    t0 = (sched.get('t0_ns') or json.load(open(f'{R}/config/sequences.json'))[seq]['t0_ns']) * 1e-9
    grid = np.arange(np.ceil(to[0] / GRID) * GRID + 1.0, to[-1], GRID)
    grid = grid[(grid > tg[0] + 1.0) & (grid < tg[-1])]
    io = nearest(to, grid)
    ok = np.abs(to[io] - grid) < 0.02
    grid, io = grid[ok], io[ok]
    ig = nearest(tg, grid)
    ok = np.abs(tg[ig] - grid) < 0.06  # V1_01 GT is 20 Hz
    grid, io, ig = grid[ok], io[ok], ig[ok]
    T = {'t': grid}
    T['t_rel'] = grid - t0
    q_est, p_est, v_est = od[io, 4:8], od[io, 1:4], od[io, 8:11]
    Rg = np.array([quat_to_R(q) for q in qg[ig]])
    T['verr'] = np.linalg.norm(v_est - np.einsum('nji,nj->ni', Rg, vg[ig]), axis=1)
    io1, ig1 = nearest(to, grid - 1.0), nearest(tg, grid - 1.0)
    Re1 = np.array([quat_to_R(q) for q in od[io1, 4:8]])
    Rg1 = np.array([quat_to_R(q) for q in qg[ig1]])
    dpe = np.einsum('nji,nj->ni', Re1, p_est - od[io1, 1:4])
    dpg = np.einsum('nji,nj->ni', Rg1, pg[ig] - pg[ig1])
    T['rpe1'] = np.linalg.norm(dpe - dpg, axis=1)
    T['tilt_est_gt'] = tilt_err_deg(q_est, qg[ig])
    # monitor signals (causal: last row at or before grid time)
    im = causal_idx(mon['t'], grid)
    valid = im >= 0
    for k, v in mon.items():
        if k in ('t', 'wall') or v.dtype.kind not in 'fi':
            continue
        T[k] = np.where(valid, v[np.maximum(im, 0)], np.nan)
    tm, cp = mon['t'], mon['cov_p']
    im1 = causal_idx(tm, grid - 1.0)
    T['dcov_p'] = np.where(im1 >= 0, np.log(T['cov_p'] / cp[np.maximum(im1, 0)]), np.nan)
    for k in [c for c in mon if c.startswith('tilt_')]:
        x = mon[k]
        base = np.full(len(grid), np.nan)
        for n, t in enumerate(grid):
            a, b = np.searchsorted(tm, t - 20.0), np.searchsorted(tm, t - 1.0)
            if b - a >= 50:
                base[n] = np.nanmedian(x[a:b])
        T['tiltx_' + k[5:]] = T[k] - base
    for k in ('nfeat_slam', 'nfeat_msckf'):
        if k in T:
            T['neg_' + k] = -T[k]
    inj = np.zeros(len(grid), int)
    eid = np.full(len(grid), -1)
    for e in sched['events']:
        a = (T['t_rel'] >= e['t_start']) & (T['t_rel'] < e['t_start'] + e['duration'])
        inj[a], eid[a] = 1, e['id']
    T['inj'], T['event_id'] = inj, eid
    keys = list(T)
    np.savetxt(out_path or os.path.join(run, 'table.csv'), np.column_stack([T[k] for k in keys]), delimiter=',',
               header=','.join(keys), comments='', fmt='%.17g')
    return T


if __name__ == '__main__':
    T = build(sys.argv[1], sys.argv[2])
    for k in ('verr', 'rpe1', 'tilt_est_gt'):
        print(k, 'median %.3f p95 %.3f max %.3f' % (np.median(T[k]), np.percentile(T[k], 95), T[k].max()))
