"""Shared helpers for Task 4: event classification (same definitions as scripts/evaluate.py events()) and run discovery."""
import glob
import json
import os

import numpy as np

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
T4 = f'{R}/task4'
VTH, MIN_WIN = 0.2, 20


def read_table(run):
    return np.genfromtxt(f'{run}/table.csv', delimiter=',', names=True)


DIV_V, DIV_HOLD_S = 2.0, 2.0   # divergence: body-frame velocity error > 2 m/s for >= 2 s (R5, PREREG_TASK4.md amendment 1)


def divergence_onset(t_rel, verr):
    """t_rel of the first window that starts a >= 2 s stretch with verr > 2 m/s (estimator lost); inf if none."""
    bad = verr > DIV_V
    n = int(round(DIV_HOLD_S / 0.1))
    if len(bad) < n:
        return float('inf')
    run = np.convolve(bad.astype(int), np.ones(n, int), mode='valid')  # run[k] = number of bad windows in k..k+n-1
    hit = np.flatnonzero(run >= n)
    return float(t_rel[hit[0]]) if len(hit) else float('inf')


def classify_events(run):
    """Per event of one run: type, params, degrading (failing window in [onset, end+5 s]), contaminated (failing window in
    the 3 s before onset), n_win. Excludes events with fewer than MIN_WIN windows (listed with 'excluded')."""
    T, sched = read_table(run), json.load(open(f'{run}/schedule.json'))
    y = T['verr'] > VTH
    div_t = divergence_onset(T['t_rel'], T['verr'])
    out = []
    for e in sched['events']:
        t_on, t_end = e['t_start'], e['t_start'] + e['duration']
        pre = (T['t_rel'] >= t_on - 3) & (T['t_rel'] < t_on)
        win = (T['t_rel'] >= t_on) & (T['t_rel'] < t_end + 5)
        row = dict(e, run=run, seq=sched['sequence'] if 'sequence' in sched else os.path.basename(run),
                   n_win=int(win.sum()), contaminated=bool(y[pre].any()), degrading=bool(y[win].any()),
                   max_verr=float(T['verr'][win].max()) if win.any() else float('nan'))
        row['excluded'] = row['n_win'] < MIN_WIN or t_on >= div_t   # events that start after the estimator was lost carry no information
        row['diverges'] = bool(t_on <= div_t < t_end + 5)
        row['div_t'] = div_t
        out.append(row)
    return out


def find_runs(root, need='table.csv'):
    return sorted(os.path.dirname(p) for p in glob.glob(f'{root}/**/{need}', recursive=True))
