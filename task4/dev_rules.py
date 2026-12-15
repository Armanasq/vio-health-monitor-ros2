#!/usr/bin/env python3
"""Rules R1-R4 of PREREG_TASK4.md section 5, applied mechanically to the dev events (V1, seeds 101-104).
usage: dev_rules.py  -> task4/params_test.json, task4/results/dev_rules_report.json"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from t4lib import T4, classify_events, find_runs  # noqa: E402

TYPES = ['blackout', 'blur', 'time_offset', 'extrinsic', 'imu_bias']


def events(cfg):
    ev = []
    for run in find_runs(f'{T4}/runs/dev/{cfg}'):
        ev += [e for e in classify_events(run) if not e['contaminated'] and not e['excluded']]
    return ev


def yld(ev):
    return (sum(e['degrading'] for e in ev) / len(ev)) if ev else float('nan'), len(ev)


def main():
    E = {c: events(c) for c in ('default', 'nocalib')}
    rep = {'n_events': {c: len(v) for c, v in E.items()}}
    cal = lambda c: [e for e in E[c] if e['type'] in ('time_offset', 'extrinsic')]  # noqa: E731
    y_def, y_nc = yld(cal('default'))[0], yld(cal('nocalib'))[0]
    cfg = 'nocalib' if (y_def < 0.25 and y_nc >= y_def + 0.15) else 'default'
    rep['R1'] = {'y_default': y_def, 'y_nocalib': y_nc, 'chosen': cfg}
    ev = E[cfg]
    prm = {'name': 'test', 'config': cfg, 'types': {}, 'durations': {}, 'gap': [12.0, 16.0], 'last_types': {}}
    rep['by_type'] = {}
    for t in TYPES:
        y, n = yld([e for e in ev if e['type'] == t])
        ndeg = sum(e['degrading'] for e in ev if e['type'] == t)
        rep['by_type'][t] = {'yield': y, 'n': n, 'n_degrading': ndeg}
        prm['durations'][t] = [8, 12] if (not np.isfinite(y) or y < 0.35) else [4, 8]       # R2
        w = int(np.clip(round(0.4 / max(y if np.isfinite(y) else 0.1, 0.1)), 1, 4))         # R4
        if n >= 5 and ndeg == 0:
            w = 1
        ndiv = sum(e['diverges'] for e in ev if e['type'] == t)
        rep['by_type'][t].update(n_diverging=ndiv, divergence_rate=(ndiv / n if n else float('nan')))
        prm['types'][t] = w
    destructive = [t for t in TYPES if rep['by_type'][t]['n'] >= 3 and rep['by_type'][t]['divergence_rate'] >= 0.5]   # R6
    for t in destructive:                       # at most one per run, as its final event, total probability 0.35 per run
        prm['last_types'][t] = round(0.35 / len(destructive), 4)
        del prm['types'][t]
    rep['R6_destructive'] = destructive
    bands = {}
    for b in 'ABC':
        yb, nb = yld([e for e in ev if e['type'] == 'blur' and e.get('band') == b])
        bands[b] = {'yield': yb, 'n': nb}
    rep['blur_bands'] = bands
    ok = [b for b in 'ABC' if bands[b]['n'] >= 1 and bands[b]['yield'] >= 0.15]               # R3' (amended: all bands that degraded on dev)
    prm['blur_bands'] = ok if ok else ['C']
    json.dump(prm, open(f'{T4}/params_test.json', 'w'), indent=1)
    os.makedirs(f'{T4}/results', exist_ok=True)
    json.dump(rep, open(f'{T4}/results/dev_rules_report.json', 'w'), indent=1, default=float)
    print(json.dumps(rep, indent=1, default=float)); print(json.dumps(prm))


if __name__ == '__main__':
    main()
