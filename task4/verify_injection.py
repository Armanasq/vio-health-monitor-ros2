#!/usr/bin/env python3
"""Evidence that the scheduled events were applied: rows per event in the injector logs vs duration x rate; for imu_bias the IMU log rows;
for time_offset the shift of the recorded OpenVINS stamps is not checked here (see test_injectors_e2e.py).  -> results/injection_check.json"""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from t4lib import T4  # noqa: E402

bad, n_ev = [], 0
per = {}
for p in sorted(glob.glob(f'{T4}/runs/*/**/schedule.json', recursive=True)):
    run = os.path.dirname(p)
    if any(k in run for k in ('_invalid', '/diag/', '/passthrough/')) or not os.path.exists(f'{run}/qc.json'):
        continue
    sch = json.load(open(p))
    img = np.genfromtxt(f'{run}/injector_log.csv', delimiter=',', skip_header=1, dtype=None, encoding=None, usecols=(2, 3, 4))
    imu = np.genfromtxt(f'{run}/imu_injector_log.csv', delimiter=',', skip_header=1, dtype=None, encoding=None, usecols=(2, 3, 4))
    for e in sch['events']:
        n_ev += 1
        if e['type'] == 'imu_bias':
            rows = [r for r in imu if r[0] == e['id'] and r[2] == 'bias']
            exp = e['duration'] * 200
        else:
            rows = [r for r in img if r[0] == e['id']]
            if e['type'] == 'blackout':
                pass
            exp = e['duration'] * 20
        ok = abs(len(rows) - exp) <= 0.06 * exp + 2
        per.setdefault(e['type'], [0, 0])
        per[e['type']][0] += 1
        per[e['type']][1] += int(ok)
        if not ok:
            bad.append((run.split('runs/')[1], e['id'], e['type'], len(rows), exp))
json.dump({'events_checked': n_ev, 'per_type_[checked, ok]': per, 'not_ok': bad}, open(f'{T4}/results/injection_check.json', 'w'), indent=1)
print(n_ev, 'events checked', per, 'not ok:', bad[:10])
