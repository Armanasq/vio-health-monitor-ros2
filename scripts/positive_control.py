#!/usr/bin/env python3
"""Positive control (descriptive, added after pre-registration; does not touch H1-H3): does the tilt monitor detect an
estimator attitude fault when one exists?  On every clean run, the recorded OpenVINS orientation is rotated about a
random horizontal axis by a tilt fault of magnitude m (step, held 5 s) at onsets every 20 s; the IMU-only references
are re-run causally on the raw IMU (pre-flight gyro bias, as online). Threshold per reference = the pre-registered
conformal 1.5 % quantile of tilt_<ref> on calibration clean runs. Output: detection rate and median delay vs m.
-> results/positive_control.json"""
import glob
import json
import os
import sys

import numpy as np

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(R, 'scripts'))
sys.path.insert(0, os.path.join(R, 'ws', 'src', 'estimator_health', 'estimator_health'))
from attitude import make_reference, qmul, tilt_err_deg  # noqa: E402
from evaluate import CALIB, col, conformal_threshold, load  # noqa: E402
from runio import read_rec  # noqa: E402

REFS = ['mahony', 'vqf', 'riann', 'tg_dcm']
MAGS = [0.0, 0.5, 1.0, 2.0, 3.0, 5.0]  # 0.0 = no fault: false-alarm baseline of the same windows
HOLD, EVERY = 5.0, 20.0


def ref_at_odom(run, seq):
    meta = json.load(open(f'{R}/config/sequences.json'))[seq]
    imu = np.loadtxt(f'{R}/data/euroc/{seq}/mav0/imu0/data.csv', delimiter=',', comments='#')
    od = read_rec(run)['odom']
    keep = np.arange(0, len(od), 10)  # 20 Hz
    od = od[keep]
    ti = imu[:, 0] * 1e-9
    i = np.searchsorted(ti, ti[0] + meta['start_offset_s'])
    b = np.array(meta['gyro_bias_preflight'])
    refs = {r: make_reference(r, 0.005) for r in REFS}
    out = {r: np.zeros((len(od), 4)) for r in REFS}
    q = {r: np.array([1.0, 0, 0, 0]) for r in REFS}
    for k, t in enumerate(od[:, 0]):
        while i < len(ti) and ti[i] <= t + 1e-6:
            for r, f in refs.items():
                q[r] = f.step(imu[i, 4:7], imu[i, 1:4] - b, 0.005)
            i += 1
        for r in REFS:
            out[r][k] = q[r]
    return od[:, 0], od[:, 4:8], out


def main():
    runs = load(['clean'])
    cal_clean = [r for r in runs if r['seq'] in CALIB]
    thr = {r: conformal_threshold(np.concatenate([col(x['T'], f'tilt_{r}') for x in cal_clean])) for r in REFS}
    rng = np.random.default_rng(0)
    res = {m: {r: {'det': 0, 'n': 0, 'delays': []} for r in REFS} for m in MAGS}
    for run in runs:
        t, qe, qr = ref_at_odom(f'{R}/runs/{run["run"]}', run['seq'])
        for t_on in np.arange(t[0] + 20.0, t[-1] - HOLD - 1, EVERY):
            w = (t >= t_on) & (t < t_on + HOLD)
            ax = rng.normal(size=2)
            ax = np.r_[ax / np.linalg.norm(ax), 0.0]
            for m in MAGS:
                a = np.radians(m)
                dq = np.r_[np.cos(a / 2), np.sin(a / 2) * ax]
                qf = np.array([qmul(q, dq) for q in qe[w]])  # body-frame tilt perturbation
                for r in REFS:
                    s = tilt_err_deg(qf, qr[r][w])
                    hit = s > thr[r]
                    res[m][r]['n'] += 1
                    if hit.any():
                        res[m][r]['det'] += 1
                        res[m][r]['delays'].append(float(t[w][np.argmax(hit)] - t_on))
    out = {'thresholds_deg': thr, 'hold_s': HOLD, 'runs': [r['run'] for r in runs], 'by_magnitude_deg': {}}
    for m in MAGS:
        out['by_magnitude_deg'][str(m)] = {r: {'n': v['n'], 'detection_rate': v['det'] / max(v['n'], 1),
                                              'median_delay_s': float(np.median(v['delays'])) if v['delays'] else None}
                                          for r, v in res[m].items()}
    json.dump(out, open(f'{R}/results/positive_control.json', 'w'), indent=1)
    print(json.dumps(out['thresholds_deg']))
    for m in MAGS:
        print(m, {r: round(v['detection_rate'], 2) for r, v in out['by_magnitude_deg'][str(m)].items()})


if __name__ == '__main__':
    main()
