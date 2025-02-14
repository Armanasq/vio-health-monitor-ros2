#!/usr/bin/env python3
"""Tilt accuracy of each IMU-only reference on the RAW EuRoC IMU (as the monitor sees it), vs GT
(config/sequences.json GT choice), for three gyro-bias treatments:
  raw       no correction
  preflight mean gyro of the first 2 s (the monitor's setting; independent of VIO and GT)
  gt_bias   GT-estimated gyro bias subtracted (oracle; this is how the RIANN/TG-DCM benchmark HDF5 was prepared)
Evaluated over the part of the sequence the replay covers (after the bag start offset), causal streaming.
Also: estimator (OpenVINS) tilt error from clean runs if available. -> results/reference_accuracy.json"""
import json
import os
import sys

import numpy as np

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(R, 'ws', 'src', 'estimator_health', 'estimator_health'))
from attitude import OnnxGru, Mahony, Vqf, tilt_err_deg  # noqa: E402


def interp_q(tq, q, t):
    i = np.clip(np.searchsorted(tq, t), 1, len(tq) - 1)
    j = np.where(np.abs(tq[i - 1] - t) < np.abs(tq[i] - t), i - 1, i)
    return q[j], np.abs(tq[j] - t) < 0.006


def run_ref(name, acc, gyr):
    f = Mahony() if name == 'mahony' else Vqf(0.005) if name == 'vqf' else OnnxGru(name)
    return np.array([f.step(acc[i], gyr[i], 0.005) for i in range(len(acc))])


def main(seqs=None):
    meta = json.load(open(f'{R}/config/sequences.json'))
    out = json.load(open(f'{R}/results/reference_accuracy.json')) if os.path.exists(f'{R}/results/reference_accuracy.json') else {}
    for seq in seqs or meta:
        m = meta[seq]
        imu = np.loadtxt(f'{R}/data/euroc/{seq}/mav0/imu0/data.csv', delimiter=',', comments='#')
        g = np.loadtxt(f'{R}/{m["gt_file"]}', delimiter=',', comments='#')
        t, gyr, acc = imu[:, 0] * 1e-9, imu[:, 1:4], imu[:, 4:7]
        tg, qg = g[:, 0] * 1e-9, g[:, 4:8]
        bw_gt = np.column_stack([np.interp(t, tg, g[:, 11 + k]) for k in range(3)])
        t_eval0 = t[0] + m['start_offset_s'] + 5.0  # replayed part (+5 s settle)
        res = {}
        for bias_mode, b in [('raw', 0.0), ('preflight', np.array(m['gyro_bias_preflight'])), ('gt_bias', bw_gt)]:
            for name in ('mahony', 'vqf', 'riann', 'tg_dcm'):
                # the replay (and so the monitor) starts at the bag start offset: start the filter there too
                s = t >= t[0] + m['start_offset_s']
                q = run_ref(name, acc[s], (gyr - b)[s])
                qgt, ok = interp_q(tg, qg, t[s])
                ev = ok & (t[s] >= t_eval0)
                e = tilt_err_deg(q[ev], qgt[ev])
                res[f'{name}/{bias_mode}'] = {'rmse_deg': float(np.sqrt(np.mean(e ** 2))), 'p50_deg': float(np.median(e)),
                                              'p95_deg': float(np.percentile(e, 95))}
        out[seq] = res
        print(seq, {k: round(v['rmse_deg'], 2) for k, v in res.items()}, flush=True)
        json.dump(out, open(f'{R}/results/reference_accuracy.json', 'w'), indent=1)


if __name__ == '__main__':
    main(sys.argv[1:] or None)
