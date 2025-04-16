#!/usr/bin/env python3
"""Offline replay of the SAME MonitorCore on a run's recorded inputs (raw IMU from the dataset + recorded
/ov_msckf/odomimu), in timestamp order, for ablations and an online/offline equivalence check.
Feature counts are taken from the online log (not recorded separately).
usage: offline_monitor.py RUN_DIR SEQ VARIANT   VARIANT in: same | dec2 | dec4 | rawbias | gtbias
-> RUN_DIR/ablation_<VARIANT>/monitor_log.csv and table.csv"""
import json
import os
import sys

import numpy as np

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(R, 'scripts'))
sys.path.insert(0, os.path.join(R, 'ws', 'src', 'estimator_health', 'estimator_health'))
from monitor import MonitorCore  # noqa: E402
from runio import read_csv, read_rec  # noqa: E402
import labels  # noqa: E402


def main(run, seq, variant):
    meta = json.load(open(f'{R}/config/sequences.json'))[seq]
    imu = np.loadtxt(f'{R}/data/euroc/{seq}/mav0/imu0/data.csv', delimiter=',', comments='#')
    od = read_rec(run)['odom']
    online = read_csv(os.path.join(run, 'monitor_log.csv'))
    bias = np.array(meta['gyro_bias_preflight'])
    dec = 1
    if variant == 'rawbias':
        bias = np.zeros(3)
    elif variant == 'gtbias':
        bias = np.array(meta['gt_bias_w_mean'])
    elif variant.startswith('dec'):
        dec = int(variant[3:])
    core = MonitorCore(gyro_bias=bias, imu_decimate=dec)
    ti = imu[:, 0] * 1e-9
    t_start = ti[0] + meta['start_offset_s']  # the replay starts at the bag start offset; the monitor saw IMU from there
    i = np.searchsorted(ti, t_start)
    rows, last = [], -1e9
    nf_t = online['t']
    for k in range(len(od)):
        t = od[k, 0]
        while i < len(ti) and ti[i] <= t + 1e-6:
            core.on_imu(ti[i], imu[i, 4:7], imu[i, 1:4])
            i += 1
        j = np.searchsorted(nf_t, t, side='right') - 1
        if j >= 0:
            core.on_features(online['nfeat_msckf'][j], 'msckf')
            core.on_features(online['nfeat_slam'][j], 'slam')
        s = core.on_odom(t, od[k, 4:8], od[k, 8:11], od[k, 11:47].reshape(6, 6), od[k, 47:83].reshape(6, 6))
        if t - last >= 0.05 - 1e-4:
            last = t
            rows.append(s)
    out = os.path.join(run, f'ablation_{variant}')
    os.makedirs(out, exist_ok=True)
    keys = list(rows[0])
    with open(f'{out}/monitor_log.csv', 'w') as f:
        f.write(','.join(keys) + '\n')
        for r in rows:
            f.write(','.join(f'{r[k]:.17g}' for k in keys) + '\n')
    labels.build(run, seq, f'{out}/monitor_log.csv', f'{out}/table.csv')
    print('ok', run, variant, len(rows))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3])
