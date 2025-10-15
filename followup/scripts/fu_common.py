"""Shared loaders for the POST-HOC / EXPLORATORY follow-up (not part of the pre-registered evaluation).
Reads only files already on disk: runs/<kind>/<seq>/rec (rosbag2), monitor_log.csv, schedule.json, EuRoC ASL GT + IMU.
Caches the recorded odometry per run in followup/cache/<kind>__<seq>.npz."""
import glob
import json
import os
import sys

import numpy as np

R = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
F = os.path.join(R, 'followup')
sys.path.insert(0, os.path.join(R, 'scripts'))
from runio import read_rec, read_csv, load_schedule  # noqa: E402

CALIB = ['V1_01_easy', 'V1_02_medium', 'V1_03_difficult']
TEST = ['MH_01_easy', 'MH_02_easy', 'MH_03_medium', 'MH_04_difficult', 'MH_05_difficult']
KINDS = ['clean', 'clean_rep', 'seed1', 'seed2']
SEQS = json.load(open(f'{R}/config/sequences.json'))
G = np.array([0, 0, 9.81])  # OpenVINS default gravity magnitude (estimator_config gravity_mag)


def runs(kinds=KINDS):
    return [(k, os.path.basename(p)) for k in kinds for p in sorted(glob.glob(f'{R}/runs/{k}/*'))
            if os.path.isdir(p) and os.path.exists(f'{p}/table.csv')]


def quat_to_R(q):
    """wxyz (Hamilton, body->world) -> R (n,3,3)."""
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def load_run(kind, seq):
    c = f'{F}/cache/{kind}__{seq}.npz'
    if not os.path.exists(c):
        rec = read_rec(f'{R}/runs/{kind}/{seq}')
        np.savez_compressed(c, odom=rec['odom'], pose=rec['pose'])
    d = dict(np.load(c))
    d['mon'] = read_csv(f'{R}/runs/{kind}/{seq}/monitor_log.csv')
    d['sched'] = load_schedule(f'{R}/runs/{kind}/{seq}')
    d['table'] = np.genfromtxt(f'{R}/runs/{kind}/{seq}/table.csv', delimiter=',', names=True)
    d['t0'] = (d['sched'].get('t0_ns') or SEQS[seq]['t0_ns']) * 1e-9
    return d


def load_gt(seq):
    """t, p (world), q wxyz (body->world), v (world), b_w, b_a."""
    g = np.loadtxt(f'{R}/{SEQS[seq]["gt_file"]}', delimiter=',', comments='#')
    out = {'t': g[:, 0] * 1e-9, 'p': g[:, 1:4], 'q': g[:, 4:8], 'v': g[:, 8:11]}
    if g.shape[1] >= 17:
        out['bw'], out['ba'] = g[:, 11:14], g[:, 14:17]
    return out


def load_imu(seq):
    a = np.loadtxt(f'{R}/data/euroc/{seq}/mav0/imu0/data.csv', delimiter=',', comments='#')
    return a[:, 0] * 1e-9, a[:, 1:4], a[:, 4:7]


def nearest(tq, t):
    i = np.clip(np.searchsorted(tq, t), 1, len(tq) - 1)
    return np.where(np.abs(tq[i - 1] - t) < np.abs(tq[i] - t), i - 1, i)


def save(name, obj):
    obj = {'NOTE': 'POST-HOC / EXPLORATORY follow-up analysis, not part of the pre-registered evaluation', **obj}
    json.dump(obj, open(f'{F}/results/{name}.json', 'w'), indent=1, default=float)


if __name__ == '__main__':
    rr = runs()
    print(len(rr), 'runs')
    for k, s in rr:
        d = load_run(k, s)
        print(k, s, d['odom'].shape, d['pose'].shape)
