#!/usr/bin/env python3
"""Nominal accuracy of a run: ATE (RMSE, m) of /ov_msckf/poseimu vs GT with evo (SE3 Umeyama alignment, -a)
and with a position+yaw (4-DoF) alignment as used by OpenVINS' ov_eval ('posyaw').
usage: eval_ate.py RUN_DIR SEQ  -> RUN_DIR/ate.json"""
import json
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from runio import load_gt, read_rec  # noqa: E402

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def assoc(t_est, t_gt, tol=0.01):
    i = np.clip(np.searchsorted(t_gt, t_est), 1, len(t_gt) - 1)
    i = np.where(np.abs(t_gt[i - 1] - t_est) < np.abs(t_gt[i] - t_est), i - 1, i)
    ok = np.abs(t_gt[i] - t_est) < tol
    return ok, i[ok]


def posyaw_ate(pe, pg):
    """Align est to gt with yaw rotation + translation (least squares), return RMSE."""
    me, mg = pe.mean(0), pg.mean(0)
    a, b = pe - me, pg - mg
    H = a[:, :2].T @ b[:, :2]
    yaw = np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    c, s = np.cos(yaw), np.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    err = (Rz @ a.T).T - b
    return float(np.sqrt((err ** 2).sum(1).mean()))


def main(run, seq):
    rec = read_rec(run)
    pose = rec['pose']
    gt = load_gt(R, seq)
    est = os.path.join(run, 'est_poseimu.tum')
    np.savetxt(est, np.column_stack([pose[:, 0], pose[:, 1:4], pose[:, 5:8], pose[:, 4]]), fmt='%.9f')
    out = {'seq': seq, 'n_pose': int(len(pose))}
    if len(pose) < 10:
        out['error'] = 'no estimate'
    else:
        ok, gi = assoc(pose[:, 0], gt[:, 0])
        out['posyaw_ate_m'] = posyaw_ate(pose[ok, 1:4], gt[gi, 1:4])
        out['est_span_s'] = float(pose[-1, 0] - pose[0, 0])
        gt_len = float(np.linalg.norm(np.diff(gt[gi, 1:4], axis=0), axis=1).sum())
        out['traj_len_m'] = gt_len
        z = os.path.join(run, 'evo_ape.zip')
        if os.path.exists(z):
            os.remove(z)
        r = subprocess.run(['evo_ape', 'tum', os.path.join(R, 'data', 'gt', f'{seq}.tum'), est, '-a',
                            '--t_max_diff', '0.01', '--save_results', z, '--no_warnings'],
                           capture_output=True, text=True)
        for line in r.stdout.splitlines():
            if line.strip().startswith('rmse'):
                out['evo_se3_ate_rmse_m'] = float(line.split()[-1])
        out['evo_cmd'] = 'evo_ape tum gt est -a --t_max_diff 0.01'
    json.dump(out, open(os.path.join(run, 'ate.json'), 'w'), indent=1)
    print(json.dumps(out))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
