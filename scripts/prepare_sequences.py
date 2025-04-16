#!/usr/bin/env python3
"""Per-sequence metadata (config/sequences.json) + GT files in TUM format (data/gt/<SEQ>.tum, for evo).
* start_offset_s: bag start offset from OpenVINS' run_ros_eth.sh
* gyro_bias_preflight: mean raw gyro over the first 2.0 s of the recording (the MAV sits on the ground before
  take-off; a standard pre-flight calibration). Independent of the VIO and of the ground truth.
* GT: EuRoC state_groundtruth_estimate0 (IMU frame), except V1_01_easy, whose orientation the OpenVINS docs
  report as inaccurate: there the OpenVINS-recomputed GT (open_vins/ov_data/euroc_mav/V1_01_easy.csv) is used."""
import hashlib
import json
import os
import sys

import numpy as np

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(R, 'scripts'))
from make_schedules import SEQS  # noqa: E402


def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 22), b''):
            h.update(b)
    return h.hexdigest()


def main():
    out = {}
    os.makedirs(f'{R}/data/gt', exist_ok=True)
    for seq, off in SEQS.items():
        m = f'{R}/data/euroc/{seq}/mav0'
        if not os.path.isdir(m):
            continue
        imu = np.loadtxt(f'{m}/imu0/data.csv', delimiter=',', comments='#')
        first = imu[:, 0] < imu[0, 0] + 2.0e9
        gt_path = (f'{R}/ws/src/open_vins/ov_data/euroc_mav/V1_01_easy.csv' if seq == 'V1_01_easy'
                   else f'{m}/state_groundtruth_estimate0/data.csv')
        g = np.loadtxt(gt_path, delimiter=',', comments='#')
        tum = np.column_stack([g[:, 0] * 1e-9, g[:, 1:4], g[:, 5:8], g[:, 4]])  # t x y z qx qy qz qw
        np.savetxt(f'{R}/data/gt/{seq}.tum', tum, fmt='%.9f')
        cam_t0 = int(open(f'{m}/cam0/data.csv').read().splitlines()[1].split(',')[0])
        out[seq] = {'start_offset_s': off, 't0_ns': cam_t0, 'gyro_bias_preflight': imu[first, 1:4].mean(0).round(6).tolist(),
                    'gyro_std_preflight': imu[first, 1:4].std(0).round(5).tolist(),
                    'gt_file': os.path.relpath(gt_path, R), 'gt_sha256': sha(gt_path),
                    'imu_sha256': sha(f'{m}/imu0/data.csv'),
                    'gt_bias_w_mean': g[:, 11:14].mean(0).round(6).tolist()}
        print(seq, out[seq]['gyro_bias_preflight'], 'GT b_w', out[seq]['gt_bias_w_mean'])
    os.makedirs(f'{R}/config', exist_ok=True)
    json.dump(out, open(f'{R}/config/sequences.json', 'w'), indent=1)


if __name__ == '__main__':
    main()
