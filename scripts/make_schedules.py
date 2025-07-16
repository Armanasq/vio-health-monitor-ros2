#!/usr/bin/env python3
"""Generate the injection schedules in advance (seeded; committed before any injected run).
Per sequence: first event >= start_offset + 25 s (OpenVINS init + settle), then events separated by
12-18 s of clean data; type = seeded permutation cycling over the 5 types, duration in {1, 2, 4, 8} s;
last event ends >= 10 s before the end of the sequence.  Output: config/schedules/seed<k>/<SEQ>.json"""
import csv
import json
import os
import sys

import numpy as np

SEQS = {'MH_01_easy': 40, 'MH_02_easy': 35, 'MH_03_medium': 5, 'MH_04_difficult': 10, 'MH_05_difficult': 14,
        'V1_01_easy': 0, 'V1_02_medium': 0, 'V1_03_difficult': 0, 'V2_01_easy': 0, 'V2_02_medium': 0,
        'V2_03_difficult': 0}  # bag start offsets from OpenVINS' run_ros_eth.sh
TYPES = ['blackout', 'blur', 'lowcontrast', 'drop', 'freeze']
DURS = [1.0, 2.0, 4.0, 8.0]  # dev runs (figs/dev) showed <= 4 s events at the first magnitudes barely degrade OpenVINS


def cam_span(asl):
    with open(os.path.join(asl, 'mav0', 'cam0', 'data.csv')) as f:
        ts = [int(r[0]) for r in csv.reader(f) if r and not r[0].startswith('#')]
    return ts[0], (ts[-1] - ts[0]) * 1e-9


def make(seq, t0, dur, off, seed):
    rng = np.random.default_rng([seed, sum(map(ord, seq))])
    types = list(rng.permutation(TYPES))
    t, ev = off + 25.0 + rng.uniform(0, 3), []
    while True:
        d = float(rng.choice(DURS))
        if t + d > dur - 10.0:
            break
        e = {'id': len(ev), 'type': str(types[len(ev) % len(types)]), 't_start': round(float(t), 3), 'duration': d}
        if e['type'] == 'blur':
            e.update(length_px=int(rng.integers(35, 61)), angle_deg=round(float(rng.uniform(0, 180)), 1))
        elif e['type'] == 'lowcontrast':
            e.update(contrast=0.05, noise_std=6.0)
        elif e['type'] == 'drop':
            e.update(p_drop=1.0)
        ev.append(e)
        t += d + rng.uniform(12.0, 18.0)
    return {'sequence': seq, 't0_ns': t0, 'seed': seed, 'bag_start_offset_s': off, 'sequence_duration_s': dur,
            'events': ev}


def main(data_root, out_root, seed):
    for seq, off in SEQS.items():
        asl = os.path.join(data_root, seq)
        if not os.path.isdir(asl):
            print('skip (no data)', seq)
            continue
        t0, dur = cam_span(asl)
        s = make(seq, t0, dur, off, seed)
        os.makedirs(f'{out_root}/seed{seed}', exist_ok=True)
        json.dump(s, open(f'{out_root}/seed{seed}/{seq}.json', 'w'), indent=1)
        print(seq, len(s['events']), [(e['type'], e['duration']) for e in s['events']])
    clean = {'t0_ns': 0, 'seed': 0, 'events': []}
    json.dump(clean, open(f'{out_root}/clean.json', 'w'))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], int(sys.argv[3]))
