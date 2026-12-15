#!/usr/bin/env python3
"""Task 4 schedule generator (seeded; schedules are committed before the runs they drive).
usage: make_schedules_t4.py PARAMS.json DATA_ROOT OUT_ROOT SEED [SEED ...] [--seqs A,B,C]
Per sequence: first event >= bag start offset + 25 s (+ U(0,3)), then each event is followed by U(gap) s of clean data;
the type order is a seeded concatenation of permutations of the weighted type multiset; the last event ends >= 10 s
before the end of the sequence.  Output: OUT_ROOT/seed<k>/<SEQ>.json (same JSON as the earlier study + type fields)."""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from make_schedules import SEQS, cam_span  # noqa: E402  (bag start offsets, camera span: reused, not copied)

DT_MS = [-50, -30, -10, 10, 30, 50]
ANGLES = [1, 2, 3, 4, 5]
GYRO_RPS, ACC_MPS2 = [0.01, 0.02, 0.05], [0.1, 0.2, 0.5]
BLUR_BANDS = {'A': (35, 60), 'B': (80, 120), 'C': (150, 200)}


def unit(rng):
    v = rng.normal(size=3)
    return [round(float(x), 5) for x in v / np.linalg.norm(v)]


def make_event(typ, rng, prm):
    e = {'type': typ}
    if typ == 'blur':
        band = str(rng.choice(prm.get('blur_bands', ['A'])))
        lo, hi = BLUR_BANDS[band]
        e.update(band=band, length_px=int(rng.integers(lo, hi + 1)), angle_deg=round(float(rng.uniform(0, 180)), 1))
    elif typ == 'time_offset':
        e.update(dt_ms=int(rng.choice(DT_MS)))
    elif typ == 'extrinsic':
        e.update(angle_deg=int(rng.choice(ANGLES)), axis_imu=unit(rng), ramp_s=1.5)
    elif typ == 'imu_bias':
        mode = str(rng.choice(['gyro', 'accel', 'both']))
        e.update(mode=mode, gyro_step=[0.0] * 3, accel_step=[0.0] * 3)
        if mode in ('gyro', 'both'):
            e['gyro_step'] = [round(float(rng.choice(GYRO_RPS)) * x, 5) for x in unit(rng)]
        if mode in ('accel', 'both'):
            e['accel_step'] = [round(float(rng.choice(ACC_MPS2)) * x, 5) for x in unit(rng)]
    elif typ == 'drop':
        e.update(p_drop=1.0)
    elif typ == 'lowcontrast':
        e.update(contrast=0.05, noise_std=6.0)
    return e


def make(seq, t0, dur, off, seed, prm):
    rng = np.random.default_rng([seed, sum(map(ord, seq)), 4])
    multiset = [t for t, w in prm['types'].items() for _ in range(int(w))]
    last = prm.get('last_types', {})  # destructive types (R6): at most one per run, always the final event, with probability p
    order = []
    t, ev = off + 25.0 + rng.uniform(0, 3), []
    has_last = bool(last) and rng.random() < sum(last.values())   # R6: decided first so that the regular events leave room for it
    reserve = (max(max(prm['durations'][k]) for k in last) + prm.get('gap', [12.0, 16.0])[1]) if has_last else 0.0
    while True:
        if not order:
            order = list(rng.permutation(multiset))
        typ = str(order.pop(0))
        d = float(rng.choice(prm['durations'][typ]))
        if t + d > dur - 10.0 - reserve:
            break
        e = {'id': len(ev), 't_start': round(float(t), 3), 'duration': d}
        e.update(make_event(typ, rng, prm))
        ev.append(e)
        t += d + rng.uniform(*prm.get('gap', [12.0, 16.0]))
    if has_last:  # R6: the destructive event closes the run (the estimator rarely recovers from it)
        typ = str(rng.choice(list(last), p=np.array(list(last.values())) / sum(last.values())))
        d = float(rng.choice(prm['durations'][typ]))
        if t + d <= dur - 10.0:
            e = {'id': len(ev), 't_start': round(float(t), 3), 'duration': d}
            e.update(make_event(typ, rng, prm))
            ev.append(e)
    return {'sequence': seq, 't0_ns': t0, 'seed': seed, 'bag_start_offset_s': off, 'sequence_duration_s': dur,
            'params': prm.get('name', ''), 'events': ev}


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    seqs = next((a.split('=')[1] for a in sys.argv if a.startswith('--seqs=')), None)
    prm, data_root, out_root, seeds = json.load(open(args[0])), args[1], args[2], [int(s) for s in args[3:]]
    for seed in seeds:
        for seq, off in SEQS.items():
            if (seqs and seq not in seqs.split(',')) or not os.path.isdir(os.path.join(data_root, seq)):
                continue
            t0, dur = cam_span(os.path.join(data_root, seq))
            s = make(seq, t0, dur, off, seed, prm)
            os.makedirs(f'{out_root}/seed{seed}', exist_ok=True)
            json.dump(s, open(f'{out_root}/seed{seed}/{seq}.json', 'w'), indent=1)
            print(seed, seq, len(s['events']), ' '.join(f"{e['type'][:4]}{e['duration']:.0f}" for e in s['events']))
