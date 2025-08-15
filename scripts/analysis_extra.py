#!/usr/bin/env python3
"""Descriptive analyses listed in PREREGISTRATION.md (no pass/fail):
 (1) ablations: AUROC of tilt signals with references re-run offline (IMU rate 100/50 Hz, raw gyro, GT-bias oracle)
 (2) online/offline equivalence of the monitor core
 (3) physics check: tilt error that would explain the velocity-error growth during outages, vs the estimator's
     actual tilt error and the references' noise floor
 (4) per-injection-type outcomes
 -> results/analysis_extra.json"""
import glob
import json
import os
import sys

import numpy as np
from sklearn.metrics import roc_auc_score

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(R, 'scripts'))
from evaluate import TEST, CALIB, VTH, col, load, conformal_threshold  # noqa: E402

G = 9.81


def ablation_auc(variant, sigs):
    ys, ss = [], {k: [] for k in sigs}
    for p in sorted(glob.glob(f'{R}/runs/*/*/ablation_{variant}/table.csv')):
        seq, kind = p.split('/')[-3], p.split('/')[-4]
        if seq not in TEST or kind == 'clean_rep':  # same run set as the pre-registered evaluation
            continue
        T = np.genfromtxt(p, delimiter=',', names=True)
        ys.append(T['verr'] > VTH)
        for k in sigs:
            ss[k].append(col(T, k))
    if not ys:
        return None
    y = np.concatenate(ys)
    return {k: float(roc_auc_score(y, np.concatenate(v))) for k, v in ss.items()} | {'n_windows': int(len(y))}


def per_seq_clean_tilt(variant=None):
    """Median / p95 of tilt_riann on clean runs per sequence (reference + estimator disagreement level)."""
    out = {}
    for p in sorted(glob.glob(f'{R}/runs/clean/*/' + (f'ablation_{variant}/' if variant else '') + 'table.csv')):
        seq = p.split('/')[-3 if variant else -2]
        T = np.genfromtxt(p, delimiter=',', names=True)
        x = T['tilt_riann'][np.isfinite(T['tilt_riann'])]
        out[seq] = {'p50': float(np.median(x)), 'p95': float(np.percentile(x, 95))}
    return out


def equivalence():
    out = []
    for p in sorted(glob.glob(f'{R}/runs/*/*/ablation_same/table.csv')):
        run = os.path.dirname(os.path.dirname(p))
        A = np.genfromtxt(f'{run}/table.csv', delimiter=',', names=True)
        B = np.genfromtxt(p, delimiter=',', names=True)
        n = min(len(A), len(B))
        d = {k: float(np.nanmax(np.abs(A[k][:n] - B[k][:n]))) for k in ('tilt_riann', 'tilt_tg_dcm', 'tilt_vqf', 'tilt_mahony', 'cov_p')}
        out.append({'run': os.path.relpath(run, R + '/runs')} | d)
    return out


def physics(runs):
    """Outage events (drop, blackout): OpenVINS propagates on the IMU only, so the body-frame velocity error grows at
    ~g*delta_theta (tilt error) + accelerometer-bias error. Implied tilt = slope / g."""
    ref_noise = {}
    clean = [r for r in runs if r['kind'] == 'clean']
    for k in ('tilt_riann', 'tilt_tg_dcm', 'tilt_vqf', 'tilt_mahony', 'tilt_est_gt'):
        x = np.concatenate([r['T'][k] for r in clean])
        x = x[np.isfinite(x)]
        ref_noise[k] = {'p50': float(np.median(x)), 'p95': float(np.percentile(x, 95))}
    ev = []
    for r in runs:
        if r['kind'] == 'clean':
            continue
        T = r['T']
        sched = json.load(open(f'{R}/runs/{r["run"]}/schedule.json'))
        for e in sched['events']:
            if e['type'] not in ('drop', 'blackout') or e['duration'] < 4:
                continue
            w = (T['t_rel'] >= e['t_start']) & (T['t_rel'] < e['t_start'] + e['duration'])
            if w.sum() < 20:
                continue
            slope = np.polyfit(T['t_rel'][w], T['verr'][w], 1)[0]
            ev.append({'run': r['run'], 'type': e['type'], 'duration': e['duration'],
                       'verr_slope_mps2': float(slope), 'implied_tilt_deg': float(np.degrees(max(slope, 0) / G)),
                       'est_tilt_err_max_deg': float(np.nanmax(T['tilt_est_gt'][w])),
                       'est_tilt_err_mean_deg': float(np.nanmean(T['tilt_est_gt'][w])),
                       'verr_end': float(T['verr'][w][-1])})
    return {'reference_noise_clean_deg': ref_noise, 'outage_events': ev,
            'median_implied_tilt_deg': float(np.median([e['implied_tilt_deg'] for e in ev])) if ev else None}


def by_type(runs, sigs, thr):
    out = {}
    for r in runs:
        if r['kind'] == 'clean' or r['seq'] not in TEST:
            continue
        T = r['T']
        sched = json.load(open(f'{R}/runs/{r["run"]}/schedule.json'))
        for e in sched['events']:
            w = (T['t_rel'] >= e['t_start']) & (T['t_rel'] < e['t_start'] + e['duration'] + 5)
            if w.sum() < 5:
                continue
            o = out.setdefault(e['type'], {'n': 0, 'max_verr': [], 'max_tilt_est_gt': [],
                                           **{f'det_{k}': 0 for k in sigs}})
            o['n'] += 1
            o['max_verr'].append(float(T['verr'][w].max()))
            o['max_tilt_est_gt'].append(float(np.nanmax(T['tilt_est_gt'][w])))
            for k in sigs:
                o[f'det_{k}'] += int((col(T, k)[w] > thr[k]).any())
    for o in out.values():
        o['median_max_verr'] = float(np.median(o.pop('max_verr')))
        o['median_max_tilt_est_gt'] = float(np.median(o.pop('max_tilt_est_gt')))
    return out


def main():
    runs = load()
    sigs = ['tilt_riann', 'tilt_tg_dcm', 'tilt_vqf', 'tilt_mahony', 'tiltx_riann', 'tiltn_riann']
    res = {'ablation': {v: ablation_auc(v, sigs) for v in ('same', 'dec2', 'dec4', 'rawbias', 'gtbias')},
           'online_offline_equivalence': equivalence(), 'physics': physics(runs),
           'clean_tilt_riann_by_seq_preflight': per_seq_clean_tilt(), 'clean_tilt_riann_by_seq_gtbias': per_seq_clean_tilt('gtbias')}
    cal_clean = [r for r in runs if r['kind'] == 'clean' and r['seq'] in CALIB]
    allsig = sigs + ['cov_p', 'dcov_p', 'neg_nfeat_slam', 'spec_p10', 'tilt_est_gt']
    thr = {k: conformal_threshold(np.concatenate([col(r['T'], k) for r in cal_clean])) for k in allsig}
    res['by_type_test'] = by_type(runs, allsig, thr)
    json.dump(res, open(f'{R}/results/analysis_extra.json', 'w'), indent=1)
    print(json.dumps({'ablation': res['ablation'], 'physics_median_implied_tilt': res['physics']['median_implied_tilt_deg'],
                      'ref_noise': res['physics']['reference_noise_clean_deg']}, indent=1))


if __name__ == '__main__':
    main()
