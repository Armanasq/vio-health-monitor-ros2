#!/usr/bin/env python3
"""Pre-registered evaluation (PREREGISTRATION.md). Reads runs/{clean,seed1,seed2}/<SEQ>/table.csv.
Writes results/eval.json, results/signal_table.csv, results/event_table.csv.
NaN signal values (e.g. spectral buffer not yet full) are treated as the lowest score (never flagged)."""
import glob
import json
import os
import sys

import numpy as np
from sklearn.metrics import roc_auc_score

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CALIB = ['V1_01_easy', 'V1_02_medium', 'V1_03_difficult']
TEST = ['MH_01_easy', 'MH_02_easy', 'MH_03_medium', 'MH_04_difficult', 'MH_05_difficult']
# deviation from PREREGISTRATION.md: V2_01-03 dropped from the test set (download stopped for bandwidth, before any test evaluation)
SIGNALS = ['tilt_riann', 'tilt_tg_dcm', 'tilt_vqf', 'tilt_mahony',
           'tiltx_riann', 'tiltx_tg_dcm', 'tiltx_vqf', 'tiltx_mahony',
           'tiltn_riann', 'tiltn_tg_dcm', 'tiltn_vqf', 'tiltn_mahony',
           'cov_p', 'cov_th', 'cov_v', 'dcov_p', 'neg_nfeat_slam', 'neg_nfeat_msckf',
           'spec_p10', 'spec_p4', 'spec_p25', 'tilt_est_gt']
ALPHA, VTH, RTH, NBOOT, BLOCK = 0.015, 0.2, 0.2, 2000, 10.0
KINDS = ['clean', 'seed1', 'seed2']


def load(kinds=KINDS, root=None):
    rows = []
    for kind in kinds:
        for p in sorted(glob.glob(f'{root or R}/runs/{kind}/*/table.csv')):
            seq = p.split('/')[-2]
            d = np.genfromtxt(p, delimiter=',', names=True)
            rows.append({'kind': kind, 'seq': seq, 'run': f'{kind}/{seq}', 'T': d})
    return rows


def col(T, k):
    x = T[k].astype(float) if k in T.dtype.names else np.full(len(T), np.nan)
    return np.where(np.isfinite(x), x, -1e300)  # NaN = never flagged (finite for sklearn)


def stack(runs, k):
    return np.concatenate([col(r['T'], k) for r in runs])


def clusters(runs):
    out, off = [], 0
    for i, r in enumerate(runs):
        t = r['T']['t'] - r['T']['t'][0]
        out.append(i * 100000 + (t // BLOCK).astype(int))
    return np.concatenate(out)


def conformal_threshold(x, alpha=ALPHA):
    x = np.sort(x[np.isfinite(x)])  # includes the -1e300 NaN-placeholders (healthy, never above)
    n = len(x)
    k = int(np.ceil((n + 1) * (1 - alpha)))
    return float(x[min(k, n) - 1])


def boot_auc(y, scores, cl, nboot=NBOOT, seed=0):
    """scores: dict name -> array. Returns per-name bootstrap AUC samples (same resamples for all)."""
    rng = np.random.default_rng(seed)
    uc = np.unique(cl)
    idx_by = {c: np.flatnonzero(cl == c) for c in uc}
    out = {k: [] for k in scores}
    for _ in range(nboot):
        pick = rng.choice(uc, len(uc), replace=True)
        ii = np.concatenate([idx_by[c] for c in pick])
        if y[ii].min() == y[ii].max():
            continue
        for k, s in scores.items():
            out[k].append(roc_auc_score(y[ii], s[ii]))
    return {k: np.array(v) for k, v in out.items()}


def ci(a):
    return [float(np.percentile(a, 2.5)), float(np.percentile(a, 97.5))] if len(a) else [np.nan, np.nan]


def events(runs, thr, signals):
    ev = []
    for r in runs:
        if r['kind'] == 'clean':
            continue
        T = r['T']
        sched = json.load(open(f'{R}/runs/{r["run"]}/schedule.json'))
        y = T['verr'] > VTH
        for e in sched['events']:
            t_on, t_end = e['t_start'], e['t_start'] + e['duration']
            pre = (T['t_rel'] >= t_on - 3) & (T['t_rel'] < t_on)
            win = (T['t_rel'] >= t_on) & (T['t_rel'] < t_end + 5)
            if win.sum() < 5:
                continue
            row = {'run': r['run'], 'seq': r['seq'], 'id': e['id'], 'type': e['type'], 'duration': e['duration'],
                   'contaminated': bool(y[pre].any()), 'max_verr': float(T['verr'][win].max()),
                   'max_rpe1': float(T['rpe1'][win].max()), 'max_tilt_est_gt': float(T['tilt_est_gt'][win].max())}
            tw = T['t_rel'][win]
            row['degrading'] = bool(y[win].any())
            row['t_err'] = float(tw[np.argmax(y[win])] - t_on) if row['degrading'] else None
            for k in signals:
                s = col(T, k)[win]
                hit = s > thr[k]
                row[f'det_{k}'] = float(tw[np.argmax(hit)] - t_on) if hit.any() else None
            ev.append(row)
    return ev


def alarm_rate(runs, k, thr):
    n_ep, minutes = 0, 0.0
    for r in runs:
        s = col(r['T'], k) > thr
        n_ep += int(s[0]) + int(np.sum(s[1:] & ~s[:-1]))
        minutes += len(s) * 0.1 / 60
    return n_ep / minutes if minutes else np.nan


def main():
    runs = load()
    cal = [r for r in runs if r['seq'] in CALIB]
    test = [r for r in runs if r['seq'] in TEST]
    cal_clean = [r for r in cal if r['kind'] == 'clean']
    test_clean = [r for r in test if r['kind'] == 'clean']
    res = {'n_runs': {'calib': len(cal), 'test': len(test)}, 'runs': [r['run'] for r in runs]}
    thr = {k: conformal_threshold(stack(cal_clean, k)) for k in SIGNALS}
    res['thresholds'] = thr
    y = stack(test, 'verr') > VTH
    y2 = stack(test, 'rpe1') > RTH
    cl = clusters(test)
    res['test_windows'] = int(len(y))
    res['test_pos_rate'] = float(y.mean())
    res['test_pos_rate_rpe'] = float(y2.mean())
    scores = {k: stack(test, k) for k in SIGNALS}
    b = boot_auc(y, scores, cl)
    shift = {}
    for k in SIGNALS:  # negative control: circular 30 s shift within each run
        shift[k] = np.concatenate([np.roll(col(r['T'], k), 300) for r in test])
    rows = []
    for k in SIGNALS:
        s = scores[k]
        flag = s > thr[k]
        neg = ~y
        row = {'signal': k, 'auroc': float(roc_auc_score(y, s)), 'auroc_ci': ci(b[k]),
               'auroc_rpe_label': float(roc_auc_score(y2, s)),
               'auroc_shift30s': float(roc_auc_score(y, shift[k])),
               'threshold': thr[k], 'recall': float(flag[y].mean()),
               'precision': float(y[flag].mean()) if flag.any() else np.nan,
               'fpr_test_all_neg': float(flag[neg].mean()),
               'fpr_test_clean_runs': float(np.mean(np.concatenate([col(r['T'], k) > thr[k] for r in test_clean]))) if test_clean else np.nan,
               'alarms_per_min_test_clean': alarm_rate(test_clean, k, thr[k])}
        rows.append(row)
    res['signals'] = rows
    # hypotheses
    d13 = b['tilt_riann'] - b['spec_p10']
    ev = events(test, thr, SIGNALS)
    res['events'] = ev
    use = [e for e in ev if not e['contaminated']]
    deg = [e for e in use if e['degrading']]
    res['n_events'] = {'all': len(ev), 'uncontaminated': len(use), 'degrading': len(deg)}
    per = {}
    for k in SIGNALS:
        dets = [e for e in deg if e[f'det_{k}'] is not None]
        dl = np.array([e[f'det_{k}'] for e in dets])
        de = np.array([e[f'det_{k}'] - e['t_err'] for e in dets])
        per[k] = {'detected_degrading': len(dets), 'det_rate_degrading': len(dets) / max(len(deg), 1),
                  'det_rate_nondegrading': float(np.mean([e[f'det_{k}'] is not None for e in use if not e['degrading']]))
                  if any(not e['degrading'] for e in use) else np.nan,
                  'median_delay_vs_onset_s': float(np.median(dl)) if len(dl) else None,
                  'median_delay_vs_error_s': float(np.median(de)) if len(de) else None}
        per[k]['by_type'] = {t: float(np.mean([e[f'det_{k}'] is not None for e in deg if e['type'] == t]))
                             for t in sorted({e['type'] for e in deg})}
    res['event_level'] = per
    both = [e for e in deg if e['det_tilt_riann'] is not None and e['det_cov_p'] is not None]
    diff = np.array([(e['det_tilt_riann'] - e['t_err']) - (e['det_cov_p'] - e['t_err']) for e in both])
    rng = np.random.default_rng(1)
    bd = np.array([np.median(rng.choice(diff, len(diff))) for _ in range(NBOOT)]) if len(diff) else np.array([])
    auc = {r['signal']: r for r in rows}
    res['H1'] = {'auroc': auc['tilt_riann']['auroc'], 'ci': auc['tilt_riann']['auroc_ci'],
                 'pass': bool(auc['tilt_riann']['auroc_ci'][0] > 0.6)}
    res['H2'] = {'n_paired': int(len(diff)), 'median_diff_s': float(np.median(diff)) if len(diff) else None,
                 'ci': ci(bd), 'pass': bool(len(bd) and ci(bd)[1] < 0)}
    res['H3'] = {'auroc_diff': float(auc['tilt_riann']['auroc'] - auc['spec_p10']['auroc']), 'ci': ci(d13),
                 'pass': bool(len(d13) and ci(d13)[0] > 0)}
    res['by_type_degrading_fraction'] = {t: [sum(e['degrading'] for e in use if e['type'] == t),
                                             sum(1 for e in use if e['type'] == t)] for t in sorted({e['type'] for e in use})}
    os.makedirs(f'{R}/results', exist_ok=True)
    json.dump(res, open(f'{R}/results/eval.json', 'w'), indent=1, default=float)
    with open(f'{R}/results/signal_table.csv', 'w') as f:
        keys = list(rows[0])
        f.write(','.join(keys) + '\n')
        for r in rows:
            f.write(','.join(str(r[k]).replace(',', ';') for k in keys) + '\n')
    with open(f'{R}/results/event_table.csv', 'w') as f:
        keys = list(ev[0]) if ev else []
        f.write(','.join(keys) + '\n')
        for e in ev:
            f.write(','.join(str(e[k]) for k in keys) + '\n')
    print(json.dumps({k: res[k] for k in ('n_runs', 'test_windows', 'test_pos_rate', 'n_events', 'H1', 'H2', 'H3')}, default=float))
    for r in rows:
        print(f"{r['signal']:16s} AUROC {r['auroc']:.3f} [{r['auroc_ci'][0]:.3f},{r['auroc_ci'][1]:.3f}] shift {r['auroc_shift30s']:.3f} "
              f"rec {r['recall']:.3f} prec {r['precision']:.3f} fpr_clean {r['fpr_test_clean_runs']:.3f} "
              f"evdet {per[r['signal']]['det_rate_degrading']:.2f} dly_err {per[r['signal']]['median_delay_vs_error_s']}")


if __name__ == '__main__':
    main()
