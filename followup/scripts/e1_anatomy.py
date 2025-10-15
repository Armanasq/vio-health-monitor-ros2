"""E1 (POST-HOC / EXPLORATORY): failure anatomy per injected event (all injected runs, V1 calibration + MH test).
Per event: velocity-error growth vs GT, position drift, recovery, and the response of each signal.
Thresholds = the pre-registered ones (results/eval.json); 'fresh' detection additionally requires the signal to be below
threshold during the 1 s before onset (removes standing alarms). Outputs followup/results/e1_anatomy.json,
followup/results/e1_events.csv, followup/figs/e1_event_*.png"""
import csv
import json

import numpy as np
from fu_common import F, R, runs, load_run, save, TEST

THR = json.load(open(f'{R}/results/eval.json'))['thresholds']
SIG = ['cov_v', 'cov_p', 'neg_nfeat_slam', 'neg_nfeat_msckf', 'tilt_riann', 'spec_p10']


def event_rows():
    rows, store = [], {}
    for kind, seq in runs(['seed1', 'seed2']):
        d = dict(np.load(f'{F}/cache/rich__{kind}__{seq}.npz'))
        d['neg_nfeat_slam'], d['neg_nfeat_msckf'] = -d['nfeat_slam'], -d['nfeat_msckf']
        tr = d['t_rel']
        for e in load_run(kind, seq)['sched']['events']:
            on, end = e['t_start'], e['t_start'] + e['duration']
            pre = (tr >= on - 3) & (tr < on)
            pre1 = (tr >= on - 1) & (tr < on)
            win = (tr >= on) & (tr < end + 5)
            dur = (tr >= on) & (tr < end)
            if win.sum() < 5 or pre.sum() < 5:
                continue
            v = d['verr']
            r = {'run': f'{kind}/{seq}', 'split': 'test' if seq in TEST else 'calib', 'type': e['type'],
                 'duration': e['duration'], 'contaminated': bool((v[pre] > 0.2).any()),
                 'verr_pre_median': float(np.median(v[pre])), 'verr_max': float(v[win].max()),
                 'degrading': bool((v[win] > 0.2).any()),
                 't_verr_peak_rel_end': float(tr[win][np.argmax(v[win])] - end)}
            if dur.sum() >= 3:
                r['verr_slope_during'] = float(np.polyfit(tr[dur] - on, v[dur], 1)[0])
            # recovery: first time after the peak where verr stays below max(0.1, 1.5*pre) for 1 s
            lvl = max(0.1, 1.5 * r['verr_pre_median'])
            after = np.where(tr >= tr[win][np.argmax(v[win])])[0]
            rec = None
            for i in after:
                j = (tr >= tr[i]) & (tr < tr[i] + 1.0)
                if (v[j] < lvl).all():
                    rec = float(tr[i] - end)
                    break
            r['recovery_s_after_end'] = rec
            i_on, i_e5 = np.argmax(tr >= on), np.where(win)[0][-1]
            ep = np.stack([d['ep0_x'], d['ep0_y'], d['ep0_z']], 1)
            r['pos_drift_m'] = float(np.linalg.norm(ep[i_e5] - ep[i_on]))  # GT-referenced drift accumulated [on, end+5)
            ie = np.argmax(tr >= end)
            ret = (tr >= end) & (tr < end + 2)
            r['verr_at_end'] = float(v[ie])
            r['verr_jump_at_return'] = float(v[ret].max() - v[ie])  # >0: error got WORSE when images came back
            r['tilt_est_gt_max'] = float(np.nanmax(d['tilt_est_gt'][win]))
            r['nees_vb_max'] = float(np.nanmax(d['nees_vb'][win]))
            r['nees_vb_end_of_event'] = float(np.nanmedian(d['nees_vb'][dur][-5:])) if dur.sum() >= 5 else None
            r['nees_vb_0_2s_after_end'] = float(np.nanmedian(d['nees_vb'][(tr >= end) & (tr < end + 2)]))
            r['nees_vb_pre_med'] = float(np.nanmedian(d['nees_vb'][pre]))
            # sigma growth vs error growth during the event (blackout = IMU-only propagation)
            r['sig_v_ratio_end_vs_pre'] = float(d['sig_v'][dur][-1] / np.median(d['sig_v'][pre])) if dur.sum() else None
            for k in SIG:
                x = d[k]
                base = np.nanmedian(x[pre])
                r[f'resp_{k}'] = float(np.nanmax(x[win]) - base)
                if k.startswith('cov'):
                    r[f'ratio_{k}'] = float(np.nanmax(x[win]) / base)
                hit = x[win] > THR[k]
                r[f'det_{k}'] = float(tr[win][np.argmax(hit)] - on) if hit.any() else None
                r[f'fresh_{k}'] = bool(not (x[pre1] > THR[k]).any())
            rows.append(r)
            store[(r['run'], e['id'])] = (d, on, end, e)
    return rows, store


def med(x):
    x = [a for a in x if a is not None and np.isfinite(a)]
    return [float(np.median(x)), float(np.percentile(x, 25)), float(np.percentile(x, 75)), len(x)] if x else None


def summarise(rows):
    out = {}
    use = [r for r in rows if not r['contaminated']]
    for t in sorted({r['type'] for r in use}):
        ev = [r for r in use if r['type'] == t]
        s = {'n': len(ev), 'n_degrading': sum(r['degrading'] for r in ev),
             'degrading_by_duration': {str(dd): [sum(r['degrading'] for r in ev if r['duration'] == dd),
                                                 sum(r['duration'] == dd for r in ev)] for dd in (1.0, 2.0, 4.0, 8.0)},
             'verr_max_median_iqr_n': med([r['verr_max'] for r in ev]),
             'verr_max_8s_median_iqr_n': med([r['verr_max'] for r in ev if r['duration'] == 8.0]),
             'verr_slope_during_median_iqr_n': med([r.get('verr_slope_during') for r in ev]),
             'verr_slope_during_8s': med([r.get('verr_slope_during') for r in ev if r['duration'] == 8.0]),
             't_verr_peak_rel_end_median_iqr_n': med([r['t_verr_peak_rel_end'] for r in ev if r['degrading']]),
             'recovery_s_after_end_degrading': med([r['recovery_s_after_end'] for r in ev if r['degrading']]),
             'pos_drift_m_median_iqr_n': med([r['pos_drift_m'] for r in ev]),
             'pos_drift_m_8s': med([r['pos_drift_m'] for r in ev if r['duration'] == 8.0]),
             'n_error_worse_at_return_gt_0.1': sum(r['verr_jump_at_return'] > 0.1 for r in ev),
             'events_error_worse_at_return': [f"{r['run']}:{r['duration']:.0f}s:+{r['verr_jump_at_return']:.2f}" for r in ev if r['verr_jump_at_return'] > 0.1],
             'tilt_est_gt_max_median': med([r['tilt_est_gt_max'] for r in ev]),
             'sig_v_ratio_end_vs_pre': med([r['sig_v_ratio_end_vs_pre'] for r in ev]),
             'nees_vb_pre_median_4_8s': med([r['nees_vb_pre_med'] for r in ev if r['duration'] >= 4]),
             'nees_vb_end_of_event_4_8s': med([r['nees_vb_end_of_event'] for r in ev if r['duration'] >= 4]),
             'nees_vb_0_2s_after_end_4_8s': med([r['nees_vb_0_2s_after_end'] for r in ev if r['duration'] >= 4]),
             'nees_vb_max_over_pre': med([r['nees_vb_max'] / r['nees_vb_pre_med'] for r in ev])}
        for k in SIG:
            s[f'{k}_detect_rate_any'] = float(np.mean([r[f'det_{k}'] is not None for r in ev]))
            fr = [r for r in ev if r[f'fresh_{k}']]
            s[f'{k}_fresh_detect'] = [sum(r[f'det_{k}'] is not None for r in fr), len(fr)]
            s[f'{k}_fresh_delay_vs_onset'] = med([r[f'det_{k}'] for r in fr])
            if k.startswith('cov'):
                s[f'{k}_ratio_median_iqr_n'] = med([r[f'ratio_{k}'] for r in ev])
            else:
                s[f'{k}_resp_median_iqr_n'] = med([r[f'resp_{k}'] for r in ev])
        out[t] = s
    return out


def fig(store, key, title, fn):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d, on, end, e = store[key]
    tr = d['t_rel']
    m = (tr >= on - 8) & (tr < end + 12)
    x = tr[m] - on
    fig, ax = plt.subplots(5, 1, figsize=(8, 9), sharex=True)
    ax[0].plot(x, d['verr'][m], 'k', label='|v err| vs GT (body)')
    ax[0].plot(x, 3 * d['sig_v'][m] * np.sqrt(3), 'C0', label='3 sigma (|v|, from cov_v)')
    ax[0].axhline(0.2, color='r', ls=':', lw=1, label='label 0.2 m/s')
    ax[0].set_ylabel('m/s'); ax[0].legend(fontsize=7)
    ax[1].semilogy(x, d['nees_vb'][m], 'C1'); ax[1].axhline(3, color='k', ls='--', lw=1)
    ax[1].set_ylabel('velocity NEES')
    ax[2].plot(x, d['nfeat_slam'][m], 'C2', label='SLAM feats'); ax[2].plot(x, d['nfeat_msckf'][m], 'C3', label='MSCKF feats (last update)')
    ax[2].legend(fontsize=7); ax[2].set_ylabel('#')
    ax[3].plot(x, d['tilt_riann'][m], 'C4', label='tilt_riann [deg]'); ax[3].plot(x, d['tilt_est_gt'][m], 'C5', label='est tilt err vs GT [deg]')
    ax[3].axhline(THR['tilt_riann'], color='C4', ls=':', lw=1); ax[3].legend(fontsize=7)
    ax[4].semilogy(x, d['spec_p10'][m], 'C6', label='spec_p10'); ax[4].axhline(THR['spec_p10'], color='C6', ls=':', lw=1)
    ax[4].legend(fontsize=7); ax[4].set_xlabel('time since injection onset [s]')
    for a in ax:
        a.axvspan(0, end - on, color='orange', alpha=0.15)
    fig.suptitle(f'POST-HOC: {title}\n{key[0]} event {key[1]} ({e["type"]}, {e["duration"]:.0f} s)', fontsize=9)
    fig.tight_layout()
    fig.savefig(f'{F}/figs/{fn}', dpi=120)
    plt.close(fig)


if __name__ == '__main__':
    rows, store = event_rows()
    keys = list(rows[0].keys() | set().union(*[r.keys() for r in rows]))
    with open(f'{F}/results/e1_events.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=sorted(keys))
        w.writeheader()
        w.writerows(rows)
    res = {'all': summarise(rows), 'test_only': summarise([r for r in rows if r['split'] == 'test']),
           'n_events': len(rows), 'n_contaminated': sum(r['contaminated'] for r in rows), 'thresholds': {k: THR[k] for k in SIG}}
    # representative events
    use = [(r, (r['run'], int(k[1]))) for r, k in zip(rows, store) if not r['contaminated']]
    pick = {}
    for t, fn in (('blackout', 'e1_event_blackout.png'), ('lowcontrast', 'e1_event_lowcontrast.png'), ('blur', 'e1_event_blur.png')):
        c = [(r, k) for r, k in use if r['type'] == t and r['duration'] == 8.0] or [(r, k) for r, k in use if r['type'] == t]
        r, k = max(c, key=lambda z: z[0]['verr_max'])
        fig(store, k, f'worst {t}', fn)
        pick[t] = {'run': k[0], 'event_id': k[1], 'verr_max': r['verr_max']}
    res['figures'] = pick
    save('e1_anatomy', res)
    for t, s in res['all'].items():
        print(t, {k: s[k] for k in ('n', 'n_degrading', 'degrading_by_duration', 'verr_max_8s_median_iqr_n', 'verr_slope_during_8s',
                                    'pos_drift_m_8s', 'recovery_s_after_end_degrading', 't_verr_peak_rel_end_median_iqr_n',
                                    'sig_v_ratio_end_vs_pre', 'n_error_worse_at_return_gt_0.1', 'events_error_worse_at_return', 'tilt_est_gt_max_median', 'nees_vb_max_over_pre', 'nees_vb_pre_median_4_8s', 'nees_vb_end_of_event_4_8s', 'nees_vb_0_2s_after_end_4_8s')})
        print('   ', {k: s[k] for k in s if 'fresh' in k or 'ratio_median' in k or 'resp_median' in k})
    print(pick)
