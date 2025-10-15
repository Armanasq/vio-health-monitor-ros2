"""E2 (POST-HOC / EXPLORATORY): is OpenVINS' covariance calibrated vs EuRoC GT, and does it still rank?
Uses followup/cache/rich__*.npz (build_rich.py). Window categories (10 Hz grid):
  clean      clean + clean_rep runs
  inj_quiet  injected runs, no event active and >= 10 s since the last event ended
  during_<type>  event active;  post_<type>  0-5 s after the event ended
Outputs followup/results/e2_consistency.json, followup/figs/e2_calibration.png"""
import glob
import json
import os

import numpy as np
from scipy.stats import chi2, spearmanr
from fu_common import F, load_run, load_gt, quat_to_R, nearest, save, TEST, CALIB

C95 = {3: chi2.ppf(0.95, 3), 2: chi2.ppf(0.95, 2)}


def cats(kind, seq, d):
    sched = load_run(kind, seq)['sched'] if kind.startswith('seed') else {'events': []}
    c = np.array(['clean' if kind.startswith('clean') else 'inj_quiet'] * len(d['t']), dtype=object)
    if kind.startswith('seed'):
        far = np.ones(len(d['t']), bool)
        for e in sched['events']:
            a, b = e['t_start'], e['t_start'] + e['duration']
            far &= ~((d['t_rel'] >= a) & (d['t_rel'] < b + 10))
        c[~far] = 'near_event'
        for e in sched['events']:
            a, b = e['t_start'], e['t_start'] + e['duration']
            c[(d['t_rel'] >= a) & (d['t_rel'] < b)] = 'during_' + e['type']
            c[(d['t_rel'] >= b) & (d['t_rel'] < b + 5)] = 'post_' + e['type']
    return c


def summ(x, dof=3):
    x = x[np.isfinite(x)]
    if len(x) == 0:
        return None
    return {'n': int(len(x)), 'mean': float(np.mean(x)), 'median': float(np.median(x)),
            'frac_above_chi2_95': float(np.mean(x > C95[dof])), 'sigma_inflation_for_mean_nees': float(np.sqrt(np.mean(x) / dof))}


def time_offset_check(kind, seq):
    """Best constant shift of GT vs estimate (+-60 ms) minimising median body velocity error (sanity check)."""
    d, g = load_run(kind, seq), load_gt(seq)
    od, t = d['odom'], d['table']['t']
    io = nearest(od[:, 0], t)
    res = {}
    for dt in np.arange(-0.06, 0.061, 0.01):
        ig = nearest(g['t'], t + dt)
        vbt = np.einsum('nji,nj->ni', quat_to_R(g['q'][ig]), g['v'][ig])
        res[round(float(dt), 3)] = float(np.median(np.linalg.norm(od[io, 8:11] - vbt, axis=1)))
    return res


def main():
    out = {}
    D = {}
    for p in sorted(glob.glob(f'{F}/cache/rich__*.npz')):
        _, kind, seq = os.path.basename(p)[:-4].split('__')
        d = dict(np.load(p, allow_pickle=True))
        d['cat'] = cats(kind, seq, d)
        D[(kind, seq)] = d
    for split, seqs in (('test_MH', TEST), ('calib_V1', CALIB)):
        S = {}
        sel = [d for (k, s), d in D.items() if s in seqs]
        cat = np.concatenate([d['cat'] for d in sel])
        for m, dof in (('nees_vb', 3), ('nees_vw', 3), ('nees_p', 3), ('nees_p0', 3), ('nees_tilt', 2)):
            x = np.concatenate([d[m] for d in sel])
            S[m] = {c: summ(x[cat == c], dof) for c in sorted(set(cat))}
            verr = np.concatenate([d['verr'] for d in sel])
            S[m]['degraded_verr_gt_0.2'] = summ(x[verr > 0.2], dof)
        # per-axis body velocity: RMS error / RMS predicted sigma on clean windows
        sel_c = [d for (k, s), d in D.items() if s in seqs and k.startswith('clean')]
        e = np.concatenate([np.stack([d['ev_x'], d['ev_y'], d['ev_z']], 1) for d in sel_c])
        S['clean_body_vel_rms_err_xyz'] = np.sqrt(np.mean(e ** 2, 0)).tolist()
        S['clean_body_vel_median_sig_v'] = float(np.median(np.concatenate([d['sig_v'] for d in sel_c])))
        # GT-noise sensitivity: add an isotropic GT velocity noise floor sigma_gt to the covariance (approx via trace)
        sens = {}
        for sg in (0.0, 0.01, 0.02, 0.03):
            x = []
            for d in sel_c:
                ee = np.stack([d['ev_x'], d['ev_y'], d['ev_z']], 1)
                # diagonal approximation of twist cov from sig_v is too crude; use per-window scale: NEES with Sigma+sg^2 I
                # requires the full matrix -> recompute from odom cache in build step is heavy; use isotropic sig_v here
                x.append(np.sum(ee ** 2, 1) / (d['sig_v'] ** 2 + sg ** 2))
            x = np.concatenate(x)
            sens[f'sigma_gt_{sg}'] = summ(x)
        S['clean_isotropic_vel_nees_vs_gt_noise_floor'] = sens
        # ranking: Spearman of predicted sigma vs |error|, all windows
        allv = [d for (k, s), d in D.items() if s in seqs]
        sv = np.concatenate([d['sig_v'] for d in allv])
        ve = np.concatenate([d['verr'] for d in allv])
        sp = np.concatenate([d['sig_p'] for d in allv])
        pe = np.concatenate([d['perr_p0'] for d in allv])
        S['spearman_sigv_verr_all'] = float(spearmanr(sv, ve)[0])
        S['spearman_sigv_verr_clean'] = float(spearmanr(np.concatenate([d['sig_v'] for d in sel_c]),
                                                        np.concatenate([d['verr'] for d in sel_c]))[0])
        S['spearman_sigp_perr0_all'] = float(spearmanr(sp, pe)[0])
        # calibration curve: decile bins of predicted sigma_v -> RMS per-axis error
        qs = np.quantile(sv, np.linspace(0, 1, 11))
        cur = []
        E = np.concatenate([np.stack([d['ev_x'], d['ev_y'], d['ev_z']], 1) for d in allv])
        for a, b in zip(qs[:-1], qs[1:]):
            m = (sv >= a) & (sv <= b)
            cur.append({'sig_lo': float(a), 'sig_hi': float(b), 'sig_median': float(np.median(sv[m])),
                        'rms_axis_err': float(np.sqrt(np.mean(E[m] ** 2))), 'frac_degraded': float(np.mean(ve[m] > 0.2)), 'n': int(m.sum())})
        S['calibration_curve_sig_v_deciles'] = cur
        out[split] = S
    out['time_offset_check_clean'] = {f'{k}/{s}': time_offset_check(k, s) for k, s in
                                       [('clean', 'MH_03_medium'), ('clean', 'V1_02_medium'), ('clean', 'MH_04_difficult')]}
    out['chi2_95'] = C95
    out['definitions'] = __doc__ + ' NEES variants: see build_rich.py docstring.'
    save('e2_consistency', out)
    # figure
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    for split, mk in (('test_MH', 'o'), ('calib_V1', 's')):
        c = out[split]['calibration_curve_sig_v_deciles']
        ax[0].loglog([r['sig_median'] for r in c], [r['rms_axis_err'] for r in c], mk + '-', label=split)
    lim = [1e-3, 1]
    ax[0].loglog(lim, lim, 'k--', lw=1, label='calibrated (err = sigma)')
    ax[0].set_xlabel('predicted per-axis velocity sigma [m/s] (decile bins)')
    ax[0].set_ylabel('RMS per-axis velocity error vs GT [m/s]')
    ax[0].set_title('OpenVINS velocity covariance: ranks, but overconfident')
    ax[0].legend(fontsize=8)
    S = out['test_MH']['nees_vb']
    keys = [k for k in S if S[k] and (k in ('clean', 'inj_quiet', 'degraded_verr_gt_0.2') or k.startswith('during') or k.startswith('post'))]
    ax[1].bar(range(len(keys)), [S[k]['median'] for k in keys], color='C0')
    ax[1].axhline(3, color='k', ls='--', lw=1, label='expected mean 3')
    ax[1].set_yscale('log')
    ax[1].set_xticks(range(len(keys)))
    ax[1].set_xticklabels(keys, rotation=60, ha='right', fontsize=8)
    ax[1].set_ylabel('median velocity NEES (body, 3 dof)')
    ax[1].set_title('MH test runs, by window category')
    ax[1].legend(fontsize=8)
    fig.suptitle('POST-HOC / EXPLORATORY', fontsize=9, color='gray')
    fig.tight_layout()
    fig.savefig(f'{F}/figs/e2_calibration.png', dpi=130)
    print(json.dumps({s: {m: {k: (v['median'] if v else None) for k, v in out[s][m].items()} for m in ('nees_vb', 'nees_p0', 'nees_p', 'nees_tilt')} for s in ('test_MH', 'calib_V1')}, indent=0))
    for s in ('test_MH', 'calib_V1'):
        print(s, {k: out[s][k] for k in ('clean_body_vel_rms_err_xyz', 'clean_body_vel_median_sig_v', 'spearman_sigv_verr_all', 'spearman_sigv_verr_clean', 'spearman_sigp_perr0_all')})
        print(s, {k: round(v['median'], 1) for k, v in out[s]['clean_isotropic_vel_nees_vs_gt_noise_floor'].items()})
        print([(round(r['sig_median'], 4), round(r['rms_axis_err'], 3), round(r['frac_degraded'], 3)) for r in out[s]['calibration_curve_sig_v_deciles']])
    print(out['time_offset_check_clean'])


if __name__ == '__main__':
    main()
