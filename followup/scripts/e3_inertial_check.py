"""E3 (POST-HOC / EXPLORATORY): velocity-level inertial consistency check.
For each 10 Hz window t: start from the recorded OpenVINS state at t-N (velocity, attitude), integrate the raw EuRoC IMU
to t, compare with OpenVINS' velocity at t. Residual |v_vio(t) - v_pred(t)| [m/s] (world frame; norm = body norm).
  own_att  : rotate accelerations with OpenVINS' own attitude at every IMU sample (=> residual is the sum of the
             velocity corrections applied by visual updates in (t-N, t], up to bias-estimate error)
  gyro_att : attitude propagated by gyro integration from OpenVINS' attitude at t-N (independent attitude over N s)
Biases (causal, no GT): gyro and accel bias = mean over [t-N-30 s, t-N] of (raw IMU - VIO-implied rate / specific force),
the VIO-implied quantities coming from finite differences of the recorded 200 Hz odometry.
Thresholds: split-conformal 1.5 % on V1 clean runs (same rule and split as the pre-registration). Test: MH (clean+seed1+seed2).
No learned inertial-velocity model exists locally (checked TG-DCM-PINN, riann_dev, gated_attitude: attitude models only),
so only the physics-based check is run.  Output: followup/results/e3_inertial_check.json, followup/figs/e3_*.png"""
import os
import sys

import numpy as np
from sklearn.metrics import roc_auc_score
from fu_common import F, R, runs, load_run, load_imu, quat_to_R, save, TEST, CALIB, G

sys.path.insert(0, os.path.join(R, 'scripts'))
from evaluate import boot_auc, ci, conformal_threshold, clusters  # noqa: E402

HORIZONS = (0.5, 1.0, 2.0)
BIASWIN = 30.0


def so3_exp(w):
    th = np.linalg.norm(w, axis=-1, keepdims=True)[..., None]
    K = np.zeros(w.shape[:-1] + (3, 3))
    K[..., 0, 1], K[..., 0, 2], K[..., 1, 2] = -w[..., 2], w[..., 1], -w[..., 0]
    K = K - np.swapaxes(K, -1, -2)
    th = np.maximum(th, 1e-12)
    return np.eye(3) + np.sin(th) / th * K + (1 - np.cos(th)) / th ** 2 * K @ K


def so3_log_small(Rm):
    return 0.5 * np.stack([Rm[..., 2, 1] - Rm[..., 1, 2], Rm[..., 0, 2] - Rm[..., 2, 0], Rm[..., 1, 0] - Rm[..., 0, 1]], -1)


def residuals(kind, seq):
    d = load_run(kind, seq)
    od, tab = d['odom'], d['table']
    ti, w, a = load_imu(seq)
    k = np.searchsorted(ti, od[:, 0] - 1e-4)
    ok = (k < len(ti)) & (np.abs(ti[np.minimum(k, len(ti) - 1)] - od[:, 0]) < 1e-3)
    od, k = od[ok], k[ok]
    t, Rw = od[:, 0], quat_to_R(od[:, 4:8])
    vw = np.einsum('nij,nj->ni', Rw, od[:, 8:11])
    wm, am = w[k], a[k]
    dt = np.diff(t, append=t[-1] + 0.005)
    # VIO-implied body rate and specific force (forward differences), instantaneous bias samples
    w_vio = so3_log_small(np.einsum('nji,njk->nik', Rw[:-1], Rw[1:])) / dt[:-1, None]
    f_vio = np.einsum('nji,nj->ni', Rw[:-1], (vw[1:] - vw[:-1]) / dt[:-1, None] + G)
    bg_i = np.vstack([wm[:-1] - w_vio, [np.nan] * 3])
    ba_i = np.vstack([am[:-1] - f_vio, [np.nan] * 3])
    # robust-ish: clip outliers (update jumps) before averaging
    for b in (bg_i, ba_i):
        med = np.nanmedian(b, 0)
        mad = np.nanmedian(np.abs(b - med), 0) * 1.4826 + 1e-9
        b[:] = np.clip(b, med - 5 * mad, med + 5 * mad)
    cs_g = np.vstack([[0, 0, 0], np.nancumsum(bg_i, 0)])
    cs_a = np.vstack([[0, 0, 0], np.nancumsum(ba_i, 0)])
    grid = tab['t']
    out = {}
    for N in HORIZONS:
        i1 = np.searchsorted(t, grid - 1e-4)
        i0 = np.searchsorted(t, grid - N - 1e-4)
        ib = np.searchsorted(t, grid - N - BIASWIN)
        valid = (i1 < len(t)) & (i0 > 0) & (i0 - ib > 200)
        i1, i0, ib = np.minimum(i1, len(t) - 1), np.minimum(i0, len(t) - 1), np.minimum(ib, len(t) - 1)
        n = np.maximum(i0 - ib, 1)[:, None]
        bg, ba = (cs_g[i0] - cs_g[ib]) / n, (cs_a[i0] - cs_a[ib]) / n
        steps = int(round(N / 0.005))
        vA, vB, Rb = vw[i0].copy(), vw[i0].copy(), Rw[i0].copy()
        for j in range(steps):
            kk = np.minimum(i0 + j, len(t) - 1)
            h = dt[kk][:, None]
            fA = np.einsum('nij,nj->ni', Rw[kk], am[kk] - ba) - G
            fB = np.einsum('nij,nj->ni', Rb, am[kk] - ba) - G
            vA += fA * h
            vB += fB * h
            Rb = Rb @ so3_exp((wm[kk] - bg) * h)
        out[f'own_att_{N}'] = np.where(valid, np.linalg.norm(vw[i1] - vA, axis=1), np.nan)
        out[f'gyro_att_{N}'] = np.where(valid, np.linalg.norm(vw[i1] - vB, axis=1), np.nan)
    return out


def main():
    allr = {}
    for kind, seq in runs(['clean', 'seed1', 'seed2']):
        c = f'{F}/cache/e3__{kind}__{seq}.npz'
        if not os.path.exists(c):
            np.savez_compressed(c, **residuals(kind, seq))
        rich = dict(np.load(f'{F}/cache/rich__{kind}__{seq}.npz'))
        allr[(kind, seq)] = {**dict(np.load(c)), **rich, 'neg_nfeat_slam': -rich['nfeat_slam']}
    names = [f'{v}_{N}' for v in ('own_att', 'gyro_att') for N in HORIZONS] + ['cov_v', 'neg_nfeat_slam', 'spec_p10']
    calib = [allr[(k, s)] for k, s in allr if s in CALIB and k == 'clean']
    test_keys = [(k, s) for k, s in allr if s in TEST]
    test = [allr[x] for x in test_keys]
    y = np.concatenate([d['verr'] > 0.2 for d in test])
    fake = [{'T': {'t': d['t']}} for d in test]
    cl = clusters(fake)
    S, res = {}, {'signals': {}}
    for nm in names:
        x = np.concatenate([d[nm] for d in test])
        S[nm] = np.where(np.isfinite(x), x, -1e300)
    bs = boot_auc(y, S, cl, nboot=1000)
    cov_thr = conformal_threshold(np.concatenate([np.where(np.isfinite(d['cov_v']), d['cov_v'], -1e300) for d in calib]))
    cov_flag = S['cov_v'] > cov_thr
    clean_mask = np.concatenate([np.full(len(d['t']), k == 'clean') for (k, s), d in zip(test_keys, test)])
    for nm in names:
        thr = conformal_threshold(np.concatenate([np.where(np.isfinite(d[nm]), d[nm], -1e300) for d in calib]))
        f = S[nm] > thr
        r = {'auroc': float(roc_auc_score(y, S[nm])), 'auroc_ci_1000boot': ci(bs[nm]), 'threshold_V1_clean_1.5pct': thr,
             'recall': float(f[y].mean()), 'precision': float(y[f].mean()) if f.any() else None,
             'fpr_test_clean_runs': float(f[clean_mask].mean()),
             'recall_on_degraded_windows_missed_by_cov_v': float(f[y & ~cov_flag].mean()) if (y & ~cov_flag).any() else None,
             'n_degraded_missed_by_cov_v': int((y & ~cov_flag).sum())}
        # per-type during/post event (0..end+5 s): flagged fraction of degraded windows
        bt = {}
        for typ in ('blackout', 'blur', 'drop', 'freeze', 'lowcontrast'):
            m = []
            for (k, s), d in zip(test_keys, test):
                mm = np.zeros(len(d['t']), bool)
                if k != 'clean':
                    for e in load_run(k, s)['sched']['events']:
                        if e['type'] == typ:
                            mm |= (d['t_rel'] >= e['t_start']) & (d['t_rel'] < e['t_start'] + e['duration'] + 5)
                m.append(mm)
            m = np.concatenate(m)
            bt[typ] = {'n_windows': int(m.sum()), 'n_degraded': int((m & y).sum()),
                       'recall_degraded': float(f[m & y].mean()) if (m & y).any() else None,
                       'flag_rate_nondegraded': float(f[m & ~y].mean()) if (m & ~y).any() else None}
        r['by_type_event_windows'] = bt
        res['signals'][nm] = r
    res['test_windows'], res['test_degraded'] = int(len(y)), int(y.sum())
    res['sanity_cov_v_auroc_matches_preregistered_0.913'] = res['signals']['cov_v']['auroc']
    # fused (exploratory): max of the two signals each normalised by its own V1 threshold
    tA = res['signals']['gyro_att_1.0']['threshold_V1_clean_1.5pct']
    fused = np.maximum(S['cov_v'] / cov_thr, S['gyro_att_1.0'] / tA)
    res['fused_max_cov_v_gyro_att_1.0'] = {'auroc': float(roc_auc_score(y, fused)), 'recall_at_1': float((fused > 1)[y].mean()),
                                           'fpr_test_clean_at_1': float((fused > 1)[clean_mask].mean())}
    save('e3_inertial_check', res)
    for nm in names:
        r = res['signals'][nm]
        print(f"{nm:16s} AUROC {r['auroc']:.3f} {np.round(r['auroc_ci_1000boot'], 3)} rec {r['recall']:.2f} prec {r['precision']} "
              f"fpr_clean {r['fpr_test_clean_runs']:.3f} rec_missed_by_cov {r['recall_on_degraded_windows_missed_by_cov_v']} ({r['n_degraded_missed_by_cov_v']})")
        print('     ', {t: (v['n_degraded'], None if v['recall_degraded'] is None else round(v['recall_degraded'], 2),
                        None if v['flag_rate_nondegraded'] is None else round(v['flag_rate_nondegraded'], 3)) for t, v in r['by_type_event_windows'].items()})
    print(res['fused_max_cov_v_gyro_att_1.0'])
    # figure: residual around the two example events of E1 (if test) -> generic: one blackout + one lowcontrast in MH
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=False)
    for a, (key, eid) in zip(ax, ((('seed1', 'MH_05_difficult'), 1), (('seed2', 'MH_01_easy'), None))):
        d = allr[key]
        ev = load_run(*key)['sched']['events']
        e = ev[eid] if eid is not None else max([e for e in ev if e['type'] in ('blackout', 'drop')], key=lambda e: e['duration'])
        m = (d['t_rel'] > e['t_start'] - 8) & (d['t_rel'] < e['t_start'] + e['duration'] + 12)
        x = d['t_rel'][m] - e['t_start']
        a.plot(x, d['verr'][m], 'k', label='|v err| vs GT')
        for N, c in zip(HORIZONS, ('C0', 'C1', 'C2')):
            a.plot(x, d[f'gyro_att_{N}'][m], c, lw=1, label=f'inertial residual N={N}s (gyro_att)')
        a.axhline(res['signals']['gyro_att_1.0']['threshold_V1_clean_1.5pct'], color='C1', ls=':', lw=1)
        a.axvspan(0, e['duration'], color='orange', alpha=0.15)
        a.set_title(f'{key[0]}/{key[1]} {e["type"]} {e["duration"]:.0f} s', fontsize=9)
        a.legend(fontsize=7); a.set_ylabel('m/s')
    ax[1].set_xlabel('time since injection onset [s]')
    fig.suptitle('POST-HOC / EXPLORATORY: velocity-level inertial check', fontsize=9, color='gray')
    fig.tight_layout()
    fig.savefig(f'{F}/figs/e3_residual_examples.png', dpi=120)


if __name__ == '__main__':
    main()
