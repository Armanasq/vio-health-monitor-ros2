#!/usr/bin/env python3
"""Task 4 evaluation (PREREG_TASK4.md sections 4, 7, 8).  usage: evaluate_t4.py OUT.json [--sets test,val,dev_default,dev_nocalib]
Per run: 10 Hz windows from runs/<...>/table.csv (labels.py) + recorded /ov_msckf/odomimu + GT.
Event statistics: rho (position, first-window alignment = primary; full-trajectory yaw+translation = sensitivity;
velocity with GT-noise floors 0/1/2 cm/s), NEES, matched clean windows, two-stage cluster bootstrap (sequences -> events/clusters).
Window statistics: AUROC of cov_v, cov_p, neg_nfeat_slam, tilt_riann (pooled and per fault type), paired differences."""
import json
import os
import sys

import numpy as np
from scipy.stats import rankdata

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f'{os.path.dirname(os.path.dirname(os.path.abspath(__file__)))}/scripts')
sys.path.insert(0, f'{os.path.dirname(os.path.dirname(os.path.abspath(__file__)))}/ws/src/estimator_health/estimator_health')
from labels import gt_full, nearest  # noqa: E402
from monitor import quat_to_R  # noqa: E402
from runio import read_rec  # noqa: E402
from t4lib import R, T4, VTH, MIN_WIN, classify_events, divergence_onset, find_runs, read_table  # noqa: E402

TYPES = ['blackout', 'blur', 'time_offset', 'extrinsic', 'imu_bias']
SETS = TYPES + ['pooled', 'pooled_nodiv']   # pooled_nodiv [E]: pooled without the event windows in which the estimator was lost (R5)
SIGS = ['cov_v', 'cov_p', 'neg_nfeat_slam', 'tilt_riann']
FLOORS = {0: 0.0, 1: 0.01, 2: 0.02}
ALIGN_S, BLOCK, B, SEED = 18.0, 10.0, 2000, 0
MH = {'MH_01_easy', 'MH_02_easy', 'MH_03_medium', 'MH_04_difficult', 'MH_05_difficult'}


def nees(e, S):
    return np.einsum('ni,ni->n', e, np.linalg.solve(S, e[..., None])[..., 0])


def Rz(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def per_window(run, seq):
    """Per-window arrays for one run (cached)."""
    cache = f'{T4}/cache/{run[len(T4) + 6:].replace("/", "_")}.npz'
    if os.path.exists(cache) and os.path.getmtime(cache) > os.path.getmtime(f'{run}/table.csv'):
        return dict(np.load(cache))
    T, od = read_table(run), read_rec(run)['odom']
    tg, pg, qg, vg = gt_full(seq)
    t = T['t']
    io, ig = nearest(od[:, 0], t), nearest(tg, t)
    p, q, vb = od[io, 1:4], od[io, 4:8], od[io, 8:11]
    P = od[io, 11:47].reshape(-1, 6, 6)[:, :3, :3]
    Sv = od[io, 47:83].reshape(-1, 6, 6)[:, :3, :3]
    Re, Rg = np.array([quat_to_R(x) for x in q]), np.array([quat_to_R(x) for x in qg[ig]])
    sched = json.load(open(f'{run}/schedule.json'))
    first_ev = min([e['t_start'] for e in sched['events']], default=1e9)
    # first-window alignment (primary): yaw = circular mean of the yaw of R_gt R_est^T, translation = mean offset
    wa = (T['t_rel'] < T['t_rel'][0] + ALIGN_S) & (T['t_rel'] < first_ev)
    Roff = np.einsum('nij,nkj->nik', Rg, Re)
    th = np.arctan2(np.sin(np.arctan2(Roff[:, 1, 0], Roff[:, 0, 0]))[wa].mean(), np.cos(np.arctan2(Roff[:, 1, 0], Roff[:, 0, 0]))[wa].mean())
    Ra = Rz(th)
    ta = pg[ig][wa].mean(0) - (p[wa] @ Ra.T).mean(0)
    ep = p @ Ra.T + ta - pg[ig]
    Pw = np.einsum('ij,njk,lk->nil', Ra, P, Ra)
    # full-trajectory yaw + translation (sensitivity; as ov_eval posyaw)
    kp = T['t_rel'] < divergence_onset(T['t_rel'], T['verr'])   # fit only before the estimator is lost (R5), apply to all windows
    pm, gm = p[kp].mean(0), pg[ig][kp].mean(0)
    a, b = p[kp] - pm, pg[ig][kp] - gm
    thf = np.arctan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
    Rf = Rz(thf)
    epf = (p - pm) @ Rf.T - (pg[ig] - gm)
    ev = vb - np.einsum('nji,nj->ni', Rg, vg[ig])
    d = {'t_rel': T['t_rel'], 'verr': T['verr'], 'inj': T['inj'], 'align_ok': np.array([wa.sum() >= 100]),
         'div_t': np.array([divergence_onset(T['t_rel'], T['verr'])])}
    d['e2_p'], d['trS_p'], d['nees_p'] = (ep ** 2).sum(1), np.trace(Pw, axis1=1, axis2=2), nees(ep, Pw) / 3
    d['e2_pf'] = (epf ** 2).sum(1)
    d['e2_v'], d['trS_v'] = (ev ** 2).sum(1), np.trace(Sv, axis1=1, axis2=2)
    for k, f in FLOORS.items():
        d[f'nees_v{k}'] = nees(ev, Sv + f * f * np.eye(3)) / 3
    for s in SIGS:
        x = T[s] if s in T.dtype.names else (-T['nfeat_slam'] if s == 'neg_nfeat_slam' else np.full(len(t), np.nan))
        d[s] = np.where(np.isfinite(x), x, -1e300)
    os.makedirs(os.path.dirname(cache), exist_ok=True)
    np.savez_compressed(cache, **d)
    return d


def win_mask(d, ev):
    return (d['t_rel'] >= ev['t_start']) & (d['t_rel'] < ev['t_start'] + ev['duration'] + 5.0)


def rho(sum_e2, sum_S, n, f=0.0):
    return float(np.sqrt(sum_e2 / (sum_S + 3 * f * f * n))) if n else np.nan


def load_group(roots, clean_roots, strict=True):
    """roots: list of run dirs of injected runs; clean_roots: clean control run dirs. Returns dict with events, window arrays."""
    inj, clean = {}, {}
    for run in roots + clean_roots:
        q = json.load(open(f'{run}/qc.json'))
        if not (q['valid'] if strict else (q['ok_counts'] and q['ok_output'])):   # dev runs (0.5x, exploratory) are used even if flagged by the IMU-delivery rule
            continue
        seq = q['seq']
        (clean if run in clean_roots else inj).setdefault(seq, []).append((run, per_window(run, seq)))
    events = []
    for seq, runs in inj.items():
        for run, d in runs:
            for e in classify_events(run):
                if e['excluded']:
                    continue
                m = win_mask(d, e)
                row = dict(e, seq=seq, run=run, align_ok=bool(d['align_ok'][0]), diverges=bool(e['diverges']),
                           rho_p=rho(d['e2_p'][m].sum(), d['trS_p'][m].sum(), m.sum()),
                           rho_pf=rho(d['e2_pf'][m].sum(), d['trS_p'][m].sum(), m.sum()),
                           nees_p=float(d['nees_p'][m].mean()))
                for k, f in FLOORS.items():
                    row[f'rho_v{k}'] = rho(d['e2_v'][m].sum(), d['trS_v'][m].sum(), m.sum(), f)
                    row[f'nees_v{k}'] = float(d[f'nees_v{k}'][m].mean())
                # matched clean windows: same t_rel interval in the clean controls of this sequence, pooled
                S = dict(e2_p=0., trS_p=0., e2_pf=0., e2_v=0., trS_v=0., n=0, nees_p=[], nees_v0=[], nees_v1=[], nees_v2=[], fail=[])
                for _, dc in clean.get(seq, []):
                    mc = win_mask(dc, e) & (dc['t_rel'] < dc['div_t'][0])
                    for k in ('e2_p', 'trS_p', 'e2_pf', 'e2_v', 'trS_v'):
                        S[k] += dc[k][mc].sum()
                    S['n'] += int(mc.sum())
                    if mc.any():
                        S['fail'].append(float((dc['verr'][mc] > VTH).any()))
                    for k in ('nees_p', 'nees_v0', 'nees_v1', 'nees_v2'):
                        S[k] += list(dc[k][mc])
                row['n_clean_win'] = S['n']
                row['clean_fail'] = float(np.mean(S['fail'])) if S['fail'] else np.nan   # share of clean controls whose matched window also contains a failing window
                row['rho_p_c'] = rho(S['e2_p'], S['trS_p'], S['n'])
                row['rho_pf_c'] = rho(S['e2_pf'], S['trS_p'], S['n'])
                for k, f in FLOORS.items():
                    row[f'rho_v{k}_c'] = rho(S['e2_v'], S['trS_v'], S['n'], f)
                    row[f'nees_v{k}_c'] = float(np.mean(S[f'nees_v{k}'])) if S['n'] else np.nan
                row['nees_p_c'] = float(np.mean(S['nees_p'])) if S['n'] else np.nan
                for k in ('p', 'pf', 'v0', 'v1', 'v2'):
                    row[f'ratio_{k}'] = row[f'rho_{k}'] / row[f'rho_{k}_c'] if row[f'rho_{k}_c'] > 0 else np.nan
                events.append(row)
    return {'events': events, 'inj': inj, 'clean': clean}


# ---------------------------------------------------------------- bootstrap
def two_stage(by_seq, stat, rng, B=None):
    B = B or globals()['B']
    """by_seq: list (one per sequence) of dict-of-arrays; stat(dict-of-arrays) -> dict name->float. Returns {name: (lo, hi, n_valid)} and point."""
    point = stat({k: np.concatenate([s[k] for s in by_seq]) for k in by_seq[0]})
    acc = {k: [] for k in point}
    for _ in range(B):
        pick = rng.integers(0, len(by_seq), len(by_seq))
        parts = []
        for i in pick:
            n = len(next(iter(by_seq[i].values())))
            if n:
                j = rng.integers(0, n, n)
                parts.append({k: v[j] for k, v in by_seq[i].items()})
        if not parts:
            continue
        r = stat({k: np.concatenate([p[k] for p in parts]) for k in parts[0]})
        for k, v in r.items():
            if np.isfinite(v):
                acc[k].append(v)
    ci = {k: ([float(np.percentile(v, 2.5)), float(np.percentile(v, 97.5))] if len(v) > 20 else [np.nan, np.nan]) for k, v in acc.items()}
    return {k: {'point': float(point[k]), 'ci': ci[k], 'n_valid': len(acc[k])} for k in point}


def event_arrays(events, seqs):
    cols = ['rho_p', 'rho_pf', 'rho_v0', 'rho_v1', 'rho_v2', 'ratio_p', 'ratio_pf', 'ratio_v0', 'ratio_v1', 'ratio_v2', 'nees_p', 'nees_v2',
            'nees_p_c', 'nees_v2_c', 'rho_p_c', 'rho_v2_c', 'degrading', 'clean_fail']
    out = []
    for s in seqs:
        ev = [e for e in events if e['seq'] == s]
        d = {c: np.array([float(e[c]) for e in ev]) for c in cols}
        d['tcode'] = np.array([TYPES.index(e['type']) if e['type'] in TYPES else -1 for e in ev])
        out.append(d)
    return out


def event_stat(deg_only):
    def f(d):
        res = {}
        for ti, t in enumerate(TYPES + ['pooled']):
            m = np.ones(len(d['tcode']), bool) if t == 'pooled' else d['tcode'] == ti
            if deg_only:
                m &= d['degrading'] > 0
            res[f'{t}|n'] = float(m.sum())
            for c in ('rho_p', 'rho_pf', 'rho_v0', 'rho_v1', 'rho_v2', 'ratio_p', 'ratio_pf', 'ratio_v0', 'ratio_v2', 'rho_p_c', 'rho_v2_c', 'nees_p', 'nees_v2',
                      'nees_p_c', 'nees_v2_c'):
                x = d[c][m]
                x = x[np.isfinite(x)]
                res[f'{t}|{c}|median'] = float(np.median(x)) if len(x) >= 3 else np.nan
            x = d['clean_fail'][m]
            x = x[np.isfinite(x)]
            res[f'{t}|clean_fail|mean'] = float(x.mean()) if len(x) >= 3 else np.nan
            for c in ('rho_p', 'rho_v2', 'rho_v0'):
                x = d[c][m]
                x = x[np.isfinite(x)]
                for th in (1, 2, 3):
                    res[f'{t}|{c}|frac>{th}'] = float((x > th).mean()) if len(x) >= 3 else np.nan
        return res
    return f


def auroc(y, s):
    n1 = int(y.sum())
    n0 = len(y) - n1
    if n1 == 0 or n0 == 0:
        return np.nan
    r = rankdata(s)
    return float((r[y].sum() - n1 * (n1 + 1) / 2) / (n1 * n0))


def window_data(g, clean_seq_ok=None):
    """Per sequence: concatenated windows of all runs with label, scores, cluster id, set membership (pooled + per type)."""
    out = []
    for seq in sorted(set(g['inj']) | set(g['clean'])):
        cols = {k: [] for k in ['y', 'cl'] + SIGS + [f'set_{t}' for t in SETS]}
        cid = 0
        for kind, runs in (('inj', g['inj'].get(seq, [])), ('clean', g['clean'].get(seq, []))):
            for run, d in runs:
                n = len(d['t_rel'])
                cl = (np.arange(n) * 0 + cid + 1 + (d['t_rel'] // BLOCK)).astype(int)  # background blocks
                base = cid + 1 + int(d['t_rel'].max() // BLOCK) + 2
                sets = {t: np.zeros(n, bool) for t in TYPES}
                nodiv = np.ones(n, bool)
                if kind == 'inj':
                    for e in json.load(open(f'{run}/schedule.json'))['events']:
                        m = win_mask(d, e)
                        cl[m] = base + e['id']
                        sets[e['type']] |= m
                        if e['t_start'] <= d['div_t'][0] < e['t_start'] + e['duration'] + 5.0:
                            nodiv &= ~m
                else:
                    for t in TYPES:
                        sets[t][:] = True
                cid = base + 100
                keep = d['t_rel'] < d['div_t'][0]   # R5: windows after the estimator was lost are dropped ...
                if kind == 'inj':
                    for e in json.load(open(f'{run}/schedule.json'))['events']:
                        if e['t_start'] <= d['div_t'][0] < e['t_start'] + e['duration'] + 5.0:
                            keep |= win_mask(d, e)       # ... except inside the event window that contains the divergence
                cols['y'].append((d['verr'] > VTH)[keep])
                cols['cl'].append(cl[keep])
                for s in SIGS:
                    cols[s].append(d[s][keep])
                for t in TYPES:
                    cols[f'set_{t}'].append(sets[t][keep])
                cols['set_pooled'].append(np.ones(int(keep.sum()), bool))
                cols['set_pooled_nodiv'].append(nodiv[keep])
        out.append({k: np.concatenate(v) if v else np.array([]) for k, v in cols.items()})
    return out


def auroc_boot(wd, rng, B=None):
    B = B or globals()['B']
    """Two-stage: sequences, then clusters inside the drawn sequence. Returns AUROC(point, CI) per set and signal, plus paired differences."""
    def stats(parts):
        res = {}
        for t in SETS:
            m = np.concatenate([p[f'set_{t}'] for p in parts])
            y = np.concatenate([p['y'] for p in parts])[m]
            sc = {s: np.concatenate([p[s] for p in parts])[m] for s in SIGS}
            for s in SIGS:
                res[f'{t}|{s}'] = auroc(y, sc[s])
            for s in SIGS[1:]:
                res[f'{t}|cov_v-{s}'] = res[f'{t}|cov_v'] - res[f'{t}|{s}']
            res[f'{t}|n_pos'] = float(y.sum()); res[f'{t}|n'] = float(len(y))
        return res
    point = stats(wd)
    acc = {k: [] for k in point}
    idx = []
    for p in wd:
        u = np.unique(p['cl'])
        idx.append((u, {c: np.flatnonzero(p['cl'] == c) for c in u}))
    for _ in range(B):
        pick = rng.integers(0, len(wd), len(wd))
        parts = []
        for i in pick:
            u, ix = idx[i]
            ch = rng.choice(u, len(u), replace=True)
            sel = np.concatenate([ix[c] for c in ch])
            parts.append({k: v[sel] for k, v in wd[i].items()})
        r = stats(parts)
        for k, v in r.items():
            if np.isfinite(v):
                acc[k].append(v)
    return {k: {'point': float(point[k]), 'ci': ([float(np.percentile(v, 2.5)), float(np.percentile(v, 97.5))] if len(v) > 20 else [np.nan, np.nan]),
                'n_valid': len(v)} for k, v in acc.items()} | {k: {'point': float(point[k])} for k in point if k not in acc or not acc[k]}


def baseline_rho(g):
    """rho on no-fault windows: (a) the clean controls after the alignment window; (b) the gaps of the injected runs (>= 3 s before an event,
    >= 10 s after its end, before the estimator is lost, after the alignment window). Per run, then median over runs, two-stage bootstrap over sequences."""
    out = {}
    for name, key in (('clean_controls', 'clean'), ('injected_gaps', 'inj')):
        by_seq = []
        for seq, runs in sorted(g[key].items()):
            vals = {'rho_p': [], 'rho_pf': [], 'rho_v0': [], 'rho_v2': [], 'nees_p': [], 'n': []}
            for run, d in runs:
                m = (d['t_rel'] >= d['t_rel'][0] + ALIGN_S) & (d['t_rel'] < d['div_t'][0])
                if key == 'inj':
                    for ev in json.load(open(f'{run}/schedule.json'))['events']:
                        m &= ~((d['t_rel'] >= ev['t_start'] - 3.0) & (d['t_rel'] < ev['t_start'] + ev['duration'] + 10.0))
                if m.sum() < 50:
                    continue
                vals['rho_p'].append(rho(d['e2_p'][m].sum(), d['trS_p'][m].sum(), m.sum()))
                vals['rho_pf'].append(rho(d['e2_pf'][m].sum(), d['trS_p'][m].sum(), m.sum()))
                vals['rho_v0'].append(rho(d['e2_v'][m].sum(), d['trS_v'][m].sum(), m.sum(), 0.0))
                vals['rho_v2'].append(rho(d['e2_v'][m].sum(), d['trS_v'][m].sum(), m.sum(), 0.02))
                vals['nees_p'].append(float(d['nees_p'][m].mean()))
                vals['n'].append(int(m.sum()))
            by_seq.append({k: np.array(v, float) for k, v in vals.items()})
        by_seq = [b for b in by_seq if len(b['n'])]
        if not by_seq:
            continue
        stat = lambda d: {f'{k}|median': float(np.median(d[k])) for k in ('rho_p', 'rho_pf', 'rho_v0', 'rho_v2', 'nees_p')} | {'n_runs': float(len(d['n'])), 'n_windows': float(d['n'].sum())}  # noqa: E731
        out[name] = two_stage(by_seq, stat, np.random.default_rng(SEED))
    return out


def conformal_threshold(x, alpha=0.015):
    x = np.sort(x)
    k = int(np.ceil((len(x) + 1) * (1 - alpha)))
    return float(x[min(k, len(x)) - 1])


def operating_point(g, v1_clean):
    """Descriptive: split-conformal 1.5 % thresholds from the dev (V1) clean controls; recall/precision on all windows of g, FPR and
    alarm episodes per minute on g's clean controls."""
    thr = {s: conformal_threshold(np.concatenate([per_window(r, json.load(open(f'{r}/qc.json'))['seq'])[s] for r in v1_clean])) for s in SIGS}
    allw = [d for runs in list(g['inj'].values()) + list(g['clean'].values()) for _, d in runs]
    y = np.concatenate([d['verr'] > VTH for d in allw])
    out = {'thresholds': thr}
    for s in SIGS:
        f = np.concatenate([d[s] > thr[s] for d in allw])
        cw = [d for runs in g['clean'].values() for _, d in runs]
        fc = np.concatenate([d[s] > thr[s] for d in cw])
        ep = sum(int(x[0]) + int(np.sum(x[1:] & ~x[:-1])) for x in (d[s] > thr[s] for d in cw))
        out[s] = {'recall': float(f[y].mean()), 'precision': float(y[f].mean()) if f.any() else None, 'fpr_clean': float(fc.mean()),
                  'alarm_episodes_per_min_clean': ep / (len(fc) * 0.1 / 60.0)}
    return out


def group_runs(name):
    if name == 'test':
        inj = [r for r in find_runs(f'{T4}/runs/test') if os.path.basename(r) in MH]
        cl = [r for r in find_runs(f'{T4}/runs/clean') if os.path.basename(r) in MH]
    elif name == 'val':
        inj = [r for r in find_runs(f'{T4}/runs/val')]
        cl = [r for r in find_runs(f'{T4}/runs/clean') if os.path.basename(r) not in MH]
    elif name == 'supp':
        inj = [r for r in find_runs(f'{T4}/runs/supp') if os.path.basename(r) in MH]
        cl = [r for r in find_runs(f'{T4}/runs/clean') if os.path.basename(r) in MH]
    elif name == 'test_supp':
        a, b = group_runs('test'), group_runs('supp')
        return a[0] + b[0], a[1]
    elif name == 'all8':
        a, b = group_runs('test'), group_runs('val')
        return a[0] + b[0], a[1] + b[1]
    elif name.startswith('dev_'):
        cfg = name[4:]
        inj = find_runs(f'{T4}/runs/dev/{cfg}')
        cl = [] if cfg == 'nocalib' else [r for r in find_runs(f'{T4}/runs/clean') if os.path.basename(r) not in MH]
    return inj, cl


def main(out_path, sets):
    res = {}
    for name in sets:
        inj, cl = group_runs(name)
        if not inj:
            continue
        g = load_group(inj, cl, strict=not name.startswith('dev_'))
        ev = g['events']
        seqs = sorted({e['seq'] for e in ev})
        rng = np.random.default_rng(SEED)
        r = {'n_runs_injected': sum(len(v) for v in g['inj'].values()), 'n_runs_clean': sum(len(v) for v in g['clean'].values()),
             'sequences': seqs}
        r['counts'] = {t: {'injected': sum(e['type'] == t for e in ev), 'uncontaminated': sum(e['type'] == t and not e['contaminated'] for e in ev),
                           'degrading': sum(e['type'] == t and e['degrading'] and not e['contaminated'] for e in ev),
                           'excluded_align': sum(e['type'] == t and not e['align_ok'] for e in ev)} for t in TYPES}
        sched_n = {t: sum(1 for runs in g['inj'].values() for run, _ in runs for x in json.load(open(f'{run}/schedule.json'))['events'] if x['type'] == t) for t in TYPES}
        for t in TYPES:
            r['counts'][t]['scheduled'] = sched_n[t]
            r['counts'][t]['lost_after_divergence'] = sched_n[t] - r['counts'][t]['injected']
        r['counts']['total'] = {k: sum(r['counts'][t][k] for t in TYPES) for k in r['counts']['blackout']}
        use = [e for e in ev if not e['contaminated'] and e['align_ok']]
        for deg in (True, False):
            r['events_degrading' if deg else 'events_all'] = two_stage(event_arrays(use, seqs), event_stat(deg), np.random.default_rng(SEED))
        r['baseline'] = baseline_rho(g)
        if cl:
            r['auroc'] = auroc_boot(window_data(g), np.random.default_rng(SEED))
            v1c = [x for x in find_runs(f'{T4}/runs/clean') if os.path.basename(x) not in MH]
            if name == 'test' and v1c:
                r['operating_point'] = operating_point(g, v1c)
        r['event_rows'] = [{k: (v if not isinstance(v, (np.floating, np.integer)) else float(v)) for k, v in e.items()
                            if k not in ('run',)} | {'run': os.path.relpath(e['run'], T4)} for e in ev]
        res[name] = r
        print(name, r['counts']['total'], flush=True)
    json.dump(res, open(out_path, 'w'), indent=1, default=float)


if __name__ == '__main__':
    sets = sys.argv[sys.argv.index('--sets') + 1].split(',') if '--sets' in sys.argv else ['test', 'val']
    if '--B' in sys.argv:   # debugging only; the reported results use B = 2000
        B = int(sys.argv[sys.argv.index('--B') + 1])
    main(sys.argv[1], sets)
