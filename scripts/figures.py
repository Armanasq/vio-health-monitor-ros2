#!/usr/bin/env python3
"""Report figures from results/eval.json and results/analysis_extra.json (static PNG)."""
import json
import os
import subprocess
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FAM = {'tilt': ('#2a78d6', 'tilt disagreement (IMU-only reference)'), 'own': ('#eb6834', "estimator's own signals"),
       'spec': ('#1baf7a', 'spectral baseline (Lanegger et al.)'), 'oracle': ('#52514e', 'oracle: estimator tilt error vs GT')}
plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.edgecolor': '#52514e', 'axes.labelcolor': '#0b0b0b', 'xtick.color': '#52514e',
                     'ytick.color': '#0b0b0b', 'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb'})


def fam(k):
    if k == 'tilt_est_gt':
        return 'oracle'
    if k.startswith('tilt'):
        return 'tilt'
    if k.startswith('spec'):
        return 'spec'
    return 'own'


def auroc_fig(ev):
    rows = sorted(ev['signals'], key=lambda r: r['auroc'])
    fig, ax = plt.subplots(figsize=(6.5, 0.24 * len(rows) + 1.2))
    for i, r in enumerate(rows):
        c = FAM[fam(r['signal'])][0]
        ax.plot(r['auroc_ci'], [i, i], color=c, lw=2, solid_capstyle='round')
        ax.plot(r['auroc'], i, 'o', ms=6, color=c, mec='#fcfcfb', mew=1.5)
        ax.plot(r['auroc_shift30s'], i, '|', ms=7, color='#9b9a94')
    ax.axvline(0.5, color='#9b9a94', lw=0.8, ls=':')
    ax.set_yticks(range(len(rows)), [r['signal'] for r in rows])
    ax.set_xlabel('AUROC on test sequences (dot, 95 % cluster-bootstrap CI); grey tick = 30 s time-shift control')
    ax.set_xlim(0.2, 1.0)
    for k, (c, lab) in FAM.items():
        ax.plot([], [], 'o', color=c, label=lab)
    ax.legend(loc='lower right', frameon=False, fontsize=8)
    ax.grid(axis='x', color='#e6e5e0', lw=0.6)
    fig.tight_layout()
    fig.savefig(f'{R}/figs/auroc_test.png', dpi=150)


def physics_fig(ex, thr):
    ph = ex['physics']
    ev = ph['outage_events']
    if not ev:
        return
    fig, ax = plt.subplots(figsize=(5.2, 4))
    x = [e['implied_tilt_deg'] for e in ev]
    y = [e['est_tilt_err_max_deg'] for e in ev]
    ax.plot(x, y, 'o', color='#2a78d6', ms=6, mec='#fcfcfb', mew=1.2, label='4-8 s drop/blackout events (all runs)')
    p95 = thr
    ax.axhline(p95, color='#eb6834', lw=2, label=f'pre-registered tilt_riann threshold = {p95:.2f}° (1.5 % FAR, calib. clean)')
    lim = max(max(x), max(y), p95) * 1.15
    ax.plot([0, lim], [0, lim], color='#9b9a94', lw=0.8, ls=':', label='y = x')
    ax.set_xlim(0, lim)
    ax.set_ylim(0, lim)
    ax.set_xlabel('tilt error that would explain the velocity-error growth, slope/g [deg]')
    ax.set_ylabel("estimator's max tilt error vs GT in the event [deg]")
    ax.legend(frameon=False, fontsize=7.5, loc='upper left')
    fig.tight_layout()
    fig.savefig(f'{R}/figs/physics_outage_tilt.png', dpi=150)


def delay_fig(ev):
    keys = ['cov_p', 'cov_v', 'dcov_p', 'neg_nfeat_slam', 'spec_p10', 'tilt_riann', 'tilt_tg_dcm']
    deg = [e for e in ev['events'] if e['degrading'] and not e['contaminated']]
    data, labs = [], []
    for k in keys:
        d = [e[f'det_{k}'] - e['t_err'] for e in deg if e[f'det_{k}'] is not None]
        data.append(d)
        labs.append(f'{k}\n{len(d)}/{len(deg)} det.')
    fig, ax = plt.subplots(figsize=(7, 3.4))
    for i, (d, k) in enumerate(zip(data, keys)):
        c = FAM[fam(k)][0]
        jitter = np.random.default_rng(i).uniform(-0.15, 0.15, len(d))
        ax.plot(np.full(len(d), i) + jitter, d, 'o', ms=4.5, color=c, alpha=0.8, mec='none')
        if d:
            ax.plot([i - 0.25, i + 0.25], [np.median(d)] * 2, color='#0b0b0b', lw=2)
    ax.axhline(0, color='#9b9a94', lw=0.8, ls=':')
    ax.set_xticks(range(len(keys)), labs, fontsize=7.5)
    ax.set_ylabel('detection time − error onset [s]\n(< 0: before |v err| > 0.2 m/s)')
    ax.grid(axis='y', color='#e6e5e0', lw=0.6)
    fig.tight_layout()
    fig.savefig(f'{R}/figs/event_delays_test.png', dpi=150)


def main():
    os.makedirs(f'{R}/figs', exist_ok=True)
    ev = json.load(open(f'{R}/results/eval.json'))
    auroc_fig(ev)
    delay_fig(ev)
    if os.path.exists(f'{R}/results/analysis_extra.json'):
        physics_fig(json.load(open(f'{R}/results/analysis_extra.json')), ev['thresholds']['tilt_riann'])
    for run in sys.argv[1:]:  # example time series
        subprocess.run([sys.executable, f'{R}/scripts/plot_run.py', f'{R}/runs/{run}',
                        f'{R}/figs/timeseries_{run.replace("/", "_")}.png'], check=True)


if __name__ == '__main__':
    main()
