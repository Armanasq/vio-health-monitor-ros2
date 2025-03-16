#!/usr/bin/env python3
"""Time-series figure of one run: labels, signals, injected windows. usage: plot_run.py RUN_DIR OUT.png"""
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

T = np.genfromtxt(sys.argv[1] + '/table.csv', delimiter=',', names=True)
t = T['t_rel']
rows = [('verr', 'vel. error [m/s]'), ('rpe1', 'RPE 1 s [m]'), ('tilt_est_gt', 'est. tilt err vs GT [deg]'),
        ('tilt_riann', 'tilt disagr. RIANN [deg]'), ('tilt_tg_dcm', 'tilt disagr. TG-DCM [deg]'),
        ('cov_p', 'trace P_pos [m²]'), ('spec_p10', 'spectral P(≥10 Hz)'), ('nfeat_slam', '# SLAM feats')]
rows = [r for r in rows if r[0] in T.dtype.names]
fig, ax = plt.subplots(len(rows), 1, figsize=(10, 1.4 * len(rows)), sharex=True)
for a, (k, lab) in zip(ax, rows):
    a.plot(t, T[k], lw=0.8, color='k')
    a.set_ylabel(lab, fontsize=7, rotation=0, ha='right')
    if k in ('cov_p', 'spec_p10'):
        a.set_yscale('log')
    inj = T['inj'] > 0
    a.fill_between(t, 0, 1, where=inj, transform=a.get_xaxis_transform(), color='tab:red', alpha=0.2, lw=0)
ax[-1].set_xlabel('time since first image [s] (red = injected window)')
plt.tight_layout()
plt.savefig(sys.argv[2], dpi=110)
