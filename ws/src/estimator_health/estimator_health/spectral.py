"""Re-implementation of the spectral-health baseline of Lanegger, Oleynikova, Siegwart, Pantic,
"When Your State Estimator Has Lost The Plot: Detecting Estimator Failures Via Spectral Analysis",
arXiv:2608.10623 (2026). What we follow from the paper (Sec. IV-VI):
  * signal: the estimator's linear velocity expressed in the body frame;
  * PSD by Welch's method, Hann window, segment overlap L/2, each segment mean-removed (detrended),
    segment length L in [N/2, N] with N = number of estimates in the last 1 s (we use L = N/2);
  * health indicator: band power P(f_co, fs/2) = sum_k S[f_k] df above a cut-off f_co (Eq. 3);
    the paper's best single cut-off for its VIO estimator (RoVIO) was 10 Hz -> our default;
  * threshold: chosen on healthy data only so that 1.5 % of healthy windows exceed it (label-free variant).
Not specified in the paper (our choice, documented): the three axes are combined by summing their band
powers (= band power of the velocity vector); the indicator is recomputed every `every_s` seconds.
"""
import collections

import numpy as np
from scipy.signal import welch


class SpectralHealth:
    def __init__(self, window_s=1.0, f_co=(4.0, 10.0, 25.0), every_s=0.05):
        self.window_s, self.f_co, self.every_s = window_s, tuple(f_co), every_s
        self.buf = collections.deque()
        self.last_t, self.last = -np.inf, self._nan()
        if not np.isfinite(window_s) or window_s <= 0 or not np.isfinite(every_s) or every_s <= 0:
            raise ValueError('window_s and every_s must be finite and positive')

    def _nan(self):
        d = {f'spec_p{int(f)}': float('nan') for f in self.f_co}
        d['spec_ptot'] = float('nan')
        return d

    def update(self, t, v_body):
        v_body = np.asarray(v_body, dtype=float)
        if v_body.shape != (3,):
            raise ValueError('v_body must have shape (3,)')
        if not np.isfinite(t) or not np.isfinite(v_body).all():
            self.buf.clear()
            self.last_t, self.last = -np.inf, self._nan()
            return self.last
        if self.buf and t < self.buf[-1][0]:
            self.buf.clear()
            self.last_t, self.last = -np.inf, self._nan()
        elif self.buf and t == self.buf[-1][0]:
            return self.last
        self.buf.append((t, v_body.copy()))
        while self.buf and self.buf[0][0] < t - self.window_s:
            self.buf.popleft()
        if t - self.last_t < self.every_s - 1e-6:
            return self.last
        self.last_t = t
        self.last = band_powers(np.array([b[0] for b in self.buf]), np.array([b[1] for b in self.buf]), self.f_co)
        return self.last


def band_powers(ts, v, f_co):
    ts = np.asarray(ts, dtype=float)
    v = np.asarray(v, dtype=float)
    if ts.ndim != 1 or v.shape != (len(ts), 3):
        raise ValueError('expected timestamps (N,) and velocities (N, 3)')
    n = len(ts)
    out = {}
    if n < 16 or not np.isfinite(ts).all() or not np.isfinite(v).all() or np.any(np.diff(ts) <= 0):
        out = {f'spec_p{int(f)}': float('nan') for f in f_co}
        out['spec_ptot'] = float('nan')
        return out
    dt = float(np.median(np.diff(ts)))
    if not np.isfinite(dt) or dt <= 0:
        out = {f'spec_p{int(f)}': float('nan') for f in f_co}
        out['spec_ptot'] = float('nan')
        return out
    fs = 1.0 / dt
    L = max(8, n // 2)
    f, S = welch(v, fs=fs, window='hann', nperseg=L, noverlap=L // 2, detrend='constant', axis=0)
    S = S.sum(1)  # sum of per-axis PSDs
    df = f[1] - f[0]
    for fc in f_co:
        out[f'spec_p{int(fc)}'] = float(S[f >= fc].sum() * df)
    out['spec_ptot'] = float(S.sum() * df)
    return out


if __name__ == '__main__':  # self-check: white noise power splits by bandwidth, sine power lands below cutoff
    rng = np.random.default_rng(0)
    t = np.arange(200) / 200.0
    v = np.zeros((200, 3)); v[:, 0] = np.sin(2 * np.pi * 2 * t)
    p = band_powers(t, v, (10.0,))
    assert p['spec_p10'] < 1e-3 * p['spec_ptot'], p
    w = rng.normal(0, 1, (200, 3))
    p = band_powers(t, w, (10.0,))
    assert abs(p['spec_ptot'] - 3.0) < 0.6 and abs(p['spec_p10'] / p['spec_ptot'] - 0.9) < 0.06, p
    print('spectral self-check OK')
