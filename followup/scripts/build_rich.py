"""POST-HOC / EXPLORATORY. Per-run 10 Hz table (same grid as runs/*/table.csv) enriched with GT-based consistency
quantities from the recorded /ov_msckf/odomimu (pose cov [p, theta] world/IMU-local, twist cov = body-frame velocity):
  nees_vb   body-frame velocity NEES: e = v_b_est - R_gt^T v_gt, Sigma = twist_cov[:3,:3]
  nees_vw   world-frame velocity NEES after full-trajectory posyaw alignment (as ov_eval): e = R_a R_est v_b - v_gt
  nees_p    position NEES, full-trajectory posyaw alignment (ov_eval convention)
  nees_p0   position NEES, alignment at the first evaluated window (covariance starts small there)
  nees_tilt (tilt_est_gt / cov_th)^2  (cov_th = roll/pitch std from the monitor log; ~2 dof)
  ev_* (3 comps of velocity body error), sig_v = sqrt(trace(cov_v)/3), perr_p = aligned position error norm
-> followup/cache/rich__<kind>__<seq>.npz"""
import numpy as np
from fu_common import runs, load_run, load_gt, quat_to_R, nearest, F


def yaw_align(a, b):
    """argmin_{R(yaw), t} sum |R a + t - b|^2."""
    ac, bc = a - a.mean(0), b - b.mean(0)
    th = np.arctan2(np.sum(ac[:, 0] * bc[:, 1] - ac[:, 1] * bc[:, 0]), np.sum(ac[:, 0] * bc[:, 0] + ac[:, 1] * bc[:, 1]))
    c, s = np.cos(th), np.sin(th)
    Ra = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return Ra, b.mean(0) - Ra @ a.mean(0)


def nees(e, S):
    return np.einsum('ni,ni->n', e, np.linalg.solve(S, e[..., None])[..., 0])


def build(kind, seq):
    d, g = load_run(kind, seq), load_gt(seq)
    T, od = d['table'], d['odom']
    t = T['t']
    io, ig = nearest(od[:, 0], t), nearest(g['t'], t)
    p, q, vb = od[io, 1:4], od[io, 4:8], od[io, 8:11]
    P = od[io, 11:47].reshape(-1, 6, 6)[:, :3, :3]
    Sv = od[io, 47:83].reshape(-1, 6, 6)[:, :3, :3]
    Re, Rg = quat_to_R(q), quat_to_R(g['q'][ig])
    vbt = np.einsum('nji,nj->ni', Rg, g['v'][ig])
    out = {'t': t, 't_rel': T['t_rel'], 'verr': T['verr'], 'inj': T['inj'], 'event_id': T['event_id']}
    eb = vb - vbt
    out['ev_x'], out['ev_y'], out['ev_z'] = eb.T
    out['nees_vb'] = nees(eb, Sv)
    out['sig_v'] = np.sqrt(np.trace(Sv, axis1=1, axis2=2) / 3)
    Ra, ta = yaw_align(p, g['p'][ig])
    vw = np.einsum('ij,njk,nk->ni', Ra, Re, vb)
    Svw = np.einsum('ij,njk,nkl,nml,pm->nip', Ra, Re, Sv, Re, Ra)
    out['nees_vw'] = nees(vw - g['v'][ig], Svw)
    Pw = np.einsum('ij,njk,lk->nil', Ra, P, Ra)
    ep = p @ Ra.T + ta - g['p'][ig]
    out['nees_p'], out['perr_p'] = nees(ep, Pw), np.linalg.norm(ep, axis=1)
    out['sig_p'] = np.sqrt(np.trace(P, axis1=1, axis2=2) / 3)
    # first-window alignment: yaw from orientation difference, translation from position
    R0 = Rg[0] @ Re[0].T
    th = np.arctan2(R0[1, 0], R0[0, 0])
    c, s = np.cos(th), np.sin(th)
    R0 = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    ep0 = (p - p[0]) @ R0.T - (g['p'][ig] - g['p'][ig][0])
    out['nees_p0'] = nees(ep0, np.einsum('ij,njk,lk->nil', R0, P, R0))
    out['perr_p0'] = np.linalg.norm(ep0, axis=1)
    out['ep0_x'], out['ep0_y'], out['ep0_z'] = ep0.T
    out['nees_tilt'] = (T['tilt_est_gt'] / T['cov_th']) ** 2
    for k in ('cov_v', 'cov_p', 'nfeat_slam', 'nfeat_msckf', 'tilt_riann', 'spec_p10', 'tilt_est_gt', 'cov_th', 'rpe1'):
        out[k] = T[k]
    np.savez_compressed(f'{F}/cache/rich__{kind}__{seq}.npz', **out)
    return out


def gt_velocity_noise(seq):
    """GT velocity vs central difference of GT position (both from EuRoC state_groundtruth_estimate0)."""
    g = load_gt(seq)
    dt = g['t'][2:] - g['t'][:-2]
    vd = (g['p'][2:] - g['p'][:-2]) / dt[:, None]
    r = g['v'][1:-1] - vd
    return float(np.sqrt(np.mean(r ** 2))), float(np.median(np.abs(r)))


if __name__ == '__main__':
    for k, s in runs():
        o = build(k, s)
        print(k, s, 'median nees_vb %.1f vw %.1f p %.1f p0 %.1f tilt %.1f' % tuple(
            np.nanmedian(o[x]) for x in ('nees_vb', 'nees_vw', 'nees_p', 'nees_p0', 'nees_tilt')))
