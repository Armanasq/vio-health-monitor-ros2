#!/usr/bin/env python3
"""Apply the hypotheses H1-H4 and the verdict rule of PREREG_TASK4.md section 8 to results/eval_t4.json (test set). -> results/verdict.json"""
import json
import os
import sys

T4 = os.path.dirname(os.path.abspath(__file__))
TYPES = ['blackout', 'blur', 'time_offset', 'extrinsic', 'imu_bias']
r = json.load(open(f'{T4}/results/eval_t4.json'))['test']
a, ed, ea, c = r['auroc'], r['events_degrading'], r['events_all'], r['counts']
lo = lambda d, k: d[k]['ci'][0]  # noqa: E731
pt = lambda d, k: d[k]['point']  # noqa: E731
H = {}
H['H1'] = {'auroc': pt(a, 'pooled|cov_v'), 'ci': a['pooled|cov_v']['ci'], 'pass': bool(lo(a, 'pooled|cov_v') > 0.70)}
feas = [t for t in TYPES if c[t]['degrading'] >= 5]
per = {t: {'auroc': pt(a, f'{t}|cov_v'), 'ci': a[f'{t}|cov_v']['ci'], 'n_degrading': c[t]['degrading']} for t in TYPES}
H['H1b'] = {'types_with_>=5_degrading': feas, 'n_pass': sum(lo(a, f'{t}|cov_v') > 0.70 for t in feas), 'of': len(feas), 'per_type': per}
H['H2a'] = {'median_rho_p': pt(ed, 'pooled|rho_p|median'), 'ci': ed['pooled|rho_p|median']['ci'], 'pass': bool(lo(ed, 'pooled|rho_p|median') > 1)}
H['H2b'] = {'median_rho_v_2cms': pt(ed, 'pooled|rho_v2|median'), 'ci': ed['pooled|rho_v2|median']['ci'], 'pass': bool(lo(ed, 'pooled|rho_v2|median') > 1)}
H['H2c'] = {'median_ratio_p': pt(ed, 'pooled|ratio_p|median'), 'ci': ed['pooled|ratio_p|median']['ci'], 'pass': bool(lo(ed, 'pooled|ratio_p|median') > 1)}
H['H2c_v'] = {'median_ratio_v_2cms': pt(ed, 'pooled|ratio_v2|median'), 'ci': ed['pooled|ratio_v2|median']['ci'], 'pass': bool(lo(ed, 'pooled|ratio_v2|median') > 1)}
H['H3'] = {'diff': pt(a, 'pooled|cov_v-tilt_riann'), 'ci': a['pooled|cov_v-tilt_riann']['ci'], 'pass': bool(lo(a, 'pooled|cov_v-tilt_riann') > 0)}
h4 = {t: {'auroc': pt(a, f'{t}|tilt_riann'), 'ci': a[f'{t}|tilt_riann']['ci']} for t in ('extrinsic', 'imu_bias')}
H['H4'] = {'per_type': h4, 'pass': bool(any(lo(a, f'{t}|tilt_riann') > 0.6 for t in h4))}
if H['H1']['pass'] and H['H2a']['pass'] and H['H2c']['pass']:
    v = 'CONFIRMED'
elif (not H['H1']['pass']) and (not H['H2a']['pass']):
    v = 'REJECTED'
else:
    v = 'REVISED'
H['verdict'] = v
H['type_specific'] = {t: {'auroc_cov_v_lower<=0.5': bool(lo(a, f'{t}|cov_v') <= 0.5), 'rho_p_median': pt(ed, f'{t}|rho_p|median'), 'rho_p_lower<=1': bool(lo(ed, f'{t}|rho_p|median') <= 1)} for t in TYPES}
json.dump(H, open(f'{T4}/results/verdict.json', 'w'), indent=1, default=float)
print(json.dumps({k: v for k, v in H.items() if k not in ('H1b', 'type_specific')}, indent=1, default=float))
print('H1b', H['H1b']['n_pass'], 'of', H['H1b']['of'], H['H1b']['types_with_>=5_degrading'])
print('type-specific', json.dumps(H['type_specific'], default=float))
