#!/usr/bin/env python3
"""Markdown tables from results/eval_t4.json for REPORT_TASK4.md.  usage: report_tables.py EVAL.json SET"""
import json
import sys

TYPES = ['blackout', 'blur', 'time_offset', 'extrinsic', 'imu_bias', 'pooled']


def f(d, k, nd=2):
    v = d.get(k)
    if not v or v['point'] != v['point']:
        return 'n/a'
    lo, hi = v['ci']
    ci = '' if lo != lo else f' [{lo:.{nd}f}, {hi:.{nd}f}]'
    return f'{v["point"]:.{nd}f}{ci}'


def main(path, name):
    r = json.load(open(path))[name]
    c = r['counts']
    print(f'### {name}: runs injected {r["n_runs_injected"]}, clean {r["n_runs_clean"]}, sequences {r["sequences"]}')
    print('| type | scheduled | analysable | uncontaminated | degrading | diverging |\n|---|---|---|---|---|---|')
    ev = r['event_rows']
    for t in TYPES[:-1] + ['total']:
        x = c[t]
        div = sum(1 for e in ev if (t == 'total' or e['type'] == t) and e.get('diverges') and not e['contaminated'])
        print(f'| {t} | {x["scheduled"]} | {x["injected"]} | {x["uncontaminated"]} | {x["degrading"]} | {div} |')
    if 'auroc' in r:
        print('\nAUROC (point [95 % CI]); n_pos = failing windows')
        print('| set | n_pos | cov_v | cov_p | neg_nfeat_slam | tilt_riann | cov_v - tilt |\n|---|---|---|---|---|---|---|')
        a = r['auroc']
        for t in TYPES + ['pooled_nodiv']:
            print(f'| {t} | {a[t + "|n_pos"]["point"]:.0f} | ' + ' | '.join(f(a, f'{t}|{s}', 3) for s in ('cov_v', 'cov_p', 'neg_nfeat_slam', 'tilt_riann')) + f' | {f(a, t + "|cov_v-tilt_riann", 3)} |')
    for key, title in (('events_degrading', 'degrading events'), ('events_all', 'all uncontaminated events')):
        e = r[key]
        print(f'\nUnderstatement, {title}: median [95 % CI]')
        print('| type | n | rho_p | rho_p matched clean | ratio_p | rho_p (full-traj align) | rho_v 0 cm/s | rho_v 2 cm/s | ratio_v 2 | frac rho_p>1 | >2 | >3 | clean window also failing |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|')
        for t in TYPES:
            print(f'| {t} | {e[t + "|n"]["point"]:.0f} | ' + ' | '.join([f(e, f'{t}|rho_p|median'), f(e, f'{t}|rho_p_c|median'), f(e, f'{t}|ratio_p|median'),
                                                                     f(e, f'{t}|rho_pf|median'), f(e, f'{t}|rho_v0|median'), f(e, f'{t}|rho_v2|median'),
                                                                     f(e, f'{t}|ratio_v2|median')] + [f(e, f'{t}|rho_p|frac>{k}', 2) for k in (1, 2, 3)] + [f(e, f'{t}|clean_fail|mean', 2)]) + ' |')
    if 'baseline' in r:
        print('\nBaseline rho on no-fault windows (median over runs [95 % CI])')
        for k, b in r['baseline'].items():
            print(' ', k, {m: f(b, f'{m}|median') for m in ('rho_p', 'rho_pf', 'rho_v0', 'rho_v2', 'nees_p')}, 'runs', b['n_runs']['point'])
    if 'operating_point' in r:
        print('\nOperating point (V1 clean thresholds, 1.5 %)')
        for s, v in r['operating_point'].items():
            if s != 'thresholds':
                print(' ', s, {k: (round(x, 3) if x is not None else None) for k, x in v.items()})


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
