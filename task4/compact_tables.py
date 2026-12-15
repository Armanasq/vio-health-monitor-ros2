#!/usr/bin/env python3
"""Compact markdown tables for REPORT_TASK4.md.  usage: compact_tables.py eval_t4.json [eval_val.json eval_dev.json]"""
import json
import sys

T = ['blackout', 'blur', 'time_offset', 'extrinsic', 'imu_bias']


def g(d, k, nd=2, ci=True):
    v = d.get(k)
    if not v or v['point'] != v['point']:
        return 'n/a'
    lo, hi = v['ci'] if 'ci' in v else (float('nan'),) * 2
    return f'{v["point"]:.{nd}f}' + (f' [{lo:.{nd}f}, {hi:.{nd}f}]' if ci and lo == lo else '')


def main(paths):
    R = json.load(open(paths[0]))['test']
    extra = {}
    for p, key in zip(paths[1:], ('val', 'dev_default')):
        try:
            extra[key] = json.load(open(p))[key]
        except Exception:
            pass
    print('TABLE 1 event counts (degrading = failing window inside [onset, end+5 s], uncontaminated)')
    print('| type | test scheduled | analysable | degrading | diverging | val degrading/analysable | dev degrading/analysable |\n|---|---|---|---|---|---|---|')
    tot = [0, 0, 0, 0]
    for t in T:
        c = R['counts'][t]
        div = sum(1 for e in R['event_rows'] if e['type'] == t and e.get('diverges') and not e['contaminated'])
        v = extra.get('val', {}).get('counts', {}).get(t, {})
        dd = extra.get('dev_default', {}).get('counts', {}).get(t, {})
        print(f"| {t} | {c['scheduled']} | {c['injected']} | {c['degrading']} | {div} | {v.get('degrading', '-')}/{v.get('injected', '-')} | {dd.get('degrading', '-')}/{dd.get('injected', '-')} |")
    c = R['counts']['total']
    print(f"| all | {c['scheduled']} | {c['injected']} | {c['degrading']} | {sum(1 for e in R['event_rows'] if e.get('diverges') and not e['contaminated'])} | "
          f"{extra.get('val', {}).get('counts', {}).get('total', {}).get('degrading', '-')}/{extra.get('val', {}).get('counts', {}).get('total', {}).get('injected', '-')} | "
          f"{extra.get('dev_default', {}).get('counts', {}).get('total', {}).get('degrading', '-')}/{extra.get('dev_default', {}).get('counts', {}).get('total', {}).get('injected', '-')} |")
    a = R['auroc']
    print('\nTABLE 2 AUROC for failing windows (test): point [95 % CI]')
    print('| set | failing windows | cov_v | cov_p | -nfeat_slam | tilt_riann | cov_v minus tilt |\n|---|---|---|---|---|---|---|')
    for t in T + ['pooled', 'pooled_nodiv']:
        print(f"| {t} | {a[t + '|n_pos']['point']:.0f} | " + ' | '.join(g(a, f'{t}|{s}', 3) for s in ('cov_v', 'cov_p', 'neg_nfeat_slam', 'tilt_riann')) + f" | {g(a, t + '|cov_v-tilt_riann', 3)} |")
    for key, title in (('events_degrading', 'degrading events'), ('events_all', 'all uncontaminated events')):
        e = R[key]
        print(f'\nTABLE 3 understatement, {title} (test): median [95 % CI]')
        print('| type | n | rho_p | rho_p, matched clean | ratio rho_p fault/clean | rho_v (2 cm/s floor) | ratio rho_v | share rho_p >1 / >2 / >3 |\n|---|---|---|---|---|---|---|---|')
        for t in T + ['pooled']:
            print(f"| {t} | {e[t + '|n']['point']:.0f} | {g(e, t + '|rho_p|median')} | {g(e, t + '|rho_p_c|median')} | {g(e, t + '|ratio_p|median')} | {g(e, t + '|rho_v2|median')} | {g(e, t + '|ratio_v2|median')} | "
                  f"{g(e, t + '|rho_p|frac>1', 2, False)} / {g(e, t + '|rho_p|frac>2', 2, False)} / {g(e, t + '|rho_p|frac>3', 2, False)} |")
    print('\nTABLE 4 sensitivity, pooled medians [95 % CI]')
    for key in ('events_degrading', 'events_all'):
        e = R[key]
        print(key, {k: g(e, f'pooled|{k}|median') for k in ('rho_p', 'rho_pf', 'rho_v0', 'rho_v1', 'rho_v2', 'ratio_p', 'ratio_pf', 'ratio_v0', 'ratio_v2', 'nees_p', 'nees_p_c', 'nees_v2', 'nees_v2_c')})
    print('\nBASELINE no-fault windows:')
    for k, b in R['baseline'].items():
        print(' ', k, {m: g(b, f'{m}|median') for m in ('rho_p', 'rho_pf', 'rho_v0', 'rho_v2', 'nees_p')}, 'runs', b['n_runs']['point'], 'windows', b['n_windows']['point'])
    print('\nOPERATING POINT:', json.dumps(R.get('operating_point', {}), default=float))


if __name__ == '__main__':
    main(sys.argv[1:])
