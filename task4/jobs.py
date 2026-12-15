#!/usr/bin/env python3
"""Job lists for run_batch_t4.py.  usage: jobs.py STAGE [seeds...]   STAGE in passthrough|dev|clean|test|val"""
import json
import os
import sys

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
T4 = f'{R}/task4'
V1 = ['V1_01_easy', 'V1_02_medium', 'V1_03_difficult']
MH = ['MH_01_easy', 'MH_02_easy', 'MH_03_medium', 'MH_04_difficult', 'MH_05_difficult']
NOCAL = f'{T4}/config/euroc_mav_nocalib'
CLEAN = f'{R}/config/schedules/clean.json'


def frozen_cfg():
    return NOCAL if json.load(open(f'{T4}/params_test.json'))['config'] == 'nocalib' else ''


def main(stage, seeds):
    J = []
    if stage == 'passthrough':  # default config (comparison with the earlier clean runs)
        J = [dict(name=f'passthrough/{s}', seq=s, schedule=CLEAN, config='') for s in V1 + MH]
    elif stage == 'dev':
        for cfg, d in (('default', ''), ('nocalib', NOCAL)):
            for k in seeds:
                J += [dict(name=f'dev/{cfg}/seed{k}/{s}', seq=s, schedule=f'{T4}/schedules/dev/seed{k}/{s}.json', config=d) for s in V1]
    elif stage == 'clean':
        J = [dict(name=f'clean/{c}/{s}', seq=s, schedule=CLEAN, config=frozen_cfg()) for c in ('a', 'b') for s in V1 + MH]
    elif stage == 'supp':
        for k in seeds:
            J += [dict(name=f'supp/seed{k}/{s}', seq=s, schedule=f'{T4}/schedules/supp/seed{k}/{s}.json', config=frozen_cfg()) for s in MH]
    elif stage in ('test', 'val'):
        for k in seeds:
            J += [dict(name=f'{stage}/seed{k}/{s}', seq=s, schedule=f'{T4}/schedules/{stage}/seed{k}/{s}.json', config=frozen_cfg())
                  for s in (MH if stage == 'test' else V1)]
    name = f'{T4}/jobs/{stage}_{"_".join(map(str, seeds)) or "all"}.json'
    json.dump(J, open(name, 'w'), indent=1)
    print(name, len(J))


if __name__ == '__main__':
    main(sys.argv[1], [int(x) for x in sys.argv[2:]])
