#!/usr/bin/env python3
"""Run many replays in parallel (each in its own ROS_DOMAIN_ID), skip finished ones, then post-process
(ATE + label table). usage: run_batch.py NPAR SEQ[,SEQ..] KIND[,KIND..]   KIND in clean, seed1, seed2, clean_rep"""
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def job(arg):
    i, seq, kind = arg
    out = f'{R}/runs/{kind}/{seq}'
    if os.path.exists(f'{out}/table.csv'):
        return f'skip {kind}/{seq}'
    sched = (f'{R}/config/schedules/clean.json' if kind.startswith('clean')
             else f'{R}/config/schedules/{kind}/{seq}.json')
    dom = 40 + i
    subprocess.run([f'{R}/scripts/run_one.sh', seq, sched, out, str(dom)], stdout=subprocess.DEVNULL,
                   stderr=open(f'{out}.err', 'w') if os.makedirs(out, exist_ok=True) is None else None)
    env = dict(os.environ)
    py = f'{R}/.venv/bin/python'
    r1 = subprocess.run(['bash', '-c', f'source {R}/env.sh && {py} {R}/scripts/eval_ate.py {out} {seq} && '
                         f'{py} {R}/scripts/labels.py {out} {seq}'], capture_output=True, text=True, env=env)
    return f'{kind}/{seq}: ' + (r1.stdout.strip().splitlines()[0][:160] if r1.returncode == 0 else 'POSTPROC FAILED ' + r1.stderr[-300:])


if __name__ == '__main__':
    npar, seqs, kinds = int(sys.argv[1]), sys.argv[2].split(','), sys.argv[3].split(',')
    jobs = [(i, s, k) for i, (s, k) in enumerate((s, k) for k in kinds for s in seqs)]
    with ThreadPoolExecutor(npar) as ex:
        for msg in ex.map(lambda a: job((a[0] % 50, a[1], a[2])), jobs):
            print(msg, flush=True)
