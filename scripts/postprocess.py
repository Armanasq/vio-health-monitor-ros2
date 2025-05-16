#!/usr/bin/env python3
"""Rebuild every run's ATE + label table, run offline ablations (in parallel), then all analyses and figures."""
import glob
import os
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = f'{R}/.venv/bin/python'
VARIANTS = ['same', 'dec2', 'dec4', 'rawbias', 'gtbias']


def one(run):
    seq = os.path.basename(run)
    log = []
    for cmd in ([PY, f'{R}/scripts/eval_ate.py', run, seq], [PY, f'{R}/scripts/labels.py', run, seq]) + \
            tuple([PY, f'{R}/scripts/offline_monitor.py', run, seq, v] for v in VARIANTS):
        r = subprocess.run(cmd, capture_output=True, text=True)
        log.append(f'{os.path.relpath(run, R)} {cmd[2].split("/")[-1]} {cmd[-1]} rc={r.returncode} {r.stderr[-200:] if r.returncode else ""}')
    return '\n'.join(log)


if __name__ == '__main__':
    runs = sorted(d for k in ('clean', 'clean_rep', 'seed1', 'seed2') for d in glob.glob(f'{R}/runs/{k}/*') if os.path.isdir(d))
    with ProcessPoolExecutor(int(sys.argv[1]) if len(sys.argv) > 1 else 8) as ex:
        for msg in ex.map(one, runs):
            print(msg, flush=True)
    for s in ('evaluate.py', 'analysis_extra.py'):
        subprocess.run([PY, f'{R}/scripts/{s}'], check=True)
