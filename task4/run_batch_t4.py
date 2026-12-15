#!/usr/bin/env python3
"""Run a list of Task 4 replays in parallel (each in its own ROS_DOMAIN_ID from a pool of 8), skip finished runs,
post-process (ATE, 10 Hz label table, QC). usage: run_batch_t4.py NPAR JOBS.json [--rate 0.33]
JOBS.json: [{"name": "dev/default/seed101/V1_01_easy", "seq": ..., "schedule": path, "config": dir-or-""}, ...]
A run is 'done' when qc.json exists. Invalid runs (qc.valid false) are moved to runs/_invalid/<name>__tryK and rerun, max 2 times."""
import json
import os
import queue
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
T4 = f'{R}/task4'
DOMAINS = queue.Queue()
for d in [int(x) for x in os.environ.get('T4_DOMAINS', ','.join(map(str, range(60, 68)))).split(',')]:
    DOMAINS.put(d)


def post(out, seq):
    py = f'{R}/.venv/bin/python'
    cmd = (f'source {R}/env.sh && {py} {R}/scripts/eval_ate.py {out} {seq} && {py} {R}/scripts/labels.py {out} {seq} '
           f'&& {py} {T4}/qc.py {out} {seq}')
    return subprocess.run(['bash', '-c', cmd], capture_output=True, text=True)


def job(j, rate):
    out = f'{T4}/runs/{j["name"]}'
    if os.path.exists(f'{out}/qc.json') and json.load(open(f'{out}/qc.json')).get('valid'):
        return f'skip {j["name"]}'
    msg = ''
    for attempt in range(3):
        if os.path.exists(out):
            k = len([p for p in os.listdir(os.path.dirname(out)) if '__try' in p]) if os.path.isdir(os.path.dirname(out)) else 0
            dst = f'{T4}/runs/_invalid/{j["name"].replace("/", "_")}__try{k}'
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.move(out, dst)
        os.makedirs(out, exist_ok=True)
        dom = DOMAINS.get()
        try:
            subprocess.run([f'{T4}/run_one_t4.sh', j['seq'], j['schedule'], out, str(dom), str(rate), j.get('config', '')],
                           stdout=subprocess.DEVNULL, stderr=open(f'{out}.err', 'w'))
        finally:
            DOMAINS.put(dom)
        r = post(out, j['seq'])
        qj = f'{out}/qc.json'
        valid = os.path.exists(qj) and json.load(open(qj)).get('valid')
        msg = f'{j["name"]}: attempt {attempt} ' + ('VALID ' if valid else 'INVALID ') + (
            r.stdout.strip().splitlines()[-1][:300] if r.returncode == 0 and r.stdout.strip() else 'POSTPROC FAILED ' + r.stderr[-300:])
        if valid:
            return msg
    return msg + ' -> gave up after 3 attempts'


if __name__ == '__main__':
    npar, jobs = int(sys.argv[1]), json.load(open(sys.argv[2]))
    rate = float(sys.argv[sys.argv.index('--rate') + 1]) if '--rate' in sys.argv else 0.33
    assert npar <= 8
    with ThreadPoolExecutor(npar) as ex:
        for m in ex.map(lambda j: job(j, rate), jobs):
            print(m, flush=True)
