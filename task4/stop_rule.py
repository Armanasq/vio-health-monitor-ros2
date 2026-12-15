#!/usr/bin/env python3
"""Stopping rule for test passes (PREREG_TASK4.md section 5). usage: stop_rule.py N -> prints counts, exit 0 if the study may stop after pass N.
Stop after the first pass N >= 4 at which test degrading events >= 50 and every type with a dev yield >= 5 % has >= 8 degrading events, or at N = 8.
Counts only (uncontaminated events); no metric values are looked at."""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from t4lib import T4, classify_events, find_runs  # noqa: E402

N = int(sys.argv[1])
ev = []
for r in find_runs(f'{T4}/runs/test'):
    if json.load(open(f'{r}/qc.json'))['valid']:
        ev += [e for e in classify_events(r) if not e['contaminated'] and not e['excluded']]
types = ['blackout', 'blur', 'time_offset', 'extrinsic', 'imu_bias']
deg = {t: sum(e['degrading'] for e in ev if e['type'] == t) for t in types}
n = {t: sum(1 for e in ev if e['type'] == t) for t in types}
dev = json.load(open(f'{T4}/results/dev_rules_report.json'))['by_type']
need = [t for t in types if dev[t]['yield'] == dev[t]['yield'] and dev[t]['yield'] >= 0.05]
ok = N >= 4 and sum(deg.values()) >= 50 and all(deg[t] >= 8 for t in need)
print(json.dumps({'pass': N, 'uncontaminated': n, 'degrading': deg, 'total_degrading': sum(deg.values()), 'types_required': need, 'stop': bool(ok or N >= 8)}))
sys.exit(0 if (ok or N >= 8) else 1)
