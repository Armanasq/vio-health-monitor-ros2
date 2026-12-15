#!/usr/bin/env bash
# Stage 2: wait for the clean controls, fix the lag threshold once, run test seeds 1-4 + validation seeds, then further test passes by the stopping rule.
cd "$(dirname "$0")"; source ../env.sh
while pgrep -f "run_batch_t4.py 6 jobs/clean_all.json" > /dev/null; do sleep 10; done
echo "clean done $(date)"; python lag_rule.py | tee logs/lag_rule.log
python jobs.py test 1 2 3 4; python jobs.py val 201 202 203
python - <<'PY'
import json
dur = {'MH_01_easy': 142, 'MH_02_easy': 115, 'MH_03_medium': 127, 'MH_04_difficult': 89, 'MH_05_difficult': 97, 'V1_01_easy': 145, 'V1_02_medium': 84, 'V1_03_difficult': 105}
J = json.load(open('jobs/test_1_2_3_4.json')) + json.load(open('jobs/val_201_202_203.json'))
J.sort(key=lambda j: (-dur[j['seq']]))
json.dump(J, open('jobs/stage2a.json', 'w'), indent=1)
PY
python run_batch_t4.py 6 jobs/stage2a.json --rate 0.33 > logs/stage2a.log 2>&1
echo "stage2a done $(date)"
for N in 5 6 7 8; do
  if python stop_rule.py $((N-1)) > logs/stop_rule_$((N-1)).log; then echo "stop after pass $((N-1))"; break; fi
  python jobs.py test $N
  python run_batch_t4.py 6 jobs/test_$N.json --rate 0.33 > logs/test_$N.log 2>&1
  echo "pass $N done $(date)"
done
python stop_rule.py 8 > logs/stop_rule_final.log; cat logs/stop_rule_final.log
echo "stage2 finished $(date)"
