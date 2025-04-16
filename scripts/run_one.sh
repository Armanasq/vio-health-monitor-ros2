#!/usr/bin/env bash
# One replay run: OpenVINS + injector + monitor (study.launch.py), rosbag2 recording of the outputs, bag replay at 1x.
# usage: run_one.sh SEQ SCHEDULE_JSON OUT_DIR ROS_DOMAIN_ID
# Process groups (set -m) so SIGINT reaches the launch and recorder (non-interactive shells otherwise ignore it).
set -e
SEQ=$1; SCHED=$(realpath "$2"); OUT=$(realpath -m "$3"); DOM=$4
R="$(cd "$(dirname "$0")/.." && pwd)"
source "$R/env.sh"
export ROS_DOMAIN_ID=$DOM ROS_LOG_DIR="$OUT/ros_log"
mkdir -p "$OUT"; rm -rf "$OUT/rec"
OFF=$(python3 -c "import json;print(json.load(open('$R/config/sequences.json'))['$SEQ']['start_offset_s'])")
BIAS=$(python3 -c "import json;print(','.join(map(str,json.load(open('$R/config/sequences.json'))['$SEQ']['gyro_bias_preflight'])))")
cp "$SCHED" "$OUT/schedule.json"
set -m
ros2 launch estimator_health study.launch.py out_dir:="$OUT" schedule:="$SCHED" gyro_bias:="$BIAS" > "$OUT/launch.log" 2>&1 &
LP=$!
ros2 bag record -o "$OUT/rec" /ov_msckf/odomimu /ov_msckf/poseimu /fault_injector/event /estimator_health/signals > "$OUT/record.log" 2>&1 &
RP=$!
python3 "$R/scripts/wait_graph.py" > "$OUT/wait_graph.log" 2>&1 || true
sleep 1
T0=$(date +%s.%N)
ros2 bag play "$R/data/bags/$SEQ" --start-offset "$OFF" --read-ahead-queue-size 2000 \
     --topics /imu0 /cam0/image_raw_clean /cam1/image_raw_clean > "$OUT/play.log" 2>&1
T1=$(date +%s.%N)
sleep 3
kill -INT -- -$RP 2>/dev/null || true; kill -INT -- -$LP 2>/dev/null || true
# run_subscribe_msckf sometimes ignores SIGINT (observed in the smoke run): escalate after 20 s
for i in $(seq 20); do kill -0 -- -$LP 2>/dev/null || break; sleep 1; done
kill -KILL -- -$LP 2>/dev/null || true
wait $RP 2>/dev/null || true; wait $LP 2>/dev/null || true
python3 -c "import json;json.dump({'seq':'$SEQ','schedule':'$SCHED','play_wall_s':$T1-$T0,'domain':$DOM},open('$OUT/run.json','w'))"
echo "done $SEQ -> $OUT"
