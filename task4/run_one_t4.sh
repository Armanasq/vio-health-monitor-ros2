#!/usr/bin/env bash
# Task 4 replay: OpenVINS + image injector + IMU injector + monitor, bag played at RATE x with /imu0 -> /imu0_clean.
# usage: run_one_t4.sh SEQ SCHEDULE_JSON OUT_DIR ROS_DOMAIN_ID [RATE=0.33] [OV_CONFIG_DIR=default]
# Same structure as scripts/run_one.sh (process groups, escalation to SIGKILL); adds load-average logging in run.json.
set -e
SEQ=$1; SCHED=$(realpath "$2"); OUT=$(realpath -m "$3"); DOM=$4; RATE=${5:-0.33}; OVD=${6:-}
R="$(cd "$(dirname "$0")/.." && pwd)"
source "$R/env.sh"
export ROS_DOMAIN_ID=$DOM ROS_LOG_DIR="$OUT/ros_log"
mkdir -p "$OUT"; rm -rf "$OUT/rec"
OFF=$(python3 -c "import json;print(json.load(open('$R/config/sequences.json'))['$SEQ']['start_offset_s'])")
BIAS=$(python3 -c "import json;print(','.join(map(str,json.load(open('$R/config/sequences.json'))['$SEQ']['gyro_bias_preflight'])))")
OVC=""; [ -n "$OVD" ] && OVC="ov_config:=$(realpath "$OVD")/estimator_config.yaml"
cp "$SCHED" "$OUT/schedule.json"
LOAD0=$(cut -d' ' -f1-3 /proc/loadavg)
# NOIMUHOP=1: diagnostic variant without the IMU forwarder (bag publishes /imu0 directly, as in the earlier study)
IMUINJ=true; REMAP="--remap /imu0:=/imu0_clean"
if [ -n "$NOIMUHOP" ]; then IMUINJ=false; REMAP=""; fi
set -m
ros2 launch estimator_health study.launch.py out_dir:="$OUT" schedule:="$SCHED" gyro_bias:="$BIAS" imu_inject:=$IMUINJ $OVC > "$OUT/launch.log" 2>&1 &
LP=$!
ros2 bag record -o "$OUT/rec" /ov_msckf/odomimu /ov_msckf/poseimu /fault_injector/event /estimator_health/signals > "$OUT/record.log" 2>&1 &
RP=$!
python3 "$R/task4/wait_graph_t4.py" > "$OUT/wait_graph.log" 2>&1 || true
sleep 1
T0=$(date +%s.%N)
ros2 bag play "$R/data/bags/$SEQ" --rate "$RATE" --start-offset "$OFF" --read-ahead-queue-size 2000 \
     --topics /imu0 /cam0/image_raw_clean /cam1/image_raw_clean $REMAP > "$OUT/play.log" 2>&1
T1=$(date +%s.%N)
LOAD1=$(cut -d' ' -f1-3 /proc/loadavg)
sleep 3
kill -INT -- -$RP 2>/dev/null || true; kill -INT -- -$LP 2>/dev/null || true
for i in $(seq 20); do kill -0 -- -$LP 2>/dev/null || break; sleep 1; done
kill -KILL -- -$LP 2>/dev/null || true
wait $RP 2>/dev/null || true; wait $LP 2>/dev/null || true
python3 -c "import json;json.dump({'seq':'$SEQ','schedule':'$SCHED','play_start_wall':$T0,'play_wall_s':$T1-$T0,'rate':$RATE,'domain':$DOM,'ov_config':'${OVD:-default}','load_start':'$LOAD0','load_end':'$LOAD1'},open('$OUT/run.json','w'))"
echo "done $SEQ -> $OUT"
