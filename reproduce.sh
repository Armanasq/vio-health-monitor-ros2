#!/usr/bin/env bash
# One command from nothing to results: download (MD5-verified) -> build -> convert -> replay all runs -> evaluate.
# Needs: ROS 2 Humble at /opt/ros/humble, system Eigen/Ceres/Boost/OpenCV (see PROGRESS.md), docker not required.
# Runtime: ~25 GB download, ~2 h of 1x replays with 3 in parallel, ~10 min post-processing.
set -e
cd "$(dirname "$0")"
./scripts/download_euroc.sh vicon_room1.zip machine_hall.zip  # MD5 vs repository metadata (V2 not used: see REPORT deviations)
./scripts/build.sh                                            # .venv (requirements.txt) + colcon (OpenVINS 6948812 + estimator_health)
./scripts/extract_euroc.sh                                    # data/euroc/<SEQ>/mav0 (+ SHA256SUMS of the inner zips)
diff <(sort data/euroc/SHA256SUMS) <(sort config/data_SHA256SUMS) && echo "inner zip hashes match"
source env.sh
for d in data/euroc/*/; do s=$(basename "$d"); [ -d "data/bags/$s" ] || python3 scripts/asl_to_rosbag2.py "data/euroc/$s" "data/bags/$s"; done
python3 scripts/prepare_sequences.py                          # config/sequences.json, data/gt/*.tum
rm -rf /tmp/eh_sched_check; for k in 1 2; do python3 scripts/make_schedules.py data/euroc /tmp/eh_sched_check $k > /dev/null; done
diff -r /tmp/eh_sched_check/seed1 config/schedules/seed1 && diff -r /tmp/eh_sched_check/seed2 config/schedules/seed2 && echo "schedules reproduce"
python3 scripts/check_reference_models.py                     # reference models vs published EuRoC numbers
python3 scripts/reference_accuracy.py                         # references on raw IMU, 3 bias treatments
SEQS=MH_01_easy,MH_02_easy,MH_03_medium,MH_04_difficult,MH_05_difficult,V1_01_easy,V1_02_medium,V1_03_difficult
python3 scripts/run_batch.py 3 $SEQS clean,clean_rep,seed1,seed2
python3 scripts/postprocess.py 8                              # ATE, labels, offline ablations, evaluate.py, analysis_extra.py
python3 scripts/positive_control.py
python3 scripts/figures.py seed2/MH_04_difficult
