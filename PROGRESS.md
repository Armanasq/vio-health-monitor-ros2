# PROGRESS (timestamped stage log; times are local, UTC+03:30)

## 2026-11-27 16:00 Stage 0: setup
- Read the prior KITTI pre-registered check (`~/project/slam_paper/portfolio/03_imu_tilt_check/REPORT.md`): NEGATIVE because
  the complementary filter's pitch is corrupted by car acceleration (pitch RMSE up to 4.6 deg); the GT-tilt oracle reached AUROC up to 0.99.
  Consequence for this study: the reference must stay accurate under acceleration, so a learned reference (RIANN, the applicant's TG-DCM)
  is the main candidate, and we report the reference's own tilt accuracy against GT before using it.
- Created `~/project/estimator_health_ros2` (git, local only).
- EuRoC download: the old robotics.ethz.ch links are gone; the dataset is on the ETH Research Collection
  (handle 20.500.11850/690084). The DSpace REST API lists 3 zips (machine_hall 12.7 GB, vicon_room1 6.0 GB, vicon_room2 6.0 GB) with MD5.
  - Problem: ~0.4 MB/s per connection and HEAD has no Content-Length, so aria2c would not split. Fix: `scripts/pdownload.py`
    (24 parallel resumable curl range requests, MD5 check). Two accidental shell kills (my `pkill -f` pattern matched my own shell) cost ~5 min.
- Build deps for OpenVINS are on the system (Eigen 3.4, Ceres 2.0, Boost 1.74, OpenCV 4.5.4, cv_bridge, image_transport): no sudo needed.

## 16:10-16:35 Stage 1/3/5 in parallel with the download (~3.5 MB/s aggregate)
- OpenVINS cloned (rpng/open_vins 6948812, v2.7-20). Docs read locally from the repo's `docs/*.dox` (WebFetch of docs.openvins.com was blocked).
  Facts used: ROS 2 node `run_subscribe_msckf`, config `euroc_mav`, subscribes `/imu0` (SensorDataQoS), `/cam0/image_raw`,`/cam1/image_raw`
  (message_filters ApproximateTime stereo sync); publishes `/ov_msckf/odomimu` (nav_msgs/Odometry at IMU rate via fast propagation,
  pose covariance 6x6 [p, theta], twist = body-frame velocity + covariance; published only if it has a subscriber), `/ov_msckf/poseimu`
  (after each update), `/ov_msckf/points_msckf`. Docs warn the EuRoC V1_01 GT orientation is inaccurate; the repo ships a recomputed one
  (`ov_data/euroc_mav/V1_01_easy.csv`). `run_ros_eth.sh` uses bag start offsets MH_01 40 s, MH_02 35, MH_03 5, MH_04 10, MH_05 5, V* 0.
- Build failure 1: link errors `ceres::Manifold`/`absl` -> /usr/local/include has Ceres 2.3 headers that shadow the system Ceres 2.0
  that CMake links. Attempt with /usr/local Ceres 2.3 failed (needs CUDA >= 12.2 found via CUDAToolkit). Fix: `ws/compat_include/ceres`
  symlink to /usr/include/ceres passed with -I (ahead of /usr/local/include).
- Lanegger et al. full text: WebFetch blocked; PDF fetched with curl, read with pdftotext. Exact method in `docs/READING.md`.
- Reference models checked BEFORE building anything on them (`scripts/check_reference_models.py` -> `results/reference_models_check.json`):
  RIANN and the applicant's TG-DCM run causally sample-by-sample with carried GRU state (ONNX, 1 thread) and reproduce the
  published EuRoC tilt RMSE of `riann_dev/TG-DCM/results/full_evaluation/tables/per_sequence.csv` to <= 0.003 deg
  (e.g. V1_02 RIANN 1.119 vs 1.119, TG-DCM 1.154 vs 1.154). 50-270 us/sample -> fine at 200 Hz. TG-DCM's training set is
  Myon + TUM-VI rooms 1-3 (riann_dev/TG-DCM/src/tg_dcm/data.py), so EuRoC is held out. NOTE: on EuRoC TG-DCM is NOT better than
  RIANN (1.14-1.51 vs 1.06-1.37 deg) and Mahony is only ~0.5-1 deg worse (1.2-2.3 deg): MAV accelerations are small.

## 16:35-17:20 Stage 2/3 (first data) and first end-to-end runs
- vicon_room1.zip MD5 OK (5ce06b40...). Each sequence ships ASL zip + ROS1 bag; ASL extracted (`scripts/extract_euroc.sh`, SHA256 of inner
  zips in data/euroc/SHA256SUMS), converted to rosbag2 with my `scripts/asl_to_rosbag2.py` (images on `/camX/image_raw_clean`).
- OpenVINS built (Release) in `ws/` after the Ceres header fix. Node shebangs: setuptools `[build_scripts] executable=/usr/bin/env python3`
  so nodes run with the project venv (onnxruntime, vqf).
- Smoke run (clean V1_02, full graph OpenVINS + injector pass-through + monitor + rosbag2 record): **ATE 0.049 m (evo SE3 and posyaw)**,
  in line with the OpenVINS docs' example table (mono 0.076-0.096 m on V1_02) -> baseline not broken.
  Monitor CPU: 0.91 ms mean / 1.85 ms p99 per IMU callback (4 references), 0.46 ms per odom callback.
  Problem: `run_subscribe_msckf` ignored SIGINT at shutdown -> run_one.sh escalates to SIGKILL after 20 s.
- **Finding (reference inputs)**: the RIANN/TG-DCM benchmark HDF5 for EuRoC has the GT gyro bias subtracted (riann_dev prep/euroc.py;
  verified: raw - b_w == HDF5 gyro to 2e-6 rad/s). On RAW EuRoC IMU (what a robot has) the references are 7-8 deg RMSE (EuRoC gyro
  z-bias ~0.077 rad/s). With a pre-flight calibration (mean gyro over the first 2 s on the ground) they are within 0.1 deg of the
  GT-bias oracle (RIANN 1.19/1.21/1.46 deg on V1_01/02/03). Decision: the monitor uses the pre-flight bias (param `gyro_bias`);
  raw and GT-bias are ablations. `results/reference_accuracy.json`.
- Dev injection run (V1_02, dev seed 99, NOT part of the evaluation): 4 s 70% frame drop, 4 s blur, 2 s blackout -> OpenVINS stereo
  barely degraded (verr max 0.12 m/s vs 0.13 clean; ATE 0.049 -> 0.082 m). Short events do not produce failures on EuRoC.
  -> running two harsher dev runs (8 s events, full drop, freeze) to choose the injection magnitudes BEFORE pre-registration.

## 17:20-17:55 Pre-registration and first calibration batch (failed -> fixed)
- Two harsher dev runs (V1_01, V1_03; 8 s events, full drop, freeze): velocity error ramps to 0.3-0.6 m/s, RPE 1 s up to 1 m,
  ATE 0.75-1.17 m, but the estimator's tilt error vs GT stayed < 1.4 deg (figs/dev/). Injection magnitudes fixed from this:
  durations {1,2,4,8} s, drop p=1, blur 35-60 px, contrast 0.05.
- **PREREGISTRATION.md committed (260f4a5)** before any evaluation run; calibration = V1 (seen in dev), test = MH + V2 (unseen).
- First calibration batch (5 parallel): clean V1_03 diverged (ATE 65 m), clean V1_02 0.092 m vs 0.049 m in the smoke run.
  Root cause: under parallel start-up the bag began before the injector/OpenVINS had subscribed; the first ~5 s of
  images were lost (injector log 1601 vs 1710 frames, no gaps afterwards) and OpenVINS initialised mid-motion.
  Fix: `scripts/wait_graph.py` blocks until all subscriptions exist; 3 parallel runs. All V1 runs deleted and re-run.
  (This is a pipeline bug, not a change to the pre-registered analysis.)

## 17:55-18:45 Calibration runs done; waiting on MH/V2 download (server throttled to ~1-5 MB/s)
- V1 calibration batch re-run with the graph-ready wait: clean ATE (posyaw) V1_01 0.056, V1_02 0.056, V1_03 0.063 m; repeat clean
  runs 0.064 / 0.049 / 0.055 m (run-to-run spread ~0.01 m, OpenVINS is multi-threaded). Injected seed1 0.52/0.20/0.17 m, seed2 0.32/0.57/0.54 m.
  All frame pairs reached the injector (2913/1711/2150).
- Offline replay of the monitor core reproduces the online log (max |diff| RIANN 0.004 deg, VQF 0.046 deg — 14 of 17100 IMU msgs were
  dropped online by the best-effort IMU subscription; cov/spectral identical). Two precision bugs fixed (CSV float formatting of
  1.4e9 s stamps with %.9g/%.10g lost sub-second resolution in offline/table files; online logs were unaffected).
- Calibration-set (in-sample, descriptive) AUROCs: cov_v 0.99, cov_p 0.98, dcov_p 0.89, neg_nfeat_slam 0.89, tilt_* 0.55-0.64,
  spec_p10 0.58, oracle tilt_est_gt 0.41 (the estimator tilt error is NOT larger when velocity degrades).
- Added positive control (`scripts/positive_control.py`, descriptive, after pre-registration): rotate the recorded OpenVINS
  attitude by a tilt fault for 5 s; with the pre-registered 1.5 % thresholds (RIANN 2.49 deg) detection is 8/15/23/54/92 % for
  0.5/1/2/3/5 deg faults (V1 clean runs only so far). The monitor works when the tilt is actually wrong (>= 3-5 deg).
- Verified (arXiv abs pages via curl): TLIO (Liu et al. 2020, arXiv 2007.01867), X-ICP (Tuna et al. 2022, arXiv 2211.16335).

## 18:45-19:10 MH data, test runs started
- machine_hall.zip MD5 OK (363f5c25...). V2 download resumed (paused while MH downloaded; the server throttles to 1-5 MB/s).
- MH extracted/converted; schedules seed1/seed2 generated by the committed generator.
- **Issue with a pre-registered rule**: "pre-flight gyro bias = mean gyro over the first 2 s" assumes the MAV is still. In MH_01 and
  MH_02 the platform moves in the first 2 s (gyro std 0.18-0.23 rad/s), giving bias errors of 0.025 and 0.09 rad/s (MH_04: 0.01).
  Not changed (pre-registered); the pre-registered GT-bias ablation is the check that the tilt result does not hinge on this, and
  VQF (online rest/motion bias estimation) is unaffected by construction. Flagged for REPORT limits.
- MH batch: clean, seed1, seed2, clean_rep, 4 runs in parallel.

## 18:04 (real clock) — interruption and resume
- Note on times: section-header times after "17:20" above were my estimates, not clock readings; the real clock at resume is 18:04.
- The session was terminated by a transient network error (EAI_AGAIN); all background jobs died (V2 download at 4.1/6.0 GB).
- Validation of the MH runs (all 20 had finished before the interruption): every run has `graph ready` (1.2-2.4 s) and the injector saw
  exactly (ASL frame pairs - 20 x start offset) frames (e.g. MH_01 2882 = 3682 - 800); all have table.csv. No re-run needed for MH_01-04.
- **MH_05 baseline broken**: OpenVINS diverged right after initialisation (t_rel 22.8 s, before any injection) in clean, clean_rep and
  seed1 (ATE ~6400 m); seed2 initialised fine. IMU shows hand-held motion 3-13 s, still 14 s, take-off ~19 s; the run_ros_eth.sh offset
  (5 s) starts inside the hand-held motion. Fix (baseline repair, decided only from init success, before any test evaluation):
  MH_05 offset 14 s; MH_05 schedules regenerated (same seeded types/durations, shifted; seed2 lost one event). Old runs moved to
  runs/_invalid/. Re-running the 4 MH_05 runs.
- V2 download restarted (resumes per 64 MB chunk; chunks are length-checked, MD5 verified at the end).

## Deviation: V2 test set dropped (user instruction via coordinator)
- The user stopped all downloading (V2 archive killed at ~4.2/6.0 GB; the resumed download had also failed on chunk 55 at ~30 MB/min).
  Partial V2 files deleted. **Test set = MH_01-05 only** (pre-registration said MH + V2). Decided before any test-set evaluation
  (no evaluate.py run on MH yet; only per-run ATE/label tables exist). Calibration set unchanged (V1).

## 18:10-19:00 (real clock) — test evaluation, report
- MH_05 re-run with offset 14 s: all 4 runs initialised (clean ATE 0.384 m; clean and clean_rep byte-identical).
- `scripts/postprocess.py`: ATE + labels + 5 offline ablation variants for 32 runs; `evaluate.py` (pre-registered, test = MH only).
- **H1 FAIL** (tilt_riann AUROC 0.577 [0.457, 0.698]); **H2 FAIL** (tilt later than cov_p by 1.75 s median, CI [0, 4.9]);
  **H3 FAIL** (vs spec_p10: +0.003 [-0.155, 0.179]). cov_v 0.913, neg_nfeat_slam 0.840, cov_p 0.784, spec_p10 0.575, oracle 0.370.
- Bias ablation: GT-bias oracle tilt_riann 0.670 [0.580, 0.749] -> still fails H1. Positive control: 5 deg tilt faults flagged 92 %,
  0 deg 33 % (thresholds transfer poorly from V1 to MH).
- Found after evaluation: online monitor lost 0.08-0.46 % IMU msgs (best-effort depth 5) and integrated with a fixed dt.
  Fixed in code (measured dt, depth 200). Lossless offline replay changes AUROC(tilt_riann) 0.577 -> 0.579. Not re-run.
- REPORT.md, USAGE.md, reproduce.sh written. reproduce.sh checked piecewise (syntax, data hashes, schedule regeneration
  identical, module self-tests); a full end-to-end re-run (~25 GB download + ~2 h replays) was NOT executed in this session.
