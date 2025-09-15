# Can an IMU-only tilt reference flag VIO degradation? A pre-registered ROS 2 study on EuRoC with OpenVINS

**Result: NEGATIVE for the tilt reference (H1, H2, H3 all fail).** In this setup the estimator's own tilt stays accurate
when the VIO degrades, so an independent tilt reference has nothing to detect. The estimator's own velocity covariance
and its feature count were the informative signals. The spectral baseline was weak and late here.

Date 2026-11-27. Pre-registration: `PREREGISTRATION.md`, commit `260f4a5` (`PREREG_COMMIT.txt`), made before any
evaluation run. Stage log: `PROGRESS.md`. Every number below comes from a file in `results/` (named in each caption).

## 1. Question
Can an independent inertial attitude reference flag degradation of a visual-inertial estimator earlier or more reliably
than the estimator's own signals (covariance, feature count)? The reference is roll/pitch from the IMU alone: Mahony
complementary filter, VQF, RIANN, and the applicant's TG-DCM. The second part of the question is how it compares with a
re-implementation of the spectral-health baseline of Lanegger et al. (2026).

## 2. Prior art (what was verified, and how)
- **Lanegger, Oleynikova, Siegwart, Pantic**, "When Your State Estimator Has Lost The Plot: Detecting Estimator Failures
  Via Spectral Analysis", arXiv:2608.10623, 2026. *Full text read (PDF).*
  - Method: body-frame velocity, Welch PSD (Hann window, overlap L/2, 1-s history), power above a cut-off frequency.
  - Headline result: 51–58 % recall at 61–84 % precision across RoVIO, DLIO and RIO. For RoVIO with a 10 Hz cut-off,
    precision is 0.715 and recall 0.599 (Table I).
  - They argue that covariances are overconfident (Sec. III).
  - What I followed and what I chose: `docs/READING.md`, `ws/src/estimator_health/estimator_health/spectral.py`.
- **OpenVINS** (Geneva et al., ICRA 2020). I read the docs and code in the repository (commit 6948812). The `odomimu`
  covariance and frames are taken from `ROS2Visualizer.cpp` and `Propagator.cpp`.
- **RIANN** (Weber, Gühmann, Seel, AI 2(3), 2021; pip 0.1.3) and **VQF** (Laidig & Seel, Inf. Fusion 2023; pip 2.1.1).
  Both were used as installed packages.
- **TLIO** (Liu et al., arXiv:2007.01867, 2020). *Abstract read:* an EKF with a learned displacement network, IMU only.
  It is related as learned inertial estimation, but it is not a health monitor.
- **X-ICP** (Tuna, Nubert, Nava, Khattak, Hutter, arXiv:2211.16335). *Abstract read:* localizability-aware LiDAR
  registration, i.e. self-assessment from the estimator's own constraints.
- **"Uncertainty-aware VI-SLAM"**: I did not identify and verify a specific paper in this session, so none is cited.
  NEES/NIS consistency checks are textbook material (Bar-Shalom et al., 2001); that reference is from memory.
- **The applicant's pre-registered KITTI check** (`~/project/slam_paper/portfolio/03_imu_tilt_check/REPORT.md`) was also
  NEGATIVE. There, car acceleration corrupted a complementary filter, and the GT-tilt oracle was informative for some
  estimators.

## 3. What was built (ROS 2 Humble, own colcon workspace `ws/`)
```
ros2 bag play (EuRoC -> rosbag2, scripts/asl_to_rosbag2.py)
   /imu0 ───────────────────────────────────────────┬──────────► ov_msckf/run_subscribe_msckf (OpenVINS stereo-inertial, euroc_mav)
   /cam0/image_raw_clean, /cam1/image_raw_clean      │                ▲ /cam0/image_raw, /cam1/image_raw
        └──► image_fault_injector (rclpy, seeded) ───┼────────────────┘
               └─ /fault_injector/event, per-frame CSV│                │ /ov_msckf/odomimu (200 Hz, pose + twist covariance)
                                                      ▼                │ /ov_msckf/points_msckf, /points_slam, /poseimu
                                       estimator_health_monitor (rclpy) ◄┘
                                          references: Mahony | VQF | RIANN | TG-DCM (ONNX, stateful GRU, 200 Hz)
                                          └─► /estimator_health/signals, /estimator_health/flag, /diagnostics, CSV log
   ros2 bag record: odomimu, poseimu, events, signals   (scripts/run_one.sh: one ROS_DOMAIN_ID per run, graph-ready wait)
```
- **Estimator.** OpenVINS 6948812, built from source without sudo. Ceres 2.3 headers in /usr/local shadowed the system
  Ceres 2.0, so the build forces the system headers (`scripts/build.sh`). The `euroc_mav` config is unchanged.
- **Injector** (`estimator_health/injector.py`).
  - It keys on image header stamps, and its randomness is a pure function of (seed, event, stamp). The same schedule
    therefore produces the same faults at any replay speed.
  - Fault types: blackout; linear motion blur (35–60 px); low contrast (c = 0.05, plus noise); full frame drop; freeze
    (the stale frame is re-sent with new stamps).
  - Schedules were generated in advance by `scripts/make_schedules.py` (seeds 1 and 2) and committed: events of 1–8 s
    separated by at least 12 s.
- **Monitor** (`estimator_health/monitor.py`).
  - A ROS-free `MonitorCore` holds all the logic; the ROS 2 node is a thin wrapper.
  - The same core is replayed offline for the ablations. Online and offline outputs agree to ≤ 0.004° for RIANN on a
    run with negligible IMU loss (`results/analysis_extra.json`, `online_offline_equivalence`).
  - Under parallel load the online monitor lost some IMU messages; see §4 and §6.5.
- **Labels.**
  - 10 Hz windows. Primary label: body-frame velocity error > 0.2 m/s (the threshold of Lanegger et al.).
  - Secondary label: 1-s RPE > 0.2 m.
  - GT is EuRoC's, except V1_01: the OpenVINS docs warn about its GT orientation, so their recomputed GT is used.
- **Thresholds and statistics.**
  - Each threshold is a split-conformal 1.5 % quantile of that signal on the clean calibration runs. This matches the
    1.5 % false-positive operating point of Lanegger et al.
  - CIs come from a cluster bootstrap over 10-s blocks (2000 resamples).

## 4. Setup actually run
- **Sequences.** Calibration: V1_01–03. Test: MH_01–05.
- **Runs per sequence.** clean, clean_rep (a repeat), seed1 and seed2 injected. All replays run at 1x real time, 3–4 in
  parallel.
- **Run validity.** 32 valid runs; each passed the graph-ready check and the frame-count check (`PROGRESS.md`).
- **What the evaluation uses.** The pre-registered evaluation uses clean, seed1 and seed2 (24 runs). The clean_rep runs
  are used only for run-to-run spread and for the positive control.
- **Deviations from the pre-registration** (all decided before any test-set evaluation):
  1. **V2_01–03 were dropped from the test set.** The download was stopped on the user's instruction because of
     bandwidth, and the partial files were deleted.
  2. **MH_05 start offset changed from 5 s to 14 s.**
     - OpenVINS diverged at initialisation, before any injection, in 3 of 4 runs.
     - Cause: at the 5-s offset the platform is being moved by hand.
     - The old runs are kept in `runs/_invalid/`.
  3. **Added after pre-registration (descriptive only):** a positive control (§6.4) and bootstrap CIs for the bias
     ablation.
  4. **Monitor fix after the evaluation.**
     - The evaluated runs used a fixed IMU dt and a best-effort IMU queue of depth 5. This lost 0.08–0.46 % of IMU
       messages (`results/monitor_runtime.json`).
     - The fixed monitor uses the measured dt and a queue depth of 200.
     - Effect on the result: a lossless offline replay gives AUROC(tilt_riann) 0.579, against 0.577 online
       (`results/analysis_extra.json`, ablation "same"). This is negligible.
- **A flaw in a pre-registered rule.** The pre-flight gyro bias is the mean of the first 2 s, which assumes the platform is
  still. MH_01 and MH_02 move during those 2 s, so their bias is wrong by 0.025 and 0.09 rad/s. The pre-registered
  GT-bias ablation (§6.3) shows that the conclusion does not depend on this.

## 5. Nominal accuracy (estimator baseline check)
ATE in metres: evo `evo_ape tum -a` (SE(3) alignment); posyaw agrees within 0.09 m. Source: `results/ate_table.json`.

| seq | clean | clean_rep | seed1 (injected) | seed2 (injected) |
|---|---|---|---|---|
| V1_01 | 0.056 | 0.064 | 0.519 | 0.317 |
| V1_02 | 0.056 | 0.049 | 0.204 | 0.574 |
| V1_03 | 0.063 | 0.055 | 0.163 | 0.531 |
| MH_01 | 0.098 | 0.086 | 0.242 | 1.687 |
| MH_02 | 0.107 | 0.113 | 0.115 | 0.443 |
| MH_03 | 0.088 | 0.092 | 0.120 | 0.428 |
| MH_04 | 0.144 | 0.179 | 0.349 | 0.618 |
| MH_05 | 0.384 | 0.384 | 0.676 | 0.371 |

- **V1.** The clean runs are at or below the OpenVINS docs' example table (mono, 0.058–0.124 m on V1_01–V2_02,
  `docs/eval-error.dox`). The baseline is not broken.
- **MH.** I have no verified published MH number to compare against.
- **MH_05.** This is the weakest clean result (0.38 m), and its clean and clean_rep runs were byte-identical.

## 6. Results

### 6.1 The references themselves (raw IMU, as on a robot)
Tilt RMSE in degrees vs GT (`results/reference_accuracy.json`):

| seq | RIANN raw | RIANN pre-flight bias | RIANN GT-bias | TG-DCM pre-flight | VQF pre-flight | Mahony pre-flight |
|---|---|---|---|---|---|---|
| V1_02 | 8.44 | 1.21 | 1.13 | 1.18 | 1.43 | 2.44 |
| MH_01 | 7.89 | 1.21 | 1.10 | 0.97 | 1.09 | 1.92 |
| MH_02 | 7.80 | **11.76** | 1.24 | 11.06 | 9.72 | 10.43 |
| MH_04 | 7.67 | 2.28 | 1.63 | 2.41 | 1.76 | 2.91 |

**Finding: the RIANN/TG-DCM benchmark's EuRoC data has the GT gyro bias subtracted.**
- Where: `riann_dev/TG-DCM/src/tg_dcm/prep/euroc.py`.
- Check: raw gyro minus the GT gyro bias matches the benchmark's gyro data to 2e-6 rad/s.
- Raw EuRoC gyro has a z-bias of about 0.077 rad/s. On raw data every reference is 7–9° off.
- With the pre-flight bias they are 1–2.3° off, except on MH_02, where the platform moves during calibration.
- Streaming both learned models through ONNX reproduces the published (bias-corrected) numbers to ≤ 0.003°
  (`results/reference_models_check.json`).
- On EuRoC, TG-DCM is not more accurate than RIANN.

### 6.2 Pre-registered test (MH: 15 runs, 15 899 windows, 2.4 % degraded)
Source: `results/eval.json` and `results/signal_table.csv`; all signals are plotted in `figs/auroc_test.png`. FPR is
measured on the clean test runs; the nominal value is 1.5 %.

| signal | AUROC [95 % CI] | 30-s shift control | recall | precision | FPR clean test | events detected (of 11 degrading) | median delay vs error onset |
|---|---|---|---|---|---|---|---|
| **tilt_riann** (primary) | 0.577 [0.457, 0.698] | 0.332 | 0.38 | 0.03 | 0.32 | 8 | −0.4 s |
| tilt_tg_dcm (own model) | 0.574 [0.469, 0.692] | 0.384 | 0.37 | 0.03 | 0.32 | 7 | −0.7 s |
| tilt_vqf | 0.499 [0.378, 0.633] | 0.357 | 0.27 | 0.02 | 0.31 | 7 | −0.7 s |
| tilt_mahony | 0.530 [0.385, 0.684] | 0.346 | 0.30 | 0.03 | 0.24 | 6 | +0.85 s |
| cov_v (velocity covariance) | **0.913 [0.829, 0.978]** | 0.440 | 0.82 | 0.16 | 0.094 | 11 | −0.7 s |
| neg_nfeat_slam (SLAM feature count) | 0.840 [0.645, 0.962] | 0.442 | 0.70 | 0.20 | 0.008 | 11 | −0.6 s |
| cov_p (position covariance) | 0.784 [0.664, 0.899] | 0.515 | 0.95 | 0.03 | **0.70** | 11 | −3.4 s |
| spec_p10 (Lanegger baseline) | 0.575 [0.498, 0.650] | 0.443 | 0.09 | 0.07 | 0.017 | 11 | +2.6 s |
| tilt_est_gt (**oracle**: estimator tilt error vs GT) | 0.370 [0.234, 0.525] | 0.622 | 0 | – | 0.003 | 0 | – |

**Pre-registered hypotheses:**
- **H1** (AUROC(tilt_riann) CI lower bound > 0.6): **FAIL**, 0.577 [0.457, 0.698].
- **H2** (tilt flags earlier than cov_p): **FAIL**. On the 8 events detected by both, tilt_riann was *later*: median
  paired difference 1.75 s, CI [0.0, 4.9] s.
- **H3** (tilt beats the spectral baseline): **FAIL**. The AUROC difference is +0.003, CI [−0.155, +0.179].

**How to read the event-level columns:**
- **Standing alarms.** The thresholds did not transfer from V1 to MH for cov_p (70 % of clean test windows flagged) or
  for the tilt signals (31–32 %). Many of their event "detections" are therefore alarms that were already on.
- **Few events degraded the estimator.** Only 11 of the 43 uncontaminated injected events pushed the velocity error above
  0.2 m/s; short events were absorbed. By type (`by_type_degrading_fraction`):

  | blur | blackout | drop | freeze | low contrast |
  |---|---|---|---|---|
  | 0/8 | 2/7 | 3/10 | 2/9 | 4/9 |

- **Feature count measures input health.** It flags every image degradation, including those that did not hurt the
  estimator, so it measures camera-input health rather than estimator health.

**Secondary label** (RPE > 0.2 m), AUROC:

| tilt_riann | cov_v | neg_nfeat_slam | spec_p10 | cov_p |
|---|---|---|---|---|
| 0.575 | 0.808 | 0.808 | 0.665 | 0.771 |

**Shift control.** For the tilt signals the 30-s time-shift control sits below 0.5 (0.33–0.38). The windows are not
exchangeable, so all CIs are approximate.

### 6.3 Ablations (offline replay of the same core)
Sources: `results/analysis_extra.json`, `results/ablation_bias_ci.json`. AUROC on the same test runs, primary label:

| reference input | tilt_riann | tilt_tg_dcm | tilt_vqf | tilt_mahony |
|---|---|---|---|---|
| raw gyro (no bias correction) | 0.413 | 0.421 | 0.479 | 0.418 |
| pre-flight bias (as run) | 0.579 | 0.575 | 0.498 | 0.529 |
| GT-bias oracle | 0.670 [0.580, 0.749] | 0.626 [0.522, 0.726] | 0.562 [0.435, 0.688] | 0.596 [0.482, 0.709] |
| references at 100 Hz (pre-flight) | 0.593 | 0.590 | 0.512 | 0.539 |
| references at 50 Hz (pre-flight) | 0.612 | 0.597 | 0.523 | 0.545 |

- **Bias.** Even with the oracle bias the H1 criterion is not met (lower bound 0.580).
- **Why the oracle-bias AUROC is above chance.** The estimator's own tilt error is not elevated in degraded windows (oracle
  AUROC 0.37). The above-chance AUROC therefore most likely comes from the reference's own error during aggressive motion,
  which coincides with harder segments. This is my inference; I did not test it.
- **NEES-like signal.** `tiltn_*` ranks windows identically to `tilt_*` (same AUROC). The estimator's tilt σ (median 0.06°
  on clean MH runs) is negligible next to the fixed 1.5° reference σ.

### 6.4 Why it fails: the estimator's tilt does not go wrong (descriptive)
- **Oracle.** The estimator's own tilt error vs GT has AUROC 0.370 for degradation, i.e. below chance. During injected
  events of each type, its median maximum is 0.36–0.49° (`by_type_test`). Its pre-registered threshold is 1.14°.
- **Physics check** (`figs/physics_outage_tilt.png`). During 4–8 s outages (18 drop/blackout events across all runs),
  OpenVINS propagates on the IMU alone.
  - The velocity error grows at a rate equivalent to a tilt error of 0.17° (g × tilt; median, range 0.03–0.29°).
  - The estimator's measured tilt error during those events was 0.10–1.31°.
  - Both are well below the tilt_riann threshold of 2.49°. That threshold is set by the references' own error of about
    1–2°.
- **Positive control** (`results/positive_control.json`; 8 clean runs, 36 fault onsets).
  - Setup: a tilt fault was added to the recorded OpenVINS attitude for 5 s, using the pre-registered thresholds.
  - Baseline: RIANN already flags 33 % of these windows with no fault, because the thresholds transfer poorly.
  - Fraction of windows flagged by RIANN, by fault size:

    | fault | 0° (none) | 0.5° | 1° | 2° | 3° | 5° |
    |---|---|---|---|---|---|---|
    | flagged | 33 % | 33 % | 42 % | 61 % | 75 % | 92 % |

  - Conclusion: the monitor works when the attitude is wrong by 3–5° or more. The VIO failures produced here were
    velocity/position failures with attitude errors ≤ 1.4°.

### 6.5 Runtime (`results/monitor_runtime.json`)
| item | measured |
|---|---|
| CPU per IMU message (4 references, Python/ONNX, 200 Hz) | 1.09 ms mean, ≈ 1.97 ms p99; about 22 % of one core |
| CPU per odometry message (includes Welch every 50 ms) | 0.46–0.64 ms |
| IMU messages lost (best-effort, depth 5, 3–4 replays in parallel) | 0.08–0.46 %; fixed afterwards, see §4 |

## 7. Pre-registered outcome
**H1 FAIL, H2 FAIL, H3 FAIL.**
- On EuRoC MH, an IMU-only tilt reference did not flag OpenVINS degradation earlier or more reliably than the estimator's
  own signals. This holds for both learned and classical references, including the applicant's TG-DCM.
- It was also no better than the spectral baseline.
- The informative signals were the velocity covariance (AUROC 0.91) and the SLAM feature count (0.84).
- The spectral baseline was weak (0.58). It tended to fire when vision came back (median +2.6 s after error onset), not
  when the estimator started to drift.

## 8. Limits
- **Small test set.** 5 sequences, 24 evaluated runs, only 11 degrading events, and V2 was dropped. The CIs are wide and
  the event-level numbers are anecdotal.
- **Thresholds transferred poorly from V1 to MH** (cov_p, tilt). With a different split, the precision/FPR numbers would
  change. AUROC is threshold-free and is the more reliable column.
- **The failure types tested do not corrupt attitude.** The faults are injected camera faults on a well-calibrated MAV
  with a good IMU. Attitude-corrupting failures were not produced: bad extrinsics, time-offset jumps, wrong updates, long
  outages on a cheap IMU. A tilt check may matter there, and the positive control suggests the attitude error would need
  to reach 3–5° or more.
- **One estimator.** Repeat clean runs differ by up to 0.035 m ATE, and there is a single run per schedule seed.
- **Pre-flight bias rule.** It failed on MH_02 (§4); the GT-bias ablation bounds its effect.
- **Spectral re-implementation.**
  - It follows the paper where the paper is specific; the axis combination and the update rate are my choices.
  - Input: OpenVINS' 200 Hz IMU-propagated velocity. The paper used RoVIO at 30 Hz.
- **Labels.** They are 0.1-s snapshots of velocity error against the EuRoC GT-fusion velocity.

## 9. What is NOT new
- Comparing an independent inertial attitude with a fused estimate is classic integrity monitoring.
- Covariance and feature-count health signals are standard.
- Spectral health is the method of Lanegger et al.
- RIANN, VQF and OpenVINS are existing tools.

What this study adds:
- A reproducible ROS 2 test harness.
- One pre-registered negative datapoint with a mechanism: OpenVINS keeps its tilt within about 1.4° while its velocity
  estimate fails, so an IMU-only tilt check has nothing to detect.
- The observation that the learned-attitude EuRoC benchmark used GT-bias-corrected gyro data.

## 10. Next steps
1. Inject faults that corrupt attitude (extrinsic rotation errors, time-offset jumps, wrong updates) on a consumer-grade
   IMU. The positive control suggests faults of 3° or more would be detectable.
2. Calibrate thresholds from healthy data on each platform, and fuse cov_v with the feature count.
3. Make the learned references robust to gyro bias: online rest-detected bias, or training on raw biased gyro data.
4. Add V2 and TUM-VI, and a second estimator (ORB-SLAM3 inertial, or a LiDAR-inertial estimator).

## Files
- Protocol and logs: `PREREGISTRATION.md`, `PROGRESS.md`, `USAGE.md`, `docs/READING.md`, `reproduce.sh`.
- Results: `results/*.json`, `results/*.csv`.
- Figures: `figs/auroc_test.png`, `figs/event_delays_test.png`, `figs/physics_outage_tilt.png`,
  `figs/timeseries_seed2_MH_04_difficult.png`.
- Code: `ws/src/estimator_health/`, `scripts/`.
