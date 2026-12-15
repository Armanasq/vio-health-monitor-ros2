# Does OpenVINS' covariance rank failures well but understate them? Task 4 (OpenVINS half)
**Verdict: CONFIRMED by the pre-registered rule, with three revisions.** On the five test sequences (MH_01-05, 152 injected events, 76 degrading) the velocity covariance ranks failing windows with AUROC 0.89 [0.80, 0.95]. In degrading events the position error is 3.3 [2.6, 4.9] times the predicted sigma (median rho_p), which is 2.5 [1.8, 3.6] times the same quantity on the same time windows of fault-free runs. Intervals are 95 %, sequence- and event-clustered bootstrap.

Revisions:
1. The old "3-6x" is not a property of healthy windows. Fault-free rho_p is 1.35 [0.98, 3.3]. rho_v is 2.1 without and 1.17 with a 2 cm/s allowance for GT-velocity noise. The factor appears in failing events (about 3x).
2. cov_v is not shown to rank time-offset (0.88 [0.61, 0.98]) or extrinsic (0.73 [0.58, 0.83]) failures. The SLAM feature count does (0.99, 0.90).
3. IMU-bias steps diverge the estimator and are understated by about 12x (rho_p 12.0 [3.4, 40]; 14.3 [4.3, 33] with the supplementary passes).

## 1. What was run
- OpenVINS 6948812 stereo-inertial, `euroc_mav` config unchanged (online calibration on). EuRoC bags replayed at 0.33x, at most 8 runs in parallel, ROS 2 Humble.
- Dev = V1_01-03 (schedule rules, thresholds). Test = MH_01-05 (all confirmatory numbers). V2_01-03 were never downloaded and are missing.
- Five fault types, injected at topic level by seeded, scheduled nodes (`image_fault_injector`, new `imu_fault_injector`):
  - blackout;
  - blur (35-200 px bands);
  - time offset (image stamps shifted by +-10/30/50 ms);
  - extrinsic (camera rig rotated 1-5 deg, distortion-aware re-rendering, ramped in and out; rotation only);
  - IMU bias step (gyro 0.01-0.05 rad/s and/or accel 0.1-0.5 m/s^2, 4-8 s).

  Events last 4-12 s with 12-16 s of clean data between them.
- Pre-registration `PREREG_TASK4.md`: commit A `4944e80` (design, before any run), commit B `9cd9c71` (frozen schedules, after the dev stage), amendment 2 `f66c096`. See `PREREG_COMMIT.txt`.
- Runs: 40 test (8 schedule seeds x 5 MH sequences), 16 clean controls (2 per sequence), 9 validation (V1, new seeds), 10 supplementary imu_bias passes, 24 dev (+8 +6 diagnostic), 3 discarded and rerun.
- Metrics as pre-registered: 10 Hz windows; failing = body-frame velocity error > 0.2 m/s; degrading event = a failing window in [onset, end + 5 s].
  - rho = RMS(error) / RMS(predicted sigma) over that window.
  - Position uses a first-window yaw+translation alignment (sensitivity: full-trajectory fit). Velocity uses GT-noise floors 0/1/2 cm/s.
  - The fault effect is rho(fault) / rho(same window in the clean controls).

## 2. Events (test set, confirmatory; validation and dev are exploratory)
| type | scheduled | analysable | degrading | diverging | val degr./analysable | dev degr./analysable |
|---|---|---|---|---|---|---|
| blackout | 40 | 39 | 28 | 0 | 1/4 | 5/6 |
| blur | 36 | 36 | 13 | 0 | 0/7 | 5/6 |
| time offset | 33 | 32 | 7 | 0 | 4/9 | 3/5 |
| extrinsic | 32 | 32 | 18 | 0 | 2/9 | 2/6 |
| IMU bias | 14 | 13 | 10 | 5 | 3/3 | 7/8 |
| all | 155 | 152 | **76** | 5 | 10/32 | 22/31 |

- Three events were lost after a divergence.
- 9 events (MH_03, 2 runs) lack the 10 s alignment window before their first event. They are left out of the rho statistics only.
- Supplementary imu_bias passes add 8 degrading events (25 degrading in 37 events with the other types).
- Over all sets there are 133 degrading events. The 50-event target holds for the test set alone.
- No fault-free window at the matched time ever contained a failing window (`clean_fail` = 0 for every type).

## 3. Ranking: AUROC of failing windows (test; all windows of clean + injected runs of the type)
| set | failing windows | cov_v | cov_p | -nfeat_slam | tilt_riann |
|---|---|---|---|---|---|
| blackout | 1246 | 0.959 [0.913, 0.986] | 0.826 [0.761, 0.898] | 0.908 [0.862, 0.943] | 0.412 [0.275, 0.540] |
| blur | 310 | 0.963 [0.910, 0.999] | 0.795 [0.503, 0.950] | 0.943 [0.899, 0.988] | 0.599 [0.360, 0.809] |
| time offset | 64 | 0.881 [0.606, 0.981] | 0.630 [0.381, 0.959] | 0.987 [0.958, 0.998] | 0.489 [0.163, 0.947] |
| extrinsic | 530 | 0.725 [0.575, 0.828] | 0.615 [0.523, 0.774] | 0.901 [0.801, 0.973] | 0.452 [0.301, 0.581] |
| IMU bias | 651 | 0.891 [0.730, 0.982] | 0.800 [0.603, 0.934] | 0.925 [0.770, 0.989] | 0.779 [0.581, 0.932] |
| **pooled** | 2939 | **0.894 [0.799, 0.950]** | 0.755 [0.686, 0.834] | 0.907 [0.854, 0.944] | 0.519 [0.393, 0.633] |

- The earlier study had 0.913 [0.829, 0.978] on 11 events. The new pooled value is consistent with it.
- Pooled AUROC without the windows of the diverging events: 0.887 [0.781, 0.949].
- cov_v minus tilt_riann, pooled: +0.37 [0.21, 0.53].
- On IMU bias the tilt check is the best of the non-covariance signals but not better than cov_v: +0.11 [-0.09, 0.32]; +0.15 [-0.03, 0.36] with supplementary.
- Operating point (1.5 % thresholds from V1 clean runs, test clean controls):

  | signal | clean-window FPR | recall | precision |
  |---|---|---|---|
  | cov_v | 9.4 % | 0.83 | 0.43 |
  | cov_p | 70 % | - | - |
  | feature count | 0.9 % | 0.85 | 0.52 |
  | tilt | 33 % | 0.61 | - |

  These false-alarm rates are close to the earlier study's (0.094, 0.70, 0.008, 0.32): the V1-to-MH threshold problem is unchanged.

## 4. Understatement: rho in degrading events (test), median [95 % CI]
| type | n | rho_p | rho_p, same window, no fault | ratio fault/clean | rho_v (2 cm/s floor) | ratio rho_v | share rho_p > 1 / 2 / 3 |
|---|---|---|---|---|---|---|---|
| blackout | 25 | 3.29 [2.31, 5.11] | 1.38 [0.86, 2.12] | 2.47 [1.39, 3.74] | 3.31 [2.71, 4.43] | 3.60 [2.19, 4.28] | 1.00 / 0.84 / 0.60 |
| blur | 11 | 4.37 [1.66, 15.7] | 1.45 [1.12, 3.27] | 1.92 [0.90, 12.2] | 2.33 [2.09, 2.57] | 3.07 [2.04, 4.01] | 1.00 / 0.82 / 0.55 |
| time offset | 7 | 3.63 [0.78, 16.4] | 1.09 [0.86, 1.16] | 3.44 [0.90, 16.8] | 2.28 [1.97, 3.59] | 2.65 [1.79, 3.76] | 0.86 / 0.71 / 0.57 |
| extrinsic | 17 | 2.83 [2.30, 3.44] | 1.13 [1.04, 2.90] | 2.53 [1.58, 2.91] | 3.28 [2.75, 4.46] | 2.76 [1.64, 6.42] | 1.00 / 0.88 / 0.47 |
| IMU bias | 9 | 12.0 [3.42, 40.2] | 1.67 [0.84, 3.35] | 5.63 [2.51, 29.0] | 16.9 [3.05, 45.5] | 15.6 [2.86, 52.7] | 1.00 / 1.00 / 0.89 |
| **pooled** | 69 | **3.29 [2.63, 4.92]** | 1.16 [1.06, 2.90] | **2.51 [1.84, 3.59]** | 3.08 [2.79, 3.37] | 3.16 [2.59, 3.97] | 0.99 / 0.86 / 0.59 |

Sensitivity, pooled degrading events:
- Full-trajectory alignment: rho_p 2.39 [1.80, 3.65] (ratio 4.40 [2.06, 7.00]).
- Velocity floor 0 / 1 / 2 cm/s: rho_v 5.03 [4.52, 5.69] / 4.10 [3.63, 4.84] / 3.08 [2.79, 3.37].
- Position NEES per dof: 22.8 [13.6, 41.0] in fault windows against 2.7 [1.8, 20.8] on the same windows without a fault (expected 1).
- Velocity NEES (2 cm/s floor): 8.8 [6.6, 13.3] against 1.17 [0.77, 1.55].
- All uncontaminated events (no selection on the error, so the degrading criterion cannot inflate rho_v): rho_p 2.47 [1.93, 3.29], ratio 1.90 [1.47, 2.51], rho_v (2 cm/s) 1.97 [1.73, 2.33].

Other baselines and robustness:
- Fault-free baselines (16 clean runs, after the alignment window): rho_p 1.35 [0.98, 3.34] (full-trajectory fit 0.61); rho_v 2.13 [1.88, 2.75] (2 cm/s: 1.17 [0.81, 1.22]).
- In the gaps of the injected runs, after the faults, rho_p stays at 4.9 [3.5, 6.9]: the position error persists while the covariance returns to its clean level.
- Per sequence the median rho_p of degrading events is 2.7-5.7 (ratio 1.9-5.1). Leaving out any one sequence gives a pooled median of 3.2-3.5.
- Test + supplementary imu_bias (17 degrading events): rho_p 14.3 [4.3, 33.0], ratio 8.5 [3.4, 16.6], AUROC cov_v 0.893 [0.791, 0.961].

## 5. Pre-registered hypotheses (test set)
| hypothesis | result | outcome |
|---|---|---|
| H1 pooled AUROC(cov_v), lower bound > 0.70 | 0.894 [0.799, 0.950] | pass |
| H1b types with lower bound > 0.70 | 3 of 5 (blackout, blur, IMU bias); time offset 0.606, extrinsic 0.575 | partial |
| H2a median rho_p, lower bound > 1 | 3.29 [2.63, 4.92] | pass |
| H2b median rho_v with 2 cm/s floor > 1 | 3.08 [2.79, 3.37] | pass (selection-inflated; see all-events row) |
| H2c ratio rho_p fault/clean > 1 | 2.51 [1.84, 3.59] | pass |
| H2c-v ratio rho_v > 1 | 3.16 [2.59, 3.97] | pass |
| H3 cov_v beats tilt check (pooled) | +0.374 [0.207, 0.532] | pass |
| H4 tilt check lower bound > 0.6 on extrinsic or IMU bias | extrinsic 0.452 [0.301, 0.581]; IMU bias 0.779 [0.581, 0.932] | fail (as expected; IMU bias borderline) |

Type-specific revision rule: only time offset has a rho_p lower bound <= 1 (0.78; 7 events). No type has a cov_v AUROC lower bound <= 0.5.

## 6. Controls
- **Pass-through.** Injectors with an empty schedule against the earlier clean/clean_rep runs (default config): 8 of 8 sequences pass the pre-registered criteria.
  - Median trajectory difference is 1-6 mm on seven sequences and 124 mm on MH_04. The earlier pair differs by 73 mm on MH_04, which is the non-deterministic sequence.
  - Two clean runs of the final harness are identical to each other on seven sequences (MH_04: 0.16 m apart).
  - The injector hop is transparent only when OpenVINS receives every IMU sample (next item).
- **Starvation.** At 0.5x with 6 parallel runs and machine load 40-55, OpenVINS lost 0.1-2.3 % of the IMU messages (counted from odomimu). Trajectories drifted by up to 0.25 m from the earlier clean runs (3 of 8 sequences passed). Rate 0.33x fixed it:
  - All 16 clean, 40 test, 9 validation and 10 supplementary runs have IMU delivery >= 99.88 %, 100 % of frames logged, and all IMU rows logged.
  - Load average at start was 15-26, from other jobs on the machine.
  - Receive-lag p95 median is 0.035 s. The clean maximum is 0.027 s, so the rule threshold is 0.091 s.
  - One test run (seed 4, MH_03) passes the lag rule by 0.05 ms.
  - Load average and QC for every run: `results/qc_table.csv`.
- **Injection.** For all 312 events checked, the injector logs hold the expected number of rows (`results/injection_check.json`). A synthetic end-to-end test confirms the IMU step values, the stamp shift and the warp (`test_injectors_e2e.py`).

## 7. Deviations from the pre-registration (all listed in its amendments)
- Rules decided after the first dev stage:
  - divergence rule R5 (post-divergence windows and events dropped);
  - destructive types placed last (R6, p = 0.35, IMU bias);
  - blur bands R3' (all three);
  - rate 0.33x with an IMU-delivery check.
- Added later: the supplementary imu_bias passes (exploratory), and `baseline_rho` on gaps in the evaluator (after commit B).
- Bugs fixed during the study:
  - the injector log tail was lost on shutdown;
  - the extrinsic warp stalled the image injector during the ramp;
  - the lag statistic was confounded by the stamp shift of time-offset events (3 runs discarded and rerun, all would have passed; no run was discarded for starvation).
- Debug evaluations on partial test data (after passes 4 and 5, B = 150) were run to find code errors. No rule changed afterwards.
- The dev stage ran at 0.5x. 8 of its 24 runs miss the later IMU-delivery condition and are used as exploratory only.

## 8. Limits and status of the evidence
- **Verified here** (command output in `results/`): all numbers above, the pass-through control, injection counts and QC.
- **Not tested, hypotheses:**
  - why the covariance understates (earlier mechanism: degraded updates pass the gate and shrink the covariance);
  - why time offset and extrinsic events rarely degrade OpenVINS. Online calibration absorbing them is plausible but untested; the dev arm without online calibration gave 4/11 degrading events against 5/11.
- **Assumptions:**
  - GT position is mm-level, and GT orientation is good enough for the first-window yaw.
  - Clean runs show what a faulted run would have done without the fault (supported by 7 of 8 sequences being deterministic).
- **Limits:**
  - One estimator.
  - 5 test sequences make the sequence-level bootstrap coarse.
  - V2 is missing.
  - Time-offset (7 events) and type-level rho_p intervals are wide.
  - Faults are windowed, extrinsic is rotation only, and camera faults are simulated by image/stamp manipulation.
  - IMU-bias steps are destructive, so each run holds at most one, and it is the last event.
- **Open:**
  - V2 and a second estimator;
  - constant (not windowed) offsets;
  - translation extrinsics;
  - the no-online-calibration arm on the test set;
  - detection delay.

Files: `task4/` (`PREREG_TASK4.md`, `PREREG_COMMIT.txt`, `schedules/`, `run_one_t4.sh`, `run_batch_t4.py`, `evaluate_t4.py`, `results/eval_t4.json`, `results/eval_supp.json`, `results/event_table_t4.csv`, `results/verdict.json`, `results/qc_table.csv`).
