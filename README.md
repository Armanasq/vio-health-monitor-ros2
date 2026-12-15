# vio-health-monitor-ros2

**Can an IMU-only tilt reference flag visual-inertial odometry (VIO) degradation? A pre-registered ROS 2 study on EuRoC with OpenVINS.**

This repository contains a ROS 2 (Humble) health monitor for a VIO estimator, a seeded camera-fault injector, the
experiment harness, and the full write-up. Camera faults (blackout, motion blur, low contrast, frame drop, frozen frames) were injected
into EuRoC replays running through OpenVINS. Candidate health signals were then compared against ground-truth
degradation labels, under a protocol fixed before any evaluation run ([`PREREGISTRATION.md`](PREREGISTRATION.md), commit
`260f4a5`).

Project page: https://armanasq.github.io/vio-health-monitor-ros2/

![AUROC of every health signal on the test set](figs/auroc_test.png)
*AUROC of each health signal for flagging degraded VIO windows, with 95 % cluster-bootstrap CIs, on the pre-registered test set (EuRoC MH_01-05, 15 runs). Source: [`results/eval.json`](results/eval.json); second-part figure: [`figs/task4_rho_p.png`](figs/task4_rho_p.png).*

## Why it matters

Visual-inertial odometry such as [OpenVINS](https://github.com/rpng/open_vins) can fail silently when the camera degrades, and a robot needs a signal that says so. An IMU-only attitude estimate is independent of the camera, so its disagreement with the estimator's tilt is a cheap candidate. This study tests that idea on [EuRoC](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets), then asks in a second pre-registered part whether the estimator's own covariance ranks failures well but understates their size.

## Data

EuRoC MAV, Machine Hall (MH_01-05) and Vicon Room 1 (V1_01-03) sequences, real recordings ([Burri et al., 2016](https://doi.org/10.1177/0278364915620033)), downloaded by `scripts/download_euroc.sh` (about 25 GB, MD5-checked). The faults are **injected in simulation** at topic level: the camera images and, in the second part, the IMU stream are altered by seeded ROS 2 nodes while the bag is replayed. V1 sequences calibrate thresholds, MH sequences are the test set. V2 sequences were not used. Nothing is simulated beyond the injected faults.

## Abstract

The hypothesis was that an independent IMU-only attitude reference could detect VIO failures early. Four references
were tested: Mahony, VQF, RIANN and TG-DCM, a learned attitude model by the author. Each one's roll/pitch disagreement
with the estimator was compared against the estimator's own signals and against a re-implementation of the
spectral-health baseline of Lanegger et al. (2026).

**Result: negative for the tilt reference.** All three pre-registered hypotheses fail. On the held-out EuRoC Machine Hall
test set (15 runs, 15,899 windows, 2.4 % degraded):

- The primary tilt signal reaches AUROC 0.577 [0.457, 0.698].
- The estimator's velocity covariance reaches AUROC **0.913** [0.829, 0.978].
- The SLAM feature count reaches AUROC **0.840** [0.645, 0.962].
- The spectral baseline reaches AUROC 0.575 [0.498, 0.650].

**The mechanism.** OpenVINS keeps its tilt within about 1.4° while its velocity estimate fails. An IMU-only tilt check
therefore has nothing to detect. A positive control shows the monitor does flag injected attitude errors of 3–5° or more.

**Side finding.** The EuRoC preparation used by the learned-attitude (RIANN/TG-DCM) benchmark subtracts the
ground-truth gyro bias. On raw EuRoC IMU data, every reference is 7–9° off until a gyro bias correction is applied.

Full report: [`REPORT.md`](REPORT.md). Post-hoc follow-up: [`followup/README.md`](followup/README.md).

## ROS 2 node graph

```mermaid
flowchart LR
  BAG["ros2 bag play<br/>(EuRoC → rosbag2)"] -- "/imu0" --> OV
  BAG -- "/imu0" --> MON
  BAG -- "/cam0,1/image_raw_clean" --> INJ["image_fault_injector<br/>(rclpy, seeded schedule)"]
  INJ -- "/cam0,1/image_raw" --> OV["OpenVINS<br/>ov_msckf/run_subscribe_msckf"]
  INJ -- "/fault_injector/event" --> REC[(ros2 bag record)]
  OV -- "/ov_msckf/odomimu (200 Hz, pose+twist cov)<br/>/ov_msckf/points_msckf, points_slam" --> MON["estimator_health_monitor (rclpy)<br/>Mahony | VQF | RIANN | TG-DCM (ONNX)<br/>covariance, feature count, spectral"]
  MON -- "/estimator_health/signals<br/>/estimator_health/flag<br/>/diagnostics" --> REC
```

- **Injector** ([`injector.py`](ws/src/estimator_health/estimator_health/injector.py)).
  - Fault types: blackout, motion blur, low contrast, frame drop, freeze.
  - Faults are keyed on image header stamps, and the randomness is a pure function of (seed, event, stamp). A
    schedule therefore produces the same faults at any replay speed.
- **Monitor** ([`monitor.py`](ws/src/estimator_health/estimator_health/monitor.py)).
  - A ROS-free `MonitorCore` holds all the logic. The node is a thin wrapper around it.
  - The same core is replayed offline for the ablations.
  - Online and offline outputs agree to ≤ 0.004° (`results/analysis_extra.json`).
  - Outputs: `/diagnostics`, a Bool flag, and a labelled `Float64MultiArray` of signals.

## Offline spectral-signal checks

The Welch baseline requires finite three-axis body-frame velocity and monotonically increasing timestamps. Windows with insufficient or invalid samples report NaN, not zero power. A backward timestamp starts a new window; duplicate timestamps do not add another observation. The method still approximates sampling frequency by the median interval and is not a nonuniform spectral estimator.

With NumPy and SciPy installed, run `python -m unittest discover -s tests -p test_spectral.py -v` from the repository root. These tests are ROS-independent numerical checks; they do not reproduce the EuRoC study.

## Build and run

Requirements: Ubuntu 22.04 with ROS 2 Humble at `/opt/ros/humble`. You also need the system Eigen, Ceres 2.0, Boost and
OpenCV packages; no sudo is needed beyond installing them.

```bash
git clone https://github.com/Armanasq/vio-health-monitor-ros2.git && cd vio-health-monitor-ros2
./scripts/build.sh      # creates .venv (requirements.txt), clones rpng/open_vins at the pinned commit, colcon-builds both packages
source env.sh
```

- **OpenVINS** is **not** vendored. `scripts/build.sh` clones `https://github.com/rpng/open_vins` and checks out commit
  `69488123ed9362dd44b6f28e7f4680abbff1442b` (v2.7-20). The `euroc_mav` config is used unchanged.
  - Ceres header workaround: if `/usr/local/include` holds newer Ceres headers, the build forces the system Ceres 2.0
    headers via `ws/compat_include`.
- **TG-DCM** is optional. Its ONNX file is not included; set `TG_DCM_ONNX` to point at it, or run without it by passing
  `references:=mahony,vqf,riann`.

**Live robot or your own bag, monitor only:**
```bash
ros2 launch estimator_health study.launch.py inject:=false out_dir:=/tmp/eh gyro_bias:=bx,by,bz \
    references:=mahony,vqf,riann thresholds:=/path/thresholds.json ov_config:=/path/to/estimator_config.yaml
ros2 topic echo /diagnostics   # level ERROR = flagged; the message lists the firing signals
```

**A bag with fault injection:**
```bash
ros2 launch estimator_health study.launch.py out_dir:=/tmp/eh schedule:=config/schedules/seed1/MH_01_easy.json gyro_bias:=...
ros2 bag play data/bags/MH_01_easy      # images stored on /camX/image_raw_clean
```

- **Full reproduction** (`reproduce.sh`): MD5-verified EuRoC download (about 25 GB), build, conversion, 32 replays,
  evaluation and figures. It takes about 2 h of real-time replays.
- **Part 2** (`task4/`): schedules are frozen in `task4/schedules/`. `task4/drive_stage2.sh` runs the test and validation replays (0.33x real time, 6 in parallel), then `python task4/evaluate_t4.py` and `python task4/report_tables.py` produce `task4/results/`. The run recordings are not included, so only the numbers can be checked without the EuRoC bags and a ROS 2 build.
- **Environment:** Python 3.10 (Ubuntu 22.04) with the versions pinned in [`requirements.txt`](requirements.txt). No GPU is needed; the TG-DCM ONNX model runs on CPU.
- **Parameters, topics and caveats:** [`USAGE.md`](USAGE.md).
- **Gyro bias:** set `gyro_bias`. On raw IMU the learned references are 7–8° off without it.

## Results at a glance

| part | quantity | value [95 % CI] | source |
|---|---|---|---|
| 1 | AUROC, IMU-only tilt (RIANN), H1 requires lower CI bound > 0.6 | 0.577 [0.457, 0.698], FAIL | `results/eval.json` |
| 1 | AUROC, velocity covariance | 0.913 [0.829, 0.978] | `results/eval.json` |
| 1 | AUROC, SLAM feature count | 0.840 [0.645, 0.962] | `results/eval.json` |
| 2 | AUROC, velocity covariance, 152 events (76 degrading) | 0.89 [0.80, 0.95] | `task4/results/verdict.json` (H1) |
| 2 | position error / predicted sigma, degrading events (median) | 3.3 [2.6, 4.9] | `task4/results/verdict.json` (H2a) |
| 2 | same, same time windows of fault-free runs | 1.16 [1.06, 2.90] | `task4/REPORT_TASK4.md` §4 |
| 2 | same, in the gaps after the faults ended | 4.9 [3.5, 6.9] | `task4/REPORT_TASK4.md` §4 |
| 2 | AUROC, covariance minus tilt check (H3) | +0.374 [0.207, 0.532] | `task4/results/verdict.json` |
| 2 | AUROC, tilt check on IMU-bias steps (H4, lower bound > 0.6 required) | 0.779 [0.581, 0.932], FAIL | `task4/results/verdict.json` |
| 2 | AUROC, tilt check on extrinsic rotation (H4) | 0.452 [0.301, 0.581], FAIL | `task4/results/verdict.json` |

Details of each part follow.

## Part 1: key results (pre-registered test: EuRoC MH_01–05, 15 runs)

Source: [`results/eval.json`](results/eval.json). Labels are 10 Hz windows; a window is degraded when the body-frame
velocity error exceeds 0.2 m/s. Each threshold is a split-conformal 1.5 % false-alarm quantile computed on the V1
calibration runs. CIs come from a cluster bootstrap over 10-s blocks.

| signal | AUROC [95 % CI] | recall | precision | FPR (clean test runs) |
|---|---|---|---|---|
| **cov_v** (velocity covariance) | **0.913** [0.829, 0.978] | 0.82 | 0.16 | 0.094 |
| neg_nfeat_slam (SLAM feature count) | 0.840 [0.645, 0.962] | 0.70 | 0.20 | 0.008 |
| cov_p (position covariance) | 0.784 [0.664, 0.899] | 0.95 | 0.03 | 0.70 |
| tilt_riann (primary hypothesis) | 0.577 [0.457, 0.698] | 0.38 | 0.03 | 0.32 |
| tilt_tg_dcm | 0.574 [0.469, 0.692] | 0.37 | 0.03 | 0.32 |
| tilt_mahony | 0.530 [0.385, 0.684] | 0.30 | 0.03 | 0.24 |
| tilt_vqf | 0.499 [0.378, 0.633] | 0.27 | 0.02 | 0.31 |
| spec_p10 (Lanegger et al. baseline, re-implemented) | 0.575 [0.498, 0.650] | 0.09 | 0.07 | 0.017 |
| tilt_est_gt (oracle: estimator tilt error vs GT) | 0.370 [0.234, 0.525] | 0 | – | 0.003 |

| pre-registered hypothesis | outcome |
|---|---|
| H1: AUROC(tilt_riann), lower CI bound > 0.6 | **FAIL**: 0.577 [0.457, 0.698] |
| H2: tilt flags earlier than position covariance | **FAIL**: tilt was later, median +1.75 s, CI [0.0, 4.9] s (8 paired events) |
| H3: tilt beats the spectral baseline | **FAIL**: ΔAUROC +0.003, CI [−0.155, +0.179] |

*In the figure above: orange bars are the estimator's own signals, blue IMU-only tilt disagreement, green the spectral baseline, grey the oracle.*

![Tilt error during outages](figs/physics_outage_tilt.png)
*Why the tilt check fails. The figure covers 4–8 s camera outages (18 drop/blackout events). The estimator's maximum
tilt error was 0.10–1.31°. The tilt error that would explain the observed velocity-error growth was 0.03–0.29°. Both
are well below the 2.49° tilt_riann threshold, which is set by the references' own 1–2° error.*

![Signals over one injected run](figs/timeseries_seed2_MH_04_difficult.png)
*One injected run (seed 2, MH_04). Red bands are injected faults. The estimator's tilt error stays below 1°, while the
velocity error and the covariance respond. The tilt disagreement is dominated by the references' own error.*

**Other findings** ([`REPORT.md`](REPORT.md)):

- **Positive control.** A synthetic tilt fault was added to the recorded attitude. RIANN detected 61 / 75 / 92 %
  of 36 fault onsets at 2 / 3 / 5°, against 33 % with no fault (`results/positive_control.json`).
- **Raw vs corrected gyro.** On raw EuRoC gyro, tilt RMSE is 7.7–8.4° for RIANN. With a pre-flight bias it falls to
  1–2.3°, except on MH_02, where the platform moves during calibration (`results/reference_accuracy.json`).
- **Runtime.** The monitor costs 1.09 ms mean CPU per IMU message with four references at 200 Hz, about 22 % of one
  core (`results/monitor_runtime.json`).

## Part 1 follow-up (post-hoc, exploratory; not part of the pre-registered test)

[`followup/README.md`](followup/README.md) reuses the same recorded runs; no new replays were made.

- **E1 Failure anatomy** (67 events).
  - **Fault duration is the main factor.** OpenVINS absorbs outages of ≤ 2 s.
  - **During dead reckoning the velocity error ramps** at 0.028–0.034 m/s per second, while the estimator's tilt error
    stays at 0.43–0.59°.
  - **Velocity NEES falls during pure IMU propagation** (blackout 42 → 28) and **rises when degraded images still feed
    updates** (blur 48 → 188). The overconfidence therefore comes from the update side. This is inferred: update-level
    χ² values were not logged.
- **E2 Covariance consistency.**
  - **Absolute scale: overconfident.** On clean MH runs, the median velocity NEES is 57, and the error/σ ratio is
    3.0–5.6 across σ-deciles.
  - **Ranking: good.** Spearman ρ(σ_v, |v err|) is 0.49 on MH and 0.67 on V1.
  - The scale is wrong but the order is right, which reconciles "covariances are overconfident" with AUROC 0.913.
  - Caveat: the accuracy of EuRoC's ground-truth velocity is unknown.
- **E3 Velocity-level inertial check.**
  - Re-integrating the raw IMU over N = 0.5–2 s windows gives AUROC 0.430–0.492.
  - Fusing it with cov_v does not help: AUROC 0.896, against 0.913 for cov_v alone.
  - It fires on corrections made when vision returns, not on drift.

![Velocity covariance calibration](followup/figs/e2_calibration.png)

## Part 2: Task 4 (pre-registered follow-up)

A second pre-registered study ([`task4/PREREG_TASK4.md`](task4/PREREG_TASK4.md), commit hashes in `task4/PREREG_COMMIT.txt`) asks
whether OpenVINS' covariance ranks failing windows well but understates the error. It uses the same EuRoC replays with injected
faults (blackout, blur, time offset, extrinsic rotation, IMU bias steps), frozen schedules, and the five Machine Hall test
sequences (MH_01-05). Full report: [`task4/REPORT_TASK4.md`](task4/REPORT_TASK4.md). Verdict by the pre-registered rule: confirmed, with three revisions listed in the report.

On the test set (152 injected events, 76 degrading; intervals are 95 %, clustered bootstrap):

- The velocity covariance ranks failing windows with AUROC 0.89 [0.80, 0.95].
- In degrading events the position error is 3.3 [2.6, 4.9] times the predicted sigma (median), against 1.16 [1.06, 2.90] on the same
  time windows of fault-free runs.
- After the faults have ended, in the gaps of the injected runs, the position error stays at 4.9 [3.5, 6.9] times the predicted
  sigma while the covariance returns to its clean level.

Two of the report's pre-registered hypotheses did not hold: the tilt check does not rank extrinsic-rotation failures (H4) and the covariance does not rank time-offset or extrinsic failures (AUROC 0.88 [0.61, 0.98] and 0.73 [0.58, 0.83], `task4/REPORT_TASK4.md`). IMU-bias steps make the estimator diverge and are understated by about 12x.

![Position error over predicted sigma per event](figs/task4_rho_p.png)
*Position error divided by predicted sigma (rho_p) for the 69 degrading test events with a valid alignment window, and for the same windows in fault-free runs; black bars are medians, dashed line is 1. Source: `task4/results/event_table_t4.csv`, script `scripts/make_figure_task4.py`.*

Per-event tables and verdicts are in `task4/results/` (`verdict.json`, `eval_t4.json`, `event_table_t4.csv`). Re-running the
evaluation (`task4/evaluate_t4.py`) needs the run recordings, which are not included; they are produced by
`task4/run_batch_t4.py` from the EuRoC bags.

## Limitations

- **Small test set.** 5 sequences, 24 evaluated runs and only 11 degrading events. The V2 sequences were dropped
  because of a bandwidth limit, before any test evaluation. The CIs are wide.
- **Thresholds transferred poorly from V1 to MH** for cov_p and the tilt signals. The FPR and precision columns depend
  on the split; AUROC is threshold-free.
- **The injected camera faults do not corrupt attitude.** Attitude-corrupting failures were not produced: bad
  extrinsics, time-offset jumps, long outages on a consumer-grade IMU. A tilt check may matter there.
- **One estimator** (OpenVINS) and one platform (EuRoC MAV).
- **Part 2:** the injected faults are synthetic; time-offset and extrinsic events rarely degrade OpenVINS (7 and 18 degrading events), so their intervals are wide; the ground-truth velocity has unknown noise (hence the 2 cm/s allowance in the report); V2 sequences were never downloaded.
- **Spectral baseline.** It follows the paper where the paper is specific. The axis combination and update rate are
  choices made here.
- **Monitor fix after the evaluation.** The evaluated runs lost 0.08–0.46 % of IMU messages under parallel load. This
  was fixed afterwards, and the effect on AUROC was negligible (0.579 vs 0.577).
- **Pre-registration not followed exactly.** All deviations are listed in `REPORT.md` §4 and were made before the
  test-set evaluation. `PREREGISTRATION.md` is kept byte-identical to commit `260f4a5`.

## Repository layout

```
ws/src/estimator_health/   ROS 2 package: monitor.py (MonitorCore + node), injector.py, attitude.py (references), spectral.py, launch/
scripts/                   build, EuRoC download/convert, batch runner, offline replay, labels, evaluation, figures
config/                    fault schedules (seeds 1, 2), sequence metadata, data checksums
results/                   evaluation outputs (JSON/CSV) quoted in REPORT.md
figs/                      figures
followup/                  post-hoc analyses: scripts, results, figures, literature check
task4/                     second pre-registered study: preregistration, schedules, scripts, results, REPORT_TASK4.md
REPORT.md  PREREGISTRATION.md  PROGRESS.md (timestamped stage log)  USAGE.md  docs/READING.md  reproduce.sh
```

Not included: EuRoC data, rosbags, run recordings, build artefacts and the OpenVINS source (cloned at a pinned commit by
`scripts/build.sh`).

## References

- P. Geneva, K. Eckenhoff, W. Lee, Y. Yang, G. Huang. *OpenVINS: A Research Platform for Visual-Inertial Estimation.*
  ICRA 2020. https://doi.org/10.1109/ICRA40945.2020.9196524, code https://github.com/rpng/open_vins
- M. Burri, J. Nikolic, P. Gohl, T. Schneider, J. Rehder, S. Omari, M. W. Achtelik, R. Siegwart. *The EuRoC micro aerial
  vehicle datasets.* IJRR 35(10), 2016. https://doi.org/10.1177/0278364915620033
- C. Lanegger, H. Oleynikova, R. Siegwart, M. Pantic. *When Your State Estimator Has Lost The Plot: Detecting Estimator Failures
  Via Spectral Analysis.* arXiv:2608.10623, 2026.
- D. Weber, C. Gühmann, T. Seel. *RIANN - A Robust Neural Network Outperforms Attitude Estimation Filters.* AI 2(3),
  2021. https://doi.org/10.3390/ai2030028
- D. Laidig, T. Seel. *VQF: Highly Accurate IMU Orientation Estimation with Bias Estimation and Magnetic Disturbance
  Rejection.* Information Fusion 91, 2023. https://doi.org/10.1016/j.inffus.2022.10.014


Licence: MIT for the code in this repository (see [`LICENSE`](LICENSE)). OpenVINS (GPL-3.0), EuRoC, RIANN and VQF are
third-party, and their own licences apply.

## Author and maintainer

**Arman Asgharpoor Golroudbari**

[ORCID](https://orcid.org/0000-0001-6271-4533) · [Google Scholar](https://scholar.google.com/citations?user=IlAgF9UAAAAJ) · [Academic website](https://armanasq.github.io/) · [GitHub](https://github.com/Armanasq) · [Academic email](mailto:A.Asgharpoor@ut.ac.ir)

## Citation

Cite this independent study and its experimental harness at the revision used. Cite OpenVINS, EuRoC and the original diagnostic methods separately where relevant. Machine-readable citation metadata: [CITATION.cff](CITATION.cff).

```bibtex
@misc{asgharpoor2026viohealth,
  author = {Asgharpoor Golroudbari, Arman},
  title = {{Can an IMU-only tilt reference flag VIO degradation? A pre-registered ROS 2 study on EuRoC with OpenVINS}},
  year = {2026},
  url = {https://github.com/Armanasq/vio-health-monitor-ros2},
  note = {Research repository; specify the revision used}
}
```
