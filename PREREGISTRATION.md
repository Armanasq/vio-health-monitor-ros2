# Pre-registration (written 2026-11-27 ~17:45 local, committed before any evaluation run)

## What was seen before writing this (disclosure)
- Clean smoke run V1_02 and three **development** injected runs (V1_02 dev seed 99; V1_01 and V1_03 hand-made dev schedules
  "dev98"), `figs/dev/`. They were used to (a) debug the pipeline and (b) choose injection magnitudes, because the first
  magnitudes (<= 4 s, 70 % drop) barely degraded OpenVINS. Impression from those plots: velocity error ramps to 0.3–0.6 m/s
  during 8 s outages, while the estimator's own tilt error vs GT stayed below 1.4 deg; the IMU-only tilt disagreement looked
  unrelated to the events; covariance rose during drop/blackout but not during freeze; the spectral power spiked when
  vision came back. **The hypotheses below were therefore written after this impression**, and the sequences seen
  (V1_01, V1_02, V1_03) are used only as the calibration set. The test set (MH_01–05, V2_01–03) has not been run.
- Reference accuracy on raw IMU (`results/reference_accuracy.json`, V1 only) — informs the choice of gyro-bias handling.

## Setup (fixed)
- Estimator: OpenVINS 6948812 stereo-inertial, config `euroc_mav` unchanged, ROS 2 node, 1x bag replay.
- Data: EuRoC (11 sequences), images through `image_fault_injector`. Bag start offsets as OpenVINS' run_ros_eth.sh.
- Runs per sequence: 1 clean (empty schedule) + injected with schedule seed 1; seed 2 added if time allows (all seeds
  analysed if run; none dropped).
- Injection schedules: `scripts/make_schedules.py` (seeded; types blackout, blur 35–60 px, lowcontrast c=0.05 + noise 6,
  drop p=1.0, freeze; durations {1,2,4,8} s; >= 12 s of clean data between events; first event 25 s after start).
- Monitor references: Mahony (Kp 0.5), VQF 6D (default), RIANN (pip 0.1.3), TG-DCM (applicant, `riann_dev/tg_dcm.onnx`),
  all at 200 Hz with the **pre-flight gyro bias** (mean gyro, first 2 s of the recording) subtracted.
- Split: **calibration = V1_01, V1_02, V1_03; test = MH_01–05, V2_01–03.** Thresholds are set on calibration only.

## Labels (10 Hz grid, 0.1 s windows as Lanegger et al.)
- **Primary**: degraded if body-frame velocity error |v_est − R_gtᵀ v_gt| > **0.2 m/s** (Lanegger et al.'s threshold).
- Secondary: 1-s RPE (translation) > 0.2 m.
- GT: EuRoC state_groundtruth_estimate0, except V1_01 (OpenVINS vicon2gt GT, docs warning).
- Windows before OpenVINS publishes (init) are not evaluated.

## Signals (higher = worse; all causal)
Primary: **tilt_riann** (angle between estimator and RIANN gravity directions in the body frame).
Secondary tilt: tilt_tg_dcm (own model), tilt_vqf, tilt_mahony; tiltx_* (minus causal 20 s running median);
tiltn_* (NEES-like, sigma_ref = 1.5 deg fixed a priori). Oracle (not a detector): tilt_est_gt.
Estimator's own: cov_p (trace position covariance), cov_th (roll/pitch std), cov_v, dcov_p (1-s log growth),
neg_nfeat_slam, neg_nfeat_msckf. Spectral baseline: **spec_p10** (primary baseline, Lanegger's best VIO cut-off), spec_p4, spec_p25.

## Metrics
1. Window-level AUROC on the test set (all runs: clean + injected), 95 % CI by cluster bootstrap (clusters = 10-s blocks
   within runs, 2000 resamples, seed 0).
2. Threshold per signal = conformal-style split quantile of the signal on **calibration clean runs**:
   the ceil((n+1)(1−α))-th order statistic with α = 0.015 (the paper's 1.5 % false-positive operating point).
   Report on test: recall, precision, false-alarm rate on clean-run windows (nominal 1.5 %).
3. Event level (test injected events): event "degrading" if the primary label fires in [onset, end + 5 s]; error onset =
   first such window. Detection = first threshold crossing in [onset, end + 5 s]. Report detection rate, delay vs
   injection onset, delay vs error onset (negative = earlier than the error), medians with bootstrap CI over events.
   Events with the label already firing in the 3 s before onset are excluded (contaminated).
4. False alarms on test clean runs: alarm episodes per minute.
5. Negative control: circular time shift of each signal by 30 s within its run → AUROC (expected ≈ 0.5).

## Hypotheses and pass/fail
- **H1 (tilt flags degradation)**: AUROC(tilt_riann) on test has 95 % CI lower bound > 0.6. Expected (after dev runs): FAIL.
- **H2 (earlier than the estimator's own signals)**: among degrading test events detected by both, median delay vs error
  onset of tilt_riann < that of cov_p, with bootstrap CI of the paired difference < 0. Expected: FAIL.
- **H3 (vs spectral baseline)**: AUROC(tilt_riann) − AUROC(spec_p10) > 0 with CI excluding 0. Expected: FAIL.
- Descriptive (no pass/fail): all other signals, per injection type, secondary label, references/ablations.

## Ablations (descriptive, offline replay of the same MonitorCore on recorded inputs)
Reference type; IMU rate for the references (200 / 100 / 50 Hz); gyro bias (raw / pre-flight / GT-bias oracle);
injection type; physics check: tilt error needed to explain the velocity-error growth during outages (Δv ≈ g·δθ·t).

## Not allowed after this commit
Changing labels, thresholds rule, split, primary signals or hypotheses. Bugs found later are fixed, re-run on all runs, and
listed in REPORT.md with their effect.
