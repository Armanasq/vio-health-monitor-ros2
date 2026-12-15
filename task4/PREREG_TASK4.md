# Task 4 pre-registration: does OpenVINS' covariance rank failures well but understate them?

Written 2026-12-04 (local), committed in the repo's local git before any Task 4 estimator run.
Commit A (this file, generator, dev schedules, injector code): hash in `task4/PREREG_COMMIT.txt` (line "design").
Commit B (frozen test schedules and parameters, written after the dev stage): same file (line "freeze").
Labels used throughout: **[C]** confirmatory (pre-registered), **[E]** exploratory.

## 0. What was seen before writing this (disclosure)
- Everything in `REPORT.md`, `followup/` of the earlier study (32 runs, 11 degrading test events): cov_v AUROC 0.913
  [0.829, 0.978]; clean-window overconfidence in velocity (NEES_v about 57), position NEES_p 2.4-10 (first-window) vs
  0.8-2.2 (full-trajectory alignment).
- Injector code (offline self-tests only, no estimator run): `ws/src/estimator_health/estimator_health/injector.py --selftest`.
- Angular-rate and GT-bias statistics of the IMU files (used only to justify magnitudes, section 3).
- **No Task 4 run of OpenVINS exists at the time of commit A.**

## 1. Claim under test, and the correction to its wording
Programme claim: "the estimator's covariance ranks failures well but understates them 3-6x", resting on 11 degrading events.
- *Ranks well* is supported by AUROC(cov_v) = 0.913 (`results/eval.json`).
- The "3-6x" figure appears in `followup/LEARNINGS.md` ("err/sigma factor (3-6x here)"); its only source is the
  clean-window sigma-decile table in `followup/README.md` E2 (error/sigma 3.0-5.6 on MH, 3.7-5.0 on V1). That table uses
  EuRoC's GT *velocity* (a fused estimate; caveat 1 there: the verdict flips if GT velocity noise is above about 1 cm/s) and
  describes clean windows, not failures. **The figure is not used in this study except as "the earlier unsupported figure".**
- New definition, independent of GT-velocity noise for the headline: understatement is
  rho = RMS(error) / RMS(predicted sigma), over a fixed window of a fault event (section 6), computed
  (i) for POSITION (GT position is mm-level), (ii) for body-frame velocity with an explicit GT-noise floor.
  rho = 1 for a consistent estimator. Because a clean estimator may already have rho > 1, the quantity of interest is the
  **change under fault**: rho_fault / rho_clean, where rho_clean is measured on the same time window of clean control runs.

## 2. Data, split, estimator
- Sequences available locally and used: MH_01-05, V1_01-03 (8). **V2_01-03 were never downloaded: missing, not used.**
- Split (written before running; same discipline as the earlier study):
  **dev = V1_01, V1_02, V1_03** (schedule adaptation, thresholds); **test = MH_01..MH_05** (all confirmatory results).
- Additional exploratory events on dev sequences use *separate* frozen-schedule seeds (201-203), never used to adapt anything.
- Estimator: OpenVINS 6948812 stereo-inertial, `euroc_mav`. Online calibration of camera extrinsics, intrinsics and time
  offset is **on** in that config (as in the earlier study). Rule R1 (section 5) decides on dev only whether the study
  runs with `task4/config/euroc_mav_nocalib` (extrinsic and time-offset calibration off) instead; one config for ALL
  runs of the study including controls.
- Monitor: unchanged (references mahony, vqf, riann, tg_dcm; pre-flight gyro bias from `config/sequences.json`). It
  subscribes to `/imu0`, i.e. it sees the *faulted* IMU (as an onboard monitor would).
- "Tilt check" = `tilt_riann` (primary signal of the earlier study).

## 3. Fault types (five), injection points and physical justification
All injectors are topic-level, seeded, scheduled by header stamp, and log the same event JSON (`/fault_injector/event`,
`schedule.json` per run). Camera faults: node `image_fault_injector` (`/cam*/image_raw_clean` -> `/cam*/image_raw`).
IMU fault: node `imu_fault_injector` in its own process (`/imu0_clean` -> `/imu0`; OpenVINS' IMU subscription is
best-effort, depth 5, so the IMU hop must not be blocked by image processing).
| type | definition | magnitudes | justification / what it does and does NOT represent |
|---|---|---|---|
| blackout | all pixels 0 | durations | existing injector |
| blur | linear motion blur, length L px | band A 35-60 px (earlier study; never degraded), B 80-120, C 150-200 | existing injector; B and C are stronger than physical blur at EuRoC speeds and are used only to find out whether blur can degrade OpenVINS at all |
| time_offset | image header stamps shifted by dt (pixels untouched), both cameras | dt in {-50,-30,-10,+10,+30,+50} ms, uniform | camera-IMU offset; 50 ms = one frame period at 20 Hz (stamp slip), 10-30 ms = uncorrected exposure/readout/transport latency. Angular rate in the data (p95 0.5-1.35 rad/s, max 4.1) turns 50 ms into up to 3 deg of rotation mismatch at p95. Windowed offset is a sync glitch, not a constant calibration error. Inherent side effect: OpenVINS discards images whose stamp is less than 1/21 s after the previous one, so about 1 frame is lost at one window boundary for |dt| >= 30 ms. With online time-offset calibration on, the estimator may partly absorb the offset (this is part of the system under test) |
| extrinsic | camera-rig rotation error vs the calibration the estimator uses, as a distortion-aware pure-rotation re-rendering of both images | angle in {1,2,3,4,5} deg about a random axis (IMU frame), linear ramp in and out of 1.5 s | exactly equivalent to a rotation error of the camera about its optical centre (depth-independent). **Translation errors (lever arm) are NOT represented**: they need scene depth; for cm-level errors at metre depths they are small next to 1-5 deg. Ramps avoid a spurious 100 deg/s apparent rotation at a step. Image borders are filled by reflection (about 1-5 % of pixels), and the bicubic remap slightly smooths warped frames; both are artefacts. A time-limited error is "a mount that shifts and comes back", not a constant mis-calibration. With online extrinsic calibration on, the estimator may adapt during the event and carry a wrong extrinsic afterwards |
| imu_bias | additive step on gyro and/or accelerometer for the window | mode in {gyro, accel, both}; gyro step magnitude in {0.01,0.02,0.05} rad/s, accel step in {0.1,0.2,0.5} m/s^2, random direction | EuRoC's own GT biases: gyro z about 0.077 rad/s, accel norm median 0.14-0.20 m/s^2 (`gt_bias_w_mean`, GT files), so the steps are 10-65 % of the gyro bias and 0.7-3x the accel bias: a thermal/turn-on-scale bias jump. The estimator models bias as a random walk, so a step is partly absorbed after some seconds |
Events are separated by U(12,16) s of clean data; event durations come from per-type sets fixed in section 5; first event
>= bag start offset + 25 s; the last ends >= 10 s before the end of the sequence.

## 4. Labels and event definitions (identical to the earlier study unless stated)
- 10 Hz grid, 0.1 s windows (`scripts/labels.py`). **Failing window** = body-frame velocity error > 0.2 m/s.
- Event window W_e = [onset, end + 5 s]. **Degrading event** = at least one failing window inside W_e; **contaminated** =
  a failing window in the 3 s before onset (excluded from event-level statistics, kept in window-level AUROC).
- Events whose W_e contains fewer than 20 windows (estimator output absent) are excluded and listed.

## 5. Schedules, dev stage, frozen rules
Generator `task4/make_schedules_t4.py` (seeded: rng = [seed, sum(ord(seq)), 4]). Schedules are committed.
- **Commit A**: dev schedules `task4/schedules/dev/seed{101..104}/V1_0{1,2,3}.json` from `params_dev.json` (all five types,
  weight 1, durations {4,8,12} s, blur bands A/B/C). Dev runs: those 12 schedules under the default config and under
  `euroc_mav_nocalib` (24 runs), plus one empty-schedule run per sequence (8 runs, pass-through control, default config).
  Dev results are [E].
- **Rules applied mechanically by `task4/dev_rules.py` to dev events only (uncontaminated events; "yield" = fraction
  degrading), producing `params_test.json`:**
  - R1 config: let y_def / y_nc be the yield of time_offset+extrinsic events under the default / nocalib config. Use
    nocalib iff y_def < 0.25 and y_nc >= y_def + 0.15; else default.
  - R2 durations: types with dev yield (chosen config, all dev durations pooled) < 0.35 use durations {8,12}; others {4,8}.
  - R3 blur band: the weakest band with dev yield >= 0.15 (at least 2 dev events), else band C only.
  - R4 weights: w = clip(round(0.4 / max(yield, 0.1)), 1, 4); a type with 0 degrading events in >= 5 dev events gets w = 1.
  - Magnitudes inside time_offset / extrinsic / imu_bias stay uniform over the sets in section 3 (no tuning on sub-bands).
- **Commit B**: `params_test.json`, `task4/schedules/test/seed{1..8}/MH_0{1..5}.json` (frozen; passes), and
  `task4/schedules/val/seed{201,202,203}/V1_0{1,2,3}.json` (exploratory validation on dev sequences). No schedule is
  edited after commit B.
- Test passes (one injected run per MH sequence per seed) are run in seed order 1, 2, ...; at least 4 passes; stop after
  the first pass N >= 4 at which test degrading events >= 50 and each type with a dev yield >= 5 % has >= 8 degrading
  events, else after pass 8. Contaminated events do not count towards the stopping rule. The stopping rule uses counts only.
- Expected yield per type (degrading / uncontaminated), stated before the new types were ever run. Earlier study,
  events of 4-8 s: blackout 6/9, drop 5/9, freeze 4/6, lowcontrast 4/11, blur 0/12 (band A). Prior for this study:
  blackout 0.55, blur 0.10 (bands B/C; A about 0), time_offset 0.25, extrinsic 0.25, imu_bias 0.35 (new types: guesses
  without data). With about 18-20 events per MH pass (570 s of usable data) this gives about 6 degrading events per pass,
  i.e. **about 48 after 8 test passes: the 50-event target is at risk on the test set alone**, hence the exploratory dev
  events (dev stage + validation seeds) count towards the "50 in total" and are reported separately.

## 6. Run protocol and controls
- Bags replayed at **0.5x** (`--rate 0.5`), at most **8 OpenVINS runs in parallel**, one ROS_DOMAIN_ID each (60-67, checked
  free of other processes at start), `ROS_LOCALHOST_ONLY=1`. Script `task4/run_one_t4.sh`; load average at start/end in `run.json`.
- Clean controls: 2 empty-schedule runs per sequence under the frozen config (plus the 8 pass-through runs if they used
  the same config). Used for: false-positive rate, baseline rho, matched clean windows, lag baseline.
- **Lag rule.** For each run, `delay_k = receive_wall(poseimu_k) - stamp_k / rate`; `lag_k = delay_k - 5th percentile
  of delay over the run`; L95 = 95th percentile of lag_k. Discard and rerun (at most twice) any run with
  L95 > 1.5 x max(L95 over clean controls) + 0.05 s. Also required: injector image rows >= 99 % and IMU rows >= 99.5 % of the
  data-file counts from the first row on; OpenVINS output until the end of the bag; init before the first event.
  Runs that fail are listed with the reason; they are never silently dropped.
- **Pass-through control (default config, 8 empty-schedule runs vs the earlier `clean` and `clean_rep` runs):** passes if for
  >= 7 of 8 sequences (a) |ATE_new - mean(ATE_old pair)| <= max(0.05 m, 2 |ATE_old - ATE_old_rep|), (b) median |p_new - p_old|
  over time <= max(0.05 m, 2 x the same between the two old runs), (c) median cov_v ratio new/old in [0.8, 1.25].
  If it fails, that is reported and the harness difference is treated as a limitation, not hidden.

## 7. Metrics and statistics
All computed on test sequences [C]; dev/validation and all-8 pooled versions are [E].
**7.1 Window-level ranking.** Scores (higher = worse): cov_v, cov_p, neg_nfeat_slam, tilt_riann. AUROC against the failing-window
label. Pooled: all windows of all test runs (clean + injected). Per type T: windows inside W_e of type-T events (all, incl.
contaminated) plus all windows of the clean controls. NaN scores = lowest. Paired AUROC differences use the same resamples.
**7.2 Understatement.** For each event with n >= 20 windows in W_e, window values e_k (error vector) and Sigma_k:
- position: e = p_est - p_gt after a rigid yaw + translation alignment. **Rule fixed in advance (primary): first-window alignment** = yaw
  from the mean orientation difference to GT and translation from the mean position offset, both over the first 18 s of output
  (before any event; run invalid if an event starts earlier). **Sensitivity (other alignment): full-trajectory 4-DoF (yaw+translation)
  fit** (as ov_eval 'posyaw'; absorbs drift and fault errors, so it is optimistic).
  rho_p = sqrt(mean ||e||^2 / mean tr Sigma_pp); NEES_p = mean(e' Sigma^-1 e) / 3.
- velocity (body frame, as the label): e = v_est - R_gt' v_gt, Sigma = twist covariance. Floors f in {0, 1, 2} cm/s for GT-velocity
  noise: rho_v(f) = sqrt(mean ||e||^2 / (mean tr Sigma_vv + 3 f^2)); NEES_v(f) = mean(e' (Sigma + f^2 I)^-1 e) / 3.
- Per event also rho on the **matched clean window** (same t_rel window, clean controls of the same sequence, pooled over their
  windows) and the ratio rho_fault / rho_clean. Fractions of events with rho > 1, > 2, > 3.
- Reported on **degrading events** (headline) and on **all uncontaminated events** (no selection on the error; the degrading
  selection uses the velocity error, which inflates rho_v even for a perfectly consistent estimator. The position results are
  less affected; this is a stated caveat, not corrected).
**7.3 Bootstrap.** Two-stage cluster bootstrap, 2000 resamples, seed 0: resample sequences with replacement, then resample
clusters within each drawn sequence with replacement (events for event statistics; for windows: event windows and 10-s blocks
of the remaining windows). Percentile 95 % intervals. Medians for rho and ratios. A resample without data for a type is skipped
and the number of valid resamples is reported.
**7.4 Operating point (descriptive).** Thresholds = split-conformal 1.5 % quantile of each signal on the V1 clean controls; recall,
precision, false-alarm episodes per minute on test clean controls.

## 8. Hypotheses [C] with pass/fail (all on the test set, degrading events unless stated)
- **H1 (ranks well).** Pooled AUROC(cov_v): lower 95 % bound > 0.70. H1b: number of types with lower bound > 0.70
  (types with >= 5 degrading events). Expected: H1 pass; H1b pass for blackout, uncertain for the rest.
- **H2a (understates position).** Median rho_p (first-window alignment) over degrading events: lower bound > 1. Expected: pass.
- **H2b (understates velocity beyond a 2 cm/s GT-noise floor).** Median rho_v(f = 2 cm/s): lower bound > 1. Expected: pass (selection-inflated).
- **H2c (worse under fault than at baseline).** Median of rho_p(fault)/rho_p(matched clean): lower bound > 1. H2c-v: same for
  rho_v(2 cm/s). Expected: pass.
- **H3 (cov_v beats the tilt check).** Pooled AUROC(cov_v) - AUROC(tilt_riann): lower bound > 0. Expected: pass.
- **H4 (the tilt check works on attitude-corrupting faults).** AUROC(tilt_riann) lower bound > 0.6 for extrinsic or imu_bias. Expected: FAIL.
- Descriptive: everything else (per-type tables, all signals, floors 0/1, second alignment, NEES, event counts, dev/validation).
**What revises the earlier finding** (written before the data): "CONFIRMED" = H1 and H2a and H2c pass. "REJECTED" = H1 and H2a both fail.
Anything else = "REVISED", with the statement of which part survives. In addition, a per-type AUROC lower bound <= 0.5 or a median
rho_p lower bound <= 1 for a type are reported as a type-specific revision whatever the pooled verdict. The earlier "3-6x" is
compared with the measured rho and its interval but carries no pass/fail.

## 9. Not allowed after commit B
Changing labels, window definitions, alignment rule, floors, hypotheses, thresholds, schedules, magnitudes or the split; dropping
events or runs other than by the rules above (lag, counts, init). Bugs are fixed, all runs re-evaluated, and listed in
`REPORT_TASK4.md` with their effect. Analyses added later are labelled [E].

## 10. Known limitations (stated in advance)
One estimator, 8 sequences (V2 missing), GT velocity is a fused estimate, 5 test sequences make the sequence-level bootstrap
coarse, event counts per type are about 10, faults are windowed (not constant calibration errors), translation extrinsic errors are
not represented, camera faults are simulated by image/stamp manipulation, repeat runs are not bit-identical (multi-threaded estimator).

---
# Amendment 1 (written after the dev stage and before any test run; commit B)
Everything above stays as committed in commit A. Where this amendment differs, **this amendment governs**. All of it was decided
from dev-sequence (V1) runs, harness diagnostics and the schedule generator; no MH run of an injected schedule existed at this point.
Disclosure: eight empty-schedule runs on all eight sequences (0.5x, "pass-through" in section 6) were run and inspected for QC
and trajectory differences only; no understatement (rho) or AUROC was computed on MH runs.

## A1.1 Harness defects found in smoke and dev runs (fixed; none changes a fault definition)
1. Injector CSV logs lost their buffered tail at shutdown (image rows 1583 of 1710): now flushed every 100/500 rows and at exit.
2. The extrinsic warp stalled the image injector during the ramp (maps computed at full resolution, 0.25 s each; 22 frames lost in a smoke
   run, caught by the frame-count check): maps are now computed on an 8-px grid and upsampled bilinearly (max map error 0.04 px, 3 ms per map);
   the clean-image subscription queue is 100 deep.
3. `run_subscribe_msckf` aborts on SIGINT (pthread assertion) after the run; outputs are complete (recorded before shutdown). Harmless.
Self-tests: `injector.py --selftest`; end-to-end test of the three new injectors with synthetic data: `task4/test_injectors_e2e.py` (passes).

## A1.2 Dev stage outcome (V1_01-03, seeds 101-104, default and nocalib config; 31 analysable events per config; `results/dev_rules_report.json`)
- R1: yield of time_offset+extrinsic events 5/11 (default) vs 4/11 (nocalib) -> **default config** (online calibration on).
- Yield (degrading / analysable) under the default config: blackout 5/6, blur 5/6 (bands A 2/3, B 2/2, C 1/1; the band-A exceedances are marginal,
  0.22-0.23 m/s on V1_03), time_offset 3/5, extrinsic 2/6, imu_bias 7/8. These dev yields come from the hardest, fastest sequences and from
  few events; MH yields are expected to be lower (earlier study: blackout 6/13, blur 0/12 in band A).
- **IMU-bias steps are destructive:** 6 of 8 imu_bias events (4-12 s, steps up to 0.05 rad/s / 0.5 m/s^2) drove OpenVINS to divergence
  (velocity error 6-31 m/s, attitude error about 10 deg), and every later event in that run was lost. The other types never diverged.

## A1.3 New rules (decided after seeing the dev stage)
- **R5 divergence.** A run is *lost* from the first window that starts a stretch of >= 2 s with body-frame velocity error > 2 m/s (`t4lib.divergence_onset`).
  Windows from that time on are dropped from all window-level statistics, and events starting after it are excluded, **except** the event
  window [onset, end + 5 s] that contains the divergence: that event stays in full (its rho includes the divergence) and is flagged `diverges`.
  The full-trajectory alignment is fitted on windows before the divergence only. AUROC is also reported without the diverging events' windows
  (`pooled_nodiv`, [E]).
- **R6 destructive types.** A type with >= 3 dev events and a dev divergence rate >= 0.5 (here: imu_bias) is removed from the regular rotation
  and appended as the **last event of a run with probability 0.35** (at most one per run). It cannot be followed by other events.
- **R3 replaced by R3'.** Original R3 (weakest band with yield >= 0.15 and >= 2 dev events) would have chosen band A on marginal exceedances.
  R3': blur uses all bands with at least one dev event and a dev yield >= 0.15 (A, B, C).
- R2/R4 applied as written: durations blackout, blur, time_offset {4,8} s; extrinsic {8,12} s; imu_bias {4,8} s; all regular weights 1.
- Resulting `params_test.json` (generated by `dev_rules.py`) and schedules: `task4/schedules/test/seed{1..8}/MH_*.json` (40 runs, 155 events:
  blackout 40, blur 36, time_offset 33, extrinsic 32, imu_bias 14) and `task4/schedules/val/seed{201,202,203}/V1_*.json` (9 runs, 32 events).
- Stopping rule (section 5) unchanged; it counts uncontaminated, analysable events. Expected degrading events on MH are uncertain (dev yields
  are optimistic); the 50-event target on the test set alone remains at risk and is reported either way.

## A1.4 Run protocol changes (QC only; they never look at metric values)
- **Rate 0.33x**, at most 6 parallel runs (cap 8), ROS_DOMAIN_ID 60-67.
- **IMU delivery check.** Diagnosis of the failed pass-through control (section 6, run at 0.5x with 6 parallel runs while the machine load average
  was 40-55): bag play without the IMU forwarder is deterministic and rate-independent (MH_05: old clean, clean_rep and a 0.5x no-forwarder run agree to 1 mm),
  while with the forwarder OpenVINS lost 0.1-2.3 % of the IMU messages under load (OpenVINS publishes one odometry message per IMU callback,
  so odomimu count / IMU samples in the span measures delivery; the injector's own row counts do not see this loss) and trajectories differed by up to
  0.25 m. A V1_01 repeat with 100.00 % delivery matched the earlier clean run to 3 mm. New validity condition: **OpenVINS received >= 99.5 % of the IMU
  samples** (`qc.py`, `imu_seen`); runs below it are discarded and rerun together with the lag rule. Dev runs below it are kept (exploratory) and flagged.
- The eight 0.5x pass-through runs are **superseded** by the clean controls `runs/clean/{a,b}/<seq>` (16 runs, final rate and parallelism), which also serve as
  the pass-through control: criteria (a)-(c) of section 6 are applied to `clean/a` against the earlier `clean`/`clean_rep` runs, and the spread between
  `clean/a` and `clean/b` is reported next to it. The result of the 0.5x pass-through check (3 of 8 sequences pass; `passthrough_check.json` from those runs) is reported as a diagnostic.
- Lag rule threshold = 1.5 x max(L95 over the final clean controls) + 0.05 s (recomputed once after the clean controls, then fixed).

## A1.5 Analysis additions
`evaluate_t4.py` (committed with this amendment; debugged on dev runs only) implements section 7 exactly, plus: R5 handling; `clean_fail` = share of the matched
clean controls whose matched window also contains a failing window (base rate of "degrading" without a fault); AUROC set `pooled_nodiv` [E];
operating point (V1 clean thresholds, 1.5 %) on the test clean controls [E].

---
# Amendment 2 (supplementary imu_bias passes; written after pass 5 of the test set, before the supplementary runs)
After 5 of at most 8 test passes the stopping-rule counts were: degrading blackout 17, blur 10, time_offset 4, extrinsic 12, imu_bias 3 (total 46; counts
only, `logs/stop_rule_5.log`). imu_bias is scheduled with probability 0.35 per run (R6) and diverges the estimator, so it will stay far below 8. To give that type a usable sample
without touching the frozen test schedules, two extra MH passes (seeds 301, 302; `params_supp_imu.json` = `params_test.json` with `last_types: {imu_bias: 1.0}`; schedules in
`task4/schedules/supp/`) are run concurrently on the spare slots. **They are exploratory ([E]) and are reported separately and as "test + supplementary" for the imu_bias type only.**
The frozen test schedules were regenerated from `params_test.json` and are byte-identical to the committed ones. No other part of the protocol changes.
Also changed after commit B and before the final evaluation (bug fixes, listed in REPORT_TASK4.md): the QC lag statistic ignores `/ov_msckf/poseimu` messages inside and 5 s after
time_offset events (their stamps contain OpenVINS' own online time-offset estimate; 3 runs were wrongly discarded and rerun, all would have been valid).
