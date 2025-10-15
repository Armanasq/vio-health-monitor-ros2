# Follow-up (POST-HOC / EXPLORATORY) — failure anatomy, covariance consistency, inertial velocity check

Date 2026-11-27. **Nothing here is part of the pre-registered evaluation.** `results/`, `REPORT.md` and the
pre-registered scripts were not modified. All analyses below were designed after seeing the pre-registered result,
on the already-recorded runs (no new replays, no downloads). Every number comes from a file in `followup/results/`.

Reproduce (project venv, `source env.sh`):
```
cd followup/scripts
python fu_common.py          # cache recorded /ov_msckf/odomimu + poseimu per run  -> followup/cache/
python build_rich.py         # 10 Hz tables + NEES variants                          -> followup/cache/rich__*.npz
python e2_consistency.py     # -> results/e2_consistency.json, figs/e2_calibration.png
python e1_anatomy.py         # -> results/e1_anatomy.json, results/e1_events.csv, figs/e1_event_*.png
python e3_inertial_check.py  # -> results/e3_inertial_check.json, figs/e3_residual_examples.png
```
Sanity check of the pipeline: E3 recomputes AUROC(cov_v) on the MH test windows as **0.913**, identical to the
pre-registered `results/eval.json` (`e3_inertial_check.json: sanity_cov_v_auroc_matches_preregistered_0.913`).

## E1 Failure anatomy (`results/e1_anatomy.json`, `results/e1_events.csv`)
68 injected events over all 16 injected runs (V1 + MH); 1 contaminated (label already firing before onset), 67 used.
"Fresh" detection = pre-registered threshold crossed in [onset, end+5 s] **and** signal below threshold in the 1 s
before onset (removes the standing alarms that inflated the pre-registered event columns). Medians.

| type | events | degrading | 8-s: max verr [m/s] | 8-s: verr slope [m/s per s] | 8-s: GT drift [m] | σ_v end/pre | NEES_v pre → end (4–8 s events) | cov_v fresh det. | delay [s] | nfeat_slam fresh det. | delay [s] | spec_p10 fresh det. | delay [s] | tilt_riann fresh det. | est. tilt err max [deg] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| blackout | 13 | 6 | 0.30 | 0.028 | 0.61 | 3.7 | 42 → 28 | 9/11 | 2.8 | 11/11 | 0.17 | 11/13 | 4.8 | 1/10 | 0.59 |
| blur | 12 | 0 | 0.11 | 0.002 | 0.15 | 1.3 | 48 → 188 | 2/12 | 4.0 | 11/12 | 0.25 | 3/12 | 2.7 | 3/10 | 0.47 |
| drop | 14 | 5 | 0.41 | 0.033 | 1.43 | 2.9 | 64 → 23 | 11/13 | 2.8 | 13/14 | 4.10 | 11/14 | 4.8 | 2/9 | 0.47 |
| freeze | 14 | 4 | 0.37 | 0.034 | 0.79 | 1.6 | 72 → 100 | 8/14 | 2.8 | 12/14 | 0.29 | 10/14 | 4.2 | 5/12 | 0.43 |
| lowcontrast | 14 | 4 | 0.14 | 0.001 | 0.22 | 1.3 | 66 → 56 | 4/11 | 3.0 | 14/14 | 0.29 | 6/13 | 5.4 | 3/11 | 0.58 |

What the data say:
- **Duration is the main factor.** Degrading by duration (1/2/4/8 s): blackout 0/2, 0/2, 2/5, 4/4; drop 0/1, 0/4, 1/5,
  4/4; freeze 0/5, 0/3, 2/3, 2/3; low contrast –, 0/3, 1/4, 3/7; blur 0 in all durations. OpenVINS on EuRoC absorbs
  outages of ≤ 2 s.
- **Dead reckoning (blackout, drop, freeze).** The velocity error ramps roughly linearly at 0.028–0.034 m/s per second.
  That equals a constant acceleration error of about 0.03 m/s² (≈ g·0.17°). It peaks 0.15–0.25 s after the images
  return, and the error is back down 0.8–1.3 s after the event ends (medians over degrading events). The estimator's
  tilt error stays at 0.43–0.59° (median max). Freeze behaves like an outage rather than a source of wrong motion: the
  re-sent stale frame apparently does not inject "zero motion".
- **Low contrast is a near-outage with a trickle of features.** SLAM features fall from about 45 to under 10
  (`figs/e1_event_lowcontrast.png`). The error is not a clean ramp (median slope 0.001 m/s per s on 8-s events), and on
  degrading events it peaks 2.8 s *before* the event ends. Blur at 35–60 px never degraded the estimator.
- **Physics of the covariance (new, and the clearest mechanism here).** Over 4–8 s events, the median velocity NEES at
  the end of the event moves as follows:
  - Pure IMU propagation (blackout 42 → 28, drop 64 → 23): NEES *falls*. The covariance grows (σ_v ×3.7 and ×2.9) and
    the 3σ envelope tracks the ramp (`figs/e1_event_blackout.png`).
  - Degraded images still feeding updates (blur 48 → 188, freeze 72 → 100): NEES *rises*. Covariance hardly grows
    (×1.3, ×1.6), while the error does.

  So the overconfidence comes from the update side, not from the IMU propagation model. I infer that the gated updates
  shrink the covariance without removing the error. I did not test this directly, because update-level χ² values were
  not logged.
- **Re-acquisition.** In 1 of 67 events (seed2/MH_01, 8-s drop) the error got *worse* when the images came back
  (+0.20 m/s). It stayed near 0.45 m/s for about 5 s (`figs/e3_residual_examples.png`). This is the only
  wrong-update failure seen in the data, and it drives that run's 1.69 m ATE.
- **Signals.**
  - Feature count fires within 0.17–0.29 s for every image-content fault. That includes blur, which never hurt the
    estimator: it measures input health. For *drop* it lags by 4.1 s, because with no frames arriving the SLAM-feature
    count is stale and decays only as features are marginalised.
  - cov_v fires 2.8–3.0 s after onset on dead-reckoning faults, i.e. it tracks the error.
  - spec_p10 fires 4.2–5.4 s after onset, i.e. at re-acquisition.
  - The MSCKF feature count per update was useless: 0 fresh detections out of 67, with a near-zero, spiky baseline.
  - tilt_riann fresh-detected only 1–5 events per type, as expected given tilt errors under 0.6°.

## E2 Covariance consistency vs GT (`results/e2_consistency.json`, `figs/e2_calibration.png`)
Velocity NEES (3 dof; expected mean 3, χ²₃ median 2.37). Body frame uses the OpenVINS twist covariance; the world-frame
variant (posyaw-aligned) gives clean-run medians within about 10 % (single runs differ by up to about 20 %). Position NEES uses OpenVINS' pose covariance, with
yaw+position aligned either at the first window (p0) or over the whole trajectory (ov_eval "posyaw").

| windows | NEES_v body (median) | NEES_p first-window align | NEES_p full posyaw | NEES_tilt (2 dof) |
|---|---|---|---|---|
| MH clean | 57 | 10.4 | 2.2 | 20 |
| MH degraded (verr > 0.2) | 126 | 101 | 36 | 9 |
| V1 clean | 59 | 2.4 | 0.8 | 56 |
| V1 degraded | 33 | 31 | 16 | 19 |

- **Absolute calibration: overconfident.** On clean MH runs the per-axis RMS velocity error is 0.025/0.025/0.031 m/s,
  against a median predicted σ of 0.009 m/s. Across σ-deciles the error/σ ratio is 3.0–5.6 on MH and 3.7–5.0 on V1.
- **Ranking: good.** The error rises monotonically with predicted σ across deciles (MH: 0.018 → 0.077 m/s RMS; the
  fraction of degraded windows goes from 0 to 14 % in the top decile). Spearman(σ_v, |v err|) is 0.49 on MH and 0.67
  on V1. So "overconfident" (Lanegger et al.) and "AUROC 0.91" are both true: the scale is wrong, the order is right.
- **Caveats (they matter).**
  1. GT velocity is EuRoC's fused estimate, and its accuracy is unknown. Adding an isotropic GT-noise floor of
     1/2/3 cm/s brings the clean MH isotropic NEES from 14.5 to 5.7/2.3/1.2. Absolute velocity overconfidence of about
     3× in σ is therefore only established if GT velocity is better than about 1 cm/s. Position GT (mm-level) does not
     have this problem: first-window NEES_p is 10 on MH, mild overconfidence.
  2. The alignment choice changes the verdict. Full-trajectory posyaw alignment absorbs drift (NEES_p 0.8–2.2 on clean
     runs, which looks "consistent").
  3. A GT time-offset scan (±60 ms) gives the minimum velocity error at 0 ms on MH_03 and V1_02, and at +20 ms on MH_04
     (0.038 vs 0.041 m/s). Time misalignment does not explain the error.
  4. NEES_tilt is limited by the accuracy of GT orientation (the OpenVINS docs warn about V1_01).

## E3 Velocity-level inertial check (`results/e3_inertial_check.json`, `figs/e3_residual_examples.png`)
- **Method.** Start from the recorded OpenVINS velocity/attitude at t−N and integrate the raw EuRoC IMU to t. Biases
  are estimated causally from the past 30 s of VIO-implied rate and specific force, with no GT. Two attitude variants:
  own VIO attitude, or gyro-propagated attitude.
- **Calibration and test.** Threshold is split-conformal 1.5 % on V1 clean runs; test is MH (15 runs, 15 899 windows,
  384 degraded). No learned inertial-velocity model exists locally: TG-DCM-PINN, riann_dev and gated_attitude contain
  attitude models only.

| signal | AUROC [95 % CI, 1000 boot] | recall | FPR clean MH | recall on the 69 degraded windows cov_v misses |
|---|---|---|---|---|
| gyro_att N=0.5 s | 0.430 [0.360, 0.495] | 0.07 | 0.019 | 0.04 |
| gyro_att N=1 s | 0.449 [0.361, 0.528] | 0.08 | 0.021 | 0.12 |
| gyro_att N=2 s | 0.487 [0.366, 0.585] | 0.11 | 0.018 | 0.20 |
| own_att N=2 s | 0.492 [0.368, 0.592] | 0.11 | 0.024 | 0.22 |
| cov_v (reference) | 0.913 [0.828, 0.977] | 0.82 | 0.094 | – |
| max(cov_v, gyro_att 1 s), each / own threshold | 0.896 | 0.84 | 0.113 | – |

- **Below chance, as the physics predicts.** During blackout and low contrast the VIO *is* IMU propagation, so the
  residual stays at its noise floor. Recall on degraded windows is 0.00 for blackout (94 windows) and low contrast
  (88 windows) at every N.
- **What it does fire on.** Velocity *corrections* when vision returns: drop windows, recall 0.11–0.29. That includes
  the one wrong re-acquisition update (seed2/MH_01). It is a re-acquisition and wrong-update detector, not a drift
  detector.
- **Fusion.** Fusing it with cov_v did not help: AUROC 0.896, against 0.913 for cov_v alone.

## E4 Comparison with prior work (claims verified from the sources named; quotes in `LITERATURE_CHECK.md`)
| work | signal | failures targeted | data | reported numbers | what this study adds / contradicts |
|---|---|---|---|---|---|
| Lanegger, Oleynikova, Siegwart, Pantic, arXiv:2608.10623 (full text) | PSD power of body velocity above a cut-off | estimator failures (consensus-labelled, 0.2 m/s) | outdoor flights, one aerial robot; RoVIO, DLIO, RIO | 51–58 % recall at 60–84 % precision; RoVIO 10 Hz P 0.715 / R 0.599; no detection delay reported; covariance compared only qualitatively (Fig. 3) | Their claim that covariances are overconfident is **confirmed in absolute terms** (NEES_v 57, err/σ 3–6×, with the GT caveat). But here the covariance **ranks** degradation well (AUROC 0.913), while spectral reaches 0.575 and fires at re-acquisition (fresh delay 4.2–5.4 s). Different estimator (OpenVINS with FEJ) and failure class (injected outages = smooth dead reckoning, with no high-frequency content to detect) |
| Geneva et al., OpenVINS, ICRA 2020 (full text) + repo config | FEJ for consistency; χ² gating of updates (`up_msckf_chi2_multipler: 1` in `euroc_mav` config; the gating is **not** described in the paper) | – | simulation NEES; EuRoC accuracy | sim Table I NEES ≈ 1.9–2.3 with true calibration; 9.2 / 1045 with bad calibration and no online calibration; repo docs example (V1_01, mono, posyaw): NEES ori 794, pos 13 | Real-data NEES is far above the sim values. Overconfidence grows when degraded images still pass into updates (blur NEES 48 → 188) and shrinks during pure propagation |
| Huang, Mourikis, Roumeliotis IJRR 2010; Li & Mourikis IJRR 2013; Hesch et al. T-RO 2014 (abstracts / Hesch full text) | FEJ / observability-constrained EKF | inconsistency from spurious information along unobservable directions (yaw) | sim + real | qualitative: "underestimate the uncertainty" | Overconfidence here is also in *observable* states (velocity, tilt) with FEJ on, so unobservable-direction information is not the whole story. The cause was not isolated: noise model, temporal correlation of features, GT noise |
| Tuna et al., X-ICP, arXiv:2211.16335 (abstract) | localizability from the optimisation's own constraints | LiDAR degeneracy | sim + real | no numbers in abstract | The VIO analogue (feature count) was the fastest signal (0.17–0.29 s), but it flags input degradation that is harmless (blur: 11/12 detected, 0/12 degrading) |
| Liu et al., TLIO, arXiv:2007.01867 (full text) | learned displacement + covariance in an EKF; χ² gate 11.345 (99 %, 3 dof); covariance ×10 | pedestrian IMU-only odometry | head-mounted IMU | "over 99% of the error points fall inside the 3σ"; 27 % / 31 % yaw / position drift improvement (ablation) | A physics-only inertial velocity check cannot help when the failure is dead reckoning (AUROC 0.43–0.49). A learned motion prior (TLIO-style) carries independent information; untested here |
| Jung, Boche, Barbas Laina, Leutenegger, arXiv:2409.12051, ICRA 2025 (abstract) | learned depth uncertainty fed into VI-SLAM factors | – | – | no numbers in abstract | Orthogonal: measurement-uncertainty modelling. Consistent with the finding that degraded measurements, not propagation, cause overconfidence |
| Li & Waslander, arXiv:1909.08537 (abstract); Bhamidipati & Gao, arXiv:1910.02165 (abstract) | RAIM-style protection levels for visual (and GPS+vision) localisation | measurement faults | EuRoC; ground vehicle | "significantly more reliable bound than the commonly used 3σ" (no numbers) | Agrees: OpenVINS' 3σ is exceeded on clean data (error/σ 3–6×). The tilt check here is the classic integrity idea and was negative |
| Tsuei, Soatto, Tabuada, Milam, arXiv:2110.02136 (abstract) | learned covariance calibration | – | real VIO data | covariance errors are "systematic" | Agrees: the error/σ ratio is a monotone, roughly constant factor, so a per-platform scale calibration would fix absolute NEES without changing AUROC |

## Limits of the follow-up
- Post-hoc and exploratory, on the same 32 runs. Event counts per type are 12–14, with 0–6 degrading. Medians/IQRs are
  descriptive; no new hypothesis test was run.
- GT velocity accuracy is unknown (E2 caveat 1).
- Update-level logs (χ² values, accepted/rejected features) were not recorded, so the "updates cause the
  overconfidence" mechanism is inferred from covariance and error behaviour, not observed directly.
