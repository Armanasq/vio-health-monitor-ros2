# Learnings: practical challenges, limits, next experiments

Sources: `PROGRESS.md`, `REPORT.md`, `results/*.json` (pre-registered study) and `followup/results/*.json` (post-hoc).

## Challenges actually hit
| # | challenge | cause | how it was detected | fix | what it teaches |
|---|---|---|---|---|---|
| 1 | OpenVINS link errors (`ceres::Manifold`, absl) | Ceres 2.3 headers in /usr/local shadowed the system Ceres 2.0 that CMake linked; building against 2.3 needed CUDA ≥ 12.2 | build failure | `ws/compat_include/ceres` → /usr/include/ceres, passed with -I ahead of /usr/local/include (`scripts/build.sh`) | Header and library versions can disagree silently; check which headers the compiler actually sees, not which package CMake found |
| 2 | IMU messages lost by the monitor (0.08–0.46 %) | best-effort QoS with queue depth 5 under 3–4 parallel replays; integration used a fixed dt | after evaluation: offline vs online replay diff, and message counts (`results/monitor_runtime.json`) | measured dt, depth 200; effect on the result was negligible (AUROC 0.577 → 0.579) | SensorDataQoS is lossy by design. An integrator must use stamps, not nominal rates, and the drop count needs logging |
| 3 | `run_subscribe_msckf` ignores SIGINT | node does not shut down on SIGINT | runs hung at the end of the smoke run | `run_one.sh` escalates to SIGKILL after 20 s | Plan for shutdown in batch harnesses; record before you kill, and check that the bag is closed |
| 4 | graph start-up race lost frames | under parallel start-up the bag began before the injector and OpenVINS had subscribed; about 5 s of images were lost (1601 vs 1710 frames), so OpenVINS initialised mid-motion | clean V1_03 diverged (ATE 65 m); clean V1_02 0.092 vs 0.049 m | `scripts/wait_graph.py` blocks until all subscriptions exist, plus a per-run frame-count check | Validate *inputs* per run (frame counts), not only outputs. A "clean" baseline that is wrong poisons every comparison |
| 5 | OpenVINS init divergence on MH_05 | the `run_ros_eth.sh` offset of 5 s starts during hand-held motion (3–13 s); static init then fails | 3/4 runs ATE ≈ 6400 m, diverging before any injection | offset 14 s, decided from init success only, before test evaluation; old runs kept in `runs/_invalid/` | Initialisation assumptions (static start) are a failure mode of their own. Document baseline repairs as deviations |
| 6 | pre-flight gyro bias wrong when the platform moves | the pre-registered rule (mean of the first 2 s) assumes rest; MH_01/02 move (bias error 0.025 and 0.09 rad/s) | RIANN tilt RMSE 11.76° on MH_02 vs 1.24° with GT bias (`results/reference_accuracy.json`) | not changed (pre-registered); GT-bias ablation bounds the effect | A calibration rule needs a precondition check (rest detection), or it fails silently |
| 7 | thresholds did not transfer V1 → MH | different scene, motion and covariance levels between sequence families | FPR on clean MH: cov_p 0.70, tilt 0.31–0.32 vs nominal 0.015 (`results/eval.json`) | none (pre-registered); AUROC reported as the threshold-free metric | A conformal threshold is only valid under exchangeability. Calibrate per platform and environment, or report threshold-free metrics |
| 8 | run-to-run spread | OpenVINS is multi-threaded | clean vs clean_rep ATE differs up to 0.035 m (MH_04 0.144 vs 0.179); MH_05 was byte-identical (`results/ate_table.json`) | repeat runs kept, used for spread only | A single run per condition is not a measurement. One seed per schedule limits the event-level claims |
| 9 | learned-attitude benchmark HDF5 had the GT gyro bias subtracted | `riann_dev/TG-DCM/src/tg_dcm/prep/euroc.py` subtracts `b_w` | raw − b_w matched the HDF5 gyro to 2e-6 rad/s; on raw IMU all references were 7–9° off | the monitor uses a pre-flight bias; raw and GT-bias runs as ablations | Benchmarks can leak GT. Check the preprocessing before trusting published accuracy on deployment-like data |
| 10 | CSV float formatting lost sub-second resolution | `%.9g`/`%.10g` on 1.4e9-s stamps | offline/online equivalence check | `%.17g` | Unix-epoch seconds need about 16 significant digits |
| 11 | a non-informative signal by construction (follow-up) | "MSCKF features in last update" is near zero and spiky in this config; the SLAM count is stale during frame drops (no update arrives) | E1: neg_nfeat_msckf 0/67 fresh detections; nfeat_slam drop delay 4.1 s vs 0.17 s for blackout | – | Know *when* a signal is refreshed. An event-driven quantity freezes exactly when its inputs stop |
| 12 | NEES verdict depends on alignment and GT (follow-up) | full-trajectory posyaw alignment absorbs drift; GT velocity is itself an estimate | NEES_p clean 0.8–2.2 (posyaw) vs 2.4–10 (first-window); NEES_v 14.5 → 2.3 with a 2 cm/s GT floor (`followup/results/e2_consistency.json`) | report both alignments and the sensitivity | Before saying "overconfident", state the alignment and the error budget of the reference |
| 13 | downloads | old EuRoC links gone; server throttled to about 0.4 MB/s per connection; `pkill -f` matched my own shell | slow transfers, dead jobs | parallel range downloader with MD5 check; later V2 dropped (bandwidth limit) | Budget data logistics as part of the experiment; never use `pkill -f` with a pattern your own command line contains |

## Limitations (combined study + follow-up)
- **One estimator, one dataset family.** OpenVINS stereo on EuRoC (5 test sequences), 11 degrading test events.
- **One failure class.** Injected camera faults produce dead-reckoning failures, i.e. missing information. Only 1 of 67
  events showed a wrong-information failure (error up 0.20 m/s at re-acquisition). Attitude-corrupting and
  wrong-update faults are essentially untested.
- **Absolute NEES depends on the GT.** The GT velocity is an estimate. The mechanism "degraded updates cause
  overconfidence" is inferred without update-level logs.
- **Everything after the pre-registration is post-hoc.** That includes the "fresh detection" metric, the NEES
  analysis and the inertial check.

## Next experiments (ranked by information per effort; all on data already on disk)
1. **Log OpenVINS update internals on the existing bags.** Per update: χ² statistic, accepted/rejected features,
   innovation, covariance trace before and after. Re-run about 6 replays (8-s blur, freeze, low contrast, blackout).
   This directly tests the E1/E2 mechanism: updates during degraded input pass the gate and shrink the covariance
   without removing the error. Effort: about 2 h.
2. **Inject wrong-information faults into the same bags.** Candidates: camera–IMU time-offset jumps (±20–50 ms),
   extrinsic rotation errors (1–5°), stereo desync, partial image shifts. This is the class where an independent
   inertial or tilt check *should* beat covariance. The positive control says tilt faults of 3–5° or more are needed,
   and E3 says the velocity check sees corrections, not drift. Effort: about half a day.
3. **Leave-one-sequence-out threshold calibration and σ scale calibration (offline only).** Fit the err/σ factor
   (3–6× here) on healthy data from the same platform. Measure FPR transfer and whether fusing cov_v with nfeat_slam
   (input health vs estimator health) gives a better operating point. Effort: about 1 h, but lower novelty.
