# Using the nodes (live robot or bag)

All commands assume `source env.sh` (ROS 2 Humble + this workspace + the project venv) after `scripts/build.sh`.

## Nodes
| node (package `estimator_health`) | subscribes | publishes |
|---|---|---|
| `estimator_health_monitor` | `imu_topic` (sensor_msgs/Imu, default `/imu0`, sensor-data QoS), `odom_topic` (nav_msgs/Odometry, default `/ov_msckf/odomimu`), `features_topic` / `slam_features_topic` (PointCloud2, OpenVINS `points_msckf` / `points_slam`, optional) | `/estimator_health/signals` (Float64MultiArray, labels in `layout.dim[0].label`), `/estimator_health/flag` (Bool), `/diagnostics` (DiagnosticArray, level ERROR + names of the signals over threshold) |
| `image_fault_injector` | `<cam>_clean` for each entry of `cameras` (stereo pairs time-synchronised) | `<cam>` (degraded or passed through), `/fault_injector/event` (String JSON on every event change) |

### Monitor parameters
- `references` (string list): any of `mahony, vqf, riann, tg_dcm`. `tg_dcm` loads `$TG_DCM_ONNX` (default `~/project/riann_dev/tg_dcm.onnx`).
- `imu_rate_hz` (200), `imu_decimate` (1): references run on every k-th IMU sample.
- `gyro_bias` ([0,0,0] rad/s): **set this**. Learned references were trained/benchmarked on bias-free gyro data; on raw
  EuRoC IMU they are off by 7–8° (results/reference_accuracy.json). Use a pre-flight static mean (robot still for ~2 s):
  `ros2 topic echo /imu0 --csv` for 2 s and average, or `scripts/prepare_sequences.py` for datasets.
- `ref_sigma_deg` (1.5): reference noise used in the NEES-like `tiltn_*` signal.
- `thresholds` (path to JSON `{signal: threshold}`): e.g. the calibrated thresholds in `results/eval.json["thresholds"]`
  (written as a separate file by you). Empty = signals only, flag always false.
- `log` (CSV path), `emit_hz` (20).
- The estimator's odometry must carry body→world orientation with a gravity-aligned world z-axis, body-frame linear
  velocity in `twist`, and pose covariance ordered [position, orientation] (OpenVINS convention; other estimators may need
  a small adapter).

### Injector parameters
- `schedule`: JSON `{"t0_ns", "seed", "events":[{"id","type","t_start","duration",...}]}` (times relative to `t0_ns`,
  matched against image header stamps). Types: `blackout`, `blur` (`length_px`, `angle_deg`), `lowcontrast`
  (`contrast`, `noise_std`), `drop` (`p_drop`), `freeze`. `scripts/make_schedules.py DATA OUT SEED` generates them.
- `cameras` (default `['/cam0/image_raw','/cam1/image_raw']`), `log` (per-frame CSV).

## Live robot (no injection)
```bash
ros2 launch estimator_health study.launch.py inject:=false out_dir:=/tmp/eh gyro_bias:=bx,by,bz \
    thresholds:=/path/thresholds.json ov_config:=/path/to/your/estimator_config.yaml
ros2 topic echo /diagnostics          # level 2 (ERROR) = flagged; message lists the firing signals
```
Camera topics then go directly to OpenVINS (`/cam0/image_raw`, `/cam1/image_raw` or as set in your OpenVINS config).

## A bag with injection
```bash
ros2 launch estimator_health study.launch.py out_dir:=/tmp/eh schedule:=config/schedules/seed1/V2_01_easy.json gyro_bias:=...
ros2 bag play data/bags/V2_01_easy     # images are stored on /camX/image_raw_clean
```
or use `scripts/run_one.sh SEQ SCHEDULE OUT DOMAIN_ID` which also records the outputs and shuts everything down.

## Notes from the study (read before trusting the flag)
- On EuRoC the tilt-disagreement signals did not detect degradation (see REPORT.md); the useful signals were the
  estimator's own covariance/feature counts. Use the monitor as a logger/diagnostics bridge and calibrate thresholds on
  healthy data from your own platform.
- `run_subscribe_msckf` sometimes ignores SIGINT; `run_one.sh` escalates to SIGKILL after 20 s.
- CPU: 1.09 ms mean / ~1.97 ms p99 per IMU message with all four references (≈22 % of one core at 200 Hz; results/monitor_runtime.json); drop references you do not need.
- IMU subscription: best-effort, queue depth 200, measured dt between samples (the evaluated runs used depth 5 + fixed dt and lost 0.08-0.46 % of IMU messages; fixed after the evaluation).
