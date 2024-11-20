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
