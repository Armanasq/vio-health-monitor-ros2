#!/usr/bin/env bash
# Build everything in this project's own colcon workspace (no sudo). OpenVINS pinned to the commit used in the study.
set -e
R="$(cd "$(dirname "$0")/.." && pwd)"
OV_COMMIT=69488123ed9362dd44b6f28e7f4680abbff1442b   # rpng/open_vins v2.7-20-g6948812 (2025-11-30)
[ -d "$R/ws/src/open_vins" ] || git clone https://github.com/rpng/open_vins.git "$R/ws/src/open_vins"
git -C "$R/ws/src/open_vins" checkout -q $OV_COMMIT
[ -x "$R/.venv/bin/python" ] || { /usr/bin/python3 -m venv --system-site-packages "$R/.venv"; "$R/.venv/bin/pip" install -r "$R/requirements.txt"; }
# /usr/local/include ships Ceres 2.3 headers that shadow the system Ceres 2.0 CMake links against -> force system headers
mkdir -p "$R/ws/compat_include" && ln -sfn /usr/include/ceres "$R/ws/compat_include/ceres"
cd "$R/ws"
source "$R/env.sh"
colcon build --packages-up-to ov_msckf estimator_health --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS=-I"$R/ws/compat_include" --parallel-workers 4
