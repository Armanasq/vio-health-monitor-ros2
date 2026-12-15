#!/usr/bin/env python3
"""Block until the replay graph is up (injector, OpenVINS, monitor and recorder subscribed), max 60 s.
Without this, under parallel load the first seconds of the bag were lost and OpenVINS initialised mid-motion."""
import sys
import time

import rclpy

rclpy.init()
n = rclpy.create_node('wait_graph')
need = {'/cam0/image_raw_clean': 1, '/cam1/image_raw_clean': 1, '/cam0/image_raw': 1, '/cam1/image_raw': 1,
        '/imu0': 2, '/imu0_clean': 1, '/ov_msckf/odomimu': 2}
t0 = time.time()
while time.time() - t0 < 60:
    rclpy.spin_once(n, timeout_sec=0.2)
    if all(n.count_subscribers(k) >= v for k, v in need.items()):
        print(f'graph ready after {time.time() - t0:.1f} s')
        sys.exit(0)
print('graph NOT ready:', {k: n.count_subscribers(k) for k in need})
sys.exit(1)
