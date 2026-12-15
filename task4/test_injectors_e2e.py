#!/usr/bin/env python3
"""End-to-end check of the three new injectors inside ROS 2 (own domain, ~20 s): synthetic /imu0_clean and stereo images with known
content go in, the nodes' /imu0 and /cam*/image_raw outputs are compared with what the schedule says must happen."""
import json
import os
import subprocess
import sys
import tempfile
import time

import numpy as np

os.environ['ROS_DOMAIN_ID'] = '71'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import Image, Imu  # noqa: E402

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
t0 = 1_400_000_000 * 10**9
sched = {'t0_ns': t0, 'seed': 1, 'events': [
    {'id': 0, 'type': 'imu_bias', 't_start': 2.0, 'duration': 2.0, 'gyro_step': [0.05, 0, 0], 'accel_step': [0, 0.5, 0]},
    {'id': 1, 'type': 'time_offset', 't_start': 5.0, 'duration': 2.0, 'dt_ms': -30},
    {'id': 2, 'type': 'extrinsic', 't_start': 8.0, 'duration': 4.0, 'angle_deg': 4, 'axis_imu': [0.2, 0.5, 0.8], 'ramp_s': 1.0}]}
d = tempfile.mkdtemp()
json.dump(sched, open(f'{d}/s.json', 'w'))
cal = f'{R}/ws/src/open_vins/config/euroc_mav/kalibr_imucam_chain.yaml'
env = dict(os.environ)
pi = subprocess.Popen(['bash', '-c', f'source {R}/env.sh; ros2 run estimator_health imu_fault_injector --ros-args -p schedule:={d}/s.json -p log:={d}/imu.csv'], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)
pc = subprocess.Popen(['bash', '-c', f'source {R}/env.sh; ros2 run estimator_health image_fault_injector --ros-args -p schedule:={d}/s.json -p log:={d}/img.csv -p calib_yaml:={cal}'], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)
rclpy.init()
n = rclpy.create_node('e2e')
q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=2000)
pub_i = n.create_publisher(Imu, '/imu0_clean', q)
pub_c = [n.create_publisher(Image, f'/cam{i}/image_raw_clean', 10) for i in (0, 1)]
imu_out, img_out = [], []
n.create_subscription(Imu, '/imu0', lambda m: imu_out.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, m.angular_velocity.x, m.linear_acceleration.y)), q)
n.create_subscription(Image, '/cam0/image_raw', lambda m: img_out.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, np.frombuffer(m.data, np.uint8).reshape(480, 752).copy())), 100)
time.sleep(4)  # nodes up
yy, xx = np.mgrid[0:480, 0:752]
tex = (127 + 60 * np.sin(xx / 17.0) * np.cos(yy / 23.0) + 50 * np.sin((xx + yy) / 41.0)).astype(np.uint8)
t = time.time()
for k in range(14 * 20):  # 14 s at 20 Hz camera / 200 Hz IMU, played at 1x
    for j in range(10):
        ts = t0 + (k * 10 + j) * 5_000_000
        m = Imu()
        m.header.stamp.sec, m.header.stamp.nanosec = ts // 10**9, ts % 10**9
        m.linear_acceleration.y, m.angular_velocity.x = 1.0, 0.1
        pub_i.publish(m)
    ts = t0 + k * 50_000_000
    for p in pub_c:
        im = Image(height=480, width=752, encoding='mono8', step=752, data=tex.tobytes())
        im.header.stamp.sec, im.header.stamp.nanosec = ts // 10**9, ts % 10**9
        p.publish(im)
    while time.time() - t < (k + 1) * 0.05:
        rclpy.spin_once(n, timeout_sec=0.002)
for _ in range(100):
    rclpy.spin_once(n, timeout_sec=0.02)
for p in (pi, pc):
    os.killpg(p.pid, 2)
time.sleep(1)
# --- checks
a = np.array([(s, w, ay) for s, w, ay in imu_out])
rel = (a[:, 0] - t0) * 1e-9
inb = (rel >= 2.0) & (rel < 4.0)
print('IMU out rows', len(a), '(sent 2800)')
assert abs(a[inb, 1].mean() - 0.15) < 1e-9 and abs(a[inb, 2].mean() - 1.5) < 1e-9, (a[inb, 1].mean(), a[inb, 2].mean())
assert abs(a[~inb, 1].mean() - 0.1) < 1e-9 and abs(a[~inb, 2].mean() - 1.0) < 1e-9
print('imu_bias OK: inside window gyro_x 0.15 (=0.1+0.05), accel_y 1.5 (=1.0+0.5); outside unchanged')
im = img_out
st = np.array([s for s, _ in im])
rel = (st - t0) * 1e-9
src = t0 + np.round(rel * 20).astype(int) * 50_000_000  # nearest sent stamp (shift is multiple of 10 ms only for -30)
shift = (st - (t0 + np.arange(len(st)) * 0)).astype(float)
exp_ms = {}
for s_, _ in im:
    pass
# time offset: frames whose output stamp is 30 ms before a 50 ms grid point
off = ((st - t0) % 50_000_000)
n_shift = int((off != 0).sum())
print('image frames out', len(im), 'with shifted stamp', n_shift, '(expected about 40 frames = 2 s x 20 Hz)')
assert 36 <= n_shift <= 41
# extrinsic: image identical outside, warped inside the hold phase (t in [9, 11]); compare against tex
def diff(i):
    return np.abs(im[i][1].astype(int) - tex.astype(int)).mean()
idx_out = [i for i, r in enumerate(rel) if r < 7.5 or r > 12.5 and r < 13]
idx_hold = [i for i, r in enumerate(rel) if 9.2 < r < 10.8]
print('mean |img - tex|: outside event %.3f, extrinsic hold %.3f' % (np.mean([diff(i) for i in idx_out]), np.mean([diff(i) for i in idx_hold])))
assert np.mean([diff(i) for i in idx_out]) < 0.01 and np.mean([diff(i) for i in idx_hold]) > 3.0
print('time_offset and extrinsic OK')
rclpy.shutdown()
