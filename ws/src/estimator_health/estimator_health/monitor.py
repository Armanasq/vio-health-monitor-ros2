"""estimator_health_monitor: online health signals for a VIO estimator (ROS 2 node + pure-python core).

Inputs : sensor_msgs/Imu (raw IMU), nav_msgs/Odometry of the estimator (OpenVINS /ov_msckf/odomimu: body->world
         orientation, body-frame velocity, 6x6 pose covariance [p, theta], twist covariance), optional
         sensor_msgs/PointCloud2 of the features used in the last update (OpenVINS /ov_msckf/points_msckf).
Signals (computed at every odometry message, emitted at `emit_hz`):
  tilt_<ref>   angle between the estimator's and the IMU-only reference's gravity direction in the body frame [deg]
  tiltn_<ref>  tilt_<ref>^2 / (sigma_tilt_est^2 + sigma_ref^2)   (NEES-like consistency with a fixed reference sigma)
  cov_p        trace of the position covariance [m^2];  cov_th: roll/pitch std of the estimator [deg]
  cov_v        trace of the velocity covariance [m^2/s^2]
  spec_*       spectral-health indicators of recent velocity estimates (see spectral.py)
  nfeat_msckf  number of MSCKF features in the last estimator update; nfeat_slam: SLAM features in the state
The core (MonitorCore) has no ROS dependency, so the same code runs online and in offline ablations.
"""
import collections
import csv
import json
import math
import os
import sys
import time

import numpy as np

try:
    from . import attitude, spectral
except ImportError:  # run as a script / offline
    import attitude
    import spectral


def quat_to_R(q):  # wxyz body->world
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class MonitorCore:
    def __init__(self, refs=('mahony', 'vqf', 'riann', 'tg_dcm'), imu_dt=0.005, ref_sigma_deg=1.5,
                 spectral_cfg=None, imu_decimate=1, gyro_bias=(0.0, 0.0, 0.0)):
        self.gyro_bias = np.asarray(gyro_bias, float)  # pre-flight static calibration (see PREREGISTRATION.md)
        self.refs = {r: attitude.make_reference(r, imu_dt * imu_decimate) for r in refs}
        self.imu_dt, self.dec, self.n_imu, self.t_last = imu_dt, imu_decimate, 0, None
        self.ref_q = {r: collections.deque(maxlen=400) for r in refs}  # (t, q)
        self.ref_sigma2 = math.radians(ref_sigma_deg) ** 2
        self.spec = spectral.SpectralHealth(**(spectral_cfg or {}))
        self.nfeat = {'msckf': float('nan'), 'slam': float('nan')}
        self.cpu_imu, self.cpu_odom = [], []

    def on_imu(self, t, acc, gyr):
        c0 = time.process_time()
        self.n_imu += 1
        if (self.n_imu - 1) % self.dec == 0:  # IMU-rate ablation: references see every dec-th sample
            # measured dt (fix after the evaluation: a fixed dt mis-integrated the 0.1-0.5 % IMU messages lost online)
            dt = t - self.t_last if self.t_last is not None else self.imu_dt * self.dec
            if not 0.0 < dt < 0.1:
                dt = self.imu_dt * self.dec
            self.t_last = t
            for r, f in self.refs.items():
                self.ref_q[r].append((t, f.step(acc, gyr - self.gyro_bias, dt)))
        self.cpu_imu.append(time.process_time() - c0)

    def on_features(self, n, kind='msckf'):
        self.nfeat[kind] = float(n)

    def _ref_at(self, r, t):
        buf = self.ref_q[r]
        if not buf:
            return None
        for tt, q in reversed(buf):  # latest reference sample not after t (causal)
            if tt <= t + 1e-6:
                return q
        return None

    def on_odom(self, t, q_est, v_body, pose_cov, twist_cov):
        """q_est wxyz body->world; pose_cov 6x6 [p(3), theta(3) local]; returns dict of signals."""
        c0 = time.process_time()
        out = {'t': t}
        R = quat_to_R(q_est)
        Sth = R @ np.asarray(pose_cov)[3:6, 3:6] @ R.T  # orientation error cov rotated to the world frame
        var_tilt = max(Sth[0, 0] + Sth[1, 1], 1e-12)
        out['cov_p'] = float(np.trace(np.asarray(pose_cov)[:3, :3]))
        out['cov_th'] = math.degrees(math.sqrt(var_tilt))
        out['cov_v'] = float(np.trace(np.asarray(twist_cov)[:3, :3]))
        for r in self.refs:
            qr = self._ref_at(r, t)
            if qr is None:
                out[f'tilt_{r}'] = out[f'tiltn_{r}'] = float('nan')
                continue
            d = float(attitude.tilt_err_deg(q_est, qr))
            out[f'tilt_{r}'] = d
            out[f'tiltn_{r}'] = math.radians(d) ** 2 / (var_tilt + self.ref_sigma2)
        out.update(self.spec.update(t, np.asarray(v_body, float)))
        out['nfeat_msckf'], out['nfeat_slam'] = self.nfeat['msckf'], self.nfeat['slam']
        out['v_norm'] = float(np.linalg.norm(v_body))
        self.cpu_odom.append(time.process_time() - c0)
        return out


def main(args=None):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, PointCloud2
    from std_msgs.msg import Bool, Float64MultiArray, MultiArrayDimension

    rclpy.init(args=args)
    node = Node('estimator_health_monitor')
    p = lambda n, d: node.declare_parameter(n, d).value  # noqa: E731
    refs = p('references', ['mahony', 'vqf', 'riann', 'tg_dcm'])
    log_path = p('log', 'monitor_log.csv')
    emit_hz = float(p('emit_hz', 20.0))
    thr_path = p('thresholds', '')  # JSON {signal: threshold} from calibration; empty = no flag
    thresholds = json.load(open(thr_path)) if thr_path else {}
    core = MonitorCore(refs=refs, imu_dt=1.0 / float(p('imu_rate_hz', 200.0)),
                       ref_sigma_deg=float(p('ref_sigma_deg', 1.5)), imu_decimate=int(p('imu_decimate', 1)),
                       gyro_bias=[float(x) for x in p('gyro_bias', [0.0, 0.0, 0.0])])
    pub_sig = node.create_publisher(Float64MultiArray, '/estimator_health/signals', 10)
    pub_flag = node.create_publisher(Bool, '/estimator_health/flag', 10)
    pub_diag = node.create_publisher(DiagnosticArray, '/diagnostics', 10)
    fh = open(log_path, 'w', newline='')
    st = {'writer': None, 'last_emit': -1e9}

    def stamp(m):
        return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec

    def on_imu(m):
        a, w = m.linear_acceleration, m.angular_velocity
        core.on_imu(stamp(m), np.array([a.x, a.y, a.z]), np.array([w.x, w.y, w.z]))

    def on_pts(m):
        core.on_features(m.width * m.height, 'msckf')

    def on_slam(m):
        core.on_features(m.width * m.height, 'slam')

    def on_odom(m):
        o, v = m.pose.pose.orientation, m.twist.twist.linear
        s = core.on_odom(stamp(m), np.array([o.w, o.x, o.y, o.z]), np.array([v.x, v.y, v.z]),
                         np.array(m.pose.covariance).reshape(6, 6), np.array(m.twist.covariance).reshape(6, 6))
        if s['t'] - st['last_emit'] < 1.0 / emit_hz - 1e-4:
            return
        st['last_emit'] = s['t']
        s['wall'] = time.time()
        if st['writer'] is None:
            st['writer'] = csv.DictWriter(fh, fieldnames=list(s.keys()))
            st['writer'].writeheader()
        st['writer'].writerow(s)
        keys = [k for k in s if k not in ('t', 'wall')]
        msg = Float64MultiArray(data=[float(s[k]) for k in keys])
        msg.layout.dim = [MultiArrayDimension(label=','.join(keys), size=len(keys), stride=len(keys))]
        pub_sig.publish(msg)
        fired = [k for k, th in thresholds.items() if np.isfinite(s.get(k, np.nan)) and s[k] > th]
        pub_flag.publish(Bool(data=bool(fired)))
        d = DiagnosticStatus(name='estimator_health', hardware_id='vio',
                             level=DiagnosticStatus.ERROR if fired else DiagnosticStatus.OK,
                             message=('degraded: ' + ','.join(fired)) if fired else 'ok',
                             values=[KeyValue(key=k, value=f'{s[k]:.4g}') for k in keys])
        da = DiagnosticArray(status=[d])
        da.header.stamp = m.header.stamp
        pub_diag.publish(da)

    imu_qos = qos_profile_sensor_data
    imu_qos.depth = 200  # depth 5 lost 0.1-0.5 % of IMU messages under load in the study (fixed afterwards)
    node.create_subscription(Imu, p('imu_topic', '/imu0'), on_imu, imu_qos)
    node.create_subscription(Odometry, p('odom_topic', '/ov_msckf/odomimu'), on_odom, 50)
    node.create_subscription(PointCloud2, p('features_topic', '/ov_msckf/points_msckf'), on_pts, 10)
    node.create_subscription(PointCloud2, p('slam_features_topic', '/ov_msckf/points_slam'), on_slam, 10)
    node.get_logger().info(f'monitor: refs={refs} log={log_path} thresholds={thresholds}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        fh.flush()
        cpu = {'imu_cb_us_mean': 1e6 * float(np.mean(core.cpu_imu or [0])),
               'imu_cb_us_p99': 1e6 * float(np.percentile(core.cpu_imu or [0], 99)),
               'odom_cb_us_mean': 1e6 * float(np.mean(core.cpu_odom or [0])),
               'odom_cb_us_p99': 1e6 * float(np.percentile(core.cpu_odom or [0], 99)),
               'n_imu': len(core.cpu_imu), 'n_odom': len(core.cpu_odom),
               'process_cpu_s': time.process_time()}
        json.dump(cpu, open(os.path.splitext(log_path)[0] + '_cpu.json', 'w'), indent=1)


if __name__ == '__main__':
    main()
