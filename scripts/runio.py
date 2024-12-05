"""Read one run's outputs: recorded rosbag2 (rosbags, pure python) + monitor/injector CSV logs."""
import csv
import json
import os

import numpy as np


def read_rec(run_dir):
    """Returns dict: odom (t, p[3], q wxyz[4], v_body[3], pose_cov[36], twist_cov[36]) and poseimu (t, p, q)."""
    from rosbags.highlevel import AnyReader
    from pathlib import Path
    odom, pose = [], []
    with AnyReader([Path(run_dir) / 'rec']) as r:
        conns = [c for c in r.connections if c.topic in ('/ov_msckf/odomimu', '/ov_msckf/poseimu')]
        for c, _, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            P = m.pose.pose
            row = [t, P.position.x, P.position.y, P.position.z,
                   P.orientation.w, P.orientation.x, P.orientation.y, P.orientation.z]
            if c.topic == '/ov_msckf/odomimu':
                v = m.twist.twist.linear
                odom.append(row + [v.x, v.y, v.z] + list(m.pose.covariance) + list(m.twist.covariance))
            else:
                pose.append(row + list(m.pose.covariance))
    odom = np.array(odom) if odom else np.zeros((0, 83))
    pose = np.array(pose) if pose else np.zeros((0, 44))
    return {'odom': odom[np.argsort(odom[:, 0])] if len(odom) else odom,
            'pose': pose[np.argsort(pose[:, 0])] if len(pose) else pose}


def read_csv(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return {}
    out = {}
    for k in rows[0]:
        try:
            out[k] = np.array([float(r[k]) for r in rows])
        except ValueError:
            out[k] = np.array([r[k] for r in rows])
    return out


def load_gt(R, seq):
    g = np.loadtxt(os.path.join(R, 'data', 'gt', f'{seq}.tum'))
    return g  # t x y z qx qy qz qw


def load_schedule(run_dir):
    return json.load(open(os.path.join(run_dir, 'schedule.json')))
