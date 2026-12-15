#!/usr/bin/env python3
"""Run QC (PREREG_TASK4.md section 6): injector row counts vs data files, OpenVINS output span, receive lag of /ov_msckf/poseimu.
usage: qc.py RUN_DIR SEQ  -> RUN_DIR/qc.json.  lag_k = delay_k - p5(delay), delay_k = receive_wall - (stamp_k - stamp_0)/rate."""
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from t4lib import R, T4  # noqa: E402


def count_from(seq, sensor, first_stamp):
    with open(f'{R}/data/euroc/{seq}/mav0/{sensor}/data.csv') as f:
        ts = np.array([int(l.split(',')[0]) for l in f if l and not l.startswith('#')])
    return int((ts >= first_stamp).sum())


def imu_delivery(run, seq):
    """Fraction of the IMU samples (data file, between the first and last /ov_msckf/odomimu stamp) that reached OpenVINS.
    odomimu is published once per IMU callback, so its message count = IMU samples OpenVINS received (best-effort, depth 5)."""
    import sqlite3
    import struct
    c = sqlite3.connect(f'{run}/rec/rec_0.db3')
    tid = c.execute("select id from topics where name='/ov_msckf/odomimu'").fetchone()[0]
    n = c.execute('select count(*) from messages where topic_id=?', (tid,)).fetchone()[0]
    stamps = []
    for order in ('asc', 'desc'):
        blob = c.execute(f'select data from messages where topic_id=? order by timestamp {order} limit 1', (tid,)).fetchone()[0]
        sec, nsec = struct.unpack_from('<iI', blob, 4)  # CDR LE: header.stamp is the first field after the 4-byte encapsulation header
        stamps.append(sec * 10**9 + nsec)
    with open(f'{R}/data/euroc/{seq}/mav0/imu0/data.csv') as f:
        ts = np.array([int(l.split(',')[0]) for l in f if l and not l.startswith('#')])
    exp = int(((ts >= stamps[0]) & (ts <= stamps[1])).sum())
    return n, exp


def poseimu_times(run):
    from rosbags.highlevel import AnyReader
    st, rx = [], []
    with AnyReader([Path(run) / 'rec']) as r:
        conns = [c for c in r.connections if c.topic == '/ov_msckf/poseimu']
        for c, ts, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            st.append(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)
            rx.append(ts * 1e-9)
    return np.array(st), np.array(rx)


def main(run, seq):
    rj = json.load(open(f'{run}/run.json'))
    rate = rj['rate']
    q = {'run': run, 'seq': seq, 'rate': rate, 'load_start': rj['load_start'], 'load_end': rj['load_end'],
         'play_wall_s': rj['play_wall_s'], 'config': rj['ov_config']}
    for key, f, sensor in (('img', 'injector_log.csv', 'cam0'), ('imu', 'imu_injector_log.csv', 'imu0')):
        rows = open(f'{run}/{f}').read().strip().splitlines()[1:]
        q[f'n_{key}'] = len(rows)
        q[f'exp_{key}'] = count_from(seq, sensor, int(rows[0].split(',')[0])) if rows else 0
    q['n_odom'], q['exp_odom'] = imu_delivery(run, seq)
    q['imu_seen'] = q['n_odom'] / max(q['exp_odom'], 1)
    st, rx = poseimu_times(run)
    # poseimu carries the image stamp plus OpenVINS' own online estimate of the camera-IMU offset, so during (and shortly after) an injected
    # time_offset event the stamp is not the data time: those messages are left out of the lag statistics (rule changed after two, then three,
    # runs were discarded because of this artifact; see REPORT_TASK4.md)
    sch = json.load(open(f'{run}/schedule.json'))
    t0s = sch['t0_ns'] * 1e-9 if sch.get('t0_ns') else 0.0
    keep = np.ones(len(st), bool)
    for e in sch['events']:
        if e['type'] == 'time_offset':
            keep &= ~((st - t0s >= e['t_start'] - 0.2) & (st - t0s < e['t_start'] + e['duration'] + 5.0))
    st_c, rx_c = st[keep], rx[keep]
    q['n_pose'] = int(len(st))
    q['pose_span_s'] = float(st[-1] - st[0]) if len(st) > 1 else 0.0
    if len(st) > 20:
        delay = rx_c - (st_c - st_c[0]) / rate
        lag = delay - np.percentile(delay, 5)
        q['lag_p50'], q['lag_p95'], q['lag_max'] = (float(np.percentile(lag, 50)), float(np.percentile(lag, 95)),
                                                   float(lag.max()))
        q['pose_per_img_after_init'] = float(len(st) / max(1, q['n_img'] - (st[0] - rows_first_stamp(run)) * 20))
    ok_img = q['n_img'] >= 0.99 * q['exp_img'] > 0
    ok_imu = q['n_imu'] >= 0.995 * q['exp_imu'] > 0
    sched = json.load(open(f'{run}/schedule.json'))
    first_ev = min([e['t_start'] for e in sched['events']], default=1e9)
    q['ok_counts'] = bool(ok_img and ok_imu)
    q['ok_output'] = bool(q['n_pose'] > 100)
    lr = f'{T4}/results/lag_rule.json'
    q['lag_threshold'] = json.load(open(lr))['threshold'] if os.path.exists(lr) else None
    q['ok_lag'] = bool(q['lag_threshold'] is None or q.get('lag_p95', 1e9) <= q['lag_threshold'])
    q['ok_imu_seen'] = bool(q['imu_seen'] >= 0.995)   # OpenVINS received >= 99.5 % of the IMU samples (earlier study: 99.89 % in the pass-through-free harness)
    q['valid'] = bool(q['ok_counts'] and q['ok_output'] and q['ok_lag'] and q['ok_imu_seen'])
    json.dump(q, open(f'{run}/qc.json', 'w'), indent=1)
    return q


def rows_first_stamp(run):
    return int(open(f'{run}/injector_log.csv').read().splitlines()[1].split(',')[0]) * 1e-9


if __name__ == '__main__':
    q = main(sys.argv[1], sys.argv[2])
    print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in q.items() if k not in ('run',)})
