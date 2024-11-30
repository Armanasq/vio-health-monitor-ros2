#!/usr/bin/env python3
"""Stage-5 precheck: do the IMU-only tilt references run causally (sample by sample, carried
GRU state) and reproduce their published EuRoC tilt RMSE?  Uses the IMU+GT HDF5 copies
(no images) in ~/project/TG-DCM-PINN/data/EuRoC-MAV. Writes results/reference_models_check.json.

References: RIANN (pip riann 0.1.3 ONNX), TG-DCM (applicant's model, riann_dev/tg_dcm.onnx),
VQF 6D (pip vqf), Mahony complementary filter (own, eh_monitor/attitude.py)."""
import glob, json, os, sys, time
import h5py, numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ws', 'src', 'estimator_health', 'estimator_health'))
from attitude import Mahony, OnnxGru, tilt_err_deg, vqf_batch  # noqa: E402

ROOT = os.path.expanduser('~/project/TG-DCM-PINN/data/EuRoC-MAV')
PUB = os.path.expanduser('~/project/riann_dev/TG-DCM/results/full_evaluation/tables/per_sequence.csv')


def main():
    pub = {}
    with open(PUB) as f:
        hdr = f.readline().strip().split(',')
        for line in f:
            r = dict(zip(hdr, line.strip().split(',')))
            pub[r['seq_id']] = r
    out = {}
    for path in sorted(glob.glob(ROOT + '/*.hdf5')):
        sid = os.path.basename(path)[:-5]
        with h5py.File(path) as h:
            acc = np.stack([h[k][:] for k in ('acc_x', 'acc_y', 'acc_z')], 1).astype(np.float32)
            gyr = np.stack([h[k][:] for k in ('gyr_x', 'gyr_y', 'gyr_z')], 1).astype(np.float32)
            dt = h['dt'][:].astype(np.float32)
            q_gt = np.stack([h[k][:] for k in ('opt_a', 'opt_b', 'opt_c', 'opt_d')], 1)
        ok = np.isfinite(q_gt).all(1)
        fs = 1.0 / float(np.median(dt))
        res = {'fs_hz': fs, 'n': int(len(acc))}
        for name in ('riann', 'tg_dcm'):
            m = OnnxGru(name)
            t0 = time.perf_counter()
            q = np.array([m.step(acc[i], gyr[i], 1.0 / fs) for i in range(len(acc))])
            el = time.perf_counter() - t0
            qb = m.batch(acc, gyr, 1.0 / fs)
            res[name] = {'tilt_rmse_deg_streaming': float(np.sqrt(np.mean(tilt_err_deg(q[ok], q_gt[ok]) ** 2))),
                         'max_abs_diff_stream_vs_batch': float(np.abs(np.abs((q * qb).sum(1)) - 1).max()),
                         'us_per_sample': 1e6 * el / len(acc)}
        mh = Mahony(kp=0.5)
        q = np.array([mh.step(acc[i], gyr[i], 1.0 / fs) for i in range(len(acc))])
        res['mahony'] = {'tilt_rmse_deg_streaming': float(np.sqrt(np.mean(tilt_err_deg(q[ok], q_gt[ok]) ** 2)))}
        q = vqf_batch(acc, gyr, 1.0 / fs)
        res['vqf'] = {'tilt_rmse_deg': float(np.sqrt(np.mean(tilt_err_deg(q[ok], q_gt[ok]) ** 2)))}
        if sid in pub:
            res['published'] = {k: float(pub[sid][k]) for k in ('model_tilt_rmse', 'riann_tilt_rmse', 'vqf_tilt_rmse')}
        out[sid] = res
        print(sid, json.dumps(res))
    os.makedirs('results', exist_ok=True)
    json.dump(out, open('results/reference_models_check.json', 'w'), indent=1)


if __name__ == '__main__':
    main()
