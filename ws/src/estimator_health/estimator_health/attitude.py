"""IMU-only attitude references (roll/pitch) usable causally at IMU rate.

Convention everywhere: quaternion [w, x, y, z], body(IMU)->world, world z up, acc = specific force
in m/s^2 (reads +9.81 on z when level and at rest), gyro in rad/s.
"""
import os

import numpy as np

G_UP = np.array([0.0, 0.0, 1.0])


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def up_in_body(q):
    """World 'up' expressed in the body frame, R(q)^T e_z (third row of R). Vectorised over q[..., 4]."""
    q = np.asarray(q, dtype=np.float64)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    v = np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def tilt_err_deg(qa, qb):
    """Yaw-invariant tilt difference: angle between the two body-frame up vectors."""
    c = np.clip((up_in_body(qa) * up_in_body(qb)).sum(-1), -1.0, 1.0)
    return np.degrees(np.arccos(c))


def roll_pitch(q):
    """Roll, pitch (rad) from the body-frame up vector (ZYX convention)."""
    u = up_in_body(q)
    return np.arctan2(u[..., 1], u[..., 2]), np.arcsin(-np.clip(u[..., 0], -1, 1))


class Mahony:
    """Mahony complementary filter on SO(3) (Ki = 0). Initialised from the first accelerometer sample."""

    def __init__(self, kp=0.5):
        self.kp, self.q = kp, None

    def step(self, acc, gyr, dt):
        a = np.asarray(acc, float)
        an = np.linalg.norm(a)
        if self.q is None:  # level-from-gravity init, yaw 0
            u = a / an
            ax = np.cross(u, G_UP)
            s = np.linalg.norm(ax)
            ang = np.arctan2(s, u @ G_UP)
            # rotation taking body up-measurement u to world up: q body->world
            self.q = np.r_[np.cos(ang / 2), (ax / s if s > 1e-9 else np.zeros(3)) * np.sin(ang / 2)]
            return self.q.copy()
        w = np.asarray(gyr, float).copy()
        if an > 1e-6:
            w += self.kp * np.cross(a / an, up_in_body(self.q))
        self.q = self.q + 0.5 * dt * qmul(self.q, np.r_[0.0, w])
        self.q /= np.linalg.norm(self.q)
        return self.q.copy()


class Vqf:
    """VQF 6D (Laidig & Seel 2023), online, default parameters."""

    def __init__(self, dt):
        from vqf import VQF
        self.f = VQF(dt)

    def step(self, acc, gyr, dt=None):
        self.f.update(np.ascontiguousarray(gyr, dtype=np.float64), np.ascontiguousarray(acc, dtype=np.float64))
        return np.asarray(self.f.getQuat6D())


def vqf_batch(acc, gyr, dt):
    from vqf import VQF
    return np.asarray(VQF(dt).updateBatch(np.ascontiguousarray(gyr, np.float64),
                                          np.ascontiguousarray(acc, np.float64))['quat6D'])


def _onnx_path(name):
    if name == 'riann':
        import riann
        return os.path.join(os.path.dirname(riann.__file__), 'riann.onnx')
    if name == 'tg_dcm':
        return os.environ.get('TG_DCM_ONNX', os.path.expanduser('~/project/riann_dev/tg_dcm.onnx'))
    raise ValueError(name)


class OnnxGru:
    """Stateful single-step inference of a GRU attitude model exported to ONNX (RIANN or TG-DCM).
    Both take [acc(3), gyr(3), dt] in physical units and return wxyz body->world."""

    def __init__(self, name):
        import onnxruntime as rt
        so = rt.SessionOptions()
        so.intra_op_num_threads = 1
        so.inter_op_num_threads = 1
        self.s = rt.InferenceSession(_onnx_path(name), so, providers=['CPUExecutionProvider'])
        ins = self.s.get_inputs()
        self.in_name, self.h_name = ins[0].name, ins[1].name
        self.h = np.zeros([d if isinstance(d, int) else 1 for d in ins[1].shape], np.float32)
        self.x = np.zeros((1, 1, 7), np.float32)

    def step(self, acc, gyr, dt):
        self.x[0, 0, :3], self.x[0, 0, 3:6], self.x[0, 0, 6] = acc, gyr, dt
        q, self.h = self.s.run(None, {self.in_name: self.x, self.h_name: self.h})
        q = q[0, 0].astype(np.float64)
        return q / np.linalg.norm(q)

    def batch(self, acc, gyr, dt):
        x = np.concatenate([acc, gyr, np.full((len(acc), 1), dt)], 1).astype(np.float32)[None]
        h = np.zeros_like(self.h)
        q = self.s.run(None, {self.in_name: x, self.h_name: h})[0][0].astype(np.float64)
        return q / np.linalg.norm(q, axis=1, keepdims=True)


def make_reference(name, dt):
    if name == 'mahony':
        return Mahony()
    if name == 'vqf':
        return Vqf(dt)
    return OnnxGru(name)


if __name__ == '__main__':  # self-check
    m = Mahony()
    tilt = np.radians(20)
    acc = 9.81 * np.array([0.0, np.sin(tilt), np.cos(tilt)])  # rolled +20 deg: up has +y body component
    for _ in range(2000):
        q = m.step(acc, np.zeros(3), 0.005)
    r, p = roll_pitch(q)
    assert abs(np.degrees(r) - 20) < 0.1 and abs(np.degrees(p)) < 0.1, (np.degrees(r), np.degrees(p))
    assert tilt_err_deg(q, np.array([1.0, 0, 0, 0])) - 20 < 0.1
    print('attitude self-check OK')
