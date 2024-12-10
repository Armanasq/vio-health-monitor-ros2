"""Seeded, reproducible camera degradation injector (ROS 2 node `image_fault_injector`).

Subscribes to the clean camera topics (bag replay remapped to <topic>_clean), applies the degradation that
is active at the image *header stamp* according to a pre-defined schedule, and republishes on the topics
the estimator listens to. Randomness is a pure function of (seed, event id, image stamp), so a run is
reproducible regardless of playback timing. Every frame decision is logged (CSV).

Schedule (JSON): {"t0_ns": <first image stamp>, "seed": int,
                  "events": [{"id", "type", "t_start", "duration", ...params}]}, times in s after t0.
Types: blackout | blur | lowcontrast | drop | freeze.
"""
import csv
import json
import sys

import cv2
import numpy as np

TYPES = ('blackout', 'blur', 'lowcontrast', 'drop', 'freeze')


def active_event(events, t):
    for e in events:
        if e['t_start'] <= t < e['t_start'] + e['duration']:
            return e
    return None


def degrade(img, ev, rng, frozen=None):
    """Return the degraded image, or None if the frame is to be dropped."""
    k = ev['type']
    if k == 'blackout':
        return np.zeros_like(img)
    if k == 'blur':  # linear motion blur, length L px, direction fixed per event
        L = int(ev.get('length_px', 31))
        ker = np.zeros((L, L), np.float32)
        ker[L // 2, :] = 1.0 / L
        ker = cv2.warpAffine(ker, cv2.getRotationMatrix2D((L / 2 - 0.5, L / 2 - 0.5), ev.get('angle_deg', 0.0), 1.0), (L, L))
        ker /= ker.sum()
        return cv2.filter2D(img, -1, ker, borderType=cv2.BORDER_REFLECT)
    if k == 'lowcontrast':  # contrast scaled to c around the mean + sensor noise: feature starvation
        c, s = float(ev.get('contrast', 0.08)), float(ev.get('noise_std', 6.0))
        m = float(img.mean())
        out = m + c * (img.astype(np.float32) - m) + rng.normal(0.0, s, img.shape)
        return np.clip(out, 0, 255).astype(np.uint8)
    if k == 'drop':
        return None if rng.random() < float(ev.get('p_drop', 1.0)) else img
    if k == 'freeze':  # camera driver stall: last pre-event frame re-sent with fresh stamps
        return frozen if frozen is not None else img
    raise ValueError(k)


def frame_rng(seed, ev_id, stamp_ns):
    return np.random.default_rng([seed, ev_id, stamp_ns & 0xFFFFFFFF, stamp_ns >> 32])


def main(args=None):
    import rclpy
    from message_filters import ApproximateTimeSynchronizer, Subscriber
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    rclpy.init(args=args)
    node = Node('image_fault_injector')
    p = lambda n, d: node.declare_parameter(n, d).value  # noqa: E731
    sched_path, log_path = p('schedule', ''), p('log', 'injector_log.csv')
    cams = p('cameras', ['/cam0/image_raw', '/cam1/image_raw'])
    sched = json.load(open(sched_path)) if sched_path else {'t0_ns': 0, 'seed': 0, 'events': []}
    events, seed, t0 = sched['events'], int(sched['seed']), int(sched['t0_ns'])
    pubs = [node.create_publisher(Image, c, 10) for c in cams]
    pub_ev = node.create_publisher(String, '/fault_injector/event', 10)
    log = csv.writer(open(log_path, 'w', newline=''))
    log.writerow(['stamp_ns', 't_rel', 'event_id', 'type', 'action'])
    st = {'last': [None] * len(cams), 'frozen': None, 'ev': None}

    def to_np(m):
        return np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]

    def cb(*msgs):
        stamp = msgs[0].header.stamp.sec * 10**9 + msgs[0].header.stamp.nanosec
        t = (stamp - t0) * 1e-9
        ev = active_event(events, t)
        eid = ev['id'] if ev else -1
        if eid != st['ev']:
            pub_ev.publish(String(data=json.dumps({'t_rel': t, 'event': ev})))
            st['frozen'] = st['last'][:] if ev and ev['type'] == 'freeze' else None
            st['ev'] = eid
        if ev is None:
            st['last'] = [to_np(m).copy() for m in msgs]
            for pub, m in zip(pubs, msgs):
                pub.publish(m)
            log.writerow([stamp, f'{t:.4f}', -1, '', 'pass'])
            return
        rng = frame_rng(seed, eid, stamp)
        outs = [degrade(to_np(m), ev, rng, st['frozen'][i] if st['frozen'] else None) for i, m in enumerate(msgs)]
        if any(o is None for o in outs):  # stereo pair dropped together
            log.writerow([stamp, f'{t:.4f}', eid, ev['type'], 'drop'])
            return
        for pub, m, o in zip(pubs, msgs, outs):
            out = Image(header=m.header, height=o.shape[0], width=o.shape[1], encoding='mono8',
                        is_bigendian=0, step=o.shape[1], data=np.ascontiguousarray(o).tobytes())
            pub.publish(out)
        log.writerow([stamp, f'{t:.4f}', eid, ev['type'], 'degraded'])

    subs = [Subscriber(node, Image, c + '_clean') for c in cams]
    if len(subs) == 1:
        subs[0].registerCallback(cb)
    else:
        sync = ApproximateTimeSynchronizer(subs, 50, 0.002)
        sync.registerCallback(cb)
    node.get_logger().info(f'injector: {len(events)} events, seed {seed}, cams {cams}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        sys.stdout.flush()


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        img = (np.random.default_rng(0).random((480, 752)) * 255).astype(np.uint8)
        r = frame_rng(1, 2, 123456789012)
        assert degrade(img, {'type': 'blackout'}, r).max() == 0
        b = degrade(img, {'type': 'blur', 'length_px': 31, 'angle_deg': 30}, r)
        assert b.shape == img.shape and b.std() < 0.5 * img.std()
        lc = degrade(img, {'type': 'lowcontrast'}, r)
        assert lc.std() < 0.3 * img.std()
        assert degrade(img, {'type': 'drop', 'p_drop': 1.0}, r) is None
        a = degrade(img, {'type': 'lowcontrast'}, frame_rng(1, 2, 5))
        assert np.array_equal(a, degrade(img, {'type': 'lowcontrast'}, frame_rng(1, 2, 5)))  # reproducible
        assert active_event([{'t_start': 1, 'duration': 2}], 2.5) and not active_event([{'t_start': 1, 'duration': 2}], 3.0)
        print('injector self-check OK')
    else:
        main()
