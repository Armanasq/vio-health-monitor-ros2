#!/usr/bin/env python3
"""Convert a EuRoC ASL sequence (mav0/) to a rosbag2 (sqlite3) with
/cam0/image_raw_clean, /cam1/image_raw_clean (sensor_msgs/Image mono8), /imu0 (sensor_msgs/Imu) and
/groundtruth/odom (nav_msgs/Odometry from state_groundtruth_estimate0, IMU body frame, for visualisation only).
Image topics get the _clean suffix: the fault injector republishes them on /camX/image_raw.
Usage: asl_to_rosbag2.py <seq_dir containing mav0> <out_bag_dir>"""
import csv
import os
import sys

import cv2
import rosbag2_py
from geometry_msgs.msg import Quaternion, Vector3
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image, Imu


def stamp(ns):
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def rows(path):
    with open(path) as f:
        return [r for r in csv.reader(f) if r and not r[0].startswith('#')]


def main(seq, out):
    m = os.path.join(seq, 'mav0')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=out, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for i, (name, typ) in enumerate([('/cam0/image_raw_clean', 'sensor_msgs/msg/Image'),
                                     ('/cam1/image_raw_clean', 'sensor_msgs/msg/Image'),
                                     ('/imu0', 'sensor_msgs/msg/Imu'),
                                     ('/groundtruth/odom', 'nav_msgs/msg/Odometry')]):
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr'))
    msgs = []
    for r in rows(f'{m}/imu0/data.csv'):
        ns = int(r[0]); v = list(map(float, r[1:7]))
        msg = Imu()
        msg.header.stamp, msg.header.frame_id = stamp(ns), 'imu0'
        msg.angular_velocity = Vector3(x=v[0], y=v[1], z=v[2])
        msg.linear_acceleration = Vector3(x=v[3], y=v[4], z=v[5])
        msg.orientation_covariance[0] = -1.0  # no orientation
        msgs.append((ns, '/imu0', msg))
    for r in rows(f'{m}/state_groundtruth_estimate0/data.csv'):
        ns = int(r[0]); v = list(map(float, r[1:11]))
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp(ns), 'world', 'imu0_gt'
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = v[0:3]
        msg.pose.pose.orientation = Quaternion(w=v[3], x=v[4], y=v[5], z=v[6])
        msg.twist.twist.linear = Vector3(x=v[7], y=v[8], z=v[9])  # world frame (EuRoC v_RS_R)
        msgs.append((ns, '/groundtruth/odom', msg))
    for cam in ('cam0', 'cam1'):
        for r in rows(f'{m}/{cam}/data.csv'):
            msgs.append((int(r[0]), f'/{cam}/image_raw_clean', (cam, r[1].strip())))
    msgs.sort(key=lambda x: (x[0], x[1]))
    for ns, topic, msg in msgs:
        if topic.endswith('_clean'):
            cam, fn = msg
            im = cv2.imread(f'{m}/{cam}/data/{fn}', cv2.IMREAD_GRAYSCALE)
            msg = Image(height=im.shape[0], width=im.shape[1], encoding='mono8', is_bigendian=0,
                        step=im.shape[1], data=im.tobytes())
            msg.header.stamp, msg.header.frame_id = stamp(ns), cam
        w.write(topic, serialize_message(msg), ns)
    del w
    print(f'wrote {out}: {len(msgs)} messages')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
