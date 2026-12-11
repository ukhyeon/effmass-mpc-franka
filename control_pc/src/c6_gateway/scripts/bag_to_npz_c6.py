#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: link-test bags -> npz.
# In/out: bag folder -> npz.
# Why: tools of the two-PC link tests.
"""C-6 T1 bags -> npz (2026-11-19). Run inside the container (rosbag2_py).
  python3 bag_to_npz_c6.py <result dir>
  <x>_bag    (bridge side, localhost-only): .../debug, .../target (Float64MultiArray), .../franka/joint_states
             -> <x>.npz: debug, target, target_t (bag receive time, s), js_t, js_stamp
  <x>_netbag (network side): /mpc/joint_trajectory, /c6/joint_states, /c6/stats
             -> <x>_net.npz: traj_t, traj_stamp, cjs_t, cjs_stamp, stats, stats_t
Times are bag receive times (system clock, s); *_stamp are header stamps (s).
"""
import glob
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    out = {}
    while r.has_next():
        topic, data, t_ns = r.read_next()
        t = t_ns * 1e-9
        if topic.endswith('/debug'):
            out.setdefault('debug', []).append(deserialize_message(data, Float64MultiArray).data)
        elif topic.endswith('/target'):
            out.setdefault('target', []).append(deserialize_message(data, Float64MultiArray).data)
            out.setdefault('target_t', []).append(t)
        elif topic.endswith('/c6/stats'):
            out.setdefault('stats', []).append(deserialize_message(data, Float64MultiArray).data)
            out.setdefault('stats_t', []).append(t)
        elif topic == '/mpc/joint_trajectory':
            m = deserialize_message(data, JointTrajectory)
            out.setdefault('traj_t', []).append(t)
            out.setdefault('traj_stamp', []).append(stamp(m))
        elif topic == '/c6/joint_states':
            m = deserialize_message(data, JointState)
            out.setdefault('cjs_t', []).append(t)
            out.setdefault('cjs_stamp', []).append(stamp(m))
        elif topic.endswith('/franka/joint_states'):
            m = deserialize_message(data, JointState)
            out.setdefault('js_t', []).append(t)
            out.setdefault('js_stamp', []).append(stamp(m))
    return {k: np.array(v, dtype=float) for k, v in out.items()}


def main():
    d = sys.argv[1]
    for bag in sorted(glob.glob(os.path.join(d, '*_bag')) + glob.glob(os.path.join(d, '*_netbag'))):
        z = read(bag)
        out = bag[:-4] + '.npz' if bag.endswith('_bag') else bag[:-7] + '_net.npz'
        np.savez_compressed(out, **z)
        print(os.path.basename(out), {k: len(v) for k, v in z.items()})


if __name__ == '__main__':
    main()
