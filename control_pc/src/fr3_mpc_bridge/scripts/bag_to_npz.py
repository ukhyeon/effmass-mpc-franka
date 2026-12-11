#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: bridge debug bags -> npz.
# In/out: bag folder -> npz.
# Why: test analysis.
"""ros2 bag(debug, target 토픽)을 npz로 바꾼다. 컨테이너 안에서 실행 (rosbag2_py 필요).
  python3 bag_to_npz.py <결과 폴더>   -> 폴더 안의 *_bag 마다 같은 이름의 .npz 생성
"""
import glob
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64MultiArray


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    debug, target, target_t = [], [], []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        msg = deserialize_message(data, Float64MultiArray)
        if topic.endswith('/debug'):
            debug.append(msg.data)
        elif topic.endswith('/target'):
            target.append(msg.data)
            target_t.append(t_ns * 1e-9)   # --use-sim-time 으로 기록한 받은 시각(시뮬레이션 시간)
    return (np.array(debug, dtype=float), np.array(target, dtype=float),
            np.array(target_t, dtype=float))


def main():
    for bag in sorted(glob.glob(os.path.join(sys.argv[1], '*_bag'))):
        debug, target, target_t = read_bag(bag)
        out = bag[:-4] + '.npz'
        np.savez_compressed(out, debug=debug, target=target, target_t=target_t)
        print(f'{os.path.basename(out)}: debug={len(debug)} target={len(target)}')


if __name__ == '__main__':
    main()
