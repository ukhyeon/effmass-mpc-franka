#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: main-PC stand-in: sends a recorded MPC stream 60 times per second.
# In/out: MPC record npz -> /mpc/joint_trajectory on the link.
# Why: tests the gateway and bridge without the MPC.
"""Main-PC stand-in for C-6 T1 (2026-11-19). Sends an MPC record (mpc_traj_export npz) 60 times per second.

  settle: python3 traj_sender.py settle --mode gateway|direct --record X.npz --out DIR
          hold the record's first measured pose (meas_q[0]) until the arm is there (distance / speed + 3 s)
  replay: python3 traj_sender.py replay --mode gateway|direct --record X.npz --out DIR
          send target_q[k] at t0 + k/60 (late timer ticks are skipped, not bunched), then stop.

mode gateway: trajectory_msgs/JointTrajectory on /mpc/joint_trajectory (one point: positions, velocities,
              accelerations; header.stamp = send time, system clock). State comes from /c6/joint_states.
mode direct : std_msgs/Float64MultiArray (7 values) straight to /NS_1/mpc_target_controller/target.
              State comes from /NS_1/franka/joint_states.
Both publishers are best effort, depth 1 (same QoS as the gateway output).
T1b additions (2026-11-19): --key sent_q replays the position target that was actually sent (what real step 3
replayed, export_mpc_cmd q_cmd); default target_q as before. --stop-after S stops sending S seconds into the replay
(sender cut test) and records the last k sent.
replay writes <out>/<tag>__base.json in the format of fr3_mpc_bridge/scripts/run_mpc_replay.py, so
controller_dev/scripts/analyze_replay.py can read it (plus send_ns per message).
"""
import argparse
import json
import os
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

RATE = 60.0
NAMES = [f'fr3_joint{i}' for i in range(1, 8)]
SETTLE_VEL = np.array([1.0, 0.5, 0.75, 0.625, 1.5, 0.75, 1.5]) * 0.8  # same as run_mpc_replay.py
BE1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class Sender(Node):
    def __init__(self, mode, ns):
        super().__init__('c6_traj_sender')
        self.mode = mode
        if mode == 'gateway':
            self.pub = self.create_publisher(JointTrajectory, '/mpc/joint_trajectory', BE1)
            self.state_topic = '/c6/joint_states'
        else:
            self.pub = self.create_publisher(Float64MultiArray, f'{ns}/mpc_target_controller/target', BE1)
            self.state_topic = f'{ns}/franka/joint_states'
        self.lock = threading.Lock()
        self.q_now = None
        self.n_state = 0
        self.sub = None
        self.task = 'idle'
        self.hold_q = None
        self.plan = None
        self.t0 = None
        self.last_k = -1
        self.log = []
        self.send_ns = {}
        self.create_timer(1.0 / RATE, self.on_timer)

    def listen(self, on):
        if on and self.sub is None:
            self.sub = self.create_subscription(JointState, self.state_topic, self.on_state, BE1)
        if not on and self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None

    def on_state(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(n in d for n in NAMES):
            self.q_now = np.array([d[n] for n in NAMES])
            self.n_state += 1

    def send(self, q, qd=None, qdd=None):
        ns = time.time_ns()
        if self.mode == 'gateway':
            m = JointTrajectory()
            m.header.stamp.sec, m.header.stamp.nanosec = ns // 1_000_000_000, ns % 1_000_000_000
            m.joint_names = NAMES
            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in q]
            p.velocities = [float(x) for x in (qd if qd is not None else np.zeros(7))]
            p.accelerations = [float(x) for x in (qdd if qdd is not None else np.zeros(7))]
            p.time_from_start = Duration(sec=0, nanosec=0)
            m.points = [p]
        else:
            m = Float64MultiArray(data=[float(x) for x in q])
        self.pub.publish(m)
        return ns

    def on_timer(self):
        with self.lock:
            if self.task == 'hold':
                self.send(self.hold_q)
            elif self.task == 'replay':
                now = time.time()
                k = int(round((now - self.t0) * RATE))
                if k >= len(self.plan[0]):
                    self.task = 'done'
                    return
                if k <= self.last_k:
                    return
                for kk in range(self.last_k + 1, k):
                    self.log.append((kk, now, 0))
                self.last_k = k
                q, qd, qdd = self.plan[0][k], self.plan[1][k], self.plan[2][k]
                ns = self.send(q, qd, qdd)
                self.send_ns[k] = ns
                self.log.append((k, ns * 1e-9, 1))


def wait_match(node, timeout=15.0):
    end = time.time() + timeout
    while node.pub.get_subscription_count() == 0 and time.time() < end:
        time.sleep(0.05)
    return node.pub.get_subscription_count()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('phase', choices=['settle', 'replay'])
    ap.add_argument('--mode', choices=['gateway', 'direct'], required=True)
    ap.add_argument('--record', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--ns', default='/NS_1')
    ap.add_argument('--label', default='')
    ap.add_argument('--key', default='target_q', choices=['target_q', 'sent_q'])
    ap.add_argument('--stop-after', type=float, default=0.0, help='stop sending this many seconds into the replay')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    z = np.load(a.record)
    tag = os.path.basename(a.record)[:-4]
    q0 = np.array(z['meas_q'][0], float)

    rclpy.init()
    node = Sender(a.mode, a.ns)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    matched = wait_match(node)
    info = dict(phase=a.phase, mode=a.mode, tag=tag, matched_subscribers=matched)

    if a.phase == 'settle':
        node.listen(True)
        end = time.time() + 15
        while node.q_now is None and time.time() < end:
            time.sleep(0.02)
        if node.q_now is None:
            info['error'] = f'no state on {node.state_topic}'
            print(json.dumps(info), flush=True)
            os._exit(3)
        settle = float(np.max(np.abs(q0 - node.q_now) / SETTLE_VEL)) + 3.0
        n0, t_a = node.n_state, time.time()
        with node.lock:
            node.hold_q, node.task = q0, 'hold'
        time.sleep(settle)
        with node.lock:
            node.task = 'idle'
        time.sleep(0.3)
        info.update(settle_s=settle, start_err=float(np.max(np.abs(node.q_now - q0))),
                    state_msgs=node.n_state - n0, state_rate_py=(node.n_state - n0) / (time.time() - t_a))
        node.listen(False)
        with open(os.path.join(a.out, f'{tag}__settle_{a.mode}.json'), 'w') as f:
            json.dump(info, f)
        print(json.dumps(info), flush=True)
        os._exit(0)

    plan = (np.asarray(z[a.key], float), np.asarray(z['target_qd'], float), np.asarray(z['target_qdd'], float))
    time.sleep(0.5)
    with node.lock:
        node.plan, node.log, node.last_k, node.send_ns = plan, [], -1, {}
        node.t0 = time.time()
        node.task = 'replay'
    stopped_at = None
    while True:
        time.sleep(0.005)
        with node.lock:
            if node.task == 'done':
                break
            if a.stop_after > 0 and time.time() - node.t0 >= a.stop_after:
                node.task = 'done'          # sender cut: nothing more is published from here on
                stopped_at = time.time()
                break
    n = len(plan[0])
    meta = dict(name=f'{tag}__base', record=f'{tag}.csv', tag=tag, cond='base', t0=node.t0, n=n, rate=RATE,
                q0=q0.tolist(), start_err=None, settle_s=None, switch_ok=True, label=a.label,
                sent=int(sum(1 for x in node.log if x[2] == 1)), log=node.log, mode=a.mode,
                send_ns={str(k): v for k, v in node.send_ns.items()}, matched_subscribers=matched,
                key=a.key, stop_after=a.stop_after, stopped_at=stopped_at,
                last_k_sent=max(node.send_ns) if node.send_ns else None)
    with open(os.path.join(a.out, f'{tag}__base.json'), 'w') as f:
        json.dump(meta, f)
    late = sum(1 for x in node.log if x[2] == 0)
    print(json.dumps(dict(info, n=n, sent=meta['sent'], timer_skipped=late)), flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
