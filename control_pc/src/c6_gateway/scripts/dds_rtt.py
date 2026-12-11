#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: DDS round-trip probe of the two-PC link.
# In/out: -> round-trip times.
# Why: measures the link without synchronized clocks.
"""DDS round-trip probe for C-6 T2 (2026-11-19 draft, not run yet). Measures what does not need synchronized clocks.

  control PC (domain 42, network-side tools profile):
      python3 dds_rtt.py pong
  main PC (domain 42, main-PC profile):
      python3 dds_rtt.py ping --rate 100 --count 6000 --size 21 --out rtt_<tag>.json

ping publishes Float64MultiArray [seq, t_send_ns_high, t_send_ns_low, payload...] on /c6/rtt_ping; pong republishes the
same message unchanged on /c6/rtt_pong. ping times everything with ITS OWN monotonic clock, so the round trip needs no
clock synchronisation. Both sides use best effort, depth 10 (the gateway uses best effort, depth 1; depth 10 keeps the
probe from dropping its own bursts). --size is the number of payload doubles (21 = 7 x position/velocity/effort, about
the size of a JointState with 7 joints).
Output (ping): RTT median / p99 / max / min in microseconds, lost (sent, never returned within --wait s), duplicates,
out-of-order returns, and the send-timer lateness, as JSON and one summary line.
"""
import argparse
import json
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray

QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class Pong(Node):
    def __init__(self):
        super().__init__('c6_rtt_pong')
        self.pub = self.create_publisher(Float64MultiArray, '/c6/rtt_pong', QOS)
        self.n = 0
        self.create_subscription(Float64MultiArray, '/c6/rtt_ping', self.on_ping, QOS)

    def on_ping(self, m):
        self.pub.publish(m)
        self.n += 1


class Ping(Node):
    def __init__(self, size):
        super().__init__('c6_rtt_ping')
        self.pub = self.create_publisher(Float64MultiArray, '/c6/rtt_ping', QOS)
        self.create_subscription(Float64MultiArray, '/c6/rtt_pong', self.on_pong, QOS)
        self.size = size
        self.lock = threading.Lock()
        self.sent = {}       # seq -> send ns (monotonic)
        self.back = {}       # seq -> first return ns
        self.dup = 0
        self.order = []      # seq in return order

    def send(self, seq):
        t = time.monotonic_ns()
        m = Float64MultiArray(data=[float(seq), float(t >> 32), float(t & 0xFFFFFFFF)] + [0.0] * self.size)
        with self.lock:
            self.sent[seq] = t
        self.pub.publish(m)
        return t

    def on_pong(self, m):
        t = time.monotonic_ns()
        seq = int(m.data[0])
        with self.lock:
            if seq in self.back:
                self.dup += 1
            else:
                self.back[seq] = t
                self.order.append(seq)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['ping', 'pong'])
    ap.add_argument('--rate', type=float, default=100.0)
    ap.add_argument('--count', type=int, default=6000)
    ap.add_argument('--size', type=int, default=21)
    ap.add_argument('--wait', type=float, default=2.0, help='seconds to wait for late returns after the last send')
    ap.add_argument('--match-timeout', type=float, default=20.0)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    rclpy.init()
    node = Pong() if a.mode == 'pong' else Ping(a.size)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    if a.mode == 'pong':
        try:
            ex.spin()
        finally:
            print(json.dumps(dict(mode='pong', echoed=node.n)), flush=True)
        return
    threading.Thread(target=ex.spin, daemon=True).start()
    end = time.time() + a.match_timeout
    while (node.pub.get_subscription_count() == 0 or node.count_publishers('/c6/rtt_pong') == 0) and time.time() < end:
        time.sleep(0.05)
    matched = dict(ping_subscribers=node.pub.get_subscription_count(), pong_publishers=node.count_publishers('/c6/rtt_pong'))
    time.sleep(1.0)  # let the pong side match its own publisher back to us
    period = 1e9 / a.rate
    t0 = time.monotonic_ns()
    late = []
    for seq in range(a.count):
        target = t0 + int(seq * period)
        while time.monotonic_ns() < target:
            time.sleep(min(0.0005, max(0.0, (target - time.monotonic_ns()) * 1e-9)))
        late.append((node.send(seq) - target) * 1e-3)
    time.sleep(a.wait)
    with node.lock:
        rtt = np.array([(node.back[s] - node.sent[s]) * 1e-3 for s in sorted(node.back)], float)
        lost = sorted(set(node.sent) - set(node.back))
        order = np.array(node.order)
        dup = node.dup
    res = dict(mode='ping', count=a.count, rate_hz=a.rate, payload_doubles=a.size, matched=matched,
               returned=int(len(rtt)), lost=len(lost), lost_first=lost[:20], duplicates=dup,
               out_of_order=int((np.diff(order) < 0).sum()) if len(order) > 1 else 0,
               rtt_us=dict(median=float(np.median(rtt)), p99=float(np.percentile(rtt, 99)), max=float(rtt.max()),
                           min=float(rtt.min())) if len(rtt) else None,
               send_late_us=dict(median=float(np.median(late)), max=float(np.max(late))))
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(dict(res, rtt_all_us=rtt.tolist()), f)
    print(json.dumps(res), flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
