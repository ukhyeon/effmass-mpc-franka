#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: replays an MPC record (60 Hz joint targets) to the bridge and records the debug topics.
# In/out: CSV record -> bridge targets, bag.
# Why: bridge tests with real MPC streams.
"""MPC 기록(60번/초 관절 목표 CSV)을 그대로 목표 토픽으로 다시 보내며 debug를 기록한다 (2026-11-19 추가).

컨테이너 안에서, 컨트롤러(mpc_target_controller)가 떠 있는 상태로 실행:
  python3 run_mpc_replay.py --out <폴더> --records a.csv,b.csv --conds base,delay20 [--sim-time]
기록마다 / 조건마다:
  1) 기록의 첫 측정 각도(q_meas 첫 줄)를 목표로 보내 그 자세로 옮긴다 (거리에 맞춰 기다림)
  2) 목표를 멈추고 컨트롤러를 껐다 켠다 (보호 장치 횟수·한계 감시를 0으로, 첫 명령 = 지금 각도)
  3) ros2 bag(debug, target) 기록을 켜고, q_cmd 를 60번/초로 보낸다 (조건 적용)
  4) 끝난 뒤 2.5 s 더 기록 (끊김 보호 확인)
조건: base / delay20 (t - 20 ms 때의 목표를 보냄) / drop20 (20% 빠짐) /
      cut (기록 가운데부터 2 s 아무것도 안 보냄) / spike (기록 가운데 메시지 하나에서 J4 +0.2 rad)
결과: <폴더>/<기록>__<조건>_bag, <기록>__<조건>.json
"""
import argparse
import csv
import json
import os
import random
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray

CTRL = 'mpc_target_controller'
RATE = 60.0
TAIL_S = 2.5
SETTLE_VEL = np.array([1.0, 0.5, 0.75, 0.625, 1.5, 0.75, 1.5]) * 0.8  # 토크 방식 기준 각도 속도 상한보다 조금 느리게 잡음


def load(fn):
    rows = list(csv.DictReader(open(fn)))
    qc = np.array([[float(r[f'q_cmd{k}']) for k in range(1, 8)] for r in rows])
    q0 = np.array([float(rows[0][f'q_meas{k}']) for k in range(1, 8)])
    return qc, q0


class Replayer(Node):
    def __init__(self, sim):
        super().__init__('mpc_replay_runner',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, sim)])
        self.pub = self.create_publisher(Float64MultiArray, f'/{CTRL}/target', 10)
        self.q_now = None
        self.create_subscription(Float64MultiArray, f'/{CTRL}/debug', self.on_debug, 10)
        self.mode = 'idle'
        self.hold_q = None
        self.lock = threading.Lock()
        self.create_timer(1.0 / RATE, self.on_timer)
        # 재생 상태
        self.qc = None
        self.t0 = None
        self.last_k = -1
        self.plan = None   # k -> 보낼 값 또는 None
        self.log = []      # (k, 보낸 시각, 보냈는가)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_debug(self, msg):
        self.q_now = np.array(msg.data[8:15])

    def on_timer(self):
        with self.lock:
            if self.mode == 'hold':
                self.pub.publish(Float64MultiArray(data=list(self.hold_q)))
            elif self.mode == 'replay':
                k = int(round((self.now_s() - self.t0) * RATE))
                if k >= len(self.plan):
                    self.mode = 'idle'
                    return
                if k <= self.last_k:
                    return
                # 타이머가 늦어 건너뛴 번호도 기록에 남긴다 (보내지는 않음: 늦은 목표를 몰아 보내지 않음)
                for kk in range(self.last_k + 1, k):
                    self.log.append((kk, self.now_s(), 0))
                self.last_k = k
                q = self.plan[k]
                if q is not None:
                    self.pub.publish(Float64MultiArray(data=list(q)))
                self.log.append((k, self.now_s(), int(q is not None)))


def make_plan(qc, cond, seed):
    n = len(qc)
    mid = n // 2
    rng = random.Random(seed)
    tk = np.arange(n) / RATE
    plan = []
    for k in range(n):
        if cond == 'delay20':
            t = max(0.0, tk[k] - 0.020)
            q = np.array([np.interp(t, tk, qc[:, j]) for j in range(7)])
        else:
            q = qc[k].copy()
        if cond == 'drop20' and rng.random() < 0.2:
            q = None
        if cond == 'cut' and mid <= k < mid + int(2.0 * RATE):
            q = None
        if cond == 'spike' and k == mid:
            q[3] += 0.2
        plan.append(q)
    return plan, dict(mid_k=mid, mid_t=mid / RATE)


def sleep_node(node, s):
    end = node.now_s() + s
    wall_end = time.time() + s * 5 + 5
    while node.now_s() < end and time.time() < wall_end:
        time.sleep(0.005)


def switch(args):
    r = subprocess.run(['ros2', 'control', 'switch_controllers'] + args, capture_output=True, text=True,
                       timeout=30)
    return r.returncode == 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--records', required=True, help='쉼표로 나눈 CSV 경로')
    ap.add_argument('--conds', default='base')
    ap.add_argument('--sim-time', action='store_true')
    ap.add_argument('--label', default='')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    rclpy.init()
    node = Replayer(a.sim_time)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    wait = time.time() + 60
    while (node.now_s() == 0.0 or node.q_now is None) and time.time() < wait:
        time.sleep(0.1)
    if node.q_now is None:
        print('no debug topic from controller', flush=True)
        os._exit(2)

    for rec in a.records.split(','):
        qc, q0 = load(rec)
        tag = os.path.basename(rec)[:-4]
        for ci, cond in enumerate(a.conds.split(',')):
            name = f'{tag}__{cond}'
            # 1) 출발 자세로
            dist = np.abs(q0 - node.q_now)
            settle = float(np.max(dist / SETTLE_VEL)) + 3.0
            with node.lock:
                node.hold_q = q0
                node.mode = 'hold'
            sleep_node(node, settle)
            with node.lock:
                node.mode = 'idle'
            sleep_node(node, 0.3)
            start_err = float(np.max(np.abs(node.q_now - q0)))
            # 2) 컨트롤러 껐다 켜기
            ok = switch(['--deactivate', CTRL]) and switch(['--activate', CTRL])
            # 3) 기록 + 재생
            plan, ev = make_plan(qc, cond, seed=1000 + ci)
            bag_dir = os.path.join(a.out, f'{name}_bag')
            subprocess.run(['rm', '-rf', bag_dir])
            cmd = ['ros2', 'bag', 'record', '-o', bag_dir, f'/{CTRL}/debug', f'/{CTRL}/target']
            if a.sim_time:
                cmd.insert(3, '--use-sim-time')
            bag = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            time.sleep(2.0)
            with node.lock:
                node.plan, node.log, node.last_k = plan, [], -1
                node.t0 = node.now_s()
                node.mode = 'replay'
            sleep_node(node, len(plan) / RATE + TAIL_S)
            with node.lock:
                node.mode = 'idle'
            bag.send_signal(subprocess.signal.SIGINT)
            bag.wait(timeout=30)
            meta = dict(name=name, record=rec, tag=tag, cond=cond, t0=node.t0, n=len(plan), rate=RATE,
                        q0=q0.tolist(), start_err=start_err, settle_s=settle, switch_ok=ok, label=a.label,
                        sent=int(sum(p is not None for p in plan)), log=node.log, **ev)
            with open(os.path.join(a.out, f'{name}.json'), 'w') as f:
                json.dump(meta, f)
            late = sum(1 for x in node.log if x[2] == 0 and plan[x[0]] is not None)
            print(f'[{a.label}] {name}: n={len(plan)} sent={meta["sent"]} timer_skipped={late} '
                  f'start_err={start_err:.4f} switch_ok={ok}', flush=True)

    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
