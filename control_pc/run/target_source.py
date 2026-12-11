#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: target publisher of the bridge tests (steps 1-4: hold, slow back-and-forth, record replay, cut).
# In/out: step + CSV record -> joint targets on the bridge topic.
# Why: the bridge was tested with known targets before the live MPC link (step 5).
"""실물 3단계용 목표 발행기 (초안, 2026-11-19 작성, 아직 실행한 적 없음).

컨테이너 안에서, 브리지(mpc_target_controller)가 이미 켜진 뒤에 실행한다. run_real_step3.sh가 부른다.
  python3 target_source.py roundtrip --ns /NS_1 --out <폴더> [--amp 0.0785 --period 10 --cycles 2 --joints 1,...,7]
  python3 target_source.py replay    --ns /NS_1 --out <폴더> --csv <기록.csv>
  (--check-only: 계획과 검사만 하고 보내지 않는다)
  ④ 움직이는 중 끊김 (2026-11-19 추가): replay --csv <기록> --cut-at K
     -> 다가가기·도착 확인 뒤 CSV 줄 1..K 를 보내고 멈춘다. 끝 자세 유지와 돌아오기는 없고, 다시 보내지 않는다.
        브리지는 target_timeout(0.1 s) 뒤 멈춤 상태로 감속해 선다. 마지막 목표와 그 차분 속도는 target_plan.json 의 cut.

순서:
  1) /<ns>/franka/joint_states 로 지금 각도 q0을 읽는다. 이 구독은 3)의 도착 확인에도 쓴다.
     실행 중에 다른 ros2 명령(param get, topic hz/echo, switch_controllers)은 쓰지 않는다.
  2) 보낼 목표를 모두 먼저 만들고 검사한다. 하나라도 걸리면 아무것도 보내지 않고 끝낸다.
     - 관절 한계: 사양 한계에서 SAFETY_MARGIN 안쪽
     - 다가가기와 돌아오기: 관절마다 이웃 목표 차이/(1/60 s) <= APPROACH_VEL_MAX (0.15 rad/s)
     - 본 동작: 이웃 목표 속도 <= MAX_TARGET_VEL
     - 전체 시간 <= --budget
  3) 다가가기: q0 -> 첫 자세를 1-cos 모양으로 이어 보낸다. 그다음 첫 자세를 계속 보내면서,
     측정 각도가 모든 관절에서 ARRIVE_TOL(0.01 rad) 안에 ARRIVE_HOLD_S 동안 들어오는지 확인한다.
     ARRIVE_TIMEOUT_S 안에 못 들어오면 보내기를 멈추고 끝낸다(본 동작 없음, 브리지는 0.1 s 뒤 멈춤 상태).
     느린 왕복은 첫 자세가 q0 자체라 다가가기 길이는 0이지만, 도착 확인은 똑같이 한다.
  4) 본 동작(왕복 또는 기록 재생) -> 끝 자세 HOLD_END_S 유지 -> (재생만, 기본) q0으로 천천히 돌아오기.
  5) 보내기를 멈춘다. 브리지의 끊김 처리(target_timeout 0.1 s)로 그 자리에 선다.
결과: <out>/target_plan.json (계획·검사 값), <out>/target_log.json (보낸 시각, 도착 확인 결과)
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

RATE = 60.0
Q_MIN = np.array([-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508])
Q_MAX = np.array([2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508])
SAFETY_MARGIN = 0.15      # rad. 브리지의 position_limit_margin(0.1)보다 넓게
APPROACH_VEL_MAX = 0.15   # rad/s, 관절마다. 다가가기·돌아오기 목표 속도 상한 (사용자 지시)
MAX_TARGET_VEL = 0.30     # rad/s. 본 동작 목표 속도 상한 (저속 기록 최대 0.244)
ARRIVE_TOL = 0.01         # rad, 관절마다 (사용자 지시)
ARRIVE_HOLD_S = 0.5       # 이 시간 동안 계속 오차 안이어야 도착으로 본다
ARRIVE_TIMEOUT_S = 15.0   # 다가가기 목표를 다 보낸 뒤 도착을 기다리는 최대 시간
HOLD_START_S = 1.0        # 맨 처음 q0을 보내는 시간
HOLD_END_S = 2.0          # 본 동작 끝 자세를 보내는 시간
JOINT_NAMES = [f'fr3_joint{i}' for i in range(1, 8)]


def cosine_move(q_from, q_to, v_peak):
    """q_from -> q_to, 1-cos 모양. 가장 많이 움직이는 관절의 최대 속도가 v_peak 이하."""
    d = float(np.max(np.abs(q_to - q_from)))
    if d < 1e-6:
        return np.zeros((0, 7))
    T = math.pi * d / (2.0 * v_peak)
    n = max(2, int(math.ceil(T * RATE)) + 1)   # +1: 나눠 보낼 때 최대 속도가 v_peak를 넘지 않게
    s = (1 - np.cos(np.pi * np.arange(1, n + 1) / n)) / 2
    return q_from + s[:, None] * (q_to - q_from)


def hold(q, seconds):
    return np.repeat(q[None, :], int(round(seconds * RATE)), axis=0)


def build(q0, a):
    """(다가가기 목표, 첫 자세, 본 동작 목록[(이름, 배열)])."""
    if a.mode == 'roundtrip':
        # 공식 joint_position_example_controller와 같은 모양: start - sign * amp/2 * (1 - cos(2 pi t / period))
        # 기본 amp 0.0785 rad(4.5 도), period 10 s -> 최대 속도 0.0247 rad/s (공식 예제와 같음)
        start = q0.copy()
        mask = np.zeros(7)
        mask[[int(j) - 1 for j in a.joints.split(',')]] = 1.0
        n = int(round(a.cycles * a.period * RATE))
        t = np.arange(1, n + 1) / RATE
        delta = a.amp / 2 * (1 - np.cos(2 * np.pi * t / a.period))
        main = start - a.sign * delta[:, None] * mask
        parts = [('roundtrip', main), ('hold_end', hold(main[-1], HOLD_END_S))]
    else:
        rows = list(csv.DictReader(open(a.csv)))
        main = np.array([[float(r[f'q_cmd{k}']) for k in range(1, 8)] for r in rows])
        start = main[0].copy()
        if a.cut_at is not None:
            # ④ (2026-11-19): CSV 줄 1..cut_at 까지 보내고 멈춘다. 끝 자세 유지·돌아오기 없음, 다시 보내지 않음.
            return np.concatenate([hold(q0, HOLD_START_S), cosine_move(q0, start, a.approach_vel)], axis=0), \
                start, [('replay', main[1:a.cut_at + 1])]
        parts = [('replay', main[1:]), ('hold_end', hold(main[-1], HOLD_END_S))]
        if a.return_to_start:
            parts += [('return', cosine_move(main[-1], q0, a.approach_vel)), ('hold_return', hold(q0, HOLD_END_S))]
    approach = np.concatenate([hold(q0, HOLD_START_S), cosine_move(q0, start, a.approach_vel)], axis=0)
    return approach, start, parts


def max_vel(seq):
    return (np.abs(np.diff(seq, axis=0)) * RATE).max(axis=0) if len(seq) > 1 else np.zeros(7)


def check(q0, approach, start, parts, budget):
    problems = []
    main = np.concatenate([start[None, :]] + [p for n, p in parts if n not in ('return', 'hold_return')], axis=0)
    ret = [p for n, p in parts if n == 'return']
    ret = np.concatenate([main[-1:]] + ret, axis=0) if ret else main[-1:]
    every = np.concatenate([q0[None, :], approach, main, ret], axis=0)
    lo, hi = Q_MIN + SAFETY_MARGIN, Q_MAX - SAFETY_MARGIN
    bad = np.argwhere((every < lo) | (every > hi))
    if len(bad):
        k, j = bad[0]
        problems.append(f'joint limit: J{j + 1} = {every[k, j]:.4f} (allowed {lo[j]:.4f}..{hi[j]:.4f})')
    va = max_vel(np.concatenate([q0[None, :], approach], axis=0))
    vr = max_vel(ret)
    vm = max_vel(main)
    if va.max() > APPROACH_VEL_MAX + 1e-9 or vr.max() > APPROACH_VEL_MAX + 1e-9:
        problems.append(f'approach/return velocity {max(va.max(), vr.max()):.3f} > {APPROACH_VEL_MAX} rad/s')
    if vm.max() > MAX_TARGET_VEL:
        problems.append(f'main motion velocity J{int(np.argmax(vm)) + 1} {vm.max():.3f} > {MAX_TARGET_VEL} rad/s')
    n_total = len(approach) + sum(len(p) for _, p in parts)
    dur = n_total / RATE + ARRIVE_TIMEOUT_S
    if dur > budget:
        problems.append(f'worst-case duration {dur:.1f} s > budget {budget:.1f} s')
    info = dict(approach_s=len(approach) / RATE, approach_max_vel=va.tolist(), main_max_vel=vm.tolist(),
                return_max_vel=vr.tolist(), worst_case_s=dur, start=start.tolist(),
                start_minus_q0=(start - q0).tolist(),
                parts=[dict(name=n, n=len(p), seconds=len(p) / RATE) for n, p in parts])
    return problems, info


class Sender(Node):
    def __init__(self, ns):
        super().__init__('real_step3_target_source')
        self.pub = self.create_publisher(Float64MultiArray, f'{ns}/mpc_target_controller/target', 10)
        self.q = None
        self.lock = threading.Lock()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(JointState, f'{ns}/franka/joint_states', self.on_js, qos)
        self.idx = None

    def on_js(self, msg):
        if self.idx is None:
            if not all(n in msg.name for n in JOINT_NAMES):
                return
            self.idx = [msg.name.index(n) for n in JOINT_NAMES]
        with self.lock:
            self.q = np.array([msg.position[i] for i in self.idx])

    def meas(self):
        with self.lock:
            return None if self.q is None else self.q.copy()


def send_seq(node, seq, log, tag):
    """seq를 60번/초로 보낸다. 늦은 번호는 몰아 보내지 않고 건너뛴다."""
    t0 = time.monotonic()
    last = -1
    while True:
        k = int((time.monotonic() - t0) * RATE)
        if k >= len(seq):
            return
        if k > last:
            for s in range(last + 1, k):
                log.append((tag, s, time.time(), 0))
            node.pub.publish(Float64MultiArray(data=seq[k].tolist()))
            log.append((tag, k, time.time(), 1))
            last = k
        time.sleep(0.002)


def wait_arrival(node, start, log):
    """첫 자세를 계속 보내며 도착을 확인한다. 돌려주는 값: (도착했는가, 걸린 시간, 마지막 최대 오차)."""
    t0 = time.monotonic()
    ok_since = None
    k = 0
    err = float('nan')
    while time.monotonic() - t0 < ARRIVE_TIMEOUT_S:
        if time.monotonic() - t0 >= k / RATE:
            node.pub.publish(Float64MultiArray(data=start.tolist()))
            log.append(('arrive_wait', k, time.time(), 1))
            k += 1
        q = node.meas()
        if q is not None:
            err = float(np.max(np.abs(q - start)))
            if err <= ARRIVE_TOL:
                ok_since = ok_since or time.monotonic()
                if time.monotonic() - ok_since >= ARRIVE_HOLD_S:
                    return True, time.monotonic() - t0, err
            else:
                ok_since = None
        time.sleep(0.002)
    return False, time.monotonic() - t0, err


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['roundtrip', 'replay'])
    ap.add_argument('--ns', default='/NS_1')
    ap.add_argument('--out', required=True)
    ap.add_argument('--budget', type=float, default=90.0, help='최악의 경우 전체 시간 상한 s')
    ap.add_argument('--check-only', action='store_true')
    ap.add_argument('--approach-vel', type=float, default=APPROACH_VEL_MAX)
    # roundtrip
    ap.add_argument('--amp', type=float, default=math.pi / 16 * 0.2 * 2)
    ap.add_argument('--period', type=float, default=10.0)
    ap.add_argument('--cycles', type=int, default=2)
    ap.add_argument('--joints', default='1,2,3,4,5,6,7')
    ap.add_argument('--sign', type=float, default=1.0, choices=[1.0, -1.0])
    # replay
    ap.add_argument('--csv')
    ap.add_argument('--no-return', dest='return_to_start', action='store_false')
    ap.add_argument('--cut-at', type=int, default=None,
                    help='④: CSV 줄 번호(0 = 첫 자세). 1..이 줄까지 재생하고 보내기를 멈춘다(돌아오기 없음)')
    a = ap.parse_args()
    if a.mode == 'replay' and not a.csv:
        sys.exit('replay needs --csv')
    if a.cut_at is not None and (a.mode != 'replay' or a.cut_at < 1):
        sys.exit('--cut-at needs replay mode and a value >= 1')
    if not (0 < a.approach_vel <= APPROACH_VEL_MAX):
        sys.exit(f'--approach-vel must be in (0, {APPROACH_VEL_MAX}]')
    os.makedirs(a.out, exist_ok=True)

    rclpy.init()
    node = Sender(a.ns)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    end = time.time() + 15
    while node.meas() is None and time.time() < end:
        time.sleep(0.05)
    q0 = node.meas()
    if q0 is None:
        print('no joint_states (nothing sent)', flush=True)
        os._exit(2)

    approach, start, parts = build(q0, a)
    problems, info = check(q0, approach, start, parts, a.budget)
    if a.cut_at is not None:
        n_rows = sum(1 for _ in open(a.csv)) - 1
        if a.cut_at > n_rows - 1:
            problems.append(f'--cut-at {a.cut_at} > last CSV row {n_rows - 1}')
        rep = parts[0][1]
        info['cut'] = dict(cut_at=a.cut_at, last_target=rep[-1].tolist() if len(rep) else None,
                           last_target_vel=((rep[-1] - rep[-2]) * RATE).tolist() if len(rep) > 1 else None)
    meta = dict(args=vars(a), q0=q0.tolist(), problems=problems, **info)
    with open(os.path.join(a.out, 'target_plan.json'), 'w') as f:
        json.dump(meta, f, indent=1)
    print(f'plan: approach {info["approach_s"]:.1f} s (max |start - q0| '
          f'{np.max(np.abs(start - q0)):.3f} rad), worst case {info["worst_case_s"]:.1f} s', flush=True)
    print(f'  main max vel {np.round(info["main_max_vel"], 3).tolist()}', flush=True)
    if problems:
        print('CHECK FAILED (nothing sent):', *problems, sep='\n  ', flush=True)
        os._exit(3)
    if a.check_only:
        print('check only: nothing sent', flush=True)
        os._exit(0)

    log = []
    result = dict()
    send_seq(node, approach, log, 'approach')
    arrived, wait_s, err = wait_arrival(node, start, log)
    result.update(arrived=arrived, arrive_wait_s=wait_s, arrive_err=err)
    print(f'arrival: {arrived} after {wait_s:.2f} s, max error {err:.4f} rad', flush=True)
    if arrived:
        for name, seq in parts:
            send_seq(node, seq, log, name)
        if a.cut_at is not None:
            last = [x for x in log if x[0] == 'replay' and x[3] == 1]
            result.update(cut_at=a.cut_at, last_sent_index=last[-1][1] if last else None,
                          last_sent_time=last[-1][2] if last else None)
            print(f'cut: stopped after CSV row {a.cut_at} (no hold, no return, nothing sent again)', flush=True)
    with open(os.path.join(a.out, 'target_log.json'), 'w') as f:
        json.dump(dict(result=result, log=log), f)
    skipped = sum(1 for x in log if x[3] == 0)
    print(f'stopped sending (skipped {skipped}). bridge goes to hold after target_timeout.', flush=True)
    os._exit(0 if arrived else 4)


if __name__ == '__main__':
    main()
