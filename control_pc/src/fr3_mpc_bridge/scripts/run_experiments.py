#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: automatic bridge tests per scenario (restart, go to the start pose, send targets, record).
# In/out: scenarios -> recorded debug values.
# Why: early bridge tuning.
"""자동 시험: 시나리오마다 컨트롤러를 다시 켜고, 기준 자세로 보낸 뒤, 목표를 보내며 debug 값을 기록한다.

컨테이너 안에서 Gazebo(mpc_gazebo.launch.py)가 떠 있는 상태로 실행:
  python3 run_experiments.py --out /ros2_ws/src/_mpc_results/G1 --scenarios base,delay10,...
결과: 시나리오마다 <out>/<이름>_bag (ros2 bag: debug·target 토픽) + <out>/<이름>.json (설정)
기록은 ros2 bag(C++)이 한다. 파이썬으로 1 kHz debug를 받으면 메시지를 놓쳐서(측정 오류) 바꿨다.
"""
import argparse
import json
import os
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from target_publisher import TargetGenerator  # noqa: E402

HOME = [0.0, -0.785398, 0.0, -2.356194, 0.0, 1.570796, 0.785398]
PUBLISH_S = 15.0   # 목표를 보내는 시간
EVENT_T = 8.0      # 튐/끊김이 일어나는 시각

SCENARIOS = {
    'base': {},
    'delay10': {'delay_ms': 10.0},
    'delay20': {'delay_ms': 20.0},
    'drop5': {'drop_prob': 0.05},
    'drop20': {'drop_prob': 0.20},
    'spike': {'spike_time_s': EVENT_T},
    'step': {'step_time_s': EVENT_T},
    'cut': {'cut_start_s': EVENT_T, 'cut_duration_s': 2.0},
    'worst': {'delay_ms': 20.0, 'drop_prob': 0.20},
    'base_nonoise': {'noise_rad': 0.0},   # 잡음 없는 목표 (떨림 원인 확인용, 2026-11-19 추가)
}


class Runner(Node):
    def __init__(self):
        super().__init__('mpc_experiment_runner',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(Float64MultiArray, '/mpc_target_controller/target', 10)
        self.gen = None
        self.mode = 'idle'   # idle / home / scenario
        self.t0 = None
        self.pub_log = []    # (보낸 시각, 보냈는가)
        self.create_timer(1.0 / 60.0, self.on_timer)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        if self.mode == 'home':
            self.pub.publish(Float64MultiArray(data=HOME))
        elif self.mode == 'scenario':
            t = self.now_s() - self.t0
            if t > PUBLISH_S:
                self.mode = 'idle'
                return
            q = self.gen.sample(t)
            self.pub_log.append((self.now_s(), q is not None))
            if q is not None:
                self.pub.publish(Float64MultiArray(data=q))


def sim_sleep(node, seconds):
    end = node.now_s() + seconds
    wall_end = time.time() + seconds * 5 + 5
    while node.now_s() < end and time.time() < wall_end:
        time.sleep(0.01)


def switch(args):
    r = subprocess.run(['ros2', 'control', 'switch_controllers'] + args, capture_output=True, text=True,
                       timeout=30)
    return r.returncode == 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--scenarios', default=','.join(SCENARIOS))
    ap.add_argument('--label', default='')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    rclpy.init()
    node = Runner()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    wait = time.time() + 30
    while node.now_s() == 0.0 and time.time() < wait:
        time.sleep(0.1)

    for name in a.scenarios.split(','):
        cfg = SCENARIOS[name]
        # 1) 컨트롤러 다시 켜기 (카운터 초기화, 켜는 순간 기준 = 지금 자세)
        ok = switch(['--deactivate', 'mpc_target_controller']) and \
            switch(['--activate', 'mpc_target_controller'])
        # 2) 기준 자세로 보내기 (3초)
        node.mode = 'home'
        sim_sleep(node, 3.0)
        node.mode = 'idle'
        # 3) 시나리오: 목표 보내기 + 기록
        node.gen = TargetGenerator(HOME, seed=1, **cfg)
        node.pub_log = []
        bag_dir = os.path.join(a.out, f'{name}_bag')
        subprocess.run(['rm', '-rf', bag_dir])
        bag = subprocess.Popen(['ros2', 'bag', 'record', '--use-sim-time', '-o', bag_dir,
                                '/mpc_target_controller/debug', '/mpc_target_controller/target'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(2.0)  # 기록 준비
        node.t0 = node.now_s()
        node.mode = 'scenario'
        sim_sleep(node, PUBLISH_S + 1.5)   # 끝난 뒤 1.5초: 끊김 보호(멈춤) 확인
        node.mode = 'idle'
        bag.send_signal(subprocess.signal.SIGINT)
        bag.wait(timeout=20)
        meta = dict(name=name, cfg=cfg, label=a.label, t0=node.t0, home=HOME,
                    amplitude=node.gen.amp, freq=node.gen.freq, ramp=node.gen.ramp,
                    sent=node.gen.sent, dropped=node.gen.dropped, switch_ok=ok,
                    publish_s=PUBLISH_S, event_t=EVENT_T)
        meta['timer_ticks'] = len(node.pub_log)
        with open(os.path.join(a.out, f'{name}.json'), 'w') as f:
            json.dump(meta, f)
        print(f'[{a.label}] {name}: timer_ticks={len(node.pub_log)} sent={node.gen.sent} '
              f'dropped={node.gen.dropped} switch_ok={ok}', flush=True)

    node.mode = 'home'
    sim_sleep(node, 2.0)
    node.mode = 'idle'
    sys.stdout.flush()
    os._exit(0)  # 실행기 스레드가 도는 중에 rclpy를 내리면 core dump가 나서 바로 끝냄 (저장은 위에서 끝남)


if __name__ == '__main__':
    main()
