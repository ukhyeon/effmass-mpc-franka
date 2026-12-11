#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: MPC stand-in that sends 7 joint targets at 60 Hz.
# In/out: -> bridge targets.
# Why: first bridge tests.
"""시험용 MPC 흉내 노드: 관절 목표 7개를 60 Hz로 보낸다.

천천히 움직이는 사인파 목표 + 작은 떨림(잡음)을 보내고, 조건을 바꿀 수 있다.
  delay_ms      : 지연. 시각 t에 "t - delay 때의 목표"를 보낸다 (네트워크 지연 흉내)
  drop_prob     : 빠짐. 이 확률로 메시지를 보내지 않는다
  noise_rad     : 떨림. 매 메시지에 더하는 잡음의 표준편차 [rad]
  spike_time_s  : 이 시각에 딱 한 번 spike_joint에 spike_rad 만큼 튄 값을 보낸다 (잘못된 값 흉내)
  step_time_s   : 이 시각부터 step_joint 목표가 step_rad 만큼 갑자기 옮겨 간다 (목표 자체가 튐)
  cut_start_s   : 이 시각부터 cut_duration_s 동안 아무것도 안 보낸다 (끊김)
시각은 모두 노드 시작 후 초. Gazebo에서는 use_sim_time:=true 로 실행한다.

예) ros2 run fr3_mpc_bridge target_publisher.py --ros-args -p use_sim_time:=true -p delay_ms:=20.0
"""
import math
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

NUM_JOINTS = 7
DEFAULT_AMPLITUDE = [0.3, 0.2, 0.3, 0.3, 0.3, 0.3, 0.4]  # rad. 최대 속도 = 2*pi*f*A (f=0.2 Hz면 0.38 rad/s 이하)


class TargetGenerator:
    """시각 t(시작 후 초)에 보낼 목표를 만든다. 자동 시험(run_experiments.py)도 이것을 쓴다."""

    def __init__(self, q0, amplitude=None, freq_hz=0.2, ramp_s=1.0, delay_ms=0.0, drop_prob=0.0,
                 noise_rad=0.002, spike_time_s=-1.0, spike_rad=0.2, spike_joint=3,
                 step_time_s=-1.0, step_rad=0.2, step_joint=3, cut_start_s=-1.0,
                 cut_duration_s=2.0, seed=0):
        self.q0 = list(q0)
        self.amp = list(amplitude or DEFAULT_AMPLITUDE)
        self.freq = freq_hz
        self.ramp = ramp_s
        self.delay = delay_ms / 1000.0
        self.drop_prob = drop_prob
        self.noise = noise_rad
        self.spike_time, self.spike_rad, self.spike_joint = spike_time_s, spike_rad, spike_joint
        self.step_time, self.step_rad, self.step_joint = step_time_s, step_rad, step_joint
        self.cut_start, self.cut_duration = cut_start_s, cut_duration_s
        self.rng = random.Random(seed)
        self.spike_done = False
        self.sent = 0
        self.dropped = 0

    def ideal(self, t):
        """잡음·지연 없는 '진짜' 목표. 분석에서 이것과 실제 각도를 비교한다."""
        if t < 0.0:
            t = 0.0
        r = min(1.0, t / self.ramp) if self.ramp > 0 else 1.0
        r = r * r * (3 - 2 * r)  # 부드럽게 시작
        q = [self.q0[j] + r * self.amp[j] * math.sin(2 * math.pi * self.freq * t + 0.5 * j)
             for j in range(NUM_JOINTS)]
        if 0 <= self.step_time <= t:
            q[self.step_joint] += self.step_rad
        return q

    def sample(self, t):
        """시각 t에 보낼 값. 보내지 않으면 None."""
        if 0 <= self.cut_start <= t < self.cut_start + self.cut_duration:
            self.dropped += 1
            return None
        if self.drop_prob > 0 and self.rng.random() < self.drop_prob:
            self.dropped += 1
            return None
        q = self.ideal(t - self.delay)
        q = [v + self.rng.gauss(0.0, self.noise) for v in q]
        if 0 <= self.spike_time <= t and not self.spike_done:
            q[self.spike_joint] += self.spike_rad
            self.spike_done = True
        self.sent += 1
        return q


class TargetPublisher(Node):
    def __init__(self):
        super().__init__('mpc_target_test_publisher')
        p = self.declare_parameter
        self.topic = p('topic', '/mpc_target_controller/target').value
        self.rate = p('rate_hz', 60.0).value
        self.duration = p('duration_s', 0.0).value  # 0이면 끝없이
        self.kw = dict(
            freq_hz=p('freq_hz', 0.2).value, ramp_s=p('ramp_s', 1.0).value,
            delay_ms=p('delay_ms', 0.0).value, drop_prob=p('drop_prob', 0.0).value,
            noise_rad=p('noise_rad', 0.002).value, spike_time_s=p('spike_time_s', -1.0).value,
            spike_rad=p('spike_rad', 0.2).value, spike_joint=p('spike_joint', 3).value,
            step_time_s=p('step_time_s', -1.0).value, step_rad=p('step_rad', 0.2).value,
            step_joint=p('step_joint', 3).value, cut_start_s=p('cut_start_s', -1.0).value,
            cut_duration_s=p('cut_duration_s', 2.0).value, seed=p('seed', 0).value,
            amplitude=list(p('amplitude', DEFAULT_AMPLITUDE).value))
        self.pub = self.create_publisher(Float64MultiArray, self.topic, 10)
        # 시작 자세는 컨트롤러 debug 토픽의 '지금 각도'(joint1..7 순서)에서 한 번 읽는다
        self.gen = None
        self.t0 = None
        self.sub = self.create_subscription(
            Float64MultiArray, '/mpc_target_controller/debug', self.on_debug, 10)
        self.timer = self.create_timer(1.0 / self.rate, self.on_timer)
        self.get_logger().info(f'waiting for /mpc_target_controller/debug to read start pose ({self.kw})')

    def on_debug(self, msg):
        if self.gen is None:
            q0 = list(msg.data[8:15])
            self.gen = TargetGenerator(q0, **self.kw)
            self.t0 = self.get_clock().now()
            self.get_logger().info(f'start pose {[round(v, 3) for v in q0]}, publishing')
            self.destroy_subscription(self.sub)

    def on_timer(self):
        if self.gen is None:
            return
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        if self.duration > 0 and t > self.duration:
            self.get_logger().info(f'done: sent {self.gen.sent}, dropped {self.gen.dropped}')
            raise SystemExit
        q = self.gen.sample(t)
        if q is not None:
            self.pub.publish(Float64MultiArray(data=q))


def main():
    rclpy.init()
    node = TargetPublisher()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
