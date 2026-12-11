// Design memo (public repo, 2026-12)
// Role: position-mode interpolation between 60 Hz targets (the generator before Ruckig).
// In/out: targets -> 1 ms commands.
// Why: kept as the "current" generator option; no ROS dependency.
// 위치 명령 방식의 잇기 (2026-11-19 추가). ROS에 의존하지 않아 오프라인 시험(tools/replay_position.cpp)에서도 그대로 쓴다.
//
// 60번/초 목표 -> (1) 토크 방식과 같은 1/60 s 직선 잇기로 기준 r(t), 기준 속도 rv(t)
//              -> (2) 관절마다 저크를 입력으로 하는 3차 추종기가 r을 따라간다
//                     원하는 속도  vd = rv + sign(e)·min(kp|e|, sqrt(A|e|))     (e = r - p)
//                     원하는 가속도 ad = sign(ev)·min(kv|ev|, sqrt(J|ev|))       (ev = vd - v)
//                                    + 속도 한계 앞에서 미리 줄이기 |a| <= sqrt(2J(vmax - v))
//                     저크         j  = clamp(ka (ad - a), ±J)
//                     p, v, a 를 저크가 일정하다고 보고 정확히 적분 -> 명령의 속도·가속도가 끊기지 않는다
// 한계: 속도 = libfranka의 자세별 속도 한계 x velocity_scale, 가속도 = max_acceleration, 저크 = max_jerk.
// 목표가 timeout 넘게 끊기면 vd = 0 으로 두어 가속도·저크 한계 안에서 부드럽게 멈춘다.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace fr3_mpc_bridge {

namespace pos {

constexpr int kN = 7;
using A7 = std::array<double, kN>;

// FR3 사양 (fr3_limits_source.md, 공식 문서 "Joint-space limits")
constexpr A7 kSpecQMin = {-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508};
constexpr A7 kSpecQMax = {2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508};
constexpr A7 kSpecDq = {2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};
constexpr double kSpecDdq = 10.0;
constexpr double kSpecDddq = 5000.0;

// 자세별 속도 한계. libfranka 0.20.4 include/franka/rate_limiting.h
// computeUpperLimitsJointVelocity / computeLowerLimitsJointVelocity 의 식을 옮김 (허용오차 1e-3 제외).
// (libfranka 쪽 함수는 deprecated 표시라 직접 부르지 않고 식만 쓴다)
inline double upperVel(int i, double q) {
  static constexpr double a[kN] = {-0.30, -0.20, -0.20, -0.30, -0.35, -0.35, -0.35};
  static constexpr double b[kN] = {12.0, 5.17, 7.00, 8.00, 34.0, 11.0, 34.0};
  static constexpr double c[kN] = {2.75010, 1.79180, 2.90650, -0.1458, 2.81010, 4.52050, 3.01960};
  return std::min(kSpecDq[i], std::max(0.0, a[i] + std::sqrt(std::max(0.0, b[i] * (c[i] - q)))));
}
inline double lowerVel(int i, double q) {
  static constexpr double a[kN] = {0.30, 0.20, 0.20, 0.30, 0.35, 0.35, 0.35};
  static constexpr double b[kN] = {12.0, 5.17, 7.00, 8.00, 34.0, 11.0, 34.0};
  static constexpr double c[kN] = {2.750100, 1.791800, 2.906500, 3.048100, 2.810100, -0.54092, 3.019600};
  return std::max(-kSpecDq[i], std::min(0.0, a[i] - std::sqrt(std::max(0.0, b[i] * (c[i] + q)))));
}

struct Params {
  double kp{20.0};              // 1/s   위치 오차 -> 속도
  double kv{60.0};              // 1/s   속도 오차 -> 가속도
  double ka{200.0};             // 1/s   가속도 오차 -> 저크 (ka·dt < 1 이어야 함)
  double velocity_scale{0.9};   // 자세별 속도 한계에 곱하는 값
  double max_acceleration{8.0};  // rad/s^2 (사양 10)
  double max_jerk{4000.0};       // rad/s^3 (사양 5000)
};

// 관절 7개를 함께 다루는 3차 추종기.
class JerkLimitedTracker {
 public:
  void reset(const A7& q) {
    p_ = q;
    v_.fill(0.0);
    a_.fill(0.0);
  }
  void setParams(const Params& p) { prm_ = p; }

  // r, rv: 기준 각도·속도. stop=true면 기준을 무시하고 속도 0으로 부드럽게 멈춘다.
  void step(const A7& r, const A7& rv, bool stop, double dt) {
    const double A = prm_.max_acceleration;
    const double J = prm_.max_jerk;
    for (int i = 0; i < kN; ++i) {
      const double p = p_[i], v = v_[i], a = a_[i];
      const double vu = prm_.velocity_scale * upperVel(i, p);
      const double vl = prm_.velocity_scale * lowerVel(i, p);
      double vd = 0.0;
      if (!stop) {
        const double e = r[i] - p;
        vd = rv[i] + std::copysign(std::min(prm_.kp * std::fabs(e), std::sqrt(A * std::fabs(e))), e);
      }
      vd = std::clamp(vd, vl, vu);
      const double ev = vd - v;
      double ad = std::copysign(std::min(prm_.kv * std::fabs(ev), std::sqrt(J * std::fabs(ev))), ev);
      ad = std::clamp(ad, -A, A);
      // 속도 한계 앞에서 가속도를 미리 줄인다: 저크 J로 a를 0까지 줄이는 동안 늘어나는 속도 a^2/(2J)
      ad = std::min(ad, std::sqrt(std::max(0.0, 2.0 * J * (vu - v))));
      ad = std::max(ad, -std::sqrt(std::max(0.0, 2.0 * J * (v - vl))));
      const double j = std::clamp(prm_.ka * (ad - a), -J, J);
      p_[i] = p + v * dt + a * dt * dt / 2.0 + j * dt * dt * dt / 6.0;
      v_[i] = v + a * dt + j * dt * dt / 2.0;
      a_[i] = a + j * dt;
    }
  }

  const A7& position() const { return p_; }
  const A7& velocity() const { return v_; }
  const A7& acceleration() const { return a_; }

 private:
  Params prm_;
  A7 p_{}, v_{}, a_{};
};

// 1 ms 명령을 후방 차분해 사양 한계와 비교한다 (FCI가 명령을 검사하는 방식과 같은 뜻).
// 메모리 할당 없음. 위반은 "주기 수"(그 주기에 관절 하나라도 넘으면 1).
struct LimitMonitor {
  A7 q1{}, q2{}, q3{};  // 이전 명령 (1, 2, 3 주기 전)
  double dt1{1e-3}, dt2{1e-3};
  int filled{0};
  unsigned long n_vel{0}, n_acc{0}, n_jerk{0};
  double max_vel_ratio{0.0}, max_acc_ratio{0.0}, max_jerk_ratio{0.0};

  void reset(const A7& q) {
    q1 = q2 = q3 = q;
    filled = 3;  // 켜는 순간 정지해 있다고 본다 (첫 명령 = 지금 각도)
    n_vel = n_acc = n_jerk = 0;
    max_vel_ratio = max_acc_ratio = max_jerk_ratio = 0.0;
    dt1 = dt2 = 1e-3;
  }
  void push(const A7& q, double dt) {
    bool bv = false, ba = false, bj = false;
    for (int i = 0; i < kN; ++i) {
      const double v0 = (q[i] - q1[i]) / dt;
      const double v1 = (q1[i] - q2[i]) / dt1;
      const double v2 = (q2[i] - q3[i]) / dt2;
      const double a0 = (v0 - v1) / dt;
      const double a1 = (v1 - v2) / dt1;
      const double j0 = (a0 - a1) / dt;
      const double vr = v0 >= 0.0 ? v0 / std::max(1e-9, upperVel(i, q[i])) : v0 / std::min(-1e-9, lowerVel(i, q[i]));
      const double ar = std::fabs(a0) / kSpecDdq;
      const double jr = std::fabs(j0) / kSpecDddq;
      max_vel_ratio = std::max(max_vel_ratio, vr);
      max_acc_ratio = std::max(max_acc_ratio, ar);
      max_jerk_ratio = std::max(max_jerk_ratio, jr);
      bv = bv || vr > 1.0;
      ba = ba || ar > 1.0;
      bj = bj || jr > 1.0;
    }
    n_vel += bv;
    n_acc += ba;
    n_jerk += bj;
    q3 = q2;
    q2 = q1;
    q1 = q;
    dt2 = dt1;
    dt1 = dt;
  }
};

}  // namespace pos
}  // namespace fr3_mpc_bridge
