// Design memo (public repo, 2026-12)
// Role: 1 ms joint position command from Ruckig toward the MPC plan (plan modes, velocity fit, post filter).
// In/out: target + current state -> next command within velocity / acceleration / jerk limits.
// Why: the official generator of the real runs (switch file BRIDGE_PLAN_ON).
// Position mode, trajectory_generator: ruckig (2026-11-19). 1 ms joint position command from Ruckig<7>
// (ros-humble-ruckig 0.9.2, Community). No ROS dependency, fixed size, no allocation in step().
//
// How MPC targets (about 60 Hz) are given to Ruckig:
//   - new target arrives -> goal = (clipped target angle, target velocity). Target velocity comes from the message
//     (if it has 14 values and ruckig_target_velocity = message) or from the difference of the last two targets:
//       v = (goal - previous goal) / (n * T), n = max(1, round(time between arrivals / T)), T = target_period (1/60 s)
//     (n handles dropped messages; rounding keeps arrival jitter out of v). v = 0 for the first target after a stop
//     and for joints clipped at the joint limit.
//   - target line: goal + v * (s - T), s = time since the target arrived (the target is "reached" at s = T).
//     Ruckig is given the point of this line lookahead periods after arrival (default 4, ruckig_lookahead), arrival
//     time fixed: every cycle minimum_duration = max(0, min_duration + (lookahead - 1) T - s). Ruckig recalculates
//     every cycle (current state = last output), so passing a constant minimum_duration would push the arrival back
//     every cycle and add lag. With lookahead 1 (goal itself at T) the 1 ms command could not correct small offsets
//     inside one 16.7 ms period (a T^2 / 4 = 0.7 mrad at 9.8 rad/s^2) and, with time synchronization, the slowest
//     joint delayed all joints: lag 45-62 ms in the fake-hardware test. Lookahead 4 gave 15 ms (offline_replay.cpp).
//     The next target arrives after one period and replaces the goal, so the far point is never reached.
//   - if the next target is late, the aim point keeps moving along the line (clipped to the joint limits).
//   - stop (no target for target_timeout, or before the first target): Ruckig velocity interface, target velocity 0
//     and acceleration 0 -> brakes within the acceleration and jerk limits without moving back.
// (draft 2026-11-20, noise study controller_dev/ruckig/offline/FILTER_RESIM.md) two options, both off by default:
//   - velocity_fit N (>= 3): target velocity = least-squares slope of the last N targets (time = arrival index x T,
//     index advances by n like the difference) instead of the difference of the last two. 2 = difference (old).
//   - post_filter M (>= 2): the 1 ms command is the Ruckig output passed through two causal moving averages of
//     length M (triangular window, delay M - 1 cycles). All weights are positive and sum to 1, so the command's
//     velocity, acceleration and jerk never exceed the largest values of the Ruckig output (limits are kept).
//     Filled with the reset position, so the first command is unchanged (q_d start). 0 or 1 = off (old).
// (night1202 copy, 2026-12-02, all off by default; off = the code paths above, unchanged)
//   plan_mode 1 (A1) / 2 (A2): the MPC sends a time-stamped plan (points with time, position, velocity, acceleration;
//     header.stamp = control PC time of the joint state the plan used). Plan time of point i = stamp + time_from_start_i.
//     Plan state at time t: cubic Hermite (position, velocity) between points, acceleration linear; Taylor (q, v, a) before
//     the first / after the last point. Joint-limit clipping as for the targets (clipped joint: velocity, acceleration 0).
//     A1: only when a new plan arrives, goal = plan state at stamp + plan_lead, arrival time fixed at stamp + plan_lead
//         (minimum_duration = stamp + plan_lead - now every cycle while > 1 ms). Once that time has passed and no new plan
//         came: goal moves along its line p + v (now - t_goal), acceleration 0 (as the target line of the old mode).
//     A2: every cycle goal = plan state at now + plan_lead, minimum_duration = plan_lead (arrival time moves with now).
//     Both start from the current command state (Ruckig current state = last output, as before).
//     Stale plan (no new plan for plan_stale, default 50 ms): goal = last point of the last plan, velocity 0, acceleration 0,
//     no arrival time (hold the last target). target_timeout (0.1 s, holding_/stop) works as before on the targets the
//     gateway still forwards with every plan. Before the first plan the old target-line logic is used.
//   plan_sync_none: in the plan modes only, Ruckig Synchronization::None (each joint reaches its own goal as early as its
//     limits allow; with Time a joint that needs long stretches all joints). Other branches set Time back (default).
//   plan_p0v (C4): keep only point 0 of each plan with its velocity, acceleration 0 -> the plan is the constant-velocity
//     line through point 0 (planAt with one point). The MPC plan's later points did not predict the later targets well
//     (night1202/REPORT.md C4: 100 ms ahead p95 59 mrad vs 18 mrad for this line).
//   ma60 (B): the 1 ms command is the Ruckig output through a 16.7 ms moving average (17 taps, end taps 0.8333, sum 1,
//     all weights positive -> velocity / acceleration / jerk never exceed the Ruckig output's). Delay 8 cycles, zeros at
//     60 / 120 / 180 Hz (-72 / -60 / -52 dB). Replaces post_filter (both on = configuration error in the controller).
// Limits: velocity = position-dependent FR3 limit (libfranka formulas, position_interpolator.hpp) x velocity_scale,
//         the smaller of the values at the current command and at the goal; acceleration and jerk from parameters.
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

#include <ruckig/ruckig.hpp>

#include "fr3_mpc_bridge/position_interpolator.hpp"

namespace fr3_mpc_bridge {
namespace pos {

struct RuckigParams {
  double velocity_scale{0.9};
  double max_acceleration{9.8};
  double max_jerk{4000.0};
  double min_duration{1.0 / 60.0};
  double target_period{1.0 / 60.0};
  double target_timeout{0.1};
  int lookahead{1};               // goal = point on the target line lookahead periods after arrival (1 = the target itself)
  bool diff_acceleration{false};  // target acceleration from differences of target velocities (false = 0)
  double extrapolation_limit{-1.0};  // [s] after the last target; < 0 = no limit. When the aim time would pass it,
                                     // aim at the line point at this time with velocity 0 (stop there)
  int velocity_fit{2};               // targets used for the velocity (2 = difference, 3..kMaxFit = least squares)
  int post_filter{0};                // triangular moving average length in cycles (0/1 = off, 2..kMaxPost)
  int plan_mode{0};                  // (night1202) 0 off, 1 A1, 2 A2
  double plan_lead{0.017};           // (night1202) [s]
  double plan_stale{0.05};           // (night1202) [s] no new plan for this long -> hold the last plan point
  bool ma60{false};                  // (night1202) B: 16.7 ms moving average of the command
  bool plan_sync_none{false};        // (night1202) plan modes only: Ruckig Synchronization::None (joints independent)
  bool plan_p0v{false};              // (night1202 C4) plan modes: use only point 0 (position + velocity), acceleration 0
};
constexpr int kMaxPlan = 16;
constexpr int kMa = 17;
// (night1202) one plan, fixed size (no allocation when copied)
struct Plan {
  double stamp{0.0};                 // [s] control PC clock
  int n{0};
  double tfs[kMaxPlan]{};
  A7 q[kMaxPlan]{}, v[kMaxPlan]{}, a[kMaxPlan]{};
  uint64_t seq{0};
};
constexpr int kMaxFit = 8;
constexpr int kMaxPost = 20;

class RuckigGenerator {
 public:
  RuckigGenerator() : otg_(0.001) {}

  void setParams(const RuckigParams& p) { prm_ = p; }

  void reset(const A7& q) {
    for (int i = 0; i < kN; ++i) {
      in_.current_position[i] = q[i];
      in_.current_velocity[i] = 0.0;
      in_.current_acceleration[i] = 0.0;
      in_.target_position[i] = q[i];
      in_.target_velocity[i] = 0.0;
      in_.target_acceleration[i] = 0.0;
      p_[i] = q[i];
      v_[i] = 0.0;
      a_[i] = 0.0;
      goal_[i] = q[i];
      goal_v_[i] = 0.0;
      goal_a_[i] = 0.0;
      prev_goal_[i] = q[i];
      ps_[i] = q[i];
      for (int k = 0; k < kMaxPost; ++k) {
        box1_[k][i] = q[i];
        box2_[k][i] = q[i];
      }
    }
    const double m = prm_.post_filter;
    for (int i = 0; i < kN; ++i) {
      sum1_[i] = m * q[i];
      sum2_[i] = m * q[i];
    }
    post_idx_ = 0;
    for (int k = 0; k < kMa; ++k) ma_buf_[k] = q;
    ma_idx_ = 0;
    pm_ = q;
    have_plan_ = false;
    plan_new_ = false;
    plan_age_ = 1e9;
    fit_n_ = 0;
    fit_t_ = 0.0;
    have_prev_ = false;
    since_target_ = 0.0;
    last_calc_us = 0.0;
    max_calc_us = 0.0;
    sum_calc_us = 0.0;
    n_calc = 0;
    n_errors = 0;
    last_result = 0;
    last_error_code = 0;
  }

  // A new target arrived (already clipped to [lo, hi]). vel = message velocity or nullptr (use difference).
  // elapsed = time since the previous accepted target, after_stop = the bridge was stopped before this target.
  void setTarget(const A7& goal, const A7* vel, double elapsed, bool after_stop, const A7& lo, const A7& hi) {
    const double T = prm_.target_period;
    const bool use_diff = have_prev_ && !after_stop && elapsed <= prm_.target_timeout;
    const double n = std::max(1.0, std::round(elapsed / T));
    // least-squares history (velocity_fit >= 3): restart after a stop or a long gap, like the difference
    if (!use_diff) {
      fit_n_ = 0;
      fit_t_ = 0.0;
    } else {
      fit_t_ += n * T;
    }
    if (prm_.velocity_fit >= 3) {
      if (fit_n_ == prm_.velocity_fit) {
        for (int k = 1; k < fit_n_; ++k) {
          fit_time_[k - 1] = fit_time_[k];
          fit_goal_[k - 1] = fit_goal_[k];
        }
        --fit_n_;
      }
      fit_time_[fit_n_] = fit_t_;
      fit_goal_[fit_n_] = goal;
      ++fit_n_;
    }
    for (int i = 0; i < kN; ++i) {
      double v = 0.0;
      if (vel != nullptr) {
        v = (*vel)[i];
      } else if (use_diff && prm_.velocity_fit >= 3 && fit_n_ >= 2) {
        double st = 0.0, stt = 0.0, sy = 0.0, sty = 0.0;
        for (int k = 0; k < fit_n_; ++k) {
          st += fit_time_[k];
          stt += fit_time_[k] * fit_time_[k];
          sy += fit_goal_[k][i];
          sty += fit_time_[k] * fit_goal_[k][i];
        }
        const double den = fit_n_ * stt - st * st;
        v = den > 1e-12 ? (fit_n_ * sty - st * sy) / den : 0.0;
      } else if (use_diff) {
        v = (goal[i] - prev_goal_[i]) / (n * T);
      }
      if (goal[i] <= lo[i] || goal[i] >= hi[i]) {
        v = 0.0;  // clipped at the joint limit: arrive at rest
      }
      double a = 0.0;
      if (prm_.diff_acceleration && use_diff && vel == nullptr) {
        a = (v - goal_v_[i]) / (n * T);
        a = std::clamp(a, -0.9 * prm_.max_acceleration, 0.9 * prm_.max_acceleration);
      }
      goal_[i] = goal[i];
      goal_v_[i] = v;
      goal_a_[i] = (goal[i] <= lo[i] || goal[i] >= hi[i]) ? 0.0 : a;
      prev_goal_[i] = goal[i];
    }
    have_prev_ = true;
    since_target_ = 0.0;
  }

  // One control cycle. stop = brake to zero velocity. Returns the Ruckig result code (>= 0 ok).
  int step(bool stop, double dt, const A7& lo, const A7& hi) {
    since_target_ += dt;
    otg_.delta_time = dt;
    in_.max_acceleration.fill(prm_.max_acceleration);
    in_.max_jerk.fill(prm_.max_jerk);
    if (stop) {
      in_.control_interface = ruckig::ControlInterface::Velocity;
      in_.minimum_duration = std::nullopt;
      for (int i = 0; i < kN; ++i) {
        in_.target_velocity[i] = 0.0;
        in_.target_acceleration[i] = 0.0;
        in_.max_velocity[i] = kSpecDq[i];
      }
      in_.min_velocity = std::nullopt;
    } else if (prm_.plan_mode != 0 && have_plan_) {
      stepPlan(lo, hi);
    } else {
      if (prm_.plan_mode != 0) in_.synchronization = ruckig::Synchronization::Time;   // (night1202) back to the default
      in_.control_interface = ruckig::ControlInterface::Position;
      // target line: goal + v (s - T) for s = time since arrival; aim at the point lookahead periods after arrival,
      // or at the current point of the line once that time has passed
      double t_aim = std::max(since_target_, prm_.lookahead * prm_.target_period);
      bool stop_at_limit = false;
      if (prm_.extrapolation_limit >= 0.0 && t_aim > prm_.extrapolation_limit) {
        t_aim = std::max(prm_.extrapolation_limit, prm_.target_period);
        stop_at_limit = true;
      }
      const double extra = t_aim - prm_.target_period;
      ruckig::StandardVector<double, kN> vmin{};
      for (int i = 0; i < kN; ++i) {
        double tp = goal_[i] + goal_v_[i] * extra;
        double ta = stop_at_limit ? 0.0 : goal_a_[i];
        double tv = stop_at_limit ? 0.0 : goal_v_[i];
        if (tp <= lo[i]) { tp = lo[i]; tv = 0.0; ta = 0.0; }
        if (tp >= hi[i]) { tp = hi[i]; tv = 0.0; ta = 0.0; }
        const double p = in_.current_position[i];
        const double vu = prm_.velocity_scale * std::min(upperVel(i, p), upperVel(i, tp));
        const double vl = prm_.velocity_scale * std::max(lowerVel(i, p), lowerVel(i, tp));
        in_.max_velocity[i] = std::max(vu, 1e-3);
        vmin[i] = std::min(vl, -1e-3);
        in_.target_position[i] = tp;
        in_.target_velocity[i] = std::clamp(tv, vmin[i], in_.max_velocity[i]);
        in_.target_acceleration[i] = std::clamp(ta, -0.9 * prm_.max_acceleration, 0.9 * prm_.max_acceleration);
      }
      in_.min_velocity = vmin;
      const double md = prm_.min_duration + (t_aim - prm_.target_period) - since_target_;
      if (md > 0.0) {
        in_.minimum_duration = md;
      } else {
        in_.minimum_duration = std::nullopt;
      }
    }
    const auto t0 = std::chrono::steady_clock::now();
    ruckig::Result r = otg_.update(in_, out_);
    if (r < 0) {
      // fallback: brake with the velocity interface (counted). Keep the failing input for diagnosis (copy, no alloc).
      ++n_errors;
      last_error_code = static_cast<int>(r);
      last_error_input = in_;
      in_.control_interface = ruckig::ControlInterface::Velocity;
      in_.minimum_duration = std::nullopt;
      in_.min_velocity = std::nullopt;
      for (int i = 0; i < kN; ++i) {
        in_.target_velocity[i] = 0.0;
        in_.target_acceleration[i] = 0.0;
        in_.max_velocity[i] = kSpecDq[i];
      }
      // (2026-11-20) force a new calculation from the given current state. Without this, two failures in a row give
      // the same fallback input as the cached one and Ruckig advances the old trajectory by 2 dt in one cycle
      // (velocity x2 for one cycle). controller_dev/ruckig/offline/noise_1120/NOISE_FIX_1120.md
      otg_.reset();
      r = otg_.update(in_, out_);
    }
    const auto t1 = std::chrono::steady_clock::now();
    last_calc_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
    max_calc_us = std::max(max_calc_us, last_calc_us);
    sum_calc_us += last_calc_us;
    ++n_calc;
    last_result = static_cast<int>(r);
    if (r >= 0) {
      for (int i = 0; i < kN; ++i) {
        p_[i] = out_.new_position[i];
        v_[i] = out_.new_velocity[i];
        a_[i] = out_.new_acceleration[i];
      }
      out_.pass_to_input(in_);
    } else {
      // last resort: keep the last command (an abrupt stop; should not happen, counted in n_errors)
      for (int i = 0; i < kN; ++i) {
        v_[i] = 0.0;
        a_[i] = 0.0;
        in_.current_position[i] = p_[i];
        in_.current_velocity[i] = 0.0;
        in_.current_acceleration[i] = 0.0;
      }
    }
    smooth();
    return last_result;
  }

  // command = filtered output when post_filter >= 2, else the Ruckig output (old behaviour); (night1202) ma60 -> pm_
  const A7& position() const { return prm_.ma60 ? pm_ : prm_.post_filter >= 2 ? ps_ : p_; }

  // (night1202) a new plan arrived (already checked: n >= 1, finite). now = control PC clock [s].
  void setPlan(const Plan& p, double now) {
    plan_ = p;
    if (prm_.plan_p0v && plan_.n > 0) {
      plan_.n = 1;
      for (int i = 0; i < kN; ++i) plan_.a[0][i] = 0.0;
    }
    have_plan_ = true;
    plan_new_ = true;
    plan_age_ = 0.0;
    now_ = now;
    ++n_plans;
  }
  // (night1202) every cycle before step(): control PC clock of this cycle
  void setNow(double now, double dt) {
    now_ = now;
    plan_age_ += dt;
  }
  unsigned long n_plans{0}, n_plan_cycles{0}, n_plan_stale{0}, n_plan_arrival{0}, n_plan_past{0};
  double lastDuration() const { return out_.trajectory.get_duration(); }   // (night1202) diagnostics
  double max_plan_age{0.0};
  const A7& ruckigPosition() const { return p_; }
  const A7& velocity() const { return v_; }
  const A7& acceleration() const { return a_; }

  double last_calc_us{0.0};
  double max_calc_us{0.0};
  double sum_calc_us{0.0};
  unsigned long n_calc{0};
  unsigned long n_errors{0};
  int last_result{0};
  int last_error_code{0};
  ruckig::InputParameter<kN> last_error_input;

 private:
  RuckigParams prm_;
  ruckig::Ruckig<kN> otg_;
  ruckig::InputParameter<kN> in_;
  ruckig::OutputParameter<kN> out_;
  A7 p_{}, v_{}, a_{};
  A7 goal_{}, goal_v_{}, goal_a_{}, prev_goal_{};
  // velocity_fit history
  double fit_time_[kMaxFit]{};
  A7 fit_goal_[kMaxFit]{};
  int fit_n_{0};
  double fit_t_{0.0};
  // post_filter: two running-sum boxes (fixed size, no allocation)
  A7 box1_[kMaxPost]{}, box2_[kMaxPost]{};
  A7 sum1_{}, sum2_{}, ps_{};
  int post_idx_{0};

  void smooth() {
    if (prm_.ma60) {
      // 17 taps: newest and oldest weight 0.8333, the 15 between 1, divided by 16.6667 (= 1000 / 60)
      ma_buf_[ma_idx_] = p_;
      constexpr double we = (1000.0 / 60.0 - 15.0) / 2.0;
      constexpr double norm = 1000.0 / 60.0;
      const int newest = ma_idx_, oldest = (ma_idx_ + 1) % kMa;
      for (int i = 0; i < kN; ++i) {
        double s = 0.0;
        for (int k = 0; k < kMa; ++k) s += ma_buf_[k][i];
        s += (we - 1.0) * (ma_buf_[newest][i] + ma_buf_[oldest][i]);
        pm_[i] = s / norm;
      }
      ma_idx_ = oldest;
      return;
    }
    const int m = prm_.post_filter;
    if (m < 2) return;
    for (int i = 0; i < kN; ++i) {
      sum1_[i] += p_[i] - box1_[post_idx_][i];
      box1_[post_idx_][i] = p_[i];
      const double b1 = sum1_[i] / m;
      sum2_[i] += b1 - box2_[post_idx_][i];
      box2_[post_idx_][i] = b1;
      ps_[i] = sum2_[i] / m;
    }
    post_idx_ = (post_idx_ + 1) % m;
  }
  bool have_prev_{false};
  double since_target_{0.0};

  // ---- (night1202) plan following and ma60
  A7 ma_buf_[kMa]{};
  A7 pm_{};
  int ma_idx_{0};
  Plan plan_;
  bool have_plan_{false};
  bool plan_new_{false};
  double plan_age_{1e9};
  double now_{0.0};
  double a1_t_{0.0};                 // A1: goal time (stamp + plan_lead)
  A7 a1_p_{}, a1_v_{}, a1_a_{};      // A1: plan state at that time

  // plan state at time t (control PC clock)
  void planAt(double t, A7& q, A7& v, A7& a) const {
    const Plan& P = plan_;
    const double t0 = P.stamp + P.tfs[0], tn = P.stamp + P.tfs[P.n - 1];
    if (P.n == 1 || t <= t0 || t >= tn) {
      const int k = (P.n == 1 || t <= t0) ? 0 : P.n - 1;
      const double h = t - (P.stamp + P.tfs[k]);
      for (int i = 0; i < kN; ++i) {
        q[i] = P.q[k][i] + P.v[k][i] * h + 0.5 * P.a[k][i] * h * h;
        v[i] = P.v[k][i] + P.a[k][i] * h;
        a[i] = P.a[k][i];
      }
      return;
    }
    int k = 0;
    while (k < P.n - 2 && t >= P.stamp + P.tfs[k + 1]) ++k;
    const double h = P.tfs[k + 1] - P.tfs[k];
    const double u = (t - (P.stamp + P.tfs[k])) / h;
    const double u2 = u * u, u3 = u2 * u;
    const double h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u, h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
    const double d00 = 6 * u2 - 6 * u, d10 = 3 * u2 - 4 * u + 1, d01 = -6 * u2 + 6 * u, d11 = 3 * u2 - 2 * u;
    for (int i = 0; i < kN; ++i) {
      q[i] = h00 * P.q[k][i] + h10 * h * P.v[k][i] + h01 * P.q[k + 1][i] + h11 * h * P.v[k + 1][i];
      v[i] = (d00 * P.q[k][i] + d01 * P.q[k + 1][i]) / h + d10 * P.v[k][i] + d11 * P.v[k + 1][i];
      a[i] = (1.0 - u) * P.a[k][i] + u * P.a[k + 1][i];
    }
  }

  // goal (tp, tv, ta) -> Ruckig input with the same clipping and limits as the target-line branch
  void setGoal(const A7& tp_in, const A7& tv_in, const A7& ta_in, const A7& lo, const A7& hi) {
    ruckig::StandardVector<double, kN> vmin{};
    for (int i = 0; i < kN; ++i) {
      double tp = tp_in[i], tv = tv_in[i], ta = ta_in[i];
      if (tp <= lo[i]) { tp = lo[i]; tv = 0.0; ta = 0.0; }
      if (tp >= hi[i]) { tp = hi[i]; tv = 0.0; ta = 0.0; }
      const double p = in_.current_position[i];
      const double vu = prm_.velocity_scale * std::min(upperVel(i, p), upperVel(i, tp));
      const double vl = prm_.velocity_scale * std::max(lowerVel(i, p), lowerVel(i, tp));
      in_.max_velocity[i] = std::max(vu, 1e-3);
      vmin[i] = std::min(vl, -1e-3);
      in_.target_position[i] = tp;
      in_.target_velocity[i] = std::clamp(tv, vmin[i], in_.max_velocity[i]);
      in_.target_acceleration[i] = std::clamp(ta, -0.9 * prm_.max_acceleration, 0.9 * prm_.max_acceleration);
    }
    in_.min_velocity = vmin;
  }

  void stepPlan(const A7& lo, const A7& hi) {
    in_.control_interface = ruckig::ControlInterface::Position;
    in_.synchronization = prm_.plan_sync_none ? ruckig::Synchronization::None : ruckig::Synchronization::Time;
    ++n_plan_cycles;
    max_plan_age = std::max(max_plan_age, plan_age_);
    A7 q{}, v{}, a{};
    if (plan_age_ > prm_.plan_stale) {
      // stale: hold the last point of the last plan (velocity 0, acceleration 0), no arrival time
      ++n_plan_stale;
      const int k = plan_.n - 1;
      for (int i = 0; i < kN; ++i) { q[i] = plan_.q[k][i]; v[i] = 0.0; a[i] = 0.0; }
      setGoal(q, v, a, lo, hi);
      in_.minimum_duration = std::nullopt;
      plan_new_ = false;
      return;
    }
    if (prm_.plan_mode == 1) {
      if (plan_new_) {
        a1_t_ = plan_.stamp + prm_.plan_lead;
        planAt(a1_t_, a1_p_, a1_v_, a1_a_);
        plan_new_ = false;
      }
      const double md = a1_t_ - now_;
      if (md > 0.001) {
        setGoal(a1_p_, a1_v_, a1_a_, lo, hi);
        in_.minimum_duration = md;
        ++n_plan_arrival;
      } else {
        // past the goal time: goal moves along its line, acceleration 0
        const double h = -md;
        for (int i = 0; i < kN; ++i) { q[i] = a1_p_[i] + a1_v_[i] * h; v[i] = a1_v_[i]; a[i] = 0.0; }
        setGoal(q, v, a, lo, hi);
        in_.minimum_duration = std::nullopt;
        ++n_plan_past;
      }
      return;
    }
    // A2
    plan_new_ = false;
    planAt(now_ + prm_.plan_lead, q, v, a);
    setGoal(q, v, a, lo, hi);
    in_.minimum_duration = prm_.plan_lead > 0.001 ? std::optional<double>(prm_.plan_lead) : std::nullopt;
  }
};

}  // namespace pos
}  // namespace fr3_mpc_bridge
