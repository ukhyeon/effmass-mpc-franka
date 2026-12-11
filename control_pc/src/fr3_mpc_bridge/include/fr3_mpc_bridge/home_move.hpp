// Design memo (public repo, 2026-12)
// Role: optional slow move to home when the bridge starts (home_on_activate).
// In/out: current joints -> Ruckig path to home.
// Why: real_run.sh --home-in-bridge; off by default.
// Position mode, home_on_activate (2026-11-21, controller_dev/home_bridge/). Default off.
// When the bridge is activated with home_on_activate: true it first moves to home_position with its own Ruckig<7>
// (position interface, target velocity and acceleration 0, all joints arrive together = time synchronization),
// ignoring MPC targets, and only then hands over to the normal generator. Limits are kept at or below the official
// move_to_start example (franka_example_controllers MotionGenerator, speed factor 0.2): velocity 0.4 rad/s (J1-4),
// 0.5 rad/s (J5-7), acceleration 1.0 rad/s^2, jerk about 6.7 rad/s^3 at its largest -> defaults 0.4/0.5, 1.0, 5.0.
// The velocity limit is also capped by 0.9 x the position-dependent FR3 limit at the current command and at home.
// No ROS dependency, fixed size, no allocation in step().
#pragma once

#include <algorithm>
#include <cmath>

#include <ruckig/ruckig.hpp>

#include "fr3_mpc_bridge/position_interpolator.hpp"

namespace fr3_mpc_bridge {
namespace pos {

class HomeMove {
 public:
  HomeMove() : otg_(0.001) {}

  void setLimits(const A7& vmax, double amax, double jmax) {
    vmax_ = vmax;
    amax_ = amax;
    jmax_ = jmax;
  }

  // start at q0 at rest, goal = home (already inside the joint limits, checked in on_configure)
  void start(const A7& q0, const A7& goal) {
    goal_ = goal;
    otg_.reset();
    for (int i = 0; i < kN; ++i) {
      in_.current_position[i] = q0[i];
      in_.current_velocity[i] = 0.0;
      in_.current_acceleration[i] = 0.0;
      in_.target_position[i] = goal[i];
      in_.target_velocity[i] = 0.0;
      in_.target_acceleration[i] = 0.0;
      p_[i] = q0[i];
      v_[i] = 0.0;
      a_[i] = 0.0;
    }
    braking_ = false;
    finished_ = false;
    planned_s = -1.0;
    n_errors = 0;
    last_result = 0;
  }

  // stop where it is (velocity interface, target velocity 0) within the same acceleration and jerk limits
  void brake() { braking_ = true; }

  int step(double dt) {
    otg_.delta_time = dt;
    in_.max_acceleration.fill(amax_);
    in_.max_jerk.fill(jmax_);
    if (braking_) {
      in_.control_interface = ruckig::ControlInterface::Velocity;
      in_.min_velocity = std::nullopt;
      for (int i = 0; i < kN; ++i) {
        in_.target_velocity[i] = 0.0;
        in_.target_acceleration[i] = 0.0;
        in_.max_velocity[i] = kSpecDq[i];
      }
    } else {
      in_.control_interface = ruckig::ControlInterface::Position;
      ruckig::StandardVector<double, kN> vmin{};
      for (int i = 0; i < kN; ++i) {
        const double p = in_.current_position[i];
        const double vu = std::min(vmax_[i], 0.9 * std::min(upperVel(i, p), upperVel(i, goal_[i])));
        const double vl = std::max(-vmax_[i], 0.9 * std::max(lowerVel(i, p), lowerVel(i, goal_[i])));
        in_.max_velocity[i] = std::max(vu, 1e-3);
        vmin[i] = std::min(vl, -1e-3);
        in_.target_position[i] = goal_[i];
        in_.target_velocity[i] = 0.0;
        in_.target_acceleration[i] = 0.0;
      }
      in_.min_velocity = vmin;
    }
    ruckig::Result r = otg_.update(in_, out_);
    if (r < 0) {
      ++n_errors;
      braking_ = true;  // the caller reports the failure; brake from the current state
      in_.control_interface = ruckig::ControlInterface::Velocity;
      in_.min_velocity = std::nullopt;
      for (int i = 0; i < kN; ++i) {
        in_.target_velocity[i] = 0.0;
        in_.target_acceleration[i] = 0.0;
        in_.max_velocity[i] = kSpecDq[i];
      }
      otg_.reset();
      r = otg_.update(in_, out_);
    }
    last_result = static_cast<int>(r);
    if (r >= 0) {
      if (planned_s < 0.0 && !braking_) planned_s = out_.trajectory.get_duration();
      for (int i = 0; i < kN; ++i) {
        p_[i] = out_.new_position[i];
        v_[i] = out_.new_velocity[i];
        a_[i] = out_.new_acceleration[i];
      }
      out_.pass_to_input(in_);
      finished_ = !braking_ && r == ruckig::Result::Finished;
    } else {
      for (int i = 0; i < kN; ++i) {  // last resort: hold the last command (counted)
        v_[i] = 0.0;
        a_[i] = 0.0;
        in_.current_position[i] = p_[i];
        in_.current_velocity[i] = 0.0;
        in_.current_acceleration[i] = 0.0;
      }
    }
    return last_result;
  }

  bool finished() const { return finished_; }  // at home, velocity and acceleration 0
  const A7& position() const { return p_; }
  const A7& velocity() const { return v_; }
  const A7& acceleration() const { return a_; }

  double planned_s{-1.0};  // trajectory duration from the first calculation [s]
  unsigned long n_errors{0};
  int last_result{0};

 private:
  ruckig::Ruckig<kN> otg_;
  ruckig::InputParameter<kN> in_;
  ruckig::OutputParameter<kN> out_;
  A7 vmax_{0.4, 0.4, 0.4, 0.4, 0.5, 0.5, 0.5};
  double amax_{1.0};
  double jmax_{5.0};
  A7 goal_{}, p_{}, v_{}, a_{};
  bool braking_{false};
  bool finished_{false};
};

}  // namespace pos
}  // namespace fr3_mpc_bridge
