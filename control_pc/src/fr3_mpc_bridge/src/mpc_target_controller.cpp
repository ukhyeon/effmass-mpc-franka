// Design memo (public repo, 2026-12)
// Role: the bridge: a 1 kHz ros2_control controller that takes the 60 Hz MPC trajectory and sends joint position commands to the FR3 (Ruckig plan mode A2 in the official setting).
// In/out: /mpc/joint_trajectory (via the gateway) + robot state -> joint position commands; debug topics.
// Why: the robot needs smooth 1 kHz commands within its limits; walkthrough in control_pc/docs/BRIDGE_WALKTHROUGH.md.
// MPC 목표 추종 컨트롤러 (초안). 설명은 ~/franka_ws/NOTES_controller.md 참고.
#include "fr3_mpc_bridge/mpc_target_controller.hpp"

#include <franka/robot_state.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <string>
#include <vector>

namespace fr3_mpc_bridge {

namespace {

// FR3 사양 한계값.
// 출처: https://frankarobotics.github.io/docs/robot_specifications.html
//       "Limits for Franka Research 3 (FR3)" > "Joint-space limits" (2026-11-18에 읽음)
// 설정 파일 값이 이것보다 크면 이 값으로 잘라 쓴다.
constexpr Array7 kSpecQMin = {-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508};  // rad
constexpr Array7 kSpecQMax = {2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508};       // rad
constexpr Array7 kSpecDqMax = {2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};                     // rad/s
constexpr Array7 kSpecTauMax = {87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};                    // Nm
constexpr Array7 kSpecDtauMax = {1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0};     // Nm/s

constexpr int kDebugSize = 86;  // debug 토픽 길이 (배치는 publishDebug() 참고)

// x를 [-limit, +limit]로 자른다. 잘렸으면 clipped=true.
inline double clampSym(double x, double limit, bool& clipped) {
  if (x > limit) { clipped = true; return limit; }
  if (x < -limit) { clipped = true; return -limit; }
  return x;
}

}  // namespace

// ---------------------------------------------------------------------------
// 어떤 인터페이스를 쓰는가: 명령은 관절 7개의 effort(토크) 또는 position(위치 방식),
// 상태는 position·velocity (+ 위치 방식에서 use_robot_time이면 robot_time)
// ---------------------------------------------------------------------------
controller_interface::InterfaceConfiguration
MpcTargetController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  const std::string kind = position_mode_ ? "/position" : "/effort";
  for (int i = 1; i <= kNumJoints; ++i) {
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + kind);
  }
  return config;
}

controller_interface::InterfaceConfiguration
MpcTargetController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= kNumJoints; ++i) {
    // 순서 중요: state_interfaces_[2*i] = position, [2*i+1] = velocity
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/position");
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/velocity");
  }
  // 위치 방식: 공식 joint_position_example_controller처럼 로봇 시각을 읽어 시간 기준으로 쓴다.
  // 순서 중요: state_interfaces_[14] = robot_time
  if (position_mode_ && use_robot_time_) {
    config.names.push_back(arm_prefix_ + robot_type_ + "/robot_time");
  }
  // 위치 방식 + 로봇 시계 + initial_command_from_q_d: 첫 명령을 로봇의 q_d에서 시작하려고 robot_state도 읽는다.
  // 순서 중요: state_interfaces_[15] = robot_state (franka_hardware가 franka::RobotState 주소를 double 비트로 내보냄)
  if (use_q_d_init_) {
    config.names.push_back(arm_prefix_ + robot_type_ + "/robot_state");
  }
  return config;
}

// ---------------------------------------------------------------------------
// update(): 1 kHz로 불린다. 여기서는 메모리 할당, 화면 출력, 잠금 대기를 하지 않는다.
// ---------------------------------------------------------------------------
controller_interface::return_type MpcTargetController::update(const rclcpp::Time& time,
                                                              const rclcpp::Duration& period) {
  double dt = period.seconds();
  if (position_mode_) {
    // 시간 기준 (공식 joint_position_example_controller 참고).
    // 로봇은 명령이 정확히 1 ms 간격이라고 보고 차분해 속도·가속도·저크를 검사한다.
    // 그래서 흔들리는 컴퓨터 시계(period)로 적분하면 안 된다(가짜 HW에서 ±15 us 흔들림 → 저크 수만 rad/s^3).
    //  - use_robot_time: 로봇 시각의 차이 (주기를 놓치면 2 ms 이상 늘어나고, 명령도 그만큼 앞으로 간다)
    //  - 아니면(가짜 HW, Gazebo): 고정 주기 = 1 / update_rate (공식 예제의 trajectory_period_)
    if (use_robot_time_) {
      const double rt = state_interfaces_[2 * kNumJoints].get_value();
      dt = robot_time_started_ ? rt - last_robot_time_ : fixed_period_;
      last_robot_time_ = rt;
      robot_time_started_ = true;
    } else {
      dt = fixed_period_;
    }
  }
  if (!(dt > 0.0) || dt > 0.01) {
    dt = 0.001;  // 첫 주기(0)나 이상한 값이면 정상 주기로 본다
  }
  last_dt_ = dt;
  ++update_count_;

  const bool state_ok = readState();  // 1. 상태 읽기
  if (!state_ok && !position_mode_) {
    writeCommand();            //    (토크 방식) 상태가 이상하면 지난 토크를 그대로 유지
    publishDebug(time);
    return controller_interface::return_type::OK;
  }
  // (위치 방식, 2026-11-19 수정) 생성기(추종기, Ruckig)는 측정값을 쓰지 않는다. 상태 값이 NaN인 주기에도
  // 자기 상태로 다음 명령을 이어서 낸다(전에는 직전 명령을 다시 내서 1 ms 동안 명령 속도가 0으로 꺾였다).
  // NaN이 bad_state_stop_cycles 주기 이어지면 끊김과 같이 멈춤 상태로 바꿔 한계 안에서 감속해 세운다.
  bad_state_run_ = state_ok ? 0 : bad_state_run_ + 1;
  if (q_d_init_pending_) {
    initFromRobotQd();         // (위치 방식, 실물) 켠 뒤 첫 주기: 생성기를 로봇의 q_d에서 시작
  }
  // (위치 방식, home_on_activate, 2026-11-21) 켠 뒤 home 으로 먼저 간다. 그동안 목표는 버리고 명령은 home 생성기가 낸다.
  if (home_start_pending_ || home_active_) {
    updateHome(dt, state_ok);
    if (home_active_) {
      writeCommand();
      publishDebug(time);
      return controller_interface::return_type::OK;
    }
  }
  updateReference(dt);         // 2. 목표를 1 ms 단위로 잇기
  if (position_mode_ && bad_state_run_ >= bad_state_stop_cycles_) {
    if (bad_state_run_ == bad_state_stop_cycles_) {
      ++bad_state_stop_events_;  // NaN이 이어지는 동안 한 번만 센다
    }
    if (!holding_) {  // NaN이 이어지는 동안 새 목표가 와도 멈춤 상태로 둔다
      holding_ = true;
      q_ref_ = cmdPosition();
      seg_start_ = q_ref_;
      seg_goal_ = q_ref_;
    }
  }
  if (position_mode_ && use_ruckig_ && ruckig_params_.plan_mode != 0) {
    // (night1202) plan following: this cycle's control PC clock, and a new plan if one arrived (try_lock, no wait)
    ruckig_.setNow(time.seconds(), dt);
    const pos::Plan* pl = plan_buffer_.readFromRT();
    if (pl != nullptr && pl->seq != last_plan_seq_) {
      last_plan_seq_ = pl->seq;
      ruckig_.setPlan(*pl, time.seconds());
    }
  }
  if (position_mode_) {
    computePosition(dt);       // 3'. 1 ms 관절 각도 명령 (속도·가속도·저크 한계 안)
  } else {
    computeTorque(dt);         // 3. 토크 계산 (+ 보호 장치)
  }
  writeCommand();              // 4. 적기
  publishDebug(time);
  return controller_interface::return_type::OK;
}

// (위치 방식, 실물) 켠 뒤 첫 update에서 생성기를 로봇이 마지막으로 받은 명령 각도 q_d에서 시작한다 (2026-11-19).
// on_activate의 측정 각도로 시작하면 로봇의 q_d와 수 µrad 차이가 첫 1 ms 계단이 된다(실물 ① 기록: 4.6 µrad -> 저크
// 비율 0.918). libfranka 예제처럼 제어 루프 첫 주기의 robot_state.q_d를 쓴다. franka_hardware의 위치 명령 초기값은
// robot_state.q(측정)라서 명령 인터페이스 값으로는 q_d를 얻을 수 없다(franka_hardware_interface.cpp:209-210).
// robot_state를 읽을 수 없거나 값이 NaN이면 on_activate의 측정 각도를 그대로 쓴다(q_d_init_fallbacks_).
void MpcTargetController::initFromRobotQd() {
  q_d_init_pending_ = false;
  const double raw = state_interfaces_[2 * kNumJoints + 1].get_value();
  const franka::RobotState* rs = nullptr;
  static_assert(sizeof(rs) == sizeof(raw), "pointer and double must have the same size");
  std::memcpy(&rs, &raw, sizeof(rs));
  if (rs == nullptr) {
    ++q_d_init_fallbacks_;
    return;
  }
  Array7 qd{};
  for (int i = 0; i < kNumJoints; ++i) {
    qd[i] = rs->q_d[i];
    if (!std::isfinite(qd[i])) {
      ++q_d_init_fallbacks_;
      return;
    }
  }
  double diff = 0.0;
  for (int i = 0; i < kNumJoints; ++i) {
    diff = std::max(diff, std::fabs(qd[i] - cmdPosition()[i]));
  }
  q_d_init_diff_ = diff;
  ++q_d_init_done_;
  tracker_.reset(qd);
  ruckig_.reset(qd);
  monitor_.reset(qd);
  q_ref_ = qd;
  seg_start_ = qd;
  seg_goal_ = qd;
  latest_target_ = qd;
}

// (위치 방식, home_on_activate) home 이동 (2026-11-21, controller_dev/home_bridge/) ------------------------
// 켠 뒤 첫 주기(q_d 초기화 뒤)에 지금 명령 위치에서 home_position 으로 Ruckig(home_move.hpp)로 간다. 그동안 들어온 목표는
// 번호만 읽고 버린다(home_ignored_). 도착 = 생성기 끝(속도·가속도 0) + 측정 오차 <= home_position_tolerance +
// 측정 속도 <= home_velocity_tolerance 가 home_settle_cycles 주기 이어짐. 시작할 때 이미 허용치 안이면 움직이지 않고 바로 도착.
// 도착하면 보통 생성기를 home 명령 위치에서 정지 상태로 다시 시작한다(그 뒤 첫 목표는 "멈춘 뒤 첫 목표"로 속도 0 출발).
// 실패(시간 초과, Ruckig 오류, 상태 NaN 이어짐, 사양 한계 넘음)면 그 자리에서 감속해 서고 목표를 계속 버린다.
// 로그는 실시간 쪽에서 쓰지 않는다: home_state_ 등 atomic 값을 homeLog()(벽시계 타이머, 실행기 스레드)가 읽어 남긴다.
void MpcTargetController::updateHome(double dt, bool state_ok) {
  const Target* target = target_buffer_.readFromRT();
  if (target != nullptr && target->seq != last_seq_) {
    last_seq_ = target->seq;  // 버린다: 도착 뒤에는 이 번호보다 새 목표만 받는다
    home_ignored_.fetch_add(1, std::memory_order_relaxed);
  }
  if (home_start_pending_) {
    home_start_pending_ = false;
    const Array7 start = cmdPosition();  // q_d 초기화 뒤의 명령 위치 (가짜 HW 는 켤 때 측정 각도)
    double err = 0.0, vel = 0.0;
    for (int i = 0; i < kNumJoints; ++i) {
      err = std::max(err, std::fabs(start[i] - home_q_[i]));
      vel = std::max(vel, std::fabs(dq_[i]));
    }
    home_start_err_.store(err);
    home_mon_before_ = monitor_.n_vel + monitor_.n_acc + monitor_.n_jerk;
    home_elapsed_ = 0.0;
    home_settle_ = 0;
    if (state_ok && err <= home_pos_tol_ && vel <= home_vel_tol_) {
      home_end_err_.store(err);
      home_end_vel_.store(vel);
      home_time_.store(0.0);
      home_state_.store(kHomeAlready);  // 움직이지 않음. 보통 생성기는 지금 명령 위치에서 그대로 시작
      return;
    }
    home_.start(start, home_q_);
    home_active_ = true;
    home_state_.store(kHomeMoving);
  }
  home_elapsed_ += dt;
  home_.step(dt);
  monitor_.push(home_.position(), dt);
  if (home_state_.load(std::memory_order_relaxed) != kHomeMoving) {
    return;  // 실패: 감속해 선 뒤 그 자리 유지, 목표는 계속 버림
  }
  int reason = 0;
  if (home_.n_errors > 0) reason = 2;
  else if (bad_state_run_ >= bad_state_stop_cycles_) reason = 3;
  else if (monitor_.n_vel + monitor_.n_acc + monitor_.n_jerk > home_mon_before_) reason = 4;
  else if (home_elapsed_ > home_timeout_) reason = 1;
  if (reason != 0) {
    home_.brake();
    home_fail_reason_.store(reason);
    home_time_.store(home_elapsed_);
    home_state_.store(kHomeFailed);
    return;
  }
  if (home_.planned_s >= 0.0) home_planned_.store(home_.planned_s, std::memory_order_relaxed);
  if (!home_.finished()) return;
  double err = 0.0, vel = 0.0;
  for (int i = 0; i < kNumJoints; ++i) {
    err = std::max(err, std::fabs(q_[i] - home_q_[i]));
    vel = std::max(vel, std::fabs(dq_[i]));
  }
  home_settle_ = (state_ok && err <= home_pos_tol_ && vel <= home_vel_tol_) ? home_settle_ + 1 : 0;
  if (home_settle_ < home_settle_cycles_) return;
  // 도착: 보통 생성기를 home 명령 위치(속도·가속도 0)에서 다시 시작. monitor_ 는 이어서 센다(차분이 끊기지 않게).
  const Array7 p = home_.position();
  tracker_.reset(p);
  ruckig_.reset(p);
  q_ref_ = p;
  seg_start_ = p;
  seg_goal_ = p;
  latest_target_ = p;
  dq_ref_.fill(0.0);
  seg_elapsed_ = 0.0;
  time_since_target_ = 0.0;
  have_target_ = false;
  holding_ = true;
  home_active_ = false;
  home_end_err_.store(err);
  home_end_vel_.store(vel);
  home_time_.store(home_elapsed_);
  home_state_.store(kHomeArrived);
}

// (home_on_activate) 벽시계 타이머(50 ms, 실시간 아님)에서 상태가 바뀌었을 때 한 줄씩 남긴다.
// run_real_step3.sh --home-in-bridge 가 launch.log 에서 "home arrived" / "home failed" 를 찾는다.
void MpcTargetController::homeLog() {
  const int st = home_state_.load();
  if (st == home_logged_) return;
  auto log = get_node()->get_logger();
  if (st == kHomeMoving) {
    const double pl = home_planned_.load();
    if (pl < 0.0) return;  // 첫 계산 뒤 계획 시간이 나오면 남긴다
    RCLCPP_INFO(log, "home: moving to home pose (max |cmd - home| %.4f rad, planned %.2f s, vmax J1-4 %.2f J5-7 %.2f, amax %.2f, jmax %.1f)",
                home_start_err_.load(), pl, home_vmax_[0], home_vmax_[4], home_amax_, home_jmax_);
  } else if (st == kHomeAlready) {
    RCLCPP_INFO(log, "home arrived: already at home pose, no move (max |cmd - home| %.2e rad <= %.4f, max |dq| %.2e), targets ignored %lu",
                home_start_err_.load(), home_pos_tol_, home_end_vel_.load(), home_ignored_.load());
  } else if (st == kHomeArrived) {
    if (home_logged_ == kHomeOff) {
      RCLCPP_INFO(log, "home: moving to home pose (max |cmd - home| %.4f rad, planned %.2f s)", home_start_err_.load(),
                  home_planned_.load());
    }
    RCLCPP_INFO(log, "home arrived: after %.2f s (planned %.2f s), max |q - home| %.2e rad, max |dq| %.2e rad/s, targets ignored %lu",
                home_time_.load(), home_planned_.load(), home_end_err_.load(), home_end_vel_.load(), home_ignored_.load());
  } else if (st == kHomeFailed) {
    static const char* kWhy[] = {"?", "timeout", "ruckig error", "state NaN", "spec limit exceeded"};
    const int r = home_fail_reason_.load();
    RCLCPP_ERROR(log, "home failed: %s after %.2f s (home_timeout %.1f s) -> braking, targets ignored (%lu so far)",
                 kWhy[(r >= 1 && r <= 4) ? r : 0], home_time_.load(), home_timeout_, home_ignored_.load());
  }
  home_logged_ = st;
}

// 1. 상태 읽기 ---------------------------------------------------------------
bool MpcTargetController::readState() {
  for (int i = 0; i < kNumJoints; ++i) {
    const double q = state_interfaces_[2 * i].get_value();
    const double dq = state_interfaces_[2 * i + 1].get_value();
    if (!std::isfinite(q) || !std::isfinite(dq)) {
      ++counters_.bad_state;
      return false;
    }
    q_[i] = q;
    dq_[i] = dq;
  }
  return true;
}

// 2. 목표를 1 ms 단위로 잇기 --------------------------------------------------
// 새 목표가 오면 "지금 기준 각도 -> 새 목표"를 target_period(1/60 s) 동안 직선으로 잇는다.
// 그 위에 기준 각도가 움직이는 속도에 상한을 둔다.
void MpcTargetController::updateReference(double dt) {
  // (a) 새 목표가 왔는지 본다. readFromRT()는 잠금을 기다리지 않는다(try_lock).
  const Target* target = target_buffer_.readFromRT();
  new_target_ = false;
  if (target != nullptr && target->seq != last_seq_) {
    last_seq_ = target->seq;
    ++counters_.targets_received;
    // (ruckig) 목표 속도를 차분으로 만들 때 쓰는 값: 이전 목표와의 시간 간격, 멈춤 상태에서 왔는지
    new_target_ = true;
    target_after_stop_ = holding_;
    target_gap_ = time_since_target_ + dt;
    target_has_dq_ = target->has_dq;
    target_dq_ = target->dq;
    bool clipped = false;
    for (int i = 0; i < kNumJoints; ++i) {
      latest_target_[i] = target->q[i];
      double goal = target->q[i];
      // 보호 장치: 목표를 관절 한계 안쪽으로 자른다
      if (goal < q_lower_[i]) { goal = q_lower_[i]; clipped = true; }
      if (goal > q_upper_[i]) { goal = q_upper_[i]; clipped = true; }
      seg_start_[i] = q_ref_[i];
      seg_goal_[i] = goal;
    }
    if (clipped) ++counters_.position_limit;
    seg_elapsed_ = 0.0;
    time_since_target_ = 0.0;
    have_target_ = true;
    holding_ = false;
  } else {
    time_since_target_ += dt;
  }

  // (b) 보호 장치: 목표가 target_timeout(0.1 s) 넘게 안 오면 그 자리(지금 기준 각도)에 멈춘다
  if (have_target_ && !holding_ && time_since_target_ > target_timeout_) {
    holding_ = true;
    ++counters_.timeout_events;
    seg_start_ = q_ref_;
    seg_goal_ = q_ref_;
  }
  // 위치 방식: 멈춤 중에는 기준을 명령 위치에 붙여 둔다. 추종기가 속도를 줄이며 조금 더 가므로,
  // 다시 목표가 오면 그 자리(명령 위치)에서 새 구간을 시작해 뒤로 끌려가지 않게 한다.
  if (position_mode_ && holding_) {
    q_ref_ = cmdPosition();
    seg_start_ = q_ref_;
    seg_goal_ = q_ref_;
  }

  // (c) 구간 안에서 직선 보간한 각도를 구한다
  double s = 1.0;
  if (!holding_) {
    seg_elapsed_ += dt;
    s = std::min(1.0, seg_elapsed_ / target_period_);
  }

  // (d) 보호 장치: 기준 각도는 한 주기에 max_ref_velocity * dt 까지만 움직인다
  // (e) 기준 속도 = 이번 주기에 기준 각도가 실제로 움직인 양 / dt (속도 상한이 걸린 뒤의 값).
  //     멈춤(holding) 중에는 기준 각도가 움직이지 않으므로 0이 된다.
  bool vel_clipped = false;
  for (int i = 0; i < kNumJoints; ++i) {
    const double desired = holding_ ? q_ref_[i] : seg_start_[i] + s * (seg_goal_[i] - seg_start_[i]);
    // 위치 방식에서는 이 속도 상한을 쓰지 않는다. 속도·가속도·저크 한계는 추종기(computePosition)가 지킨다.
    const double step = position_mode_ ? desired - q_ref_[i]
                                       : clampSym(desired - q_ref_[i], max_ref_velocity_[i] * dt, vel_clipped);
    q_ref_[i] += step;
    // 선택: 기준 속도 필터 (ref_velocity_filter_alpha = 1.0 이면 필터 없음 = 기본).
    // 목표의 잡음이 구간마다 기준 속도 계단이 되어 토크가 튀는 것을 줄이려고 둔다.
    dq_ref_[i] = (1.0 - ref_vel_alpha_) * dq_ref_[i] + ref_vel_alpha_ * (step / dt);
  }
  if (vel_clipped) ++counters_.velocity_limit;
}

// 3. 토크 계산 (+ 보호 장치) ---------------------------------------------------
// damping_mode = "reference_velocity" (기본, 새 식):
//   토크 = 강성 x (기준 각도 - 지금 각도) + 감쇠 x (기준 속도 - 속도)
// damping_mode = "velocity" (이전 식, 공식 예제와 같음):
//   토크 = 강성 x (기준 각도 - 지금 각도) - 감쇠 x 속도
// 중력 보상은 로봇(또는 Gazebo 하드웨어)이 따로 더하므로 여기에는 없다.
void MpcTargetController::computeTorque(double dt) {
  bool err_clipped = false;
  bool tau_clipped = false;
  bool rate_clipped = false;
  for (int i = 0; i < kNumJoints; ++i) {
    dq_filtered_[i] = (1.0 - dq_filter_alpha_) * dq_filtered_[i] + dq_filter_alpha_ * dq_[i];

    // 보호 장치: (기준 - 지금) 차이에 상한
    const double error = clampSym(q_ref_[i] - q_[i], max_position_error_[i], err_clipped);

    const double dq_ref = use_ref_velocity_ ? dq_ref_[i] : 0.0;
    double tau = k_gains_[i] * error + d_gains_[i] * (dq_ref - dq_filtered_[i]);

    // 보호 장치: 토크 크기 상한
    tau = clampSym(tau, tau_limit_[i], tau_clipped);

    // 보호 장치: 토크 변화율 상한 (한 주기에 dtau_limit * dt 까지만 바뀜)
    tau = tau_prev_[i] + clampSym(tau - tau_prev_[i], dtau_limit_[i] * dt, rate_clipped);

    tau_[i] = tau;
    tau_prev_[i] = tau;
  }
  if (err_clipped) ++counters_.error_limit;
  if (tau_clipped) ++counters_.torque_limit;
  if (rate_clipped) ++counters_.torque_rate_limit;
}

// 3'. (위치 방식) 1 ms 관절 각도 명령 ----------------------------------------------
// 기준(q_ref_, dq_ref_)을 저크 한계 3차 추종기로 따라간다. 목표가 끊겨 멈춤(holding_)이면
// 기준을 무시하고 속도 0으로 부드럽게 줄인다. 자세한 식은 position_interpolator.hpp.
// trajectory_generator: ruckig 이면 Ruckig<7>이 명령을 만든다(ruckig_generator.hpp). 목표 받기, 한계 안쪽 자르기,
// 0.1 s 끊김 판단(holding_)은 updateReference() 그대로 쓴다.
void MpcTargetController::computePosition(double dt) {
  if (use_ruckig_) {
    if (new_target_) {
      ruckig_.setTarget(seg_goal_, target_has_dq_ ? &target_dq_ : nullptr, target_gap_, target_after_stop_,
                        q_lower_, q_upper_);
    }
    ruckig_.step(holding_, dt, q_lower_, q_upper_);
    monitor_.push(ruckig_.position(), dt);
    return;
  }
  tracker_.step(q_ref_, dq_ref_, holding_, dt);
  monitor_.push(tracker_.position(), dt);
}

// 4. 적기 --------------------------------------------------------------------
void MpcTargetController::writeCommand() {
  if (position_mode_) {
    const auto& qc = cmdPosition();
    for (int i = 0; i < kNumJoints; ++i) {
      command_interfaces_[i].set_value(qc[i]);
    }
    return;
  }
  for (int i = 0; i < kNumJoints; ++i) {
    command_interfaces_[i].set_value(tau_[i]);
  }
}

// (시험용) 내부 값을 debug 토픽으로 낸다. trylock이 실패하면 이번에는 건너뛴다(기다리지 않음).
// 메시지 배열은 on_configure에서 미리 크기를 잡아 두어서 여기서는 할당이 없다.
// 배치: [0]시간, [1-7]기준각도, [8-14]지금각도, [15-21]속도, [22-28]토크,
//       [29-35]받은 목표 원본, [36-43]보호 장치 횟수(Counters 순서), [44]멈춤 여부, [45]마지막 목표 후 시간,
//       [46-52]기준 속도,
//       (위치 방식) [53-59]명령 속도, [60-66]명령 가속도, [67]방식(0 토크, 1 위치), [68]이번 dt,
//       [69-75]위치 명령, [76-78]사양 한계 넘은 주기 수(속도/가속도/저크), [79-81]사양 대비 최대 비율(속도/가속도/저크)
//       (ruckig) [82]이번 Ruckig 계산 시간 us, [83]Ruckig 결과 코드, [84]생성기(0 current, 1 ruckig), [85]켠 뒤 최대 계산 시간 us
void MpcTargetController::publishDebug(const rclcpp::Time& time) {
  if (!debug_pub_ || debug_every_n_ <= 0 || (update_count_ % debug_every_n_) != 0) {
    return;
  }
  if (!debug_pub_->trylock()) {
    return;
  }
  auto& d = debug_pub_->msg_.data;
  d[0] = time.seconds();
  for (int i = 0; i < kNumJoints; ++i) {
    d[1 + i] = q_ref_[i];
    d[8 + i] = q_[i];
    d[15 + i] = dq_[i];
    d[22 + i] = tau_[i];
    d[29 + i] = latest_target_[i];
    d[46 + i] = dq_ref_[i];
    d[53 + i] = cmdVelocity()[i];
    d[60 + i] = cmdAcceleration()[i];
    d[69 + i] = cmdPosition()[i];
  }
  d[67] = position_mode_ ? 1.0 : 0.0;
  d[68] = last_dt_;
  d[76] = static_cast<double>(monitor_.n_vel);
  d[77] = static_cast<double>(monitor_.n_acc);
  d[78] = static_cast<double>(monitor_.n_jerk);
  d[79] = monitor_.max_vel_ratio;
  d[80] = monitor_.max_acc_ratio;
  d[81] = monitor_.max_jerk_ratio;
  d[82] = ruckig_.last_calc_us;
  d[83] = static_cast<double>(ruckig_.last_result);
  d[84] = use_ruckig_ ? 1.0 : 0.0;
  d[85] = ruckig_.max_calc_us;
  d[36] = static_cast<double>(counters_.targets_received);
  d[37] = static_cast<double>(counters_.position_limit);
  d[38] = static_cast<double>(counters_.velocity_limit);
  d[39] = static_cast<double>(counters_.error_limit);
  d[40] = static_cast<double>(counters_.torque_limit);
  d[41] = static_cast<double>(counters_.torque_rate_limit);
  d[42] = static_cast<double>(counters_.timeout_events);
  d[43] = static_cast<double>(counters_.bad_state);
  d[44] = holding_ ? 1.0 : 0.0;
  d[45] = time_since_target_;
  debug_pub_->unlockAndPublish();
}

// ---------------------------------------------------------------------------
// 토픽 콜백: 실시간 스레드가 아니다. 검사한 뒤 RealtimeBuffer에 넣기만 한다.
// ---------------------------------------------------------------------------
void MpcTargetController::targetCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
  // 7개(각도)만 받는다. ruckig + ruckig_target_velocity: message 일 때만 14개(각도 7 + 속도 7)도 받는다.
  const bool with_dq = use_ruckig_ && ruckig_msg_velocity_ && msg->data.size() == 2u * kNumJoints;
  if (msg->data.size() != static_cast<size_t>(kNumJoints) && !with_dq) {
    ++rejected_msgs_;
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                         "target must have %d values, got %zu (ignored)", kNumJoints,
                         msg->data.size());
    return;
  }
  Target t;
  for (size_t i = 0; i < msg->data.size(); ++i) {
    if (!std::isfinite(msg->data[i])) {
      ++rejected_msgs_;
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                           "target contains NaN/inf (ignored)");
      return;
    }
  }
  for (int i = 0; i < kNumJoints; ++i) {
    t.q[i] = msg->data[i];
    t.dq[i] = with_dq ? msg->data[kNumJoints + i] : 0.0;
  }
  t.has_dq = with_dq;
  t.seq = ++callback_seq_;
  target_buffer_.writeFromNonRT(t);
}

// (night1202) plan from the gateway copy (forward_plan): [0] version 1, [1] header.stamp [s], [2] n points (1..16),
// [3] has velocities, [4] has accelerations, then per point: time_from_start [s], position 7, velocity 7, acceleration 7.
// Missing velocities / accelerations are 0. Not real time: checks, then RealtimeBuffer.
void MpcTargetController::planCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
  const auto& d = msg->data;
  const size_t kHead = 5, kPt = 1 + 3 * kNumJoints;
  bool ok = d.size() >= kHead && d[0] == 1.0 && std::isfinite(d[1]) && d[2] >= 1.0 && d[2] <= pos::kMaxPlan;
  const int n = ok ? static_cast<int>(d[2]) : 0;
  ok = ok && d.size() >= kHead + static_cast<size_t>(n) * kPt;
  pos::Plan p;
  for (int k = 0; ok && k < n; ++k) {
    const size_t b = kHead + static_cast<size_t>(k) * kPt;
    p.tfs[k] = d[b];
    ok = std::isfinite(p.tfs[k]) && (k == 0 || p.tfs[k] > p.tfs[k - 1] + 1e-4);
    for (int i = 0; ok && i < kNumJoints; ++i) {
      p.q[k][i] = d[b + 1 + i];
      p.v[k][i] = d[b + 1 + kNumJoints + i];
      p.a[k][i] = d[b + 1 + 2 * kNumJoints + i];
      ok = std::isfinite(p.q[k][i]) && std::isfinite(p.v[k][i]) && std::isfinite(p.a[k][i]);
    }
  }
  if (!ok) {
    ++plan_rejected_;
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "plan message rejected (layout / NaN)");
    return;
  }
  p.stamp = d[1];
  p.n = n;
  p.seq = ++plan_callback_seq_;
  plan_buffer_.writeFromNonRT(p);
}

// ---------------------------------------------------------------------------
// 생명주기: init -> configure(설정 읽기, 토픽 만들기) -> activate(켜기) -> deactivate(끄기)
// ---------------------------------------------------------------------------
CallbackReturn MpcTargetController::on_init() {
  try {
    auto_declare<std::string>("robot_type", "fr3");
    auto_declare<std::string>("arm_prefix", "");
    auto_declare<std::vector<double>>("k_gains", {});
    auto_declare<std::vector<double>>("d_gains", {});
    auto_declare<std::vector<double>>("max_position_error", {});
    auto_declare<std::vector<double>>("tau_limit", {});
    auto_declare<std::vector<double>>("dtau_limit", {});
    auto_declare<std::vector<double>>("max_ref_velocity", {});
    auto_declare<double>("position_limit_margin", 0.1);
    auto_declare<double>("target_period", 1.0 / 60.0);
    auto_declare<double>("target_timeout", 0.1);
    auto_declare<double>("dq_filter_alpha", 0.99);
    auto_declare<int>("debug_publish_every_n", 1);
    auto_declare<std::string>("damping_mode", "reference_velocity");
    auto_declare<double>("ref_velocity_filter_alpha", 1.0);
    // 위치 방식 (2026-11-19 추가)
    auto_declare<std::string>("command_mode", "torque");
    auto_declare<bool>("use_robot_time", true);
    auto_declare<double>("position_kp", 20.0);
    auto_declare<double>("position_kv", 60.0);
    auto_declare<double>("position_ka", 200.0);
    auto_declare<double>("position_velocity_scale", 0.9);
    auto_declare<double>("position_max_acceleration", 8.0);
    auto_declare<double>("position_max_jerk", 4000.0);
    // 위치 방식의 궤적 생성기 (2026-11-19 추가): current(기본) | ruckig
    auto_declare<std::string>("trajectory_generator", "current");
    auto_declare<double>("ruckig_max_acceleration", 9.8);  // 10 x 0.98: at exactly 10 the 1 ms re-differentiated command exceeds 10 by rounding
    auto_declare<double>("ruckig_max_jerk", 4000.0);
    auto_declare<double>("ruckig_min_duration", -1.0);  // < 0: target_period 사용
    auto_declare<std::string>("ruckig_target_velocity", "difference");  // difference | message
    auto_declare<int>("ruckig_lookahead", 4);  // aim at the target line this many target periods after arrival
    auto_declare<double>("ruckig_extrapolation_limit", -1.0);  // [s] < 0: no limit (stop at the line point at this time)
    // (draft 2026-11-20, FILTER_RESIM.md) noise: smoother target velocity and a smoothed command. Defaults = old behaviour.
    auto_declare<int>("ruckig_velocity_fit", 2);  // targets for the velocity: 2 = difference, 3..8 = least squares
    auto_declare<int>("ruckig_post_filter", 0);   // triangular moving average of the command, cycles: 0 = off, 2..20
    // (night1202) plan following and B filter, off by default (ruckig_generator.hpp)
    auto_declare<std::string>("plan_mode", "off");    // off | A1 | A2
    auto_declare<double>("plan_lead", 0.017);         // [s]
    auto_declare<double>("plan_stale", 0.05);         // [s]
    auto_declare<bool>("ruckig_ma60", false);
    auto_declare<bool>("plan_sync_none", false);      // plan modes: Ruckig Synchronization::None         // B: 16.7 ms moving average of the command (instead of post_filter)
    auto_declare<bool>("plan_p0v", false);            // plan modes: only point 0 + its velocity (night1202 C4)
    // 위치 방식: 상태 값 NaN이 이 주기 수만큼 이어지면 멈춤 상태로 감속 (2026-11-19 추가)
    auto_declare<int>("bad_state_stop_cycles", 10);
    // 위치 방식 + use_robot_time: 켠 뒤 첫 주기에 생성기를 robot_state의 q_d에서 시작 (2026-11-19 추가)
    auto_declare<bool>("initial_command_from_q_d", true);
    // 위치 방식: 켠 뒤 home 으로 먼저 이동하고 도착한 뒤에만 목표를 받는다 (2026-11-21 추가, 기본 꺼짐).
    // home 값·한계 기본값은 공식 move_to_start 예제(MotionGenerator speed 0.2) 이하.
    auto_declare<bool>("home_on_activate", false);
    auto_declare<std::vector<double>>("home_position", {0.0, -M_PI_4, 0.0, -3.0 * M_PI_4, 0.0, M_PI_2, M_PI_4});
    auto_declare<std::vector<double>>("home_max_velocity", {0.4, 0.4, 0.4, 0.4, 0.5, 0.5, 0.5});
    auto_declare<double>("home_max_acceleration", 1.0);
    auto_declare<double>("home_max_jerk", 5.0);
    auto_declare<double>("home_position_tolerance", 0.005);
    auto_declare<double>("home_velocity_tolerance", 0.02);
    auto_declare<int>("home_settle_cycles", 100);
    auto_declare<double>("home_timeout", 30.0);
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool MpcTargetController::loadArrayParam(const std::string& name, Array7& out,
                                         bool must_be_positive) {
  const auto values = get_node()->get_parameter(name).as_double_array();
  if (values.size() != static_cast<size_t>(kNumJoints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "'%s' must have %d values but has %zu", name.c_str(),
                 kNumJoints, values.size());
    return false;
  }
  for (int i = 0; i < kNumJoints; ++i) {
    if (!std::isfinite(values[i]) || values[i] < 0.0 || (must_be_positive && values[i] <= 0.0)) {
      RCLCPP_FATAL(get_node()->get_logger(), "'%s'[%d] = %f is not allowed", name.c_str(), i,
                   values[i]);
      return false;
    }
    out[i] = values[i];
  }
  return true;
}

CallbackReturn MpcTargetController::on_configure(const rclcpp_lifecycle::State& /*previous*/) {
  auto node = get_node();
  robot_type_ = node->get_parameter("robot_type").as_string();
  arm_prefix_ = node->get_parameter("arm_prefix").as_string();
  arm_prefix_ = arm_prefix_.empty() ? "" : arm_prefix_ + "_";

  if (!loadArrayParam("k_gains", k_gains_, false) || !loadArrayParam("d_gains", d_gains_, false) ||
      !loadArrayParam("max_position_error", max_position_error_, true) ||
      !loadArrayParam("tau_limit", tau_limit_, true) ||
      !loadArrayParam("dtau_limit", dtau_limit_, true) ||
      !loadArrayParam("max_ref_velocity", max_ref_velocity_, true)) {
    return CallbackReturn::FAILURE;
  }

  // 설정 값이 사양보다 크면 사양 값으로 자른다
  for (int i = 0; i < kNumJoints; ++i) {
    if (tau_limit_[i] > kSpecTauMax[i]) {
      RCLCPP_WARN(node->get_logger(), "tau_limit[%d] %.1f > spec %.1f, using spec", i,
                  tau_limit_[i], kSpecTauMax[i]);
      tau_limit_[i] = kSpecTauMax[i];
    }
    if (dtau_limit_[i] > kSpecDtauMax[i]) {
      RCLCPP_WARN(node->get_logger(), "dtau_limit[%d] %.1f > spec %.1f, using spec", i,
                  dtau_limit_[i], kSpecDtauMax[i]);
      dtau_limit_[i] = kSpecDtauMax[i];
    }
    if (max_ref_velocity_[i] > kSpecDqMax[i]) {
      RCLCPP_WARN(node->get_logger(), "max_ref_velocity[%d] %.2f > spec %.2f, using spec", i,
                  max_ref_velocity_[i], kSpecDqMax[i]);
      max_ref_velocity_[i] = kSpecDqMax[i];
    }
  }

  const double margin = node->get_parameter("position_limit_margin").as_double();
  for (int i = 0; i < kNumJoints; ++i) {
    q_lower_[i] = kSpecQMin[i] + margin;
    q_upper_[i] = kSpecQMax[i] - margin;
  }
  target_period_ = node->get_parameter("target_period").as_double();
  target_timeout_ = node->get_parameter("target_timeout").as_double();
  dq_filter_alpha_ = node->get_parameter("dq_filter_alpha").as_double();
  debug_every_n_ = static_cast<int>(node->get_parameter("debug_publish_every_n").as_int());
  const std::string damping_mode = node->get_parameter("damping_mode").as_string();
  ref_vel_alpha_ = node->get_parameter("ref_velocity_filter_alpha").as_double();
  if (!(ref_vel_alpha_ > 0.0 && ref_vel_alpha_ <= 1.0)) {
    RCLCPP_FATAL(node->get_logger(), "ref_velocity_filter_alpha must be in (0, 1]");
    return CallbackReturn::FAILURE;
  }
  if (damping_mode == "reference_velocity") {
    use_ref_velocity_ = true;
  } else if (damping_mode == "velocity") {
    use_ref_velocity_ = false;
  } else {
    RCLCPP_FATAL(node->get_logger(),
                 "damping_mode must be 'reference_velocity' or 'velocity', got '%s'",
                 damping_mode.c_str());
    return CallbackReturn::FAILURE;
  }
  const std::string command_mode = node->get_parameter("command_mode").as_string();
  if (command_mode == "torque") {
    position_mode_ = false;
  } else if (command_mode == "position") {
    position_mode_ = true;
  } else {
    RCLCPP_FATAL(node->get_logger(), "command_mode must be 'torque' or 'position', got '%s'",
                 command_mode.c_str());
    return CallbackReturn::FAILURE;
  }
  use_robot_time_ = node->get_parameter("use_robot_time").as_bool();
  use_q_d_init_ = position_mode_ && use_robot_time_ && node->get_parameter("initial_command_from_q_d").as_bool();
  pos_params_.kp = node->get_parameter("position_kp").as_double();
  pos_params_.kv = node->get_parameter("position_kv").as_double();
  pos_params_.ka = node->get_parameter("position_ka").as_double();
  pos_params_.velocity_scale = node->get_parameter("position_velocity_scale").as_double();
  pos_params_.max_acceleration = node->get_parameter("position_max_acceleration").as_double();
  pos_params_.max_jerk = node->get_parameter("position_max_jerk").as_double();
  // 사양보다 큰 값은 받지 않는다 (속도 비율 1 이하, 가속도 10 이하, 저크 5000 이하).
  // ka·0.001 >= 1 이면 1 ms 적분이 불안정하므로 막는다.
  if (!(pos_params_.kp > 0.0) || !(pos_params_.kv > 0.0) || !(pos_params_.ka > 0.0) ||
      pos_params_.ka * 0.001 >= 1.0 || !(pos_params_.velocity_scale > 0.0) ||
      pos_params_.velocity_scale > 1.0 || !(pos_params_.max_acceleration > 0.0) ||
      pos_params_.max_acceleration > pos::kSpecDdq || !(pos_params_.max_jerk > 0.0) ||
      pos_params_.max_jerk > pos::kSpecDddq) {
    RCLCPP_FATAL(node->get_logger(),
                 "position_* parameters out of range (kp,kv,ka>0, ka<1000, 0<velocity_scale<=1, "
                 "0<max_acceleration<=10, 0<max_jerk<=5000)");
    return CallbackReturn::FAILURE;
  }
  tracker_.setParams(pos_params_);
  {
    const std::string gen = node->get_parameter("trajectory_generator").as_string();
    const std::string tv = node->get_parameter("ruckig_target_velocity").as_string();
    if (gen != "current" && gen != "ruckig") {
      RCLCPP_FATAL(node->get_logger(), "trajectory_generator must be 'current' or 'ruckig', got '%s'", gen.c_str());
      return CallbackReturn::FAILURE;
    }
    if (tv != "difference" && tv != "message") {
      RCLCPP_FATAL(node->get_logger(), "ruckig_target_velocity must be 'difference' or 'message', got '%s'",
                   tv.c_str());
      return CallbackReturn::FAILURE;
    }
    use_ruckig_ = position_mode_ && gen == "ruckig";
    ruckig_msg_velocity_ = tv == "message";
    if (gen == "ruckig" && !position_mode_) {
      RCLCPP_WARN(node->get_logger(), "trajectory_generator 'ruckig' is used only with command_mode 'position'");
    }
    ruckig_params_.velocity_scale = pos_params_.velocity_scale;
    ruckig_params_.max_acceleration = node->get_parameter("ruckig_max_acceleration").as_double();
    ruckig_params_.max_jerk = node->get_parameter("ruckig_max_jerk").as_double();
    const double md = node->get_parameter("ruckig_min_duration").as_double();
    ruckig_params_.target_period = node->get_parameter("target_period").as_double();
    ruckig_params_.min_duration = md < 0.0 ? ruckig_params_.target_period : md;
    ruckig_params_.target_timeout = node->get_parameter("target_timeout").as_double();
    ruckig_params_.lookahead = static_cast<int>(node->get_parameter("ruckig_lookahead").as_int());
    ruckig_params_.extrapolation_limit = node->get_parameter("ruckig_extrapolation_limit").as_double();
    ruckig_params_.velocity_fit = static_cast<int>(node->get_parameter("ruckig_velocity_fit").as_int());
    ruckig_params_.post_filter = static_cast<int>(node->get_parameter("ruckig_post_filter").as_int());
    if (ruckig_params_.velocity_fit < 2 || ruckig_params_.velocity_fit > pos::kMaxFit) {
      RCLCPP_FATAL(node->get_logger(), "ruckig_velocity_fit must be 2..%d", pos::kMaxFit);
      return CallbackReturn::FAILURE;
    }
    {
      const std::string pm = node->get_parameter("plan_mode").as_string();
      ruckig_params_.plan_mode = pm == "A1" ? 1 : pm == "A2" ? 2 : 0;
      ruckig_params_.plan_lead = node->get_parameter("plan_lead").as_double();
      ruckig_params_.plan_stale = node->get_parameter("plan_stale").as_double();
      ruckig_params_.ma60 = node->get_parameter("ruckig_ma60").as_bool();
      ruckig_params_.plan_sync_none = node->get_parameter("plan_sync_none").as_bool();
      ruckig_params_.plan_p0v = node->get_parameter("plan_p0v").as_bool();
      if (pm != "off" && pm != "A1" && pm != "A2") {
        RCLCPP_FATAL(node->get_logger(), "plan_mode must be off, A1 or A2, got '%s'", pm.c_str());
        return CallbackReturn::FAILURE;
      }
      if (!(ruckig_params_.plan_lead >= 0.0 && ruckig_params_.plan_lead <= 0.1) ||
          !(ruckig_params_.plan_stale > 0.0 && ruckig_params_.plan_stale < node->get_parameter("target_timeout").as_double())) {
        RCLCPP_FATAL(node->get_logger(), "plan_lead must be 0..0.1 s and 0 < plan_stale < target_timeout");
        return CallbackReturn::FAILURE;
      }
      if (ruckig_params_.ma60 && ruckig_params_.post_filter >= 2) {
        RCLCPP_FATAL(node->get_logger(), "ruckig_ma60 and ruckig_post_filter >= 2 cannot both be on");
        return CallbackReturn::FAILURE;
      }
      if (ruckig_params_.plan_mode != 0 && !use_ruckig_) {
        RCLCPP_FATAL(node->get_logger(), "plan_mode needs command_mode position and trajectory_generator ruckig");
        return CallbackReturn::FAILURE;
      }
      RCLCPP_INFO(node->get_logger(), "night1202: plan_mode=%s plan_lead=%.3f plan_stale=%.3f ruckig_ma60=%d plan_sync_none=%d plan_p0v=%d",
                  pm.c_str(), ruckig_params_.plan_lead, ruckig_params_.plan_stale, ruckig_params_.ma60 ? 1 : 0,
                  ruckig_params_.plan_sync_none ? 1 : 0, ruckig_params_.plan_p0v ? 1 : 0);
    }
    if (ruckig_params_.post_filter < 0 || ruckig_params_.post_filter > pos::kMaxPost) {
      RCLCPP_FATAL(node->get_logger(), "ruckig_post_filter must be 0..%d", pos::kMaxPost);
      return CallbackReturn::FAILURE;
    }
    bad_state_stop_cycles_ = static_cast<int>(node->get_parameter("bad_state_stop_cycles").as_int());
    if (bad_state_stop_cycles_ < 1) {
      RCLCPP_FATAL(node->get_logger(), "bad_state_stop_cycles must be >= 1");
      return CallbackReturn::FAILURE;
    }
    if (ruckig_params_.lookahead < 1 || ruckig_params_.lookahead > 6) {
      RCLCPP_FATAL(node->get_logger(), "ruckig_lookahead must be 1..6");
      return CallbackReturn::FAILURE;
    }
    if (!(ruckig_params_.max_acceleration > 0.0) || ruckig_params_.max_acceleration > pos::kSpecDdq ||
        !(ruckig_params_.max_jerk > 0.0) || ruckig_params_.max_jerk > pos::kSpecDddq) {
      RCLCPP_FATAL(node->get_logger(), "ruckig_* out of range (0<max_acceleration<=10, 0<max_jerk<=5000)");
      return CallbackReturn::FAILURE;
    }
    ruckig_.setParams(ruckig_params_);
    RCLCPP_INFO(node->get_logger(),
                "trajectory_generator=%s (ruckig: amax=%.2f jmax=%.0f vscale=%.2f min_duration=%.4f "
                "target_velocity=%s lookahead=%d extrapolation_limit=%.3f velocity_fit=%d post_filter=%d)",
                use_ruckig_ ? "ruckig" : "current", ruckig_params_.max_acceleration, ruckig_params_.max_jerk,
                ruckig_params_.velocity_scale, ruckig_params_.min_duration, tv.c_str(), ruckig_params_.lookahead,
                ruckig_params_.extrapolation_limit, ruckig_params_.velocity_fit, ruckig_params_.post_filter);
  }
  home_on_activate_ = node->get_parameter("home_on_activate").as_bool();
  if (home_on_activate_) {
    if (!position_mode_) {
      RCLCPP_FATAL(node->get_logger(), "home_on_activate needs command_mode 'position'");
      return CallbackReturn::FAILURE;
    }
    const auto hp = node->get_parameter("home_position").as_double_array();
    const auto hv = node->get_parameter("home_max_velocity").as_double_array();
    home_amax_ = node->get_parameter("home_max_acceleration").as_double();
    home_jmax_ = node->get_parameter("home_max_jerk").as_double();
    home_pos_tol_ = node->get_parameter("home_position_tolerance").as_double();
    home_vel_tol_ = node->get_parameter("home_velocity_tolerance").as_double();
    home_settle_cycles_ = static_cast<int>(node->get_parameter("home_settle_cycles").as_int());
    home_timeout_ = node->get_parameter("home_timeout").as_double();
    bool ok = hp.size() == static_cast<size_t>(kNumJoints) && hv.size() == static_cast<size_t>(kNumJoints);
    for (int i = 0; ok && i < kNumJoints; ++i) {
      home_q_[i] = hp[i];
      home_vmax_[i] = hv[i];
      // home 은 목표 허용 범위 안, 속도는 예제(2.0/2.5 x 0.2) 의 5 배 이하로만 받는다
      ok = std::isfinite(hp[i]) && hp[i] >= q_lower_[i] && hp[i] <= q_upper_[i] && hv[i] > 0.0 && hv[i] <= 2.0;
    }
    ok = ok && home_amax_ > 0.0 && home_amax_ <= 5.0 && home_jmax_ > 0.0 && home_jmax_ <= 100.0 && home_pos_tol_ > 0.0 &&
         home_pos_tol_ <= 0.05 && home_vel_tol_ > 0.0 && home_settle_cycles_ >= 1 && home_timeout_ > 0.0;
    if (!ok) {
      RCLCPP_FATAL(node->get_logger(),
                   "home_* parameters out of range (7 values, home inside the joint limits - margin, 0<vmax<=2, "
                   "0<amax<=5, 0<jmax<=100, 0<position_tolerance<=0.05, velocity_tolerance>0, settle>=1, timeout>0)");
      return CallbackReturn::FAILURE;
    }
    home_.setLimits(home_vmax_, home_amax_, home_jmax_);
    if (!home_timer_) {
      home_timer_ = node->create_wall_timer(std::chrono::milliseconds(50), [this]() { homeLog(); });
    }
    RCLCPP_INFO(node->get_logger(),
                "home_on_activate: on, home [%.4f %.4f %.4f %.4f %.4f %.4f %.4f], vmax [%.2f %.2f %.2f %.2f %.2f %.2f %.2f], "
                "amax %.2f, jmax %.1f, tol %.4f rad / %.3f rad/s x %d cycles, timeout %.1f s",
                home_q_[0], home_q_[1], home_q_[2], home_q_[3], home_q_[4], home_q_[5], home_q_[6], home_vmax_[0],
                home_vmax_[1], home_vmax_[2], home_vmax_[3], home_vmax_[4], home_vmax_[5], home_vmax_[6], home_amax_,
                home_jmax_, home_pos_tol_, home_vel_tol_, home_settle_cycles_, home_timeout_);
  }
  {
    const int rate = static_cast<int>(get_update_rate());
    fixed_period_ = rate > 0 ? 1.0 / rate : 0.001;
  }

  if (!(margin >= 0.0) || !(target_period_ > 0.0) || !(target_timeout_ > 0.0) ||
      !(dq_filter_alpha_ > 0.0 && dq_filter_alpha_ <= 1.0)) {
    RCLCPP_FATAL(node->get_logger(), "invalid margin/target_period/target_timeout/filter alpha");
    return CallbackReturn::FAILURE;
  }

  // 목표 토픽: 최신 값 하나만 중요하므로 깊이 1. best_effort로 받으면
  // reliable/best_effort 어느 쪽 발행자와도 연결된다.
  target_sub_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
      "~/target", rclcpp::QoS(1).best_effort(),
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) { targetCallback(msg); });

  if (ruckig_params_.plan_mode != 0 && !plan_sub_) {
    plan_sub_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
        "~/plan", rclcpp::QoS(1).best_effort(),
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) { planCallback(msg); });
  }

  if (debug_every_n_ > 0) {
    debug_pub_raw_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
        "~/debug", rclcpp::SystemDefaultsQoS());
    debug_pub_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
        debug_pub_raw_);
    debug_pub_->lock();
    debug_pub_->msg_.data.assign(kDebugSize, 0.0);  // 미리 크기를 잡아 update()에서 할당이 없게
    debug_pub_->unlock();
  }

  RCLCPP_INFO(node->get_logger(),
              "configured: k=[%.0f %.0f %.0f %.0f %.0f %.0f %.0f] d=[%.1f %.1f %.1f %.1f %.1f %.1f "
              "%.1f] target_period=%.4f timeout=%.3f damping_mode=%s ref_vel_alpha=%.3f "
              "command_mode=%s use_robot_time=%d pos(kp=%.1f kv=%.1f ka=%.1f vscale=%.2f amax=%.1f "
              "jmax=%.0f)",
              k_gains_[0], k_gains_[1], k_gains_[2], k_gains_[3], k_gains_[4], k_gains_[5],
              k_gains_[6], d_gains_[0], d_gains_[1], d_gains_[2], d_gains_[3], d_gains_[4],
              d_gains_[5], d_gains_[6], target_period_, target_timeout_,
              use_ref_velocity_ ? "reference_velocity" : "velocity", ref_vel_alpha_,
              position_mode_ ? "position" : "torque", use_robot_time_ ? 1 : 0, pos_params_.kp,
              pos_params_.kv, pos_params_.ka, pos_params_.velocity_scale,
              pos_params_.max_acceleration, pos_params_.max_jerk);
  return CallbackReturn::SUCCESS;
}

CallbackReturn MpcTargetController::on_activate(const rclcpp_lifecycle::State& /*previous*/) {
  // 보호 장치: 켜는 순간 기준 각도 = 지금 자세. 켜기 전에 받은 목표는 쓰지 않는다.
  if (!readState()) {
    RCLCPP_ERROR(get_node()->get_logger(), "state is NaN/inf, refusing to activate");
    return CallbackReturn::ERROR;
  }
  q_ref_ = q_;
  seg_start_ = q_;
  seg_goal_ = q_;
  latest_target_ = q_;
  dq_filtered_.fill(0.0);
  dq_ref_.fill(0.0);
  tau_.fill(0.0);
  tau_prev_.fill(0.0);
  seg_elapsed_ = 0.0;
  time_since_target_ = 0.0;
  last_seq_ = target_buffer_.readFromNonRT()->seq;  // 이 번호까지는 "옛 목표"
  last_plan_seq_ = plan_buffer_.readFromNonRT()->seq;  // (night1202) plans before activation are not used
  have_target_ = false;
  holding_ = true;
  counters_ = Counters{};
  update_count_ = 0;
  // 위치 방식: 첫 명령 = 지금 각도, 속도·가속도 0에서 시작
  tracker_.reset(q_);
  monitor_.reset(q_);
  ruckig_.reset(q_);
  new_target_ = false;
  bad_state_run_ = 0;
  bad_state_stop_events_ = 0;
  q_d_init_pending_ = use_q_d_init_;
  home_start_pending_ = home_on_activate_;
  home_active_ = false;
  home_ignored_.store(0);
  home_fail_reason_.store(0);
  home_planned_.store(-1.0);
  home_state_.store(kHomeOff);
  home_logged_ = kHomeOff;
  robot_time_started_ = false;
  last_dt_ = 0.001;
  RCLCPP_INFO(get_node()->get_logger(), home_on_activate_ ? "activated: moving to the home pose first, MPC targets ignored until it is reached"
                                                          : "activated: holding current pose until a target arrives");
  return CallbackReturn::SUCCESS;
}

CallbackReturn MpcTargetController::on_deactivate(const rclcpp_lifecycle::State& /*previous*/) {
  // 끌 때 토크 명령을 0으로 남겨 둔다 (위치 방식은 마지막 각도 명령을 그대로 둔다: 0을 쓰면 관절 0 rad 명령이 된다)
  tau_.fill(0.0);
  tau_prev_.fill(0.0);
  if (!position_mode_) {
    for (auto& ci : command_interfaces_) {
      ci.set_value(0.0);
    }
  }
  RCLCPP_INFO(get_node()->get_logger(),
              "deactivated. counters: targets=%lu pos_lim=%lu vel_lim=%lu err_lim=%lu tau_lim=%lu "
              "rate_lim=%lu timeouts=%lu bad_state=%lu rejected_msgs=%lu",
              counters_.targets_received, counters_.position_limit, counters_.velocity_limit,
              counters_.error_limit, counters_.torque_limit, counters_.torque_rate_limit,
              counters_.timeout_events, counters_.bad_state, rejected_msgs_);
  if (position_mode_) {
    RCLCPP_INFO(get_node()->get_logger(), "bad state (NaN) stops: %lu (after %d cycles)", bad_state_stop_events_,
                bad_state_stop_cycles_);
    RCLCPP_INFO(get_node()->get_logger(),
                "initial command from robot q_d: %s, done %lu, fallbacks %lu, |q_d - measured start| %.3e rad",
                use_q_d_init_ ? "on" : "off (measured)", q_d_init_done_, q_d_init_fallbacks_, q_d_init_diff_);
  }
  if (position_mode_) {
    RCLCPP_INFO(get_node()->get_logger(),
                "position command vs spec: over vel/acc/jerk = %lu/%lu/%lu cycles, max ratio "
                "%.3f/%.3f/%.3f",
                monitor_.n_vel, monitor_.n_acc, monitor_.n_jerk, monitor_.max_vel_ratio,
                monitor_.max_acc_ratio, monitor_.max_jerk_ratio);
  }
  if (home_on_activate_) {
    static const char* kSt[] = {"not started", "moving", "arrived", "failed", "already at home"};
    const int st = home_state_.load();
    RCLCPP_INFO(get_node()->get_logger(), "home: %s, time %.2f s, targets ignored %lu, home ruckig errors %lu",
                kSt[(st >= 0 && st <= 4) ? st : 0], home_time_.load(), home_ignored_.load(), home_.n_errors);
  }
  if (use_ruckig_) {
    RCLCPP_INFO(get_node()->get_logger(), "ruckig: updates=%lu errors=%lu mean=%.1f us max=%.1f us last_error=%d",
                ruckig_.n_calc, ruckig_.n_errors,
                ruckig_.n_calc ? ruckig_.sum_calc_us / ruckig_.n_calc : 0.0, ruckig_.max_calc_us,
                ruckig_.last_error_code);
    if (ruckig_params_.plan_mode != 0) {
      RCLCPP_INFO(get_node()->get_logger(),
                  "plan: mode %d lead %.3f received %lu rejected %lu, cycles on plan %lu (A1 before goal time %lu, after %lu), "
                  "stale %lu, max age %.1f ms",
                  ruckig_params_.plan_mode, ruckig_params_.plan_lead, ruckig_.n_plans, plan_rejected_, ruckig_.n_plan_cycles,
                  ruckig_.n_plan_arrival, ruckig_.n_plan_past, ruckig_.n_plan_stale, 1e3 * ruckig_.max_plan_age);
    }
    if (ruckig_.n_errors > 0) {
      RCLCPP_WARN(get_node()->get_logger(), "ruckig last failing input:\n%s",
                  ruckig_.last_error_input.to_string().c_str());
    }
  }
  return CallbackReturn::SUCCESS;
}

}  // namespace fr3_mpc_bridge

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_mpc_bridge::MpcTargetController, controller_interface::ControllerInterface)
