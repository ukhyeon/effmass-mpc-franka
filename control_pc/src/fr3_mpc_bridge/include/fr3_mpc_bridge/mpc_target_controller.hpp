// Design memo (public repo, 2026-12)
// Role: declarations and parameters of the bridge controller.
// In/out: -
// Why: see mpc_target_controller.cpp.
// MPC 목표 추종 컨트롤러 (초안)
//
// 메인 PC의 MPC가 약 60 Hz로 보내는 관절 목표 각도 7개를 받아,
// 1 kHz로 불리는 update()에서 관절 임피던스 토크로 바꿔 로봇에 적는다.
//   토크 = 강성 x (기준 각도 - 지금 각도) + 감쇠 x (기준 속도 - 속도)   (damping_mode 기본)
//   토크 = 강성 x (기준 각도 - 지금 각도) - 감쇠 x 속도                (damping_mode: velocity)
// 출발점: franka_example_controllers/JointImpedanceExampleController
//
// command_mode: torque (기본, 위 식) / position (2026-11-19 추가: 관절 각도 명령, position_interpolator.hpp)
// position 방식의 trajectory_generator: current (기본, 3차 추종기) / ruckig (2026-11-19 추가, ruckig_generator.hpp)
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "fr3_mpc_bridge/home_move.hpp"
#include "fr3_mpc_bridge/position_interpolator.hpp"
#include "fr3_mpc_bridge/ruckig_generator.hpp"

namespace fr3_mpc_bridge {

using CallbackReturn = controller_interface::CallbackReturn;

constexpr int kNumJoints = 7;
using Array7 = std::array<double, kNumJoints>;

// 토픽 콜백(실시간 아님) -> update()(실시간) 로 넘기는 목표 한 묶음.
// 크기가 고정된 구조체라 복사할 때 메모리 할당이 없다.
struct Target {
  Array7 q{};          // 목표 관절 각도 [rad]
  Array7 dq{};         // 목표 관절 속도 [rad/s] (has_dq일 때만, ruckig + ruckig_target_velocity: message)
  bool has_dq{false};
  uint64_t seq{0};     // 받은 순서 번호. update()는 이 번호가 바뀌면 "새 목표"로 본다.
};

// 보호 장치가 걸린 횟수 (update()가 1 ms마다 올린다)
struct Counters {
  uint64_t targets_received{0};   // update()가 새 목표로 받아들인 횟수
  uint64_t position_limit{0};     // 목표가 관절 한계 근처라 잘라낸 횟수
  uint64_t velocity_limit{0};     // 기준 각도의 속도 상한에 걸린 주기 수
  uint64_t error_limit{0};        // (기준 - 지금) 차이 상한에 걸린 주기 수
  uint64_t torque_limit{0};       // 토크 크기 상한에 걸린 주기 수
  uint64_t torque_rate_limit{0};  // 토크 변화율 상한에 걸린 주기 수
  uint64_t timeout_events{0};     // 목표가 timeout 넘게 안 와서 멈춘 횟수(사건 단위)
  uint64_t bad_state{0};          // 상태 값이 NaN/inf 였던 주기 수
};

class MpcTargetController : public controller_interface::ControllerInterface {
 public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

 private:
  // ---- update()의 네 단계 ----
  bool readState();                      // 1. 상태 읽기
  void updateReference(double dt);       // 2. 목표를 1 ms 단위로 잇기
  void computeTorque(double dt);         // 3. 토크 계산 (+ 보호 장치)
  void computePosition(double dt);       // 3'. (위치 방식) 1 ms 관절 각도 명령 만들기
  void writeCommand();                   // 4. 적기
  void initFromRobotQd();                // (위치 방식, 실물) 켠 뒤 첫 주기에 생성기를 로봇 q_d에서 시작
  void updateHome(double dt, bool state_ok);   // (위치 방식, home_on_activate) 켠 뒤 home 이동, 목표 무시
  void homeLog();                              // (home_on_activate) 실시간 아님: 상태가 바뀌면 한 줄 남김
  void publishDebug(const rclcpp::Time& time);  // (시험용) 내부 값 내보내기

  void targetCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg);  // 실시간 아님
  void planCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg);    // (night1202) not real time
  bool loadArrayParam(const std::string& name, Array7& out, bool must_be_positive);

  // ---- 설정 (on_configure에서 읽음) ----
  std::string robot_type_;
  std::string arm_prefix_;
  Array7 k_gains_{};             // 강성 [Nm/rad]
  Array7 d_gains_{};             // 감쇠 [Nm·s/rad]
  Array7 max_position_error_{};  // (기준 - 지금) 차이 상한 [rad]
  Array7 tau_limit_{};           // 토크 크기 상한 [Nm]
  Array7 dtau_limit_{};          // 토크 변화율 상한 [Nm/s]
  Array7 max_ref_velocity_{};    // 기준 각도가 움직이는 속도 상한 [rad/s]
  Array7 q_lower_{};             // 목표로 허용하는 최소 각도 (= 사양 q_min + 여유) [rad]
  Array7 q_upper_{};             // 목표로 허용하는 최대 각도 (= 사양 q_max - 여유) [rad]
  double target_period_{1.0 / 60.0};  // 목표 사이를 이을 시간 [s]
  double target_timeout_{0.1};        // 이 시간 넘게 목표가 없으면 멈춤 [s]
  double dq_filter_alpha_{0.99};      // 속도 필터 (공식 예제와 같은 값)
  int debug_every_n_{1};              // 시험용 debug 토픽을 몇 주기마다 낼지 (0 = 끔)
  bool use_ref_velocity_{true};       // damping_mode: true = 새 식(기준 속도 사용), false = 이전 식
  double ref_vel_alpha_{1.0};         // 기준 속도 필터 (1.0 = 필터 없음)
  bool position_mode_{false};         // command_mode: false = torque(기본), true = position
  bool use_robot_time_{true};         // (위치 방식) dt를 로봇 시각(robot_time) 차이로 잰다. 가짜 HW·Gazebo는 false
  pos::Params pos_params_;            // (위치 방식) 추종기 이득과 한계
  bool use_ruckig_{false};            // (위치 방식) trajectory_generator: false = current(기본), true = ruckig
  bool ruckig_msg_velocity_{false};   // ruckig_target_velocity: false = difference(기본), true = message (14개 값)
  pos::RuckigParams ruckig_params_;
  // (night1202) plan following (plan_mode A1 / A2) and ma60 (B); off by default
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr plan_sub_;
  realtime_tools::RealtimeBuffer<pos::Plan> plan_buffer_;
  uint64_t plan_callback_seq_{0};   // callback side only
  uint64_t plan_rejected_{0};       // callback side only
  uint64_t last_plan_seq_{0};       // update() side

  // ---- 목표 전달 통로 ----
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_sub_;
  realtime_tools::RealtimeBuffer<Target> target_buffer_;
  uint64_t callback_seq_{0};  // 콜백 쪽에서만 씀
  uint64_t rejected_msgs_{0};  // 콜백 쪽에서만 씀 (크기 틀림, NaN)

  // ---- update() 안에서 쓰는 값 (모두 고정 크기) ----
  Array7 q_{};            // 지금 각도
  Array7 dq_{};           // 지금 속도
  Array7 dq_filtered_{};  // 필터 거친 속도
  Array7 q_ref_{};        // 기준 각도: 1 ms마다 목표 쪽으로 조금씩 움직이는 값
  Array7 dq_ref_{};       // 기준 속도: 이번 주기 기준 각도 변화 / dt (속도 상한 뒤, 멈춤 중 0)
  Array7 seg_start_{};    // 이번 구간 시작 각도
  Array7 seg_goal_{};     // 이번 구간 끝 각도 (= 가장 최근 목표)
  Array7 latest_target_{};  // 받은 목표 원본 (기록용)
  Array7 tau_{};          // 이번에 낼 토크
  Array7 tau_prev_{};     // 지난번 낸 토크 (변화율 상한용)
  double seg_elapsed_{0.0};          // 이번 구간에서 지난 시간
  double time_since_target_{0.0};    // 마지막 목표 이후 지난 시간
  uint64_t last_seq_{0};             // 마지막으로 받아들인 목표 번호
  bool have_target_{false};          // 켜진 뒤 목표를 한 번이라도 받았는가
  bool holding_{true};               // 지금 멈춰 있는가 (켜진 직후 또는 timeout)
  Counters counters_;
  uint64_t update_count_{0};

  // ---- (위치 방식) ----
  pos::JerkLimitedTracker tracker_;   // 1 ms 명령 = tracker_.position()
  pos::LimitMonitor monitor_;         // 명령을 후방 차분해 사양 한계와 비교한 횟수·최대 비율
  pos::RuckigGenerator ruckig_;       // trajectory_generator: ruckig 일 때 1 ms 명령 = ruckig_.position()
  bool new_target_{false};            // 이번 주기에 새 목표를 받았는가 (updateReference가 세움)
  bool target_after_stop_{false};     // 그 목표가 멈춤(holding) 상태에서 들어왔는가
  double target_gap_{0.0};            // 그 목표와 이전 목표 사이 시간 [s]
  Array7 target_dq_{};                // 그 목표의 속도 (메시지 값)
  bool target_has_dq_{false};
  int bad_state_run_{0};                  // 상태 값 NaN이 이어진 주기 수
  int bad_state_stop_cycles_{10};         // 이만큼 이어지면 멈춤 상태로 (bad_state_stop_cycles)
  unsigned long bad_state_stop_events_{0};
  bool use_q_d_init_{false};              // 첫 명령을 robot_state의 q_d에서 (위치 방식 + use_robot_time)
  bool q_d_init_pending_{false};
  unsigned long q_d_init_done_{0};
  unsigned long q_d_init_fallbacks_{0};
  double q_d_init_diff_{0.0};             // |q_d - on_activate 측정 각도| 최대 (기록용)
  // ---- (위치 방식) home_on_activate (2026-11-21, 기본 꺼짐, home_move.hpp) ----
  bool home_on_activate_{false};
  Array7 home_q_{};
  Array7 home_vmax_{};
  double home_amax_{1.0};
  double home_jmax_{5.0};
  double home_pos_tol_{0.005};
  double home_vel_tol_{0.02};
  int home_settle_cycles_{100};
  double home_timeout_{30.0};
  pos::HomeMove home_;
  bool home_active_{false};         // 켠 뒤 home 이동 중이거나 실패해 멈춘 상태: 명령 = home_, 목표 무시
  bool home_start_pending_{false};
  double home_elapsed_{0.0};
  int home_settle_{0};
  unsigned long home_mon_before_{0};
  enum HomeState { kHomeOff = 0, kHomeMoving = 1, kHomeArrived = 2, kHomeFailed = 3, kHomeAlready = 4 };
  std::atomic<int> home_state_{kHomeOff};   // 실시간 쪽이 쓰고 homeLog()가 읽는다
  std::atomic<int> home_fail_reason_{0};    // 1 시간 초과, 2 Ruckig 오류, 3 상태 NaN, 4 사양 한계 넘음
  std::atomic<double> home_start_err_{0.0}; // 시작 때 max |명령 - home|
  std::atomic<double> home_planned_{-1.0};
  std::atomic<double> home_time_{0.0};      // 도착(또는 실패)까지 걸린 시간
  std::atomic<double> home_end_err_{0.0};   // 도착 때 max |측정 - home|
  std::atomic<double> home_end_vel_{0.0};   // 도착 때 max |측정 속도|
  std::atomic<unsigned long> home_ignored_{0};  // home 이동 중 버린 목표 수
  int home_logged_{kHomeOff};               // homeLog() 쪽에서만 씀
  rclcpp::TimerBase::SharedPtr home_timer_;
  const Array7& cmdPosition() const {
    return home_active_ ? home_.position() : use_ruckig_ ? ruckig_.position() : tracker_.position();
  }
  const Array7& cmdVelocity() const {
    return home_active_ ? home_.velocity() : use_ruckig_ ? ruckig_.velocity() : tracker_.velocity();
  }
  const Array7& cmdAcceleration() const {
    return home_active_ ? home_.acceleration() : use_ruckig_ ? ruckig_.acceleration() : tracker_.acceleration();
  }
  double last_robot_time_{0.0};
  bool robot_time_started_{false};
  double last_dt_{0.001};
  double fixed_period_{0.001};        // robot_time이 없을 때 쓰는 고정 주기 = 1 / update_rate

  // ---- 시험용 debug 토픽 ----
  std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64MultiArray>> debug_pub_raw_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>> debug_pub_;
};

}  // namespace fr3_mpc_bridge
