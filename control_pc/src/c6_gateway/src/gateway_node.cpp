// Design memo (public repo, 2026-12)
// Role: gateway between the network (main PC, ROS domain 42, wired card) and the local bridge domain 41 (loopback), two DDS contexts in one process.
// In/out: /mpc/joint_trajectory from the main PC -> the bridge's target topic (with forward_plan, the whole plan first, on the plan topic); progress file for the run script.
// Why: the real-time bridge stays localhost-only; only this process talks to the network.
// C-6 gateway (2026-11-19, two-context version). One ordinary (non-real-time) process between the main PC and
// fr3_mpc_bridge. It joins two ROS networks at the same time, each with its own rclcpp context, DDS participant,
// domain and Fast DDS transport settings:
//
//   control side  (context "ctrl"): the bridge's domain, loopback only (UDP 127.0.0.1 + shared memory, the same
//                                   transports the localhost-only bridge uses; profile c6_ctrl, = T1 "v_lo")
//                 publishes  Float64MultiArray  target -> /NS_1/mpc_target_controller/target
//                 subscribes JointState         state  <- /NS_1/franka/joint_states
//   network side  (context "net") : domain 42, wired LAN card only (+ loopback for tools on this PC); not eno1
//                                   (robot) and not Wi-Fi (profile c6_net, explicit unicast locators = T1 "v_explicit")
//                 subscribes JointTrajectory    target <- /mpc/joint_trajectory
//                 publishes  JointState         state  -> /c6/joint_states,  stats -> /c6/stats
//
// Why two contexts: with one participant, a non-loopback address in the interface whitelist made Fast DDS stop
// announcing 127.0.0.1, so the localhost-only bridge and the gateway did not find each other (T1_REPORT.md).
// Why not one XML default profile: rmw_fastrtps creates every participant from the Fast DDS factory's default
// participant QoS, and a default XML profile is one per process. Here the gateway loads one XML file with two
// named (non-default) profiles and makes each one the factory default just before the first node of its context is
// created (rmw_fastrtps creates the participant when the first node of a context is created).
//
// Hand-over between the two sides happens inside this process: the network-side target callback publishes on the
// control-side publisher, the control-side state callback publishes on the network-side publisher. Publishers are
// thread safe. The receive callbacks do not open files and do not grow containers (the target message and the log
// are allocated up front; when the log is full, rows are counted as overflow). Message objects themselves are
// allocated by rclcpp, as for every subscriber.
//
// Process settings (environment, read before any context exists):
//   C6_FASTDDS_XML   file with the participant profiles (required)
//   C6_CTRL_DOMAIN   domain of the bridge (required)          C6_NET_DOMAIN   network domain (default 42)
//   C6_CTRL_PROFILE  (default c6_ctrl)                         C6_NET_PROFILE  (default c6_net)
//   C6_NET_IFACE     wired LAN card (default <CTRL_WIRED_IF>). Its IPv4 address must be in the c6_net whitelist,
//                    and the whitelist may contain nothing else than that address and 127.0.0.1.
//   FASTRTPS_DEFAULT_PROFILES_FILE must not be set; ROS_LOCALHOST_ONLY is ignored (set to 0 for both contexts).
// Node parameters (both nodes get the command line; read on the network node): as before (topics, send_velocity,
// joint_names, log_csv, log_capacity, state_in_depth).
//
// (night1202 copy, 2026-12-02) forward_plan (default false = old behaviour): also publish the whole trajectory on
// plan_out_topic (/NS_1/mpc_target_controller/plan), Float64MultiArray, BEFORE the usual 7-value target:
//   [0] 1 (layout version) [1] header.stamp [s] [2] n points (1..16, extra points dropped and counted)
//   [3] velocities present (1/0) [4] accelerations present (1/0), then per point: time_from_start [s], positions 7,
//   velocities 7, accelerations 7 (0 when absent), joints in joint_names order. Fixed length 5 + 16 x 22.
// A point with a wrong position / velocity / acceleration count or NaN rejects the message (same counters as before).
//
// stats layout ([i] = value, all counters cumulative since start):
//  [0] system time s  [1] targets received  [2] forwarded  [3] rejected (all reasons)
//  [4] states received  [5] states republished  [6] log rows dropped (log full)
//  [7] process CPU user s  [8] process CPU system s
//  [9] rejected: joint names  [10] no point  [11] position count  [12] velocity count  [13] NaN/inf

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <sys/resource.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/domain/qos/DomainParticipantQos.hpp>
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.h>
#include <fastdds/rtps/transport/shared_mem/SharedMemTransportDescriptor.h>
#include <rclcpp/rclcpp.hpp>
#include <rmw/rmw.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace c6_gateway {

namespace dds = eprosima::fastdds::dds;
using ReturnCode = eprosima::fastrtps::types::ReturnCode_t;

constexpr int kN = 7;
constexpr int kStatsSize = 14;

enum Status : uint8_t { kOk = 0, kNames = 1, kNoPoint = 2, kPosCount = 3, kVelCount = 4, kNotFinite = 5 };
constexpr int kNumStatus = 6;

struct LogRow {
  uint64_t seq;            // receive order (1, 2, ...)
  int64_t recv_sys_ns;     // system clock at callback entry
  int64_t recv_steady_ns;  // steady clock at callback entry
  int64_t stamp_ns;        // header.stamp of the message
  int64_t pub_sys_ns;      // system clock right after publish (0 when rejected)
  uint8_t status;          // Status
};

inline int64_t sysNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch()).count();
}
inline int64_t steadyNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ------------------------------------------------------------------ process setup helpers (before any context)
std::string envOr(const char* name, const std::string& dflt) {
  const char* v = std::getenv(name);
  return (v != nullptr && v[0] != '\0') ? std::string(v) : dflt;
}

std::string interfaceIPv4(const std::string& iface) {
  ifaddrs* list = nullptr;
  if (getifaddrs(&list) != 0) {
    throw std::runtime_error("getifaddrs failed");
  }
  std::string ip;
  for (ifaddrs* a = list; a != nullptr; a = a->ifa_next) {
    if (a->ifa_addr != nullptr && a->ifa_addr->sa_family == AF_INET && iface == a->ifa_name) {
      char buf[INET_ADDRSTRLEN] = {0};
      inet_ntop(AF_INET, &reinterpret_cast<sockaddr_in*>(a->ifa_addr)->sin_addr, buf, sizeof(buf));
      ip = buf;
      break;
    }
  }
  freeifaddrs(list);
  if (ip.empty()) {
    throw std::runtime_error("interface " + iface + " has no IPv4 address");
  }
  return ip;
}

// Collects the UDPv4 whitelist entries and whether shared memory is present; checks builtin transports are off.
std::set<std::string> udpWhitelist(const dds::DomainParticipantQos& q, const std::string& what, bool* has_shm) {
  if (q.transport().use_builtin_transports) {
    throw std::runtime_error(what + ": useBuiltinTransports must be false");
  }
  std::set<std::string> wl;
  bool udp = false;
  *has_shm = false;
  for (const auto& t : q.transport().user_transports) {
    if (auto u = std::dynamic_pointer_cast<eprosima::fastdds::rtps::UDPv4TransportDescriptor>(t)) {
      udp = true;
      if (u->interfaceWhiteList.empty()) {
        throw std::runtime_error(what + ": UDPv4 transport without interfaceWhiteList (would use every card)");
      }
      wl.insert(u->interfaceWhiteList.begin(), u->interfaceWhiteList.end());
    } else if (std::dynamic_pointer_cast<eprosima::fastdds::rtps::SharedMemTransportDescriptor>(t)) {
      *has_shm = true;
    } else {
      throw std::runtime_error(what + ": only UDPv4 and SHM transports are allowed");
    }
  }
  if (!udp) {
    throw std::runtime_error(what + ": no UDPv4 transport");
  }
  return wl;
}

std::string joinSet(const std::set<std::string>& s) {
  std::string out;
  for (const auto& x : s) out += (out.empty() ? "" : ",") + x;
  return out;
}

struct Profiles {
  dds::DomainParticipantQos ctrl, net;
  std::string summary;
};

// Loads the XML, takes the two named profiles and checks the transports:
//   ctrl: UDPv4 whitelist exactly {127.0.0.1} (+ optional SHM)
//   net : UDPv4 whitelist contains the wired card's address, nothing but {wired, 127.0.0.1}
Profiles loadProfiles(const std::string& xml, const std::string& ctrl_name, const std::string& net_name,
                      const std::string& wired_ip) {
  auto* f = dds::DomainParticipantFactory::get_instance();
  f->load_profiles();  // default (environment) profiles first, so they cannot be loaded later over ours
  if (f->load_XML_profiles_file(xml) != ReturnCode::RETCODE_OK) {
    throw std::runtime_error("cannot load " + xml);
  }
  Profiles p;
  if (f->get_participant_qos_from_profile(ctrl_name, p.ctrl) != ReturnCode::RETCODE_OK) {
    throw std::runtime_error("profile " + ctrl_name + " not found in " + xml);
  }
  if (f->get_participant_qos_from_profile(net_name, p.net) != ReturnCode::RETCODE_OK) {
    throw std::runtime_error("profile " + net_name + " not found in " + xml);
  }
  bool shm_c = false, shm_n = false;
  const auto wl_c = udpWhitelist(p.ctrl, ctrl_name, &shm_c);
  const auto wl_n = udpWhitelist(p.net, net_name, &shm_n);
  if (wl_c != std::set<std::string>{"127.0.0.1"}) {
    throw std::runtime_error(ctrl_name + ": UDP whitelist must be exactly 127.0.0.1, is " + joinSet(wl_c));
  }
  if (wl_n.count(wired_ip) == 0) {
    throw std::runtime_error(net_name + ": UDP whitelist " + joinSet(wl_n) + " does not contain the wired card " +
                             wired_ip + " (DHCP address changed? regenerate the XML)");
  }
  for (const auto& a : wl_n) {
    if (a != wired_ip && a != "127.0.0.1") {
      throw std::runtime_error(net_name + ": UDP whitelist may only hold " + wired_ip + " and 127.0.0.1, has " + a);
    }
  }
  p.summary = ctrl_name + " udp=" + joinSet(wl_c) + (shm_c ? " +shm" : "") + " | " + net_name +
              " udp=" + joinSet(wl_n) + (shm_n ? " +shm" : "");
  return p;
}

// ------------------------------------------------------------------ the gateway
// The network-side node is this object; the control-side node is created separately (other context) and handed in.
class Gateway : public rclcpp::Node {
 public:
  Gateway(const rclcpp::NodeOptions& net_options, rclcpp::Node::SharedPtr ctrl_node)
      : Node("c6_gateway", net_options), ctrl_(std::move(ctrl_node)) {
    const auto target_in = declare_parameter<std::string>("target_in_topic", "/mpc/joint_trajectory");
    const auto target_out = declare_parameter<std::string>("target_out_topic", "/NS_1/mpc_target_controller/target");
    const auto state_in = declare_parameter<std::string>("state_in_topic", "/NS_1/franka/joint_states");
    const auto state_out = declare_parameter<std::string>("state_out_topic", "/c6/joint_states");
    const auto stats_topic = declare_parameter<std::string>("stats_topic", "/c6/stats");
    const auto state_in_depth = declare_parameter<int>("state_in_depth", 5);
    send_velocity_ = declare_parameter<bool>("send_velocity", false);
    log_csv_ = declare_parameter<std::string>("log_csv", "");
    // (2026-11-20) optional: once a second write "time_s targets_received forwarded" to this file (tmp + rename).
    // Lets run_real_step3.sh --end-after-idle see target progress without ROS tools. Empty = off (old behaviour).
    progress_file_ = declare_parameter<std::string>("progress_file", "");
    const auto log_capacity = declare_parameter<int>("log_capacity", 200000);
    forward_plan_ = declare_parameter<bool>("forward_plan", false);   // (night1202)
    const auto plan_out = declare_parameter<std::string>("plan_out_topic", "/NS_1/mpc_target_controller/plan");
    expected_ = declare_parameter<std::vector<std::string>>(
        "joint_names", {"fr3_joint1", "fr3_joint2", "fr3_joint3", "fr3_joint4", "fr3_joint5", "fr3_joint6",
                        "fr3_joint7"});
    if (expected_.size() != static_cast<size_t>(kN)) {
      throw std::runtime_error("joint_names must have 7 entries");
    }

    log_.reserve(static_cast<size_t>(std::max(0, static_cast<int>(log_capacity))));
    out_.data.assign(send_velocity_ ? 2 * kN : kN, 0.0);
    stats_.data.assign(kStatsSize, 0.0);

    const auto qos = rclcpp::QoS(1).best_effort();
    // control side (bridge's domain, loopback only)
    target_pub_ = ctrl_->create_publisher<std_msgs::msg::Float64MultiArray>(target_out, qos);
    if (forward_plan_) {   // (night1202)
      plan_out_.data.assign(kPlanHead + kPlanMax * kPlanPt, 0.0);
      plan_pub_ = ctrl_->create_publisher<std_msgs::msg::Float64MultiArray>(plan_out, qos);
      RCLCPP_INFO(get_logger(), "night1202: forward_plan on -> %s (max %d points)", plan_out.c_str(), kPlanMax);
    }
    state_sub_ = ctrl_->create_subscription<sensor_msgs::msg::JointState>(
        state_in, rclcpp::QoS(static_cast<size_t>(std::max<int64_t>(1, state_in_depth))).best_effort(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { onState(*m); });
    // network side (domain 42, wired card)
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>(state_out, qos);
    stats_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(stats_topic, rclcpp::QoS(10));
    target_sub_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
        target_in, qos, [this](trajectory_msgs::msg::JointTrajectory::ConstSharedPtr m) { onTarget(*m); });
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { publishStats(); });

    RCLCPP_INFO(get_logger(), "net: %s -> ctrl: %s (%d values); ctrl: %s -> net: %s; stats %s; log %s (capacity %ld)",
                target_in.c_str(), target_out.c_str(), static_cast<int>(out_.data.size()), state_in.c_str(),
                state_out.c_str(), stats_topic.c_str(), log_csv_.empty() ? "(none)" : log_csv_.c_str(),
                static_cast<long>(log_capacity));
  }

  // Called after both executors stopped. Writes the CSV and a short summary.
  void writeLog() {
    publishStats();  // refresh counters in stats_ (publishes only while the context is still ok)
    if (log_csv_.empty()) {
      return;
    }
    FILE* f = std::fopen(log_csv_.c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "c6_gateway: cannot open %s\n", log_csv_.c_str());
      return;
    }
    std::fprintf(f, "seq,recv_sys_ns,recv_steady_ns,stamp_ns,pub_sys_ns,status\n");
    for (const auto& r : log_) {
      std::fprintf(f, "%llu,%lld,%lld,%lld,%lld,%u\n", static_cast<unsigned long long>(r.seq),
                   static_cast<long long>(r.recv_sys_ns), static_cast<long long>(r.recv_steady_ns),
                   static_cast<long long>(r.stamp_ns), static_cast<long long>(r.pub_sys_ns),
                   static_cast<unsigned>(r.status));
    }
    std::fclose(f);
    const std::string sp = log_csv_ + ".summary.txt";
    FILE* s = std::fopen(sp.c_str(), "w");
    if (s != nullptr) {
      const char* names[kStatsSize] = {"time_s", "targets_received", "forwarded", "rejected", "states_received",
                                       "states_republished", "log_overflow", "cpu_user_s", "cpu_sys_s",
                                       "rej_names", "rej_no_point", "rej_pos_count", "rej_vel_count",
                                       "rej_not_finite"};
      for (int i = 0; i < kStatsSize; ++i) {
        std::fprintf(s, "%s=%.6f\n", names[i], stats_.data[static_cast<size_t>(i)]);
      }
      std::fprintf(s, "start_sys_ns=%lld\n", static_cast<long long>(start_sys_ns_));
      if (forward_plan_) {   // (night1202)
        std::fprintf(s, "plans_forwarded=%llu\nplan_dropped_points=%llu\n", static_cast<unsigned long long>(plans_forwarded_),
                     static_cast<unsigned long long>(plan_dropped_points_));
      }
      std::fprintf(s, "transports=%s\n", transports_.c_str());
      std::fclose(s);
    }
  }

  void setTransportsSummary(const std::string& s) { transports_ = s; }

 private:
  // network-side executor thread
  void onTarget(const trajectory_msgs::msg::JointTrajectory& m) {
    const int64_t recv_sys = sysNs();
    const int64_t recv_steady = steadyNs();
    const uint64_t seq = received_.fetch_add(1, std::memory_order_relaxed) + 1;
    const uint8_t st = check(m);
    int64_t pub_sys = 0;
    if (st == kOk && forward_plan_) {   // (night1202) whole plan first, then the usual target
      auto& d = plan_out_.data;
      const size_t n = std::min(m.points.size(), static_cast<size_t>(kPlanMax));
      if (m.points.size() > n) plan_dropped_points_ += m.points.size() - n;
      const bool hv = !m.points[0].velocities.empty(), ha = !m.points[0].accelerations.empty();
      d[0] = 1.0;
      d[1] = static_cast<double>(m.header.stamp.sec) + 1e-9 * static_cast<double>(m.header.stamp.nanosec);
      d[2] = static_cast<double>(n);
      d[3] = hv ? 1.0 : 0.0;
      d[4] = ha ? 1.0 : 0.0;
      for (size_t k = 0; k < n; ++k) {
        const auto& q = m.points[k];
        const size_t b = kPlanHead + k * kPlanPt;
        d[b] = static_cast<double>(q.time_from_start.sec) + 1e-9 * static_cast<double>(q.time_from_start.nanosec);
        for (int i = 0; i < kN; ++i) {
          const size_t src = static_cast<size_t>(map_[i]);
          d[b + 1 + i] = q.positions[src];
          d[b + 1 + kN + i] = hv ? q.velocities[src] : 0.0;
          d[b + 1 + 2 * kN + i] = ha ? q.accelerations[src] : 0.0;
        }
      }
      plan_pub_->publish(plan_out_);
      ++plans_forwarded_;
    }
    if (st == kOk) {
      const auto& p = m.points[0];
      for (int i = 0; i < kN; ++i) {
        out_.data[static_cast<size_t>(i)] = p.positions[static_cast<size_t>(map_[i])];
        if (send_velocity_) {
          out_.data[static_cast<size_t>(kN + i)] = p.velocities[static_cast<size_t>(map_[i])];
        }
      }
      target_pub_->publish(out_);  // control-side publisher, same process
      pub_sys = sysNs();
      forwarded_.fetch_add(1, std::memory_order_relaxed);
    } else {
      rejected_[st].fetch_add(1, std::memory_order_relaxed);
    }
    if (log_.size() < log_.capacity()) {
      const int64_t stamp = static_cast<int64_t>(m.header.stamp.sec) * 1000000000LL + m.header.stamp.nanosec;
      log_.push_back(LogRow{seq, recv_sys, recv_steady, stamp, pub_sys, st});
    } else {
      log_overflow_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  uint8_t check(const trajectory_msgs::msg::JointTrajectory& m) {
    if (m.joint_names.size() != static_cast<size_t>(kN)) {
      return kNames;
    }
    for (int i = 0; i < kN; ++i) {
      map_[i] = -1;
      for (int j = 0; j < kN; ++j) {
        if (m.joint_names[static_cast<size_t>(j)] == expected_[static_cast<size_t>(i)]) {
          map_[i] = j;
          break;
        }
      }
      if (map_[i] < 0) {
        return kNames;
      }
    }
    if (m.points.empty()) {
      return kNoPoint;
    }
    const auto& p = m.points[0];
    if (p.positions.size() != static_cast<size_t>(kN)) {
      return kPosCount;
    }
    if (send_velocity_ && p.velocities.size() != static_cast<size_t>(kN)) {
      return kVelCount;
    }
    if (forward_plan_) {   // (night1202) every forwarded point must be complete and finite
      const bool hv = !p.velocities.empty(), ha = !p.accelerations.empty();
      const size_t n = std::min(m.points.size(), static_cast<size_t>(kPlanMax));
      for (size_t k = 0; k < n; ++k) {
        const auto& q = m.points[k];
        if (q.positions.size() != static_cast<size_t>(kN)) return kPosCount;
        if ((hv && q.velocities.size() != static_cast<size_t>(kN)) || (!hv && !q.velocities.empty())) return kVelCount;
        if ((ha && q.accelerations.size() != static_cast<size_t>(kN)) || (!ha && !q.accelerations.empty())) return kVelCount;
        for (int i = 0; i < kN; ++i) {
          if (!std::isfinite(q.positions[static_cast<size_t>(i)]) || (hv && !std::isfinite(q.velocities[static_cast<size_t>(i)])) ||
              (ha && !std::isfinite(q.accelerations[static_cast<size_t>(i)]))) return kNotFinite;
        }
      }
    }
    for (int i = 0; i < kN; ++i) {
      if (!std::isfinite(p.positions[static_cast<size_t>(i)])) {
        return kNotFinite;
      }
      if (send_velocity_ && !std::isfinite(p.velocities[static_cast<size_t>(i)])) {
        return kNotFinite;
      }
    }
    return kOk;
  }

  // control-side executor thread
  void onState(const sensor_msgs::msg::JointState& m) {
    states_in_.fetch_add(1, std::memory_order_relaxed);
    state_pub_->publish(m);  // network-side publisher, same process
    states_out_.fetch_add(1, std::memory_order_relaxed);
  }

  // network-side executor thread (timer) and main thread after both executors stopped
  void publishStats() {
    rusage ru{};
    getrusage(RUSAGE_SELF, &ru);
    uint64_t rej = 0;
    for (int i = 1; i < kNumStatus; ++i) {
      rej += rejected_[i].load(std::memory_order_relaxed);
    }
    auto& d = stats_.data;
    d[0] = static_cast<double>(sysNs()) * 1e-9;
    d[1] = static_cast<double>(received_.load(std::memory_order_relaxed));
    d[2] = static_cast<double>(forwarded_.load(std::memory_order_relaxed));
    d[3] = static_cast<double>(rej);
    d[4] = static_cast<double>(states_in_.load(std::memory_order_relaxed));
    d[5] = static_cast<double>(states_out_.load(std::memory_order_relaxed));
    d[6] = static_cast<double>(log_overflow_.load(std::memory_order_relaxed));
    d[7] = static_cast<double>(ru.ru_utime.tv_sec) + 1e-6 * static_cast<double>(ru.ru_utime.tv_usec);
    d[8] = static_cast<double>(ru.ru_stime.tv_sec) + 1e-6 * static_cast<double>(ru.ru_stime.tv_usec);
    for (int i = 1; i < kNumStatus; ++i) {
      d[static_cast<size_t>(8 + i)] = static_cast<double>(rejected_[i].load(std::memory_order_relaxed));
    }
    if (get_node_base_interface()->get_context()->is_valid()) {
      stats_pub_->publish(stats_);
    }
    if (!progress_file_.empty()) {
      const std::string tmp = progress_file_ + ".tmp";
      if (FILE* f = std::fopen(tmp.c_str(), "w")) {
        std::fprintf(f, "%.3f %.0f %.0f\n", d[0], d[1], d[2]);
        std::fclose(f);
        std::rename(tmp.c_str(), progress_file_.c_str());
      }
    }
  }

  rclcpp::Node::SharedPtr ctrl_;
  std::vector<std::string> expected_;
  bool send_velocity_{false};
  std::string log_csv_;
  std::string progress_file_;
  std::string transports_;
  std::array<int, kN> map_{};                    // network thread only
  // (night1202) forward_plan
  static constexpr int kPlanMax = 16;
  static constexpr size_t kPlanHead = 5, kPlanPt = 1 + 3 * kN;
  bool forward_plan_{false};
  std_msgs::msg::Float64MultiArray plan_out_;    // network thread only
  uint64_t plans_forwarded_{0}, plan_dropped_points_{0};   // network thread only (read after the stop)
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr plan_pub_;   // ctrl
  std_msgs::msg::Float64MultiArray out_;         // network thread only
  std_msgs::msg::Float64MultiArray stats_;       // network thread (timer), then main thread after the stop
  std::vector<LogRow> log_;                      // network thread only (read after the stop)

  std::atomic<uint64_t> received_{0}, forwarded_{0}, states_in_{0}, states_out_{0}, log_overflow_{0};
  std::array<std::atomic<uint64_t>, kNumStatus> rejected_{};
  int64_t start_sys_ns_{sysNs()};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr target_pub_;   // ctrl
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;     // ctrl
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;        // net
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr stats_pub_;    // net
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr target_sub_;  // net
  rclcpp::TimerBase::SharedPtr timer_;                                          // net
};

}  // namespace c6_gateway

int main(int argc, char** argv) {
  using namespace c6_gateway;
  try {
    // ---- process settings and checks (no ROS yet)
    const std::string xml = envOr("C6_FASTDDS_XML", "");
    const std::string ctrl_dom_s = envOr("C6_CTRL_DOMAIN", "");
    if (xml.empty() || ctrl_dom_s.empty()) {
      throw std::runtime_error("set C6_FASTDDS_XML and C6_CTRL_DOMAIN");
    }
    const size_t ctrl_dom = static_cast<size_t>(std::stoul(ctrl_dom_s));
    const size_t net_dom = static_cast<size_t>(std::stoul(envOr("C6_NET_DOMAIN", "42")));
    if (ctrl_dom == net_dom) {
      throw std::runtime_error("C6_CTRL_DOMAIN and C6_NET_DOMAIN must differ");
    }
    if (!envOr("FASTRTPS_DEFAULT_PROFILES_FILE", "").empty()) {
      throw std::runtime_error("unset FASTRTPS_DEFAULT_PROFILES_FILE (the gateway picks its two profiles itself)");
    }
    const std::string rmw = rmw_get_implementation_identifier();
    if (rmw != "rmw_fastrtps_cpp") {
      throw std::runtime_error("needs rmw_fastrtps_cpp, running " + rmw);
    }
    const std::string iface = envOr("C6_NET_IFACE", "<CTRL_WIRED_IF>");
    const std::string wired_ip = interfaceIPv4(iface);
    Profiles prof = loadProfiles(xml, envOr("C6_CTRL_PROFILE", "c6_ctrl"), envOr("C6_NET_PROFILE", "c6_net"), wired_ip);
    // rcl reads ROS_LOCALHOST_ONLY for every context; both contexts take their transports from the profiles instead.
    setenv("ROS_LOCALHOST_ONLY", "0", 1);
    auto* factory = eprosima::fastdds::dds::DomainParticipantFactory::get_instance();

    // ---- control side: context, then make c6_ctrl the factory default, then the first node (creates the participant)
    auto ctx_ctrl = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions io_ctrl;
    io_ctrl.set_domain_id(ctrl_dom);
    ctx_ctrl->init(argc, argv, io_ctrl);
    if (factory->set_default_participant_qos(prof.ctrl) != ReturnCode::RETCODE_OK) {
      throw std::runtime_error("set_default_participant_qos(ctrl) failed");
    }
    auto ctrl_node = std::make_shared<rclcpp::Node>("c6_gateway_ctrl", rclcpp::NodeOptions().context(ctx_ctrl));

    // ---- network side
    auto ctx_net = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions io_net;
    io_net.set_domain_id(net_dom);
    ctx_net->init(argc, argv, io_net);
    if (factory->set_default_participant_qos(prof.net) != ReturnCode::RETCODE_OK) {
      throw std::runtime_error("set_default_participant_qos(net) failed");
    }
    auto gw = std::make_shared<Gateway>(rclcpp::NodeOptions().context(ctx_net), ctrl_node);
    gw->setTransportsSummary(prof.summary);
    RCLCPP_INFO(gw->get_logger(), "ctrl domain %zu, net domain %zu, wired %s=%s, transports: %s", ctrl_dom, net_dom,
                iface.c_str(), wired_ip.c_str(), prof.summary.c_str());

    // SIGINT/SIGTERM shut down every initialized context (rclcpp signal handler)
    rclcpp::install_signal_handlers();

    // ---- one executor per context; control side in its own thread
    rclcpp::ExecutorOptions eo_ctrl;
    eo_ctrl.context = ctx_ctrl;
    rclcpp::executors::SingleThreadedExecutor ex_ctrl(eo_ctrl);
    ex_ctrl.add_node(ctrl_node);
    rclcpp::ExecutorOptions eo_net;
    eo_net.context = ctx_net;
    rclcpp::executors::SingleThreadedExecutor ex_net(eo_net);
    ex_net.add_node(gw);
    std::thread t_ctrl([&ex_ctrl]() { ex_ctrl.spin(); });
    ex_net.spin();
    // one side stopped (signal): stop the other one too
    ctx_ctrl->shutdown("c6_gateway: network side stopped");
    t_ctrl.join();
    if (ctx_net->is_valid()) {
      ctx_net->shutdown("c6_gateway: done");
    }
    gw->writeLog();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "c6_gateway: %s\n", e.what());
    return 1;
  }
  return 0;
}
