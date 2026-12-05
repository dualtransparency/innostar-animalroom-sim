#ifndef SVTROBO_SWERVE_SWERVE_NODE_HPP_
#define SVTROBO_SWERVE_SWERVE_NODE_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <linux/can.h>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "svtrobo_swerve/steering_motor.h"
#include "svtrobo_swerve/swerve_kinematics.hpp"
#include "svtrobo_swerve/wheel_motor.h"

namespace svtrobo_swerve {

// Translation uses the same norm/deadzone as IK, including diagonal motion.
// Preserve the existing strictly-greater angular output threshold.
inline bool drive_command_is_moving(const Twist2D& twist, const IkOptions& options) {
  return std::hypot(twist.vx, twist.vy) >= options.cmd_deadzone ||
         std::fabs(twist.wz) > options.wz_deadzone;
}

// Pure state/geometry logic. Times are steady-clock seconds; measurements are
// actual received motor angles, never CSP setpoints or repeated ROS caches.
struct SteeringPrepareState {
  static constexpr double lease_s = .25, feedback_s = .15, tolerance_rad = .08;
  // CAN_ERR_FLAG in a RAW filter mask selects error-frame filtering on Linux.
  // Reject error frames separately in the receive path instead.
  static constexpr canid_t feedback_filter_mask = CAN_EFF_FLAG | CAN_RTR_FLAG | 0x1f00ff00U;
  bool active{false}, blocked{false}, ready{false};
  int mode{1};  // 1: common heading; 2: independent FL/FR/RL/RR headings.
  double heading{0.0}, last_request{-1e9}, stable_since{-1.0};
  std::array<double, 4> target_headings{};
  uint64_t generation{0};
  std::array<double, 4> actual{}, received{{-1e9, -1e9, -1e9, -1e9}};
  std::array<bool, 4> faults{{false, false, false, false}};

  bool stop_wheels() const { return active || blocked; }
  void cancel(bool latch) {
    if (active || blocked != latch) ++generation;
    active = false; blocked = latch; ready = false; stable_since = -1.;
  }
  void request(bool enable, double value, double now) {
    if (!std::isfinite(value) || !std::isfinite(now)) { cancel(true); return; }
    if (!enable) { cancel(false); return; }
    request_targets(1, {{value, value, value, value}}, now);
  }
  void request_targets(int requested_mode, std::array<double, 4> values, double now) {
    if ((requested_mode != 1 && requested_mode != 2) || !std::isfinite(now)) {
      cancel(true); return;
    }
    for (double& value : values) {
      if (!std::isfinite(value)) { cancel(true); return; }
      // Bounded normalization; never choose a pi-shifted wheel-speed branch.
      value = std::remainder(value, 2.*kPi);
    }
    if (requested_mode == 1) {
      for (double value : values)
        if (std::fabs(wrap_to_pi(value-values[0])) > 1e-9) { cancel(true); return; }
    }
    if (active && (now < last_request || now-last_request > lease_s)) {
      cancel(true); return;
    }
    // A lost lease cannot resume when delayed active=1 messages arrive.
    if (blocked) return;
    bool changed = !active || mode != requested_mode;
    for (size_t i = 0; i < 4; ++i)
      changed = changed || std::fabs(wrap_to_pi(values[i]-target_headings[i])) > 1e-9;
    if (changed) {
      ++generation; ready = false; stable_since = -1.;
    }
    active = true; mode = requested_mode; target_headings = values;
    heading = mode == 1 ? values[0] : 0.;
    last_request = now;
  }
  void request_frame(const std::vector<double>& values, double now) {
    if (values.size() == 2 && (values[0] == 0. || values[0] == 1.)) {
      request(values[0] == 1., values[1], now);
    } else if (values.size() == 5 && values[0] == 2.) {
      request_targets(2, {{values[1], values[2], values[3], values[4]}}, now);
    } else {
      cancel(true);
    }
  }
  void sample(size_t i, double angle, double stamp, bool fault) {
    if (i < 4 && std::isfinite(angle) && std::isfinite(stamp) && stamp >= received[i]) {
      actual[i] = angle; received[i] = stamp; faults[i] = fault;
    }
  }
  double oldest_age(double now) const {
    double age = 0.;
    for (double stamp : received) age = std::max(age, now-stamp);
    return age;
  }
  bool fresh(double now) const {
    for (size_t i = 0; i < 4; ++i)
      if (faults[i] || now < received[i] || now-received[i] > feedback_s) return false;
    return true;
  }
  double max_error(const std::array<double, 4>& zeros) const {
    double error = 0.;
    for (size_t i = 0; i < 4; ++i)
      error = std::max(error, std::fabs(wrap_to_pi(actual[i]-zeros[i]-target_headings[i])));
    return error;
  }
  void update(double now, const std::array<double, 4>& zeros, bool hubs_ok = true) {
    if (active && (now < last_request || now-last_request > lease_s)) cancel(true);
    const bool aligned = active && !blocked && hubs_ok && fresh(now) && max_error(zeros) <= tolerance_rad;
    if (!aligned) { stable_since = -1.; ready = false; return; }
    if (stable_since < 0.) stable_since = now;
    ready = now-stable_since >= .2;
  }
  std::array<double, 4> targets(const std::array<double, 4>& zeros,
                                const std::array<double, 4>& previous) const {
    std::array<double, 4> result{};
    for (size_t i = 0; i < 4; ++i)
      result[i] = previous[i]+wrap_to_pi(zeros[i]+target_headings[i]-previous[i]);
    return result;
  }
  std::array<double, 4> park_targets(double now, const std::array<double, 4>& previous) const {
    auto result = previous;
    for (size_t i = 0; i < 4; ++i)
      if (!faults[i] && now >= received[i] && now-received[i] <= feedback_s)
        result[i] = previous[i]+wrap_to_pi(actual[i]-previous[i]);
    return result;
  }
};

class SwerveNode : public rclcpp::Node {
public:
  SwerveNode();
  ~SwerveNode() override;

private:
  void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void prepare_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg);
  void open_steering_feedback();
  void poll_steering_feedback();
  void publish_prepare_status();
  void control_loop();
  void log_event(const std::string &event, const std::string &detail);

  // Hardware (same as chassis_control)
  RobStrideMotor steer_fl_;
  RobStrideMotor steer_fr_;
  RobStrideMotor steer_rl_;
  RobStrideMotor steer_rr_;
  std::unique_ptr<ZLAC8015D> hub_front_;
  std::unique_ptr<ZLAC8015D> hub_rear_;
  bool hub_front_ok_{false};
  bool hub_rear_ok_{false};

  void try_init_hub(std::unique_ptr<ZLAC8015D> &hub, bool &ok, int node_id,
                    const char *name);
  void safe_hub_speed(std::unique_ptr<ZLAC8015D> &hub, bool &ok,
                      const char *name, int16_t left_rpm, int16_t right_rpm);
  void publish_hub_drive_health();

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr prepare_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr prepare_pub_;
  rclcpp::TimerBase::SharedPtr prepare_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hub_drive_health_pub_;
  std::thread worker_;
  std::atomic<bool> running_{true};

  Twist2D twist_raw_{};
  Twist2D twist_filt_{};
  std::mutex twist_mutex_;
  SteeringPrepareState prepare_;
  uint64_t applied_prepare_generation_{0};
  int steer_feedback_socket_{-1};
  std::chrono::steady_clock::time_point last_command_time_{};
  double command_timeout_s_{0.5};
  bool auto_home_enabled_{false};
  bool clear_fault_on_start_{false};

  RobotGeometry geo_{};
  IkOptions ik_opt_{};
  std::array<double, 4> start_angle_{};
  std::array<double, 4> last_steer_cmd_{};
  std::array<double, 4> filtered_steer_{};
  std::array<bool, 4> flip_latched_{{false, false, false, false}};
  std::array<bool, 4> prev_flip_latched_{{false, false, false, false}};
  bool shared_flip_latched_{false};
  bool prev_shared_flip_{false};
  double flip_cooldown_s_{0.0};
  double idle_s_{0.0};
  double home_delay_s_{0.4};

  // Wheel direction macros matching chassis_control.h
  int fl_dir_{-1};
  int fr_dir_{1};
  int rl_dir_{-1};
  int rr_dir_{1};

  double max_steer_rate_{6.0};  // rad/s
  double filter_alpha_{0.8};
  double steer_csp_speed_{20.0};
  double twist_filter_alpha_{0.35};  // 指令低通，减轻边界抖
  double rpm_slew_per_s_{400.0};    // 轮速变号时限斜率，避免瞬间倒车感
  std::array<double, 4> last_sent_rpm_{{0, 0, 0, 0}};

  std::ofstream log_;
  std::mutex log_mutex_;
  std::string log_path_;
  double prev_vx_{0.0}, prev_vy_{0.0}, prev_wz_{0.0};
};

}  // namespace svtrobo_swerve

#endif
