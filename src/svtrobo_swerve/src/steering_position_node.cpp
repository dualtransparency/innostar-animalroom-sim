#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "svtrobo_swerve/steering_motor.h"

using namespace std::chrono_literals;

namespace {
constexpr uint8_t kMasterId = 0xFF;
constexpr uint8_t kFrontLeftMotorId = 0x65;
constexpr uint8_t kFrontRightMotorId = 0x66;
constexpr uint8_t kRearLeftMotorId = 0x67;
constexpr uint8_t kRearRightMotorId = 0x68;
constexpr int kDefaultActuatorType = 0;
constexpr int kDefaultReceiveTimeoutMs = 2;
constexpr double kPi = 3.14159265358979323846;

double wrap_to_pi(double a) {
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
  return a;
}
}  // namespace

class SteeringPositionNode : public rclcpp::Node {
public:
  SteeringPositionNode() : Node("steering_position_node") {
    declare_parameter<std::string>("can_interface", "can2");
    declare_parameter<double>("publish_hz", 20.0);
    declare_parameter<int>("receive_timeout_ms", kDefaultReceiveTimeoutMs);
    declare_parameter<double>("robot.fl_motor_start_angle", 0.0);
    declare_parameter<double>("robot.fr_motor_start_angle", 0.0);
    declare_parameter<double>("robot.rl_motor_start_angle", 0.0);
    declare_parameter<double>("robot.rr_motor_start_angle", 0.0);

    get_parameter("can_interface", can_interface_);
    get_parameter("publish_hz", publish_hz_);
    get_parameter("receive_timeout_ms", receive_timeout_ms_);
    get_parameter("robot.fl_motor_start_angle", start_angle_fl_);
    get_parameter("robot.fr_motor_start_angle", start_angle_fr_);
    get_parameter("robot.rl_motor_start_angle", start_angle_rl_);
    get_parameter("robot.rr_motor_start_angle", start_angle_rr_);

    if (publish_hz_ <= 0.0) {
      publish_hz_ = 20.0;
    }
    if (receive_timeout_ms_ < 1) {
      receive_timeout_ms_ = kDefaultReceiveTimeoutMs;
    }

    RCLCPP_INFO(get_logger(),
                "steer zeros (rad) FL=%.4f FR=%.4f RL=%.4f RR=%.4f; "
                "topics publish wrap_to_pi(raw - zero)",
                start_angle_fl_, start_angle_fr_, start_angle_rl_,
                start_angle_rr_);

    front_left_motor_ = std::make_unique<RobStrideMotor>(
        can_interface_, kMasterId, kFrontLeftMotorId, kDefaultActuatorType);
    front_right_motor_ = std::make_unique<RobStrideMotor>(
        can_interface_, kMasterId, kFrontRightMotorId, kDefaultActuatorType);
    rear_left_motor_ = std::make_unique<RobStrideMotor>(
        can_interface_, kMasterId, kRearLeftMotorId, kDefaultActuatorType);
    rear_right_motor_ = std::make_unique<RobStrideMotor>(
        can_interface_, kMasterId, kRearRightMotorId, kDefaultActuatorType);

    pub_front_left_ = create_publisher<std_msgs::msg::Float64>(
        "/front_left_steering_angle", 10);
    pub_front_right_ = create_publisher<std_msgs::msg::Float64>(
        "/front_right_steering_angle", 10);
    pub_rear_left_ = create_publisher<std_msgs::msg::Float64>(
        "/rear_left_steering_angle", 10);
    pub_rear_right_ = create_publisher<std_msgs::msg::Float64>(
        "/rear_right_steering_angle", 10);
    // 聚合话题顺序: [FL, FR, RL, RR]，单位 rad，相对标定零位
    pub_all_angles_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        "/all_steering_angles", 10);

    {
      auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
      health_pub_ = create_publisher<std_msgs::msg::String>("/health/steer", qos);
      publish_steer_health("启动中(等待角度反馈)");
    }

    const auto period =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::duration<double>(1.0 / publish_hz_));
    timer_ = create_wall_timer(
        period.count() > 0 ? period : 50ms,
        std::bind(&SteeringPositionNode::publish_angles, this));

    worker_thread_ = std::thread(&SteeringPositionNode::receive_loop, this);
  }

  ~SteeringPositionNode() override {
    running_ = false;
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

private:
  bool receive_motor_feedback(RobStrideMotor &motor, double &cached_angle,
                              bool &has_angle, const char *name) {
    try {
      const bool ok =
          motor.receive_status_frame(static_cast<double>(receive_timeout_ms_) / 1000.0);
      if (!ok) {
        return false;
      }

      const double angle = static_cast<double>(motor.position_);
      if (std::isfinite(angle)) {
        std::lock_guard<std::mutex> lock(cache_mutex_);
        cached_angle = angle;
        has_angle = true;
        return true;
      }

      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "%s angle is invalid", name);
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Failed to read %s: %s", name, e.what());
    }

    return false;
  }

  void receive_loop() {
    while (running_) {
      bool received_any = false;
      received_any |= receive_motor_feedback(*front_left_motor_, front_left_angle_,
                                             has_front_left_angle_, "front_left");
      received_any |= receive_motor_feedback(*front_right_motor_, front_right_angle_,
                                             has_front_right_angle_, "front_right");
      received_any |= receive_motor_feedback(*rear_left_motor_, rear_left_angle_,
                                             has_rear_left_angle_, "rear_left");
      received_any |= receive_motor_feedback(*rear_right_motor_, rear_right_angle_,
                                             has_rear_right_angle_, "rear_right");

      if (!received_any) {
        std::this_thread::sleep_for(1ms);
      }
    }
  }

  void publish_steer_health(const std::string& text) {
    if (!health_pub_) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = text;
    health_pub_->publish(msg);
  }

  void publish_angles() {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    std_msgs::msg::Float64 msg;

    // 相对标定零位（与 IK 一致）：wrap_to_pi(raw - start_angle)
    const double fl_rel = wrap_to_pi(front_left_angle_ - start_angle_fl_);
    const double fr_rel = wrap_to_pi(front_right_angle_ - start_angle_fr_);
    const double rl_rel = wrap_to_pi(rear_left_angle_ - start_angle_rl_);
    const double rr_rel = wrap_to_pi(rear_right_angle_ - start_angle_rr_);

    if (has_front_left_angle_) {
      msg.data = fl_rel;
      pub_front_left_->publish(msg);
    }
    if (has_front_right_angle_) {
      msg.data = fr_rel;
      pub_front_right_->publish(msg);
    }
    if (has_rear_left_angle_) {
      msg.data = rl_rel;
      pub_rear_left_->publish(msg);
    }
    if (has_rear_right_angle_) {
      msg.data = rr_rel;
      pub_rear_right_->publish(msg);
    }

    if (has_front_left_angle_ && has_front_right_angle_ &&
        has_rear_left_angle_ && has_rear_right_angle_) {
      std_msgs::msg::Float64MultiArray all_msg;
      all_msg.data = {fl_rel, fr_rel, rl_rel, rr_rel};
      pub_all_angles_->publish(all_msg);
      publish_steer_health("正常");
    } else {
      std::string detail = "故障(缺反馈";
      if (!has_front_left_angle_) detail += " 前左";
      if (!has_front_right_angle_) detail += " 前右";
      if (!has_rear_left_angle_) detail += " 后左";
      if (!has_rear_right_angle_) detail += " 后右";
      detail += ",查can2)";
      publish_steer_health(detail);
    }
  }

  std::string can_interface_ = "can2";
  double publish_hz_ = 20.0;
  int receive_timeout_ms_ = kDefaultReceiveTimeoutMs;
  double start_angle_fl_ = 0.0;
  double start_angle_fr_ = 0.0;
  double start_angle_rl_ = 0.0;
  double start_angle_rr_ = 0.0;
  std::atomic<bool> running_{true};
  std::thread worker_thread_;
  std::mutex cache_mutex_;

  double front_left_angle_ = 0.0;
  double front_right_angle_ = 0.0;
  double rear_left_angle_ = 0.0;
  double rear_right_angle_ = 0.0;
  bool has_front_left_angle_ = false;
  bool has_front_right_angle_ = false;
  bool has_rear_left_angle_ = false;
  bool has_rear_right_angle_ = false;

  std::unique_ptr<RobStrideMotor> front_left_motor_;
  std::unique_ptr<RobStrideMotor> front_right_motor_;
  std::unique_ptr<RobStrideMotor> rear_left_motor_;
  std::unique_ptr<RobStrideMotor> rear_right_motor_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_front_left_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_front_right_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_rear_left_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_rear_right_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_all_angles_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<SteeringPositionNode>();
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("steering_position_node"), "%s", e.what());
    try {
      auto n = std::make_shared<rclcpp::Node>("steering_position_fail");
      auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
      auto pub = n->create_publisher<std_msgs::msg::String>("/health/steer", qos);
      std_msgs::msg::String msg;
      msg.data = std::string("故障(启动失败:") + e.what() + ")";
      pub->publish(msg);
      rclcpp::sleep_for(100ms);
    } catch (...) {
    }
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
