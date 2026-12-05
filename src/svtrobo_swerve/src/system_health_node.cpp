/******************************************************************************
 * @file    system_health_node.cpp
 * @brief   汇总升降 / 转向 / 轮毂健康，发布中文 /robot_fault_name
 *****************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <mutex>
#include <string>

using namespace std::chrono_literals;

namespace {

rclcpp::QoS latched_qos() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
}

}  // namespace

class SystemHealthNode : public rclcpp::Node {
public:
  SystemHealthNode() : Node("system_health_node") {
    declare_parameter<double>("stale_sec", 2.0);
    get_parameter("stale_sec", stale_sec_);
    if (stale_sec_ < 0.5) {
      stale_sec_ = 0.5;
    }

    // 默认 QoS + 定时重发，直接 `ros2 topic echo /robot_fault_name` 即可
    pub_ = create_publisher<std_msgs::msg::String>("/robot_fault_name", 10);

    sub_lift_pos_ = create_subscription<std_msgs::msg::Float64>(
        "/aimotor/position_state", 10,
        [this](const std_msgs::msg::Float64::SharedPtr) {
          std::lock_guard<std::mutex> lock(mu_);
          last_lift_pos_ = now();
        });

    sub_lift_health_ = create_subscription<std_msgs::msg::String>(
        "/health/lift", latched_qos(),
        [this](const std_msgs::msg::String::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mu_);
          lift_reported_ = msg->data;
          last_lift_report_ = now();
        });

    sub_steer_angles_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/all_steering_angles", 10,
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr) {
          std::lock_guard<std::mutex> lock(mu_);
          last_steer_angles_ = now();
        });

    sub_steer_health_ = create_subscription<std_msgs::msg::String>(
        "/health/steer", latched_qos(),
        [this](const std_msgs::msg::String::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mu_);
          steer_reported_ = msg->data;
          last_steer_report_ = now();
        });

    sub_hub_status_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/all_hub_status", 10,
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr) {
          std::lock_guard<std::mutex> lock(mu_);
          last_hub_status_ = now();
        });

    sub_hub_fault_name_ = create_subscription<std_msgs::msg::String>(
        "/all_hub_fault_name", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mu_);
          hub_fault_name_ = msg->data;
          last_hub_fault_name_ = now();
        });

    sub_hub_drive_ = create_subscription<std_msgs::msg::String>(
        "/health/hub_drive", latched_qos(),
        [this](const std_msgs::msg::String::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mu_);
          hub_drive_ = msg->data;
          last_hub_drive_ = now();
        });

    timer_ = create_wall_timer(500ms, std::bind(&SystemHealthNode::tick, this));
    // 启动先发一条，避免 echo 时长时间空白
    tick();
    RCLCPP_INFO(get_logger(),
                "system_health_node 已启动，汇总话题: /robot_fault_name");
  }

private:
  rclcpp::Time now() { return get_clock()->now(); }

  bool fresh(const rclcpp::Time& t) {
    if (t.nanoseconds() == 0) {
      return false;
    }
    return (now() - t).seconds() <= stale_sec_;
  }

  std::string lift_line() {
    if (!lift_reported_.empty() && fresh(last_lift_report_) &&
        lift_reported_.find("故障") != std::string::npos) {
      return lift_reported_;
    }
    if (fresh(last_lift_pos_)) {
      return "正常";
    }
    if (!lift_reported_.empty()) {
      return lift_reported_;
    }
    return "故障(无位置反馈,升降节点未启动或串口失败)";
  }

  std::string steer_line() {
    if (!steer_reported_.empty() && fresh(last_steer_report_) &&
        steer_reported_.find("故障") != std::string::npos) {
      return steer_reported_;
    }
    if (fresh(last_steer_angles_)) {
      return "正常";
    }
    if (!steer_reported_.empty()) {
      return steer_reported_;
    }
    return "故障(无角度反馈,转向节点未启动或can2异常)";
  }

  std::string hub_line() {
    std::string drive = hub_drive_.empty() ? "" : hub_drive_;
    const bool drive_fresh = fresh(last_hub_drive_);
    const bool feedback_ok = fresh(last_hub_status_) || fresh(last_hub_fault_name_);

    std::string drive_part;
    if (drive_fresh && !drive.empty()) {
      drive_part = drive;
    } else if (!drive.empty()) {
      drive_part = drive + "(状态过期)";
    }

    std::string code_part;
    if (fresh(last_hub_fault_name_) && !hub_fault_name_.empty()) {
      if (hub_fault_name_ == "前桥 无故障; 后桥 无故障") {
        code_part = "驱动器正常";
      } else {
        code_part = hub_fault_name_;
      }
    } else if (!feedback_ok) {
      code_part = "反馈节点无数据(未启动或can3异常)";
    }

    const bool drive_ok = (drive == "正常");
    const bool drive_bad = drive_fresh && !drive.empty() && !drive_ok;

    if (drive_bad && !code_part.empty() && code_part != "驱动器正常") {
      return drive_part + "; " + code_part;
    }
    if (drive_bad) {
      return drive_part;
    }
    if (!feedback_ok) {
      return code_part.empty() ? "故障(无反馈)" : code_part;
    }
    if (!code_part.empty() && code_part != "驱动器正常") {
      return code_part;
    }
    return "正常";
  }

  void tick() {
    std::string lift;
    std::string steer;
    std::string hub;
    {
      std::lock_guard<std::mutex> lock(mu_);
      lift = lift_line();
      steer = steer_line();
      hub = hub_line();
    }

    std_msgs::msg::String msg;
    msg.data = "升降:" + lift + " | 转向:" + steer + " | 轮毂:" + hub;
    pub_->publish(msg);

    if (msg.data != last_published_) {
      last_published_ = msg.data;
      if (lift == "正常" && steer == "正常" && hub == "正常") {
        RCLCPP_INFO(get_logger(), "%s", msg.data.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "%s", msg.data.c_str());
      }
    }
  }

  double stale_sec_ = 2.0;
  std::mutex mu_;

  rclcpp::Time last_lift_pos_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_lift_report_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_steer_angles_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_steer_report_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_hub_status_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_hub_fault_name_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_hub_drive_{0, 0, RCL_ROS_TIME};

  std::string lift_reported_;
  std::string steer_reported_;
  std::string hub_fault_name_;
  std::string hub_drive_;
  std::string last_published_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_lift_pos_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_lift_health_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_steer_angles_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_steer_health_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_hub_status_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_hub_fault_name_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_hub_drive_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SystemHealthNode>());
  rclcpp::shutdown();
  return 0;
}
