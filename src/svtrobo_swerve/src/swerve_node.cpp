#include "svtrobo_swerve/swerve_node.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace svtrobo_swerve {

namespace {
constexpr const char *kSteerCan = "can2";
constexpr const char *kHubCan = "can3";
double steady_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

SwerveNode::SwerveNode()
    : Node("svtrobo_swerve_node"),
      steer_fl_(kSteerCan, 0xFF, 0x65, 0),
      steer_fr_(kSteerCan, 0xFF, 0x66, 0),
      steer_rl_(kSteerCan, 0xFF, 0x67, 0),
      steer_rr_(kSteerCan, 0xFF, 0x68, 0) {
  declare_parameter<double>("robot.chassis_radius", 0.0875);
  declare_parameter<double>("robot.wheel_perimeter", 0.647);
  declare_parameter<double>("robot.fl_motor_start_angle", 9.3123);
  declare_parameter<double>("robot.fr_motor_start_angle", 4.0913);
  declare_parameter<double>("robot.rl_motor_start_angle", 9.4964);
  declare_parameter<double>("robot.rr_motor_start_angle", 5.3417);
  declare_parameter<double>("robot.max_wheel_rpm", 100.0);
  declare_parameter<double>("control.max_steer_rate", 6.0);
  declare_parameter<double>("control.filter_alpha", 0.8);
  declare_parameter<double>("control.steer_csp_speed", 20.0);
  declare_parameter<double>("control.twist_filter_alpha", 0.35);
  declare_parameter<double>("control.rpm_slew_per_s", 400.0);
  declare_parameter<bool>("control.enable_flip", false);
  declare_parameter<double>("control.flip_prefer_rad", 2.9);
  declare_parameter<double>("control.flip_stick_rad", 0.45);
  declare_parameter<double>("control.wz_deadzone", 0.05);
  declare_parameter<double>("control.home_delay_s", 0.4);
  declare_parameter<bool>("control.auto_home", false);
  declare_parameter<double>("safety.command_timeout_s", 0.5);
  declare_parameter<bool>("safety.clear_fault_on_start", false);
  declare_parameter<int>("wheel.fl_direction", -1);
  declare_parameter<int>("wheel.fr_direction", 1);
  declare_parameter<int>("wheel.rl_direction", -1);
  declare_parameter<int>("wheel.rr_direction", 1);
  declare_parameter<std::string>("debug_log_path", "svtrobo_swerve_debug.log");

  double chassis_radius = 0.0875;
  double wheel_perimeter = 0.647;
  double max_rpm = 100.0;
  get_parameter("robot.chassis_radius", chassis_radius);
  get_parameter("robot.wheel_perimeter", wheel_perimeter);
  get_parameter("robot.max_wheel_rpm", max_rpm);
  get_parameter("robot.fl_motor_start_angle", start_angle_[0]);
  get_parameter("robot.fr_motor_start_angle", start_angle_[1]);
  get_parameter("robot.rl_motor_start_angle", start_angle_[2]);
  get_parameter("robot.rr_motor_start_angle", start_angle_[3]);
  get_parameter("control.max_steer_rate", max_steer_rate_);
  get_parameter("control.filter_alpha", filter_alpha_);
  get_parameter("control.steer_csp_speed", steer_csp_speed_);
  get_parameter("control.twist_filter_alpha", twist_filter_alpha_);
  get_parameter("control.rpm_slew_per_s", rpm_slew_per_s_);
  get_parameter("control.enable_flip", ik_opt_.enable_flip);
  get_parameter("control.flip_prefer_rad", ik_opt_.flip_prefer_rad);
  get_parameter("control.flip_stick_rad", ik_opt_.flip_stick_rad);
  get_parameter("control.wz_deadzone", ik_opt_.wz_deadzone);
  get_parameter("control.home_delay_s", home_delay_s_);
  get_parameter("control.auto_home", auto_home_enabled_);
  get_parameter("safety.command_timeout_s", command_timeout_s_);
  get_parameter("safety.clear_fault_on_start", clear_fault_on_start_);
  if (!std::isfinite(command_timeout_s_) || command_timeout_s_ <= 0.0) {
    throw std::invalid_argument("safety.command_timeout_s must be positive");
  }
  get_parameter("wheel.fl_direction", fl_dir_);
  get_parameter("wheel.fr_direction", fr_dir_);
  get_parameter("wheel.rl_direction", rl_dir_);
  get_parameter("wheel.rr_direction", rr_dir_);
  get_parameter("debug_log_path", log_path_);

  geo_ = make_square_geometry(chassis_radius, wheel_perimeter);
  geo_.max_rpm = max_rpm;

  // 启动时以当前机械角为滤波初值，避免猛甩；零位目标仍用标定写入的 start_angle
  auto try_init_from_mech = [](RobStrideMotor &m, double) {
    float pos = 0.0f;
    if (m.read_mech_position(pos, 0.1) && std::isfinite(pos)) {
      return static_cast<double>(pos);
    }
    throw std::runtime_error("No valid steering position; refusing to enable motors");
  };

  RCLCPP_INFO(get_logger(),
              "calib zeros (params): FL=%.4f FR=%.4f RL=%.4f RR=%.4f",
              start_angle_[0], start_angle_[1], start_angle_[2],
              start_angle_[3]);

  for (auto *m : {&steer_fl_, &steer_fr_, &steer_rl_, &steer_rr_}) {
    m->Get_RobStrite_Motor_parameter(0x7005);
    usleep(100);
  }

  last_steer_cmd_[0] = try_init_from_mech(steer_fl_, start_angle_[0]);
  last_steer_cmd_[1] = try_init_from_mech(steer_fr_, start_angle_[1]);
  last_steer_cmd_[2] = try_init_from_mech(steer_rl_, start_angle_[2]);
  last_steer_cmd_[3] = try_init_from_mech(steer_rr_, start_angle_[3]);
  filtered_steer_ = last_steer_cmd_;

  RCLCPP_INFO(get_logger(),
              "mech now / hold init: FL=%.4f FR=%.4f RL=%.4f RR=%.4f",
              last_steer_cmd_[0], last_steer_cmd_[1], last_steer_cmd_[2],
              last_steer_cmd_[3]);
  RCLCPP_INFO(get_logger(),
              "zero-cmd will track calib zeros (atan2=0 -> start_angle)");

  log_.open(log_path_, std::ios::out | std::ios::app);
  if (log_.is_open()) {
    RCLCPP_INFO(get_logger(), "swerve debug log -> %s", log_path_.c_str());
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4)
        << "zeros FL=" << start_angle_[0] << " FR=" << start_angle_[1]
        << " RL=" << start_angle_[2] << " RR=" << start_angle_[3]
        << " | mech FL=" << last_steer_cmd_[0] << " FR=" << last_steer_cmd_[1]
        << " RL=" << last_steer_cmd_[2] << " RR=" << last_steer_cmd_[3];
    log_event("START", oss.str());
  }

  RobStrideMotor *initial_steers[] = {&steer_fl_, &steer_fr_, &steer_rl_, &steer_rr_};
  for (size_t i = 0; i < 4; ++i) {
    auto *m = initial_steers[i];
    // Replace any previously latched target while disabled, before enabling hold.
    m->Disenable_Motor(0);
    m->Set_RobStrite_Motor_parameter(0x7005, PosCSP_control_mode, Set_mode);
    m->Set_RobStrite_Motor_parameter(0x7017, static_cast<float>(steer_csp_speed_), Set_parameter);
    m->Set_RobStrite_Motor_parameter(0x7016, static_cast<float>(last_steer_cmd_[i]), Set_parameter);
    m->Get_RobStrite_Motor_parameter(0x7005);
    m->enable_motor();
  }

  try_init_hub(hub_front_, hub_front_ok_, 1, "前桥轮毂");
  try_init_hub(hub_rear_, hub_rear_ok_, 2, "后桥轮毂");

  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    hub_drive_health_pub_ =
        create_publisher<std_msgs::msg::String>("/health/hub_drive", qos);
    publish_hub_drive_health();
  }

  if (!hub_front_ok_ || !hub_rear_ok_) {
    const std::string summary =
        std::string("【轮毂未就绪】前桥=") + (hub_front_ok_ ? "正常" : "失败") +
        "，后桥=" + (hub_rear_ok_ ? "正常" : "失败") +
        "。转向仍可用，但车轮不会转。"
        "请检查：① can3 波特率是否与驱动器一致（常见 500k，当前若是 1M 会不通）"
        " ② 驱动器供电 ③ CAN 接线。修好后重新启动本节点。";
    log_event("HUB_WARN", summary);
    RCLCPP_ERROR(get_logger(), "%s", summary.c_str());
  }

  cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/svtrobot_cmd", 10,
      std::bind(&SwerveNode::cmd_callback, this, std::placeholders::_1));
  prepare_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/svtrobot_steering_prepare", rclcpp::QoS(1).reliable(),
      std::bind(&SwerveNode::prepare_callback, this, std::placeholders::_1));
  prepare_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/svtrobot_steering_prepare_status", rclcpp::QoS(1).reliable());
  // Passive listener: the existing CSP commands already produce type-2 status.
  // No extra steering writer and no query/zero/configuration frames are added.
  try {
    open_steering_feedback();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_logger(), "Steering preparation unavailable: %s", error.what());
  }
  prepare_timer_ = create_wall_timer(std::chrono::milliseconds(40),
      std::bind(&SwerveNode::publish_prepare_status, this));

  RCLCPP_INFO(get_logger(),
              "节点已启动（四转四驱，反轮优化=%s）",
              ik_opt_.enable_flip ? "开" : "关");
  worker_ = std::thread(&SwerveNode::control_loop, this);
}

void SwerveNode::publish_hub_drive_health() {
  if (!hub_drive_health_pub_) {
    return;
  }
  std_msgs::msg::String msg;
  if (hub_front_ok_ && hub_rear_ok_) {
    msg.data = "正常";
  } else {
    msg.data = std::string("故障(前桥") + (hub_front_ok_ ? "正常" : "失败") +
               ",后桥" + (hub_rear_ok_ ? "正常" : "失败") + ")";
  }
  hub_drive_health_pub_->publish(msg);
}

void SwerveNode::try_init_hub(std::unique_ptr<ZLAC8015D> &hub, bool &ok,
                              int node_id, const char *name) {
  ok = false;
  try {
    hub = std::make_unique<ZLAC8015D>(kHubCan, node_id, 0.3);
  } catch (const std::exception &e) {
    const std::string msg =
        std::string("【错误】") + name +
        "：打不开 can3（" + e.what() + "）。该桥驱动已禁用。";
    log_event("HUB_FAIL", msg);
    RCLCPP_ERROR(get_logger(), "%s", msg.c_str());
    hub.reset();
    return;
  }

  const int hb = hub->wait_heartbeat(1.0);
  try {
    // Clear stale targets before enabling; never silently clear a hardware fault.
    hub->stop();
    hub->set_target_speed_lr_rpm(0, 0);
    if (clear_fault_on_start_) {
      hub->clear_fault();
    }
    const auto fault = hub->read_fault_code_u32();
    if (fault != 0) {
      throw std::runtime_error("hardware fault remains: " + std::to_string(fault));
    }
    hub->set_velocity_mode();
    hub->enable_operation();
    ok = true;
    const std::string msg =
        std::string("【正常】") + name + "（节点" + std::to_string(node_id) +
        "）已连接" + (hb >= 0 ? "" : "（无心跳但 SDO 成功）");
    log_event("HUB", msg);
    RCLCPP_INFO(get_logger(), "%s", msg.c_str());
  } catch (const std::exception &e) {
    const std::string detail = e.what();
    std::string hint;
    if (hb < 0) {
      hint =
          "总线上听不到该驱动器心跳，多半是 can3 波特率不对、没上电或线没接好。";
    } else {
      hint = "有心跳但设置速度模式失败，请查驱动器状态/节点号是否为 " +
             std::to_string(node_id) + "。";
    }
    const std::string msg = std::string("【错误】") + name + "（节点" +
                            std::to_string(node_id) + "）无应答，驱动已禁用。" +
                            hint + " 技术细节：" + detail;
    log_event("HUB_FAIL", msg);
    RCLCPP_ERROR(get_logger(), "%s", msg.c_str());
    ok = false;
  }
}

void SwerveNode::safe_hub_speed(std::unique_ptr<ZLAC8015D> &hub, bool &ok,
                                const char *name, int16_t left_rpm,
                                int16_t right_rpm) {
  if (!hub) {
    return;
  }
  if (!ok) {
    if (left_rpm != 0 || right_rpm != 0) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 3000,
          "【错误】%s 离线，已跳过轮速指令（车轮不会转）。修好 can3/驱动器后请重启节点。",
          name);
    }
    return;
  }
  try {
    hub->set_target_speed_lr_rpm(left_rpm, right_rpm);
  } catch (const std::exception &e) {
    ok = false;
    const std::string msg = std::string("【错误】") + name +
                            " 运行中通信失败，已禁用该桥驱动：" + e.what();
    log_event("HUB_FAIL", msg);
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", msg.c_str());
    publish_hub_drive_health();
  }
}

SwerveNode::~SwerveNode() {
  running_ = false;
  if (worker_.joinable()) {
    worker_.join();
  }
  if (steer_feedback_socket_ >= 0) close(steer_feedback_socket_);
  ZLAC8015D *hubs[] = {hub_front_.get(), hub_rear_.get()};
  // Zero both axles before waiting; never keep one axle driving while stopping the other.
  for (auto *hub : hubs) {
    if (!hub) continue;
    try {
      hub->set_target_speed_lr_rpm(0, 0);
    } catch (...) {
    }
  }
  const auto stop_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(800);
  while (std::chrono::steady_clock::now() < stop_deadline) {
    bool stopped = true;
    for (auto *hub : hubs) {
      if (!hub) continue;
      try {
        const auto speed = hub->read_actual_speed_lr_0p1rpm();
        stopped = stopped && std::abs(speed.first) <= 2 && std::abs(speed.second) <= 2;
      } catch (...) {
        stopped = false;
      }
    }
    if (stopped) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  for (auto *hub : hubs) {
    if (!hub) continue;
    try {
      hub->stop();
    } catch (...) {
    }
  }
  steer_fl_.Disenable_Motor(0);
  steer_fr_.Disenable_Motor(0);
  steer_rl_.Disenable_Motor(0);
  steer_rr_.Disenable_Motor(0);
  log_event("STOP", "shutdown");
  std::lock_guard<std::mutex> lk(log_mutex_);
  if (log_.is_open()) {
    log_.close();
  }
}

void SwerveNode::log_event(const std::string &event, const std::string &detail) {
  std::lock_guard<std::mutex> lk(log_mutex_);
  if (!log_.is_open()) {
    return;
  }
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      now.time_since_epoch())
                      .count() %
                  1000;
  std::tm tm_buf{};
#if defined(_WIN32)
  localtime_s(&tm_buf, &t);
#else
  localtime_r(&t, &tm_buf);
#endif
  log_ << std::put_time(&tm_buf, "%H:%M:%S") << '.' << std::setw(3)
       << std::setfill('0') << ms << " [" << event << "] " << detail << '\n';
  log_.flush();
}

void SwerveNode::cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  {
    std::lock_guard<std::mutex> lk(twist_mutex_);
    if (prepare_.stop_wheels()) {
      twist_raw_ = {};
      last_command_time_ = {};
      return;  // Never queue a movement command behind preparation/cancellation.
    }
    twist_raw_.vx = msg->linear.x;
    twist_raw_.vy = msg->linear.y;
    twist_raw_.wz = msg->angular.z;
    if (!std::isfinite(twist_raw_.vx) || !std::isfinite(twist_raw_.vy) ||
        !std::isfinite(twist_raw_.wz)) {
      twist_raw_ = {};
    }
    last_command_time_ = std::chrono::steady_clock::now();
  }
  if (std::fabs(msg->linear.x - prev_vx_) > 0.15 ||
      std::fabs(msg->linear.y - prev_vy_) > 0.15 ||
      std::fabs(msg->angular.z - prev_wz_) > 0.15) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3) << "vx=" << msg->linear.x
        << " vy=" << msg->linear.y << " wz=" << msg->angular.z;
    log_event("CMD", oss.str());
    prev_vx_ = msg->linear.x;
    prev_vy_ = msg->linear.y;
    prev_wz_ = msg->angular.z;
  }
}

void SwerveNode::prepare_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
  std::lock_guard<std::mutex> lk(twist_mutex_);
  const auto generation = prepare_.generation;
  prepare_.request_frame(msg->data, steady_seconds());
  if (generation != prepare_.generation) {
    twist_raw_ = {};
    last_command_time_ = {};
  }
}

void SwerveNode::open_steering_feedback() {
  const int fd = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd < 0) throw std::runtime_error("Cannot open passive steering feedback socket");
  try {
    const int one = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &one, sizeof(one)) < 0)
      throw std::runtime_error("Cannot timestamp steering feedback");
    std::array<can_filter, 4> filters{};
    for (size_t i = 0; i < filters.size(); ++i) {
      filters[i].can_id = CAN_EFF_FLAG | (2U << 24) | ((101U+i) << 8);
      filters[i].can_mask = SteeringPrepareState::feedback_filter_mask;
    }
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), sizeof(filters)) < 0)
      throw std::runtime_error("Cannot filter steering feedback");
    ifreq interface{};
    std::strncpy(interface.ifr_name, kSteerCan, IFNAMSIZ-1);
    if (ioctl(fd, SIOCGIFINDEX, &interface) < 0)
      throw std::runtime_error("Cannot resolve can2 for steering feedback");
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = interface.ifr_ifindex;
    if (bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
      throw std::runtime_error("Cannot bind steering feedback");
    steer_feedback_socket_ = fd;
  } catch (...) {
    close(fd);
    throw;
  }
}

void SwerveNode::poll_steering_feedback() {
  if (steer_feedback_socket_ < 0) return;
  for (int n = 0; n < 256; ++n) {
    can_frame frame{};
    iovec buffer{&frame, sizeof(frame)};
    alignas(cmsghdr) char ancillary[CMSG_SPACE(sizeof(timespec))]{};
    msghdr message{};
    message.msg_iov = &buffer;
    message.msg_iovlen = 1;
    message.msg_control = ancillary;
    message.msg_controllen = sizeof(ancillary);
    const auto length = recvmsg(steer_feedback_socket_, &message, MSG_DONTWAIT);
    if (length < 0) {
      if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        close(steer_feedback_socket_);
        steer_feedback_socket_ = -1;  // Freshness expires; preparation cannot progress.
      }
      break;
    }
    if (length != sizeof(frame) || frame.can_dlc != 8 ||
        (message.msg_flags & (MSG_DONTROUTE | MSG_TRUNC | MSG_CTRUNC)) ||
        !(frame.can_id & CAN_EFF_FLAG) || (frame.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) ||
        ((frame.can_id >> 24) & 31) != 2) continue;
    const auto motor = (frame.can_id >> 8) & 255;
    if (motor < 101 || motor > 104) continue;
    timespec stamp{};
    bool stamped = false;
    for (auto* c = CMSG_FIRSTHDR(&message); c; c = CMSG_NXTHDR(&message, c)) {
      if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SO_TIMESTAMPNS &&
          c->cmsg_len >= CMSG_LEN(sizeof(stamp))) {
        std::memcpy(&stamp, CMSG_DATA(c), sizeof(stamp));
        stamped = true;
      }
    }
    if (!stamped) continue;
    const double wall = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    const double age = wall-(static_cast<double>(stamp.tv_sec)+stamp.tv_nsec*1e-9);
    if (age < -.001 || age > SteeringPrepareState::feedback_s) continue;
    const auto raw = static_cast<uint16_t>((frame.data[0] << 8) | frame.data[1]);
    const double angle = (static_cast<double>(raw)/32767.-1.) *
        ACTUATOR_OPERATION_MAPPING.at(ActuatorType::ROBSTRIDE_00).position;
    const bool fault = ((frame.can_id >> 16) & 63) != 0;
    std::lock_guard<std::mutex> lk(twist_mutex_);
    prepare_.sample(motor-101, angle, steady_seconds()-std::max(0., age), fault);
  }
}

void SwerveNode::publish_prepare_status() {
  std_msgs::msg::Float64MultiArray message;
  {
    std::lock_guard<std::mutex> lk(twist_mutex_);
    const double now = steady_seconds();
    // Do not refresh any sample timestamp here: a ROS heartbeat is not feedback.
    message.data = {prepare_.active ? 1. : 0.,
                    prepare_.ready && prepare_.fresh(now) && now-prepare_.last_request <= .25 ? 1. : 0.,
                    prepare_.heading, prepare_.max_error(start_angle_), prepare_.oldest_age(now), now,
                    static_cast<double>(prepare_.mode), prepare_.target_headings[0],
                    prepare_.target_headings[1], prepare_.target_headings[2], prepare_.target_headings[3]};
  }
  prepare_pub_->publish(message);
}

void SwerveNode::control_loop() {
  using clock = std::chrono::steady_clock;
  auto last = clock::now();
  constexpr double kDtFallback = 0.005;

  RobStrideMotor *steers[4] = {&steer_fl_, &steer_fr_, &steer_rl_, &steer_rr_};
  bool prepare_was_moving = false;

  while (running_) {
    poll_steering_feedback();
    auto now = clock::now();
    double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    if (dt < 1e-4 || dt > 0.1) {
      dt = kDtFallback;
    }

    Twist2D raw;
    bool command_stale;
    bool preparing, prepare_stop, prepare_move, prepare_changed;
    std::array<double, 4> prepare_target{};
    {
      std::lock_guard<std::mutex> lk(twist_mutex_);
      const double sample_now = steady_seconds();
      prepare_.update(sample_now, start_angle_, hub_front_ok_ && hub_rear_ok_);
      prepare_changed = applied_prepare_generation_ != prepare_.generation;
      applied_prepare_generation_ = prepare_.generation;
      if (prepare_changed) { twist_raw_ = {}; last_command_time_ = {}; }
      preparing = prepare_.active;
      prepare_stop = prepare_.stop_wheels();
      prepare_move = preparing && prepare_.fresh(sample_now) && hub_front_ok_ && hub_rear_ok_;
      if (prepare_changed || (prepare_stop && prepare_was_moving && !prepare_move)) {
        // On a real transition or feedback loss, discard queued steering travel
        // wherever fresh measurements exist. Inactive heartbeats are a no-op.
        last_steer_cmd_ = prepare_.park_targets(sample_now, last_steer_cmd_);
        filtered_steer_ = last_steer_cmd_;
      }
      prepare_was_moving = prepare_move;
      prepare_target = prepare_.targets(start_angle_, last_steer_cmd_);
      raw = twist_raw_;
      command_stale = last_command_time_ == clock::time_point{} ||
          std::chrono::duration<double>(now - last_command_time_).count() > command_timeout_s_;
      if (prepare_stop || command_stale || !hub_front_ok_ || !hub_rear_ok_) {
        raw = {};
      }
    }
    if (prepare_changed) {
      twist_filt_ = {};
      last_sent_rpm_ = {0, 0, 0, 0};
      idle_s_ = 0.;
      if (preparing) {
        shared_flip_latched_ = prev_shared_flip_ = false;
        flip_latched_.fill(false); prev_flip_latched_.fill(false);
        flip_cooldown_s_ = 0.;
      }
    }
    if (prepare_stop) {
      // Both axles are zeroed before the first preparation steering write.
      safe_hub_speed(hub_front_, hub_front_ok_, "hub_front(node1)", 0, 0);
      safe_hub_speed(hub_rear_, hub_rear_ok_, "hub_rear(node2)", 0, 0);
      last_sent_rpm_ = {0, 0, 0, 0};
    }
    const Twist2D prev_filt = twist_filt_;
    // 指令低通：右前↔后退边界少抖
    const double a = std::clamp(twist_filter_alpha_, 0.05, 1.0);
    twist_filt_.vx += a * (raw.vx - twist_filt_.vx);
    twist_filt_.vy += a * (raw.vy - twist_filt_.vy);
    twist_filt_.wz += a * (raw.wz - twist_filt_.wz);
    // 以原始指令判断空闲，避免滤波尾巴与回零抢舵导致 alignment_scale≈0 动不了
    const double raw_speed = std::hypot(raw.vx, raw.vy);
    const double prev_speed = std::hypot(prev_filt.vx, prev_filt.vy);
    const bool raw_idle = raw_speed < ik_opt_.cmd_deadzone &&
                          std::fabs(raw.wz) < ik_opt_.wz_deadzone;
    // 行走后改原地转：平移滤波残差会让 IK 走进「复合运动」大转舵，这里立刻清掉
    const bool raw_pure_rot = raw_speed < ik_opt_.cmd_deadzone &&
                              std::fabs(raw.wz) >= ik_opt_.wz_deadzone;

    // 平移航向突变（如右前→后退）：滤波立刻跟上，避免继续沿旧方向蹭
    bool snap_filt = false;
    if (raw_speed >= ik_opt_.cmd_deadzone && prev_speed >= ik_opt_.cmd_deadzone) {
      const double h_raw = std::atan2(raw.vy, raw.vx);
      const double h_prev = std::atan2(prev_filt.vy, prev_filt.vx);
      if (std::fabs(wrap_to_pi(h_raw - h_prev)) > 1.2) {  // ~70°
        snap_filt = true;
      }
    }
    if (raw.vx * prev_filt.vx < 0.0 &&
        std::fabs(raw.vx) >= ik_opt_.cmd_deadzone &&
        std::fabs(prev_filt.vx) >= ik_opt_.cmd_deadzone) {
      snap_filt = true;
    }
    if (snap_filt) {
      twist_filt_ = raw;
    }

    if (raw_idle) {
      idle_s_ += dt;
      // 松杆立即停车（不用滤波残留继续推），舵角先保持，延时后再回零
      twist_filt_ = {};
    } else if (raw_pure_rot) {
      idle_s_ = 0.0;
      twist_filt_.vx = 0.0;
      twist_filt_.vy = 0.0;
    } else {
      idle_s_ = 0.0;
    }
    const bool do_home = !prepare_stop && auto_home_enabled_ && !command_stale && raw_idle &&
                         idle_s_ >= home_delay_s_;
    const Twist2D twist = twist_filt_;

    // 翻支冷却：刚切入反轮支后短时间禁止再切
    if (flip_cooldown_s_ > 0.0) {
      flip_cooldown_s_ = std::max(0.0, flip_cooldown_s_ - dt);
    }
    const bool allow_flip = flip_cooldown_s_ <= 0.0;

    const auto ik =
        inverse_kinematics(twist, geo_, start_angle_, last_steer_cmd_,
                           flip_latched_, shared_flip_latched_, ik_opt_,
                           allow_flip);

    std::array<double, 4> target{};
    std::array<double, 4> rpm{};
    for (int i = 0; i < 4; ++i) {
      target[i] = ik[i].steer_rad;
      rpm[i] = ik[i].drive_rpm;
    }
    if (prepare_stop) {
      rpm.fill(0.);
      target = prepare_move ? prepare_target : last_steer_cmd_;
    }

    if (do_home) {
      // 空闲超过延时：舵回标定零点，清翻支（不算切入反轮，不触发冷却）
      shared_flip_latched_ = false;
      for (int i = 0; i < 4; ++i) {
        flip_latched_[i] = false;
        double delta = wrap_to_pi(start_angle_[i] - last_steer_cmd_[i]);
        if (std::fabs(delta) < 0.015) {
          delta = 0.0;
        }
        target[i] = last_steer_cmd_[i] + delta;
        rpm[i] = 0.0;
      }
      prev_shared_flip_ = false;
      prev_flip_latched_ = flip_latched_;
    } else {
      // 仅在「切入」反轮支时冷却，清支/回零不冷却
      bool engaged_flip = false;
      if (allow_flip) {
        if (!prev_shared_flip_ && shared_flip_latched_) {
          engaged_flip = true;
        }
        for (int i = 0; i < 4; ++i) {
          if (!prev_flip_latched_[i] && flip_latched_[i]) {
            engaged_flip = true;
            break;
          }
        }
      }
      if (engaged_flip) {
        flip_cooldown_s_ = 0.35;
        std::ostringstream oss;
        oss << "shared " << prev_shared_flip_ << "->" << shared_flip_latched_
            << " wheels";
        for (int i = 0; i < 4; ++i) {
          oss << ' ' << prev_flip_latched_[i] << "->" << flip_latched_[i];
        }
        oss << " vx=" << twist.vx << " vy=" << twist.vy << " wz=" << twist.wz;
        log_event("FLIP", oss.str());
      }
      prev_shared_flip_ = shared_flip_latched_;
      prev_flip_latched_ = flip_latched_;
    }

    // Rate limit + low-pass on steer
    for (int i = 0; i < 4; ++i) {
      const double max_step = max_steer_rate_ * dt;
      double step = target[i] - filtered_steer_[i];
      if (step > max_step) {
        step = max_step;
      } else if (step < -max_step) {
        step = -max_step;
      }
      const double limited = filtered_steer_[i] + step;
      filtered_steer_[i] =
          filter_alpha_ * limited + (1.0 - filter_alpha_) * filtered_steer_[i];
      last_steer_cmd_[i] = filtered_steer_[i];
    }

    for (int i = 0; i < 4; ++i) {
      try {
        steers[i]->RobStrite_Motor_PosCSP_control(
            static_cast<float>(steer_csp_speed_),
            static_cast<float>(filtered_steer_[i]));
      } catch (const std::exception &e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "steer[%d]: %s",
                             i, e.what());
      }
    }

    // 大转舵时整车减速；对穿掉头舵几乎不动时 scale≈1
    const double scale = alignment_scale(target, filtered_steer_);
    const bool moving = drive_command_is_moving(twist, ik_opt_);

    bool prepare_blocks_now;
    { std::lock_guard<std::mutex> lk(twist_mutex_); prepare_blocks_now = prepare_.stop_wheels(); }
    if (moving && scale > 1e-3 && !prepare_stop && !prepare_blocks_now) {
      const double max_drpm = std::max(1.0, rpm_slew_per_s_) * dt;
      auto slew = [&](int i, double want) {
        double &cur = last_sent_rpm_[i];
        const double d = want - cur;
        if (d > max_drpm) {
          cur += max_drpm;
        } else if (d < -max_drpm) {
          cur -= max_drpm;
        } else {
          cur = want;
        }
        return cur;
      };
      const double fr_w = rpm[1] * fr_dir_ * scale;
      const double fl_w = rpm[0] * fl_dir_ * scale;
      const double rl_w = rpm[2] * rl_dir_ * scale;
      const double rr_w = rpm[3] * rr_dir_ * scale;
      safe_hub_speed(hub_front_, hub_front_ok_, "hub_front(node1)",
                     static_cast<int16_t>(slew(1, fr_w)),
                     static_cast<int16_t>(slew(0, fl_w)));
      safe_hub_speed(hub_rear_, hub_rear_ok_, "hub_rear(node2)",
                     static_cast<int16_t>(slew(2, rl_w)),
                     static_cast<int16_t>(slew(3, rr_w)));
    } else if (!prepare_stop) {
      last_sent_rpm_ = {0, 0, 0, 0};
      safe_hub_speed(hub_front_, hub_front_ok_, "hub_front(node1)", 0, 0);
      safe_hub_speed(hub_rear_, hub_rear_ok_, "hub_rear(node2)", 0, 0);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}

}  // namespace svtrobo_swerve
