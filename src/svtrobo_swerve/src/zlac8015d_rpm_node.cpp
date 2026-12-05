/******************************************************************************
 * @file    zlac8015d_rpm_node.cpp
 * @brief   ZLAC8015D hub feedback: RPM / position / status(temp/V/I/fault)
 *****************************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>

#include <cstring>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <map>
#include <string>
#include <vector>

struct HubState
{
  double left_rpm = 0.0;
  double right_rpm = 0.0;
  int zero_cnt = 0;

  double left_pos = 0.0;
  double right_pos = 0.0;

  double left_temp = 0.0;    // °C
  double right_temp = 0.0;
  double driver_temp = 0.0;

  double bus_voltage = 0.0;  // V
  double left_current = 0.0; // A
  double right_current = 0.0;

  uint32_t fault_u32 = 0;    // 0x603F low16=L high16=R
};

class ZLAC8015DRpmNode : public rclcpp::Node {
public:
  ZLAC8015DRpmNode() : Node("zlac8015d_rpm_node") {
    declare_parameter<std::string>("can_interface", "can3");
    declare_parameter<double>("poll_hz", 50.0);
    declare_parameter<int>("response_window_ms", 8);
    get_parameter("can_interface", can_iface_);
    get_parameter("poll_hz", poll_hz_);
    get_parameter("response_window_ms", response_window_ms_);

    if (poll_hz_ <= 0.0) {
      poll_hz_ = 50.0;
    }
    if (response_window_ms_ < 1) {
      response_window_ms_ = 1;
    }

    initDrivers();
    // 先建话题，再开 CAN：即使 can3 失败也能持续发布故障中文名
    initPublishers();
    try {
      openCanSocket();
      can_ok_ = true;
      RCLCPP_INFO(get_logger(),
                  "ZLAC hub feedback: can=%s poll=%.1fHz (pos/status ~%.1fHz each phase)",
                  can_iface_.c_str(), poll_hz_,
                  poll_hz_ / static_cast<double>(kFeedbackPhases));
      publishStatus();  // 立刻发一帧，方便 topic list / echo 发现
    } catch (const std::exception& e) {
      can_ok_ = false;
      can_error_ = e.what();
      RCLCPP_ERROR(get_logger(),
                   "打开 %s 失败: %s —— 将持续发布故障话题，请检查 CAN",
                   can_iface_.c_str(), can_error_.c_str());
      publishCanFailStatus();
    }
    RCLCPP_INFO(get_logger(),
                "轮毂状态话题已就绪: /all_hub_status  /all_hub_fault_name  "
                "(汇总: /robot_fault_name)");

    const auto period = std::chrono::duration<double>(1.0 / poll_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(period),
        std::bind(&ZLAC8015DRpmNode::onTimer, this));
  }

  ~ZLAC8015DRpmNode() {
    if (can_sock_ >= 0) {
      close(can_sock_);
    }
  }

private:
  void onTimer() {
    if (can_ok_) {
      publishStatus();
      publishRpm();
      publishPosition();
      try {
        requestActualSpeed(front_sdo_tx_id_);
        requestActualSpeed(rear_sdo_tx_id_);
        readFramesWithinWindow(response_window_ms_);
        pollFeedbackPhase();
      } catch (const std::exception& e) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                              "CAN 轮询异常: %s", e.what());
      }
    } else {
      publishCanFailStatus();
    }
  }
  static constexpr int ZERO_CONFIRM_COUNT = 3;
  static constexpr double ZERO_THRESHOLD_RPM = 1.0;
  static constexpr int kFeedbackPhases = 8;

  // RPM（独立）
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_front_left_rpm_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_front_right_rpm_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_rear_left_rpm_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_rear_right_rpm_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_all_rpm_;

  // Position（独立）
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_front_left_pos_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_front_right_pos_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_rear_left_pos_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_rear_right_pos_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_all_pos_;

  // 温度 / 电压 / 电流 / 故障码 → 数值；故障中文名单独 String
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_hub_status_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_hub_fault_name_;

  rclcpp::TimerBase::SharedPtr timer_;
  std::string can_iface_;
  int can_sock_ = -1;
  bool can_ok_ = false;
  std::string can_error_;
  double poll_hz_ = 50.0;
  int response_window_ms_ = 8;
  int feedback_phase_ = 0;
  std::string last_fault_name_logged_;  // 仅故障/恢复时打日志

  std::map<uint32_t, HubState> driver_states_;
  uint32_t front_sdo_tx_id_ = 0;
  uint32_t rear_sdo_tx_id_ = 0;
  uint32_t front_sdo_rx_id_ = 0;
  uint32_t rear_sdo_rx_id_ = 0;

  void initDrivers() {
    front_sdo_tx_id_ = 0x600 + 1;
    rear_sdo_tx_id_ = 0x600 + 2;
    front_sdo_rx_id_ = 0x580 + 1;
    rear_sdo_rx_id_ = 0x580 + 2;
    driver_states_[front_sdo_rx_id_] = HubState();
    driver_states_[rear_sdo_rx_id_] = HubState();
  }

  void initPublishers() {
    pub_front_left_rpm_ = create_publisher<std_msgs::msg::Float64>("/front_left_rpm", 10);
    pub_front_right_rpm_ = create_publisher<std_msgs::msg::Float64>("/front_right_rpm", 10);
    pub_rear_left_rpm_ = create_publisher<std_msgs::msg::Float64>("/rear_left_rpm", 10);
    pub_rear_right_rpm_ = create_publisher<std_msgs::msg::Float64>("/rear_right_rpm", 10);
    pub_all_rpm_ = create_publisher<std_msgs::msg::Float64MultiArray>("/all_wheel_rpm", 10);

    pub_front_left_pos_ = create_publisher<std_msgs::msg::Float64>("/front_left_position", 10);
    pub_front_right_pos_ = create_publisher<std_msgs::msg::Float64>("/front_right_position", 10);
    pub_rear_left_pos_ = create_publisher<std_msgs::msg::Float64>("/rear_left_position", 10);
    pub_rear_right_pos_ = create_publisher<std_msgs::msg::Float64>("/rear_right_position", 10);
    pub_all_pos_ = create_publisher<std_msgs::msg::Float64MultiArray>("/all_wheel_position", 10);

    // 全部用默认 QoS，保证 `ros2 topic echo` 无需额外参数即可订阅
    pub_hub_status_ =
        create_publisher<std_msgs::msg::Float64MultiArray>("/all_hub_status", 10);
    pub_hub_fault_name_ =
        create_publisher<std_msgs::msg::String>("/all_hub_fault_name", 10);
  }

  void openCanSocket() {
    can_sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (can_sock_ < 0) {
      throw std::runtime_error("Failed to create CAN socket: " + std::string(strerror(errno)));
    }

    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, can_iface_.c_str(), IFNAMSIZ - 1);
    if (ioctl(can_sock_, SIOCGIFINDEX, &ifr) < 0) {
      close(can_sock_);
      throw std::runtime_error("Failed to get CAN interface index: " + std::string(strerror(errno)));
    }

    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(can_sock_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
      close(can_sock_);
      throw std::runtime_error("Failed to bind CAN socket: " + std::string(strerror(errno)));
    }

    int flags = fcntl(can_sock_, F_GETFL, 0);
    if (flags < 0 || fcntl(can_sock_, F_SETFL, flags | O_NONBLOCK) < 0) {
      close(can_sock_);
      throw std::runtime_error("Failed to set non-blocking CAN socket: " + std::string(strerror(errno)));
    }

    struct can_filter filters[2];
    filters[0].can_id = front_sdo_rx_id_;
    filters[0].can_mask = CAN_SFF_MASK;
    filters[1].can_id = rear_sdo_rx_id_;
    filters[1].can_mask = CAN_SFF_MASK;
    if (setsockopt(can_sock_, SOL_CAN_RAW, CAN_RAW_FILTER, &filters, sizeof(filters)) < 0) {
      close(can_sock_);
      throw std::runtime_error("Failed to set CAN filter: " + std::string(strerror(errno)));
    }
  }

  void sendSdoRead(uint32_t sdo_tx_id, uint16_t index, uint8_t sub) {
    struct can_frame req {};
    req.can_id = sdo_tx_id;
    req.can_dlc = 8;
    req.data[0] = 0x40;
    req.data[1] = static_cast<uint8_t>(index & 0xFF);
    req.data[2] = static_cast<uint8_t>((index >> 8) & 0xFF);
    req.data[3] = sub;

    const int nbytes = write(can_sock_, &req, sizeof(req));
    if (nbytes != static_cast<int>(sizeof(req))) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "SDO read send failed can_id=0x%03X index=0x%04X:%02X",
                           sdo_tx_id, index, sub);
    }
  }

  void requestActualSpeed(uint32_t sdo_tx_id) {
    sendSdoRead(sdo_tx_id, 0x606C, 0x03);
  }

  void readCanFrame() {
    struct can_frame frame {};
    const int nbytes = read(can_sock_, &frame, sizeof(frame));
    if (nbytes <= 0) {
      return;
    }

    auto it = driver_states_.find(frame.can_id);
    if (it == driver_states_.end() || frame.can_dlc != 8) {
      return;
    }

    const uint8_t* d = frame.data;
    const uint8_t cmd = d[0];
    const uint16_t index = static_cast<uint16_t>(d[1] | (d[2] << 8));
    const uint8_t sub = d[3];
    HubState& st = it->second;

    if (cmd == 0x80) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "SDO abort from 0x%03X index=0x%04X:%02X",
                           frame.can_id, index, sub);
      return;
    }

    // Speed 0x606C:03
    if (cmd == 0x43 && index == 0x606C && sub == 0x03) {
      const int16_t left_raw = static_cast<int16_t>(d[4] | (d[5] << 8));
      const int16_t right_raw = static_cast<int16_t>(d[6] | (d[7] << 8));
      const double left_rpm = -left_raw / 10.0;
      const double right_rpm = -right_raw / 10.0;

      if (std::abs(left_rpm) < ZERO_THRESHOLD_RPM &&
          std::abs(right_rpm) < ZERO_THRESHOLD_RPM) {
        st.zero_cnt++;
        if (st.zero_cnt >= ZERO_CONFIRM_COUNT) {
          st.left_rpm = 0.0;
          st.right_rpm = 0.0;
        }
      } else {
        st.zero_cnt = 0;
        st.left_rpm = left_rpm;
        st.right_rpm = right_rpm;
      }
      return;
    }

    // Position 0x6064
    if (cmd == 0x43 && index == 0x6064) {
      const int32_t pos = static_cast<int32_t>(
          d[4] | (d[5] << 8) | (d[6] << 16) | (d[7] << 24));
      if (sub == 0x01) {
        st.left_pos = static_cast<double>(pos);
      } else if (sub == 0x02) {
        st.right_pos = static_cast<double>(pos);
      }
      return;
    }

    // Temperature 0x2032 (0.1°C)
    if ((cmd == 0x4B || cmd == 0x43) && index == 0x2032) {
      const int16_t raw = static_cast<int16_t>(d[4] | (d[5] << 8));
      const double temp_c = raw / 10.0;
      if (sub == 0x01) {
        st.left_temp = temp_c;
      } else if (sub == 0x02) {
        st.right_temp = temp_c;
      } else if (sub == 0x03) {
        st.driver_temp = temp_c;
      }
      return;
    }

    // Bus voltage 0x2035 (0.01V)
    if ((cmd == 0x4B || cmd == 0x43) && index == 0x2035 && sub == 0x00) {
      const uint16_t raw = static_cast<uint16_t>(d[4] | (d[5] << 8));
      st.bus_voltage = raw / 100.0;
      return;
    }

    // Current 0x6077:03 — low16 L, high16 R, unit 0.1A
    if (cmd == 0x43 && index == 0x6077 && sub == 0x03) {
      const int16_t left_raw = static_cast<int16_t>(d[4] | (d[5] << 8));
      const int16_t right_raw = static_cast<int16_t>(d[6] | (d[7] << 8));
      st.left_current = left_raw / 10.0;
      st.right_current = right_raw / 10.0;
      return;
    }

    // Fault 0x603F
    if (cmd == 0x43 && index == 0x603F && sub == 0x00) {
      st.fault_u32 = static_cast<uint32_t>(
          d[4] | (d[5] << 8) | (d[6] << 16) | (d[7] << 24));
      return;
    }
  }

  void readFramesWithinWindow(int window_ms) {
    struct pollfd pfd {};
    pfd.fd = can_sock_;
    pfd.events = POLLIN;

    int remaining_ms = window_ms;
    while (remaining_ms > 0) {
      const int ret = poll(&pfd, 1, remaining_ms);
      if (ret <= 0) {
        break;
      }
      readCanFrame();
      remaining_ms = 1;
    }
  }

  void requestPair(uint16_t index, uint8_t sub) {
    sendSdoRead(front_sdo_tx_id_, index, sub);
    sendSdoRead(rear_sdo_tx_id_, index, sub);
    readFramesWithinWindow(response_window_ms_);
  }

  void pollFeedbackPhase() {
    switch (feedback_phase_) {
      case 0: requestPair(0x6064, 0x01); break;  // pos L
      case 1: requestPair(0x6064, 0x02); break;  // pos R
      case 2: requestPair(0x2032, 0x01); break;  // motor temp L
      case 3: requestPair(0x2032, 0x02); break;  // motor temp R
      case 4: requestPair(0x2032, 0x03); break;  // driver temp
      case 5: requestPair(0x2035, 0x00); break;  // bus voltage
      case 6: requestPair(0x6077, 0x03); break;  // current LR
      case 7: requestPair(0x603F, 0x00); break;  // fault
      default: break;
    }
    feedback_phase_ = (feedback_phase_ + 1) % kFeedbackPhases;
  }

  static void publishF64(const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr& pub,
                         double value) {
    std_msgs::msg::Float64 msg;
    msg.data = value;
    pub->publish(msg);
  }

  void publishRpm() {
    const HubState& front = driver_states_[front_sdo_rx_id_];
    const HubState& rear = driver_states_[rear_sdo_rx_id_];

    publishF64(pub_front_left_rpm_, front.left_rpm);
    publishF64(pub_front_right_rpm_, front.right_rpm);
    publishF64(pub_rear_left_rpm_, rear.left_rpm);
    publishF64(pub_rear_right_rpm_, rear.right_rpm);

    std_msgs::msg::Float64MultiArray all;
    all.data = {front.left_rpm, front.right_rpm, rear.left_rpm, rear.right_rpm};
    pub_all_rpm_->publish(all);
  }

  void publishPosition() {
    const HubState& front = driver_states_[front_sdo_rx_id_];
    const HubState& rear = driver_states_[rear_sdo_rx_id_];

    publishF64(pub_front_left_pos_, front.left_pos);
    publishF64(pub_front_right_pos_, front.right_pos);
    publishF64(pub_rear_left_pos_, rear.left_pos);
    publishF64(pub_rear_right_pos_, rear.right_pos);

    std_msgs::msg::Float64MultiArray all_pos;
    all_pos.data = {front.left_pos, front.right_pos, rear.left_pos, rear.right_pos};
    pub_all_pos_->publish(all_pos);
  }

  // 单侧 16bit 故障码 → 中文（可多故障叠加）
  static std::string decodeSideFaultZh(uint16_t code) {
    if (code == 0) {
      return "无故障";
    }

    static const struct {
      uint16_t bit;
      const char* name;
    } kTable[] = {
        {0x0001, "过压"},
        {0x0002, "欠压"},
        {0x0004, "过流"},
        {0x0008, "过载"},
        {0x0010, "电流超差"},
        {0x0020, "编码器超差"},
        {0x0040, "速度超差"},
        {0x0080, "参考电压出错"},
        {0x0100, "EEPROM读写错误"},
        {0x0200, "霍尔出错"},
        {0x0400, "电机超温"},
        {0x0800, "编码器错误"},
        {0x1000, "驱动器过温"},
        {0x2000, "速度给定错误"},
    };

    std::vector<std::string> names;
    uint16_t remain = code;
    for (const auto& e : kTable) {
      if ((code & e.bit) != 0) {
        names.emplace_back(e.name);
        remain = static_cast<uint16_t>(remain & ~e.bit);
      }
    }
    if (remain != 0) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "未知(0x%04X)", remain);
      names.emplace_back(buf);
    }

    std::string out = names[0];
    for (size_t i = 1; i < names.size(); ++i) {
      out += "+";
      out += names[i];
    }
    return out;
  }

  // 整桥 U32：低16左 / 高16右
  static std::string decodeHubFaultZh(uint32_t fault) {
    const uint16_t left = static_cast<uint16_t>(fault & 0xFFFF);
    const uint16_t right = static_cast<uint16_t>((fault >> 16) & 0xFFFF);
    if (left == 0 && right == 0) {
      return "无故障";
    }
    return "左:" + decodeSideFaultZh(left) + "|右:" + decodeSideFaultZh(right);
  }

  void logFaultNameIfChanged(const std::string& name) {
    if (name == last_fault_name_logged_) {
      return;
    }
    last_fault_name_logged_ = name;
    if (name == "前桥 无故障; 后桥 无故障") {
      RCLCPP_INFO(get_logger(), "/all_hub_fault_name 恢复: %s", name.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "/all_hub_fault_name 故障: %s", name.c_str());
    }
  }

  void publishCanFailStatus() {
    std_msgs::msg::String name_msg;
    name_msg.data = "前桥 通信失败(" + can_iface_ + ":" + can_error_ +
                    "); 后桥 通信失败(" + can_iface_ + ":" + can_error_ + ")";
    pub_hub_fault_name_->publish(name_msg);
    logFaultNameIfChanged(name_msg.data);

    std_msgs::msg::Float64MultiArray msg;
    msg.data.assign(14, 0.0);
    pub_hub_status_->publish(msg);
  }

  // /all_hub_status layout:
  //  0-3  FL/FR/RL/RR motor temp °C
  //  4-5  front/rear driver temp °C
  //  6-7  front/rear bus voltage V
  //  8-11 FL/FR/RL/RR current A
  // 12-13 front/rear fault code (uint32 as float; 0=ok)
  // 中文名见 /all_hub_fault_name
  void publishStatus() {
    const HubState& front = driver_states_[front_sdo_rx_id_];
    const HubState& rear = driver_states_[rear_sdo_rx_id_];

    std_msgs::msg::Float64MultiArray msg;
    msg.data = {
        front.left_temp, front.right_temp, rear.left_temp, rear.right_temp,
        front.driver_temp, rear.driver_temp,
        front.bus_voltage, rear.bus_voltage,
        front.left_current, front.right_current, rear.left_current, rear.right_current,
        static_cast<double>(front.fault_u32),
        static_cast<double>(rear.fault_u32),
    };
    pub_hub_status_->publish(msg);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                         "/all_hub_status 发布中 V=[%.1f,%.1f] 故障码=[%.0f,%.0f]",
                         front.bus_voltage, rear.bus_voltage,
                         static_cast<double>(front.fault_u32),
                         static_cast<double>(rear.fault_u32));

    std_msgs::msg::String name_msg;
    name_msg.data = "前桥 " + decodeHubFaultZh(front.fault_u32) +
                    "; 后桥 " + decodeHubFaultZh(rear.fault_u32);
    pub_hub_fault_name_->publish(name_msg);
    logFaultNameIfChanged(name_msg.data);
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ZLAC8015DRpmNode>());
  rclcpp::shutdown();
  return 0;
}
