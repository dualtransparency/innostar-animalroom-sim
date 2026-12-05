/**
 * 霍尔升降控制器 RS485 ROS2 节点
 * 协议帧：AA + LEN + CMD + DATA + FF
 * 串口默认：/dev/ttyUSB0，38400 8N1（无需启动参数）
 *
 * 订阅：
 *   /hall_lift/control_cmd  std_msgs/String   up | down | stop
 *   /hall_lift/height_cmd   std_msgs/Float64  运行到指定高度 (cm，范围 0~60)
 *
 * 发布：
 *   /hall_lift/height       std_msgs/Float64  当前高度 (cm)
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <clocale>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr uint8_t FRAME_HEAD = 0xAA;
constexpr uint8_t FRAME_TAIL = 0xFF;

class SerialPort {
public:
  SerialPort() = default;
  ~SerialPort() { close(); }

  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  void open(const std::string& port, int baudrate, double timeout_sec, double write_timeout_sec) {
    close();
    timeout_sec_ = timeout_sec;
    write_timeout_sec_ = write_timeout_sec;

    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error("无法打开串口: " + port + " (" + std::string(strerror(errno)) + ")");
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
      close();
      throw std::runtime_error("tcgetattr 失败");
    }

    cfmakeraw(&tty);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    speed_t speed = baud_to_constant(baudrate);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      close();
      throw std::runtime_error("tcsetattr 失败");
    }

    tcflush(fd_, TCIOFLUSH);

    int flags = fcntl(fd_, F_GETFL, 0);
    fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);
    is_open_ = true;
  }

  bool is_open() const { return is_open_; }

  void close() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    is_open_ = false;
  }

  void write(const uint8_t* data, size_t len) {
    if (!is_open_) {
      throw std::runtime_error("串口未打开");
    }

    size_t total = 0;
    auto deadline = std::chrono::steady_clock::now() +
                    std::chrono::duration<double>(write_timeout_sec_);
    while (total < len) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("串口写入超时");
      }
      ssize_t n = ::write(fd_, data + total, len - total);
      if (n < 0) {
        if (errno == EINTR) {
          continue;
        }
        throw std::runtime_error("串口写入失败");
      }
      total += static_cast<size_t>(n);
    }
  }

  void flush() {
    if (!is_open_) {
      return;
    }
    tcdrain(fd_);
  }

  size_t read(uint8_t* buf, size_t max_len) {
    if (!is_open_ || max_len == 0) {
      return 0;
    }

    int available = 0;
    ioctl(fd_, FIONREAD, &available);

    size_t to_read = max_len;
    if (available > 0) {
      to_read = std::min(to_read, static_cast<size_t>(available));
    } else {
      to_read = 1;
      fd_set fds;
      FD_ZERO(&fds);
      FD_SET(fd_, &fds);
      timeval tv{};
      tv.tv_sec = static_cast<time_t>(timeout_sec_);
      tv.tv_usec = static_cast<suseconds_t>((timeout_sec_ - tv.tv_sec) * 1e6);
      int sel = select(fd_ + 1, &fds, nullptr, nullptr, &tv);
      if (sel <= 0) {
        return 0;
      }
    }

    ssize_t n = ::read(fd_, buf, to_read);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        return 0;
      }
      throw std::runtime_error("串口读取失败");
    }
    return static_cast<size_t>(n);
  }

private:
  static speed_t baud_to_constant(int baudrate) {
    switch (baudrate) {
      case 9600: return B9600;
      case 19200: return B19200;
      case 38400: return B38400;
      case 57600: return B57600;
      case 115200: return B115200;
      default:
        throw std::runtime_error("不支持的波特率: " + std::to_string(baudrate));
    }
  }

  int fd_ = -1;
  bool is_open_ = false;
  double timeout_sec_ = 0.2;
  double write_timeout_sec_ = 0.5;
};

struct Frame {
  uint8_t command = 0;
  std::vector<uint8_t> data;
  std::vector<uint8_t> raw;
};

class HallRS485Controller {
public:
  HallRS485Controller(const std::string& port,
                      int baudrate = 38400,
                      double timeout = 0.2,
                      double write_timeout = 0.5) {
    ser_.open(port, baudrate, timeout, write_timeout);
  }

  ~HallRS485Controller() { close(); }

  HallRS485Controller(const HallRS485Controller&) = delete;
  HallRS485Controller& operator=(const HallRS485Controller&) = delete;

  void close() { ser_.close(); }
  bool is_open() const { return ser_.is_open(); }

  static std::vector<uint8_t> build_frame(uint8_t command, const std::vector<uint8_t>& data) {
    size_t length = 2 + data.size();
    if (length > 0xFF) {
      throw std::invalid_argument("数据域过长");
    }

    std::vector<uint8_t> frame;
    frame.reserve(length + 2);
    frame.push_back(FRAME_HEAD);
    frame.push_back(static_cast<uint8_t>(length));
    frame.push_back(command);
    frame.insert(frame.end(), data.begin(), data.end());
    frame.push_back(FRAME_TAIL);
    return frame;
  }

  std::vector<uint8_t> send(uint8_t command, const std::vector<uint8_t>& data = {}) {
    auto frame = build_frame(command, data);
    ser_.write(frame.data(), frame.size());
    ser_.flush();
    return frame;
  }

  std::optional<Frame> read_frame(double timeout = 1.0) {
    using clock = std::chrono::steady_clock;
    auto deadline = clock::now() + std::chrono::duration<double>(timeout);

    uint8_t chunk[256];
    while (clock::now() < deadline) {
      size_t n = ser_.read(chunk, sizeof(chunk));
      if (n > 0) {
        rx_buffer_.insert(rx_buffer_.end(), chunk, chunk + n);
      }

      auto frame = extract_frame();
      if (frame) {
        return frame;
      }
    }
    return std::nullopt;
  }

  static std::vector<uint8_t> encode_height(double height_cm) {
    if (height_cm < 0.0 || height_cm > 999.9) {
      throw std::invalid_argument("高度必须在 0.0~999.9 cm 范围内");
    }

    double rounded = std::round(height_cm * 10.0) / 10.0;
    if (rounded < 0.0) {
      rounded = 0.0;
    }
    if (rounded > 999.9) {
      rounded = 999.9;
    }

    char text[16];
    std::snprintf(text, sizeof(text), "%05.1f", rounded);
    if (std::strlen(text) != 5) {
      throw std::invalid_argument(std::string("高度格式异常：") + text);
    }

    return std::vector<uint8_t>(text, text + 5);
  }

  static double decode_height(const std::vector<uint8_t>& data) {
    if (data.size() != 5) {
      throw std::invalid_argument("高度数据应为5字节，实际为" + std::to_string(data.size()) + "字节");
    }
    std::string text(data.begin(), data.end());
    try {
      size_t idx = 0;
      double value = std::stod(text, &idx);
      if (idx == 0) {
        throw std::invalid_argument("empty");
      }
      return value;
    } catch (...) {
      throw std::invalid_argument("无法解析高度: " + text);
    }
  }

  void up() { send(0x02, {0x00}); }
  void down() { send(0x03, {0x00}); }
  void stop() { send(0x04, {0x00}); }

  void save_position(int index) {
    check_position_index(index);
    send(0x05, {static_cast<uint8_t>(index)});
  }

  void goto_saved_position(int index) {
    check_position_index(index);
    send(0x06, {static_cast<uint8_t>(index)});
  }

  std::optional<double> read_saved_position(int index, double timeout = 1.0) {
    check_position_index(index);
    send(0x07, {static_cast<uint8_t>(index)});
    auto frame = read_frame(timeout);
    if (!frame) {
      return std::nullopt;
    }
    if (frame->command != 0x01 && frame->command != 0x07) {
      throw std::runtime_error("收到非预期命令");
    }
    return decode_height(frame->data);
  }

  void reset() { send(0x08, {0x00}); }
  void clear_error() { send(0x09, {0x00}); }

  void set_current_position(double height_cm) {
    send(0x60, encode_height(height_cm));
  }

  void move_to_height(double height_cm) {
    send(0x80, encode_height(height_cm));
  }

  std::optional<double> query_height(double timeout = 1.0) {
    send(0x01, {0x00});
    auto frame = read_frame(timeout);
    if (!frame) {
      return std::nullopt;
    }
    if (frame->command != 0x01) {
      throw std::runtime_error("收到非高度帧");
    }
    return decode_height(frame->data);
  }

  static void check_position_index(int index) {
    if (index < 0 || index > 3) {
      throw std::invalid_argument("位置编号只能是 0、1、2、3");
    }
  }

  // 非阻塞拉取缓冲中的完整帧（用于被动上报）
  std::optional<Frame> poll_frame() {
    uint8_t chunk[256];
    size_t n = ser_.read(chunk, sizeof(chunk));
    if (n > 0) {
      rx_buffer_.insert(rx_buffer_.end(), chunk, chunk + n);
    }
    return extract_frame();
  }

private:
  std::optional<Frame> extract_frame() {
    while (true) {
      auto head_it = std::find(rx_buffer_.begin(), rx_buffer_.end(), FRAME_HEAD);
      if (head_it == rx_buffer_.end()) {
        rx_buffer_.clear();
        return std::nullopt;
      }

      if (head_it != rx_buffer_.begin()) {
        rx_buffer_.erase(rx_buffer_.begin(), head_it);
      }

      if (rx_buffer_.size() < 4) {
        return std::nullopt;
      }

      uint8_t length = rx_buffer_[1];
      size_t total_length = static_cast<size_t>(length) + 2;

      if (length < 2) {
        rx_buffer_.erase(rx_buffer_.begin());
        continue;
      }

      if (rx_buffer_.size() < total_length) {
        return std::nullopt;
      }

      std::vector<uint8_t> candidate(
        rx_buffer_.begin(),
        rx_buffer_.begin() + static_cast<std::ptrdiff_t>(total_length));

      if (candidate.back() != FRAME_TAIL) {
        rx_buffer_.erase(rx_buffer_.begin());
        continue;
      }

      rx_buffer_.erase(
        rx_buffer_.begin(),
        rx_buffer_.begin() + static_cast<std::ptrdiff_t>(total_length));

      Frame frame;
      frame.command = candidate[2];
      frame.data.assign(candidate.begin() + 3, candidate.end() - 1);
      frame.raw = std::move(candidate);
      return frame;
    }
  }

  SerialPort ser_;
  std::vector<uint8_t> rx_buffer_;
};

}  // namespace

class HallRs485Node : public rclcpp::Node {
public:
  HallRs485Node() : Node("hall_rs485_controller_node") {
    // 默认即可单独启动，无需传参；仅 serial_port 可按需覆盖
    declare_parameter<std::string>("serial_port", kDefaultPort);

    get_parameter("serial_port", serial_port_);

    height_pub_ = create_publisher<std_msgs::msg::Float64>("/hall_lift/height", 10);

    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      "/hall_lift/control_cmd", 10,
      std::bind(&HallRs485Node::onControlCmd, this, std::placeholders::_1));

    height_cmd_sub_ = create_subscription<std_msgs::msg::Float64>(
      "/hall_lift/height_cmd", 10,
      std::bind(&HallRs485Node::onHeightCmd, this, std::placeholders::_1));

    try {
      controller_ = std::make_unique<HallRS485Controller>(
        serial_port_, kBaudrate, kTimeoutSec, kWriteTimeoutSec);
    } catch (const std::exception& exc) {
      RCLCPP_FATAL(get_logger(), "串口初始化失败: %s", exc.what());
      return;
    }

    timer_ = create_wall_timer(
      std::chrono::milliseconds(kPollMs),
      std::bind(&HallRs485Node::onTimer, this));

    RCLCPP_INFO(get_logger(), "霍尔升降节点已启动: port=%s baud=%d", serial_port_.c_str(), kBaudrate);
    RCLCPP_INFO(get_logger(), "指令: /hall_lift/control_cmd = up|down|stop");
    RCLCPP_INFO(get_logger(), "高度: /hall_lift/height_cmd = Float64(cm)");
  }

  ~HallRs485Node() override {
    if (controller_) {
      try {
        controller_->stop();
      } catch (...) {
      }
      controller_->close();
    }
  }

  bool ready() const { return controller_ && controller_->is_open(); }

private:
  static constexpr const char* kDefaultPort = "/dev/ttyUSB0";
  static constexpr int kBaudrate = 38400;
  static constexpr double kTimeoutSec = 0.2;
  static constexpr double kWriteTimeoutSec = 0.5;
  static constexpr double kFrameTimeoutSec = 1.0;
  static constexpr int kPollMs = 200;
  static constexpr double kMinHeightCm = 0.0;
  static constexpr double kMaxHeightCm = 60.0;

  void publishHeight(double height_cm) {
    std_msgs::msg::Float64 msg;
    msg.data = height_cm;
    height_pub_->publish(msg);
  }

  void handleIncomingFrame(const Frame& frame) {
    if (frame.command == 0x01 && frame.data.size() == 5) {
      try {
        publishHeight(HallRS485Controller::decode_height(frame.data));
      } catch (const std::exception& exc) {
        RCLCPP_WARN(get_logger(), "高度解析失败: %s", exc.what());
      }
      return;
    }

    if (frame.command == 0x09 && !frame.data.empty()) {
      const uint8_t code = frame.data[0];
      const char* meaning = "未知错误";
      if (code == 0) {
        meaning = "无错误/清错";
      } else if (code == 1) {
        meaning = "不同步";
      } else if (code == 2) {
        meaning = "过流";
      }
      RCLCPP_WARN(get_logger(), "错误码=%u，含义=%s", static_cast<unsigned>(code), meaning);
    }
  }

  void onTimer() {
    if (!ready()) {
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    try {
      while (auto frame = controller_->poll_frame()) {
        handleIncomingFrame(*frame);
      }

      auto height = controller_->query_height(kFrameTimeoutSec);
      if (height) {
        publishHeight(*height);
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "查询高度超时");
      }
    } catch (const std::exception& exc) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "定时轮询失败: %s", exc.what());
    }
  }

  void onHeightCmd(const std_msgs::msg::Float64::SharedPtr msg) {
    if (!ready()) {
      RCLCPP_ERROR(get_logger(), "串口未就绪，忽略高度指令");
      return;
    }

    if (msg->data < kMinHeightCm || msg->data > kMaxHeightCm) {
      RCLCPP_ERROR(
        get_logger(),
        "目标高度 %.1f cm 超限，允许范围 %.1f~%.1f cm",
        msg->data, kMinHeightCm, kMaxHeightCm);
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    try {
      controller_->move_to_height(msg->data);
      RCLCPP_INFO(get_logger(), "运行到高度: %.1f cm", msg->data);
    } catch (const std::exception& exc) {
      RCLCPP_ERROR(get_logger(), "高度指令失败: %s", exc.what());
    }
  }

  void onControlCmd(const std_msgs::msg::String::SharedPtr msg) {
    if (!ready()) {
      RCLCPP_ERROR(get_logger(), "串口未就绪，忽略控制指令");
      return;
    }

    std::string text = msg->data;
    auto not_space = [](unsigned char c) { return !std::isspace(c); };
    text.erase(text.begin(), std::find_if(text.begin(), text.end(), not_space));
    text.erase(std::find_if(text.rbegin(), text.rend(), not_space).base(), text.end());
    if (text.empty()) {
      return;
    }

    // 只取首个单词，忽略多余参数
    std::istringstream iss(text);
    std::string action;
    iss >> action;

    std::lock_guard<std::mutex> lock(mutex_);
    try {
      if (action == "up") {
        controller_->up();
        RCLCPP_INFO(get_logger(), "执行: 上升");
      } else if (action == "down") {
        controller_->down();
        RCLCPP_INFO(get_logger(), "执行: 下降");
      } else if (action == "stop") {
        controller_->stop();
        RCLCPP_INFO(get_logger(), "执行: 停止");
      } else {
        RCLCPP_WARN(
          get_logger(),
          "未知指令: '%s'（仅支持 up / down / stop；指定高度请发 /hall_lift/height_cmd）",
          action.c_str());
      }
    } catch (const std::exception& exc) {
      RCLCPP_ERROR(get_logger(), "控制指令失败: %s", exc.what());
    }
  }

  std::string serial_port_ = kDefaultPort;

  std::unique_ptr<HallRS485Controller> controller_;
  std::mutex mutex_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr height_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr height_cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  setlocale(LC_ALL, "");
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HallRs485Node>();
  if (!node->ready()) {
    RCLCPP_FATAL(node->get_logger(), "节点未就绪，退出");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
