#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "svtrobo_swerve/steering_motor.h"

namespace {
constexpr uint8_t kMasterId = 0xFF;
constexpr uint8_t kFrontLeftMotorId = 0x65;
constexpr uint8_t kFrontRightMotorId = 0x66;
constexpr uint8_t kRearLeftMotorId = 0x67;
constexpr uint8_t kRearRightMotorId = 0x68;
constexpr int kDefaultActuatorType = 0;
constexpr auto kWriteInterval = std::chrono::seconds(5);

std::atomic<bool> g_running{true};

void on_signal(int) { g_running = false; }

struct Args {
  std::string can_interface = "can2";
  std::string params_path;
  bool write = false;
  bool help = false;
};

void print_usage(const char *argv0) {
  std::cout
      << "Usage: " << argv0
      << " [--can IFACE] [--params PATH | PATH] [--write]\n"
      << "\n"
      << "Steering zero calibrator:\n"
      << "  1. Stop svtrobo_swerve_node / bringup first (CAN conflict otherwise)\n"
      << "  2. Tool disables four steering motors so you can turn by hand\n"
      << "  3. Live-print mechPos continuously\n"
      << "  4. Every 5s write params.yaml (if path/--write given)\n"
      << "  5. Run until Ctrl+C\n"
      << "\n"
      << "Options:\n"
      << "  --can IFACE     CAN interface (default: can2)\n"
      << "  --params PATH   params.yaml path\n"
      << "  PATH            same as --params (positional; implies write)\n"
      << "  --write         write snapshot into params.yaml every 5s\n"
      << "  -h, --help      show this help\n"
      << "\n"
      << "Example (note the -- before app args):\n"
      << "  ros2 run svtrobo_swerve steering_zero_calibrator -- --write \\\n"
      << "    ~/svtrobo_4ws/src/svtrobo_swerve/config/params.yaml\n";
}

std::string expand_path(std::string path) {
  if (path.empty() || path[0] != '~') {
    return path;
  }
  const char *home = std::getenv("HOME");
  if (!home) {
    return path;
  }
  if (path.size() == 1) {
    return std::string(home);
  }
  if (path[1] == '/') {
    return std::string(home) + path.substr(1);
  }
  return path;
}

Args parse_args(int argc, char **argv) {
  Args args;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "-h" || a == "--help") {
      args.help = true;
    } else if (a == "--write") {
      args.write = true;
    } else if (a == "--can" && i + 1 < argc) {
      args.can_interface = argv[++i];
    } else if (a == "--params" && i + 1 < argc) {
      args.params_path = expand_path(argv[++i]);
      args.write = true;
    } else if (!a.empty() && a[0] != '-') {
      if (!args.params_path.empty()) {
        std::cerr << "Multiple params paths given: '" << args.params_path
                  << "' and '" << a << "'\n";
        args.help = true;
      } else {
        args.params_path = expand_path(a);
        // Passing a path means the user wants file updates.
        args.write = true;
      }
    } else {
      std::cerr << "Unknown argument: " << a << "\n";
      args.help = true;
    }
  }
  return args;
}

std::string default_params_path() {
  const std::string share =
      ament_index_cpp::get_package_share_directory("svtrobo_swerve");
  return share + "/config/params.yaml";
}

std::string format_angle(double v) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4) << v;
  return oss.str();
}

void print_yaml_snippet(double fl, double fr, double rl, double rr) {
  std::cout << "\n# Snapshot:\n"
            << "      fl_motor_start_angle: " << format_angle(fl) << "\n"
            << "      fr_motor_start_angle: " << format_angle(fr) << "\n"
            << "      rl_motor_start_angle: " << format_angle(rl) << "\n"
            << "      rr_motor_start_angle: " << format_angle(rr) << "\n"
            << std::flush;
}

bool replace_yaml_angle_line(std::string &content, const std::string &key,
                             double value) {
  std::istringstream in(content);
  std::ostringstream out;
  std::string line;
  bool found = false;
  bool first = true;
  while (std::getline(in, line)) {
    if (!first) {
      out << '\n';
    }
    first = false;

    const auto key_pos = line.find(key);
    const auto colon = (key_pos == std::string::npos)
                           ? std::string::npos
                           : line.find(':', key_pos + key.size());
    if (key_pos != std::string::npos && colon != std::string::npos) {
      // Keep indentation before the key.
      out << line.substr(0, key_pos) << key << ": " << format_angle(value);
      found = true;
    } else {
      out << line;
    }
  }
  if (content.empty() || content.back() == '\n') {
    out << '\n';
  }
  if (!found) {
    return false;
  }
  content = out.str();
  return true;
}

bool write_params_yaml(const std::string &path, double fl, double fr, double rl,
                       double rr) {
  std::ifstream in(path);
  if (!in) {
    std::cerr << "\n[WRITE FAIL] cannot open for read: " << path << "\n"
              << std::flush;
    return false;
  }
  std::ostringstream buffer;
  buffer << in.rdbuf();
  std::string content = buffer.str();
  in.close();

  const bool ok_fl = replace_yaml_angle_line(content, "fl_motor_start_angle", fl);
  const bool ok_fr = replace_yaml_angle_line(content, "fr_motor_start_angle", fr);
  const bool ok_rl = replace_yaml_angle_line(content, "rl_motor_start_angle", rl);
  const bool ok_rr = replace_yaml_angle_line(content, "rr_motor_start_angle", rr);
  if (!(ok_fl && ok_fr && ok_rl && ok_rr)) {
    std::cerr << "\n[WRITE FAIL] missing keys in " << path
              << " fl=" << ok_fl << " fr=" << ok_fr << " rl=" << ok_rl
              << " rr=" << ok_rr << "\n"
              << std::flush;
    return false;
  }

  std::ofstream out(path, std::ios::trunc);
  if (!out) {
    std::cerr << "\n[WRITE FAIL] cannot open for write: " << path << "\n"
              << std::flush;
    return false;
  }
  out << content;
  out.flush();
  if (!out) {
    std::cerr << "\n[WRITE FAIL] stream error while writing: " << path << "\n"
              << std::flush;
    return false;
  }

  std::cout << "\n[WRITE OK] " << path << "\n"
            << "  fl=" << format_angle(fl) << " fr=" << format_angle(fr)
            << " rl=" << format_angle(rl) << " rr=" << format_angle(rr) << "\n"
            << std::flush;
  return true;
}

}  // namespace

int main(int argc, char **argv) {
  std::cout << "argv:";
  for (int i = 0; i < argc; ++i) {
    std::cout << " [" << argv[i] << "]";
  }
  std::cout << "\n";

  const Args args = parse_args(argc, argv);
  if (args.help) {
    print_usage(argv[0]);
    return 0;
  }

  std::string params_path = args.params_path;
  bool do_write = args.write;
  if (params_path.empty()) {
    try {
      params_path = default_params_path();
    } catch (const std::exception &e) {
      if (do_write) {
        std::cerr << "Cannot resolve package share params.yaml: " << e.what()
                  << "\nPass a params PATH explicitly.\n";
        return 1;
      }
    }
  }

  if (do_write && params_path.empty()) {
    std::cerr << "No params path available. Pass a PATH.\n";
    return 1;
  }

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  std::cout
      << "=== Steering zero calibrator ===\n"
      << "CAN: " << args.can_interface << "\n"
      << "write_enabled: " << (do_write ? "yes" : "no") << "\n"
      << "params_path: " << (params_path.empty() ? "(none)" : params_path)
      << "\n"
      << "IMPORTANT: stop svtrobo_swerve_node / bringup before continuing.\n"
      << "Motors will be disabled so you can turn them by hand.\n"
      << "Live angles update continuously; "
      << (do_write ? "writing every 5s." : "snapshot print every 5s (no file).")
      << "\n"
      << "Press Ctrl+C to stop.\n"
      << "Tip: ros2 run svtrobo_swerve steering_zero_calibrator -- --write PATH\n\n";

  if (do_write) {
    std::ifstream probe(params_path);
    if (!probe) {
      std::cerr << "[WARN] cannot open params path now: " << params_path
                << "\nWrites will fail until the file is readable/writable.\n";
    } else {
      std::cout << "[OK] params file is readable.\n";
    }
  }

  std::unique_ptr<RobStrideMotor> fl;
  std::unique_ptr<RobStrideMotor> fr;
  std::unique_ptr<RobStrideMotor> rl;
  std::unique_ptr<RobStrideMotor> rr;

  try {
    fl = std::make_unique<RobStrideMotor>(args.can_interface, kMasterId,
                                          kFrontLeftMotorId, kDefaultActuatorType);
    fr = std::make_unique<RobStrideMotor>(args.can_interface, kMasterId,
                                          kFrontRightMotorId, kDefaultActuatorType);
    rl = std::make_unique<RobStrideMotor>(args.can_interface, kMasterId,
                                          kRearLeftMotorId, kDefaultActuatorType);
    rr = std::make_unique<RobStrideMotor>(args.can_interface, kMasterId,
                                          kRearRightMotorId, kDefaultActuatorType);
  } catch (const std::exception &e) {
    std::cerr << "Failed to open motors on " << args.can_interface << ": "
              << e.what() << "\n";
    return 1;
  }

  fl->Disenable_Motor(0);
  usleep(50000);
  fr->Disenable_Motor(0);
  usleep(50000);
  rl->Disenable_Motor(0);
  usleep(50000);
  rr->Disenable_Motor(0);
  usleep(50000);

  double fl_angle = 0.0;
  double fr_angle = 0.0;
  double rl_angle = 0.0;
  double rr_angle = 0.0;
  bool has_fl = false;
  bool has_fr = false;
  bool has_rl = false;
  bool has_rr = false;

  auto last_write = std::chrono::steady_clock::now() - kWriteInterval;

  while (g_running) {
    float pos = 0.0f;
    if (fl->read_mech_position(pos, 0.05)) {
      fl_angle = pos;
      has_fl = true;
    }
    if (fr->read_mech_position(pos, 0.05)) {
      fr_angle = pos;
      has_fr = true;
    }
    if (rl->read_mech_position(pos, 0.05)) {
      rl_angle = pos;
      has_rl = true;
    }
    if (rr->read_mech_position(pos, 0.05)) {
      rr_angle = pos;
      has_rr = true;
    }

    std::cout << "\rFL=" << (has_fl ? format_angle(fl_angle) : "----")
              << "  FR=" << (has_fr ? format_angle(fr_angle) : "----")
              << "  RL=" << (has_rl ? format_angle(rl_angle) : "----")
              << "  RR=" << (has_rr ? format_angle(rr_angle) : "----")
              << " rad   [Ctrl+C to stop]    " << std::flush;

    const auto now = std::chrono::steady_clock::now();
    if (now - last_write >= kWriteInterval) {
      last_write = now;
      if (has_fl && has_fr && has_rl && has_rr) {
        print_yaml_snippet(fl_angle, fr_angle, rl_angle, rr_angle);
        if (do_write) {
          write_params_yaml(params_path, fl_angle, fr_angle, rl_angle,
                            rr_angle);
        } else {
          std::cout << "[INFO] write disabled (no path/--write). "
                       "File not updated.\n"
                    << std::flush;
        }
      } else {
        std::cout << "\n[SKIP] need valid reads from all four motors "
                  << "(fl=" << has_fl << " fr=" << has_fr << " rl=" << has_rl
                  << " rr=" << has_rr << ")\n"
                  << std::flush;
      }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  std::cout << "\nStopped. Restart svtrobo_swerve to load the latest zero "
               "angles if params were updated.\n";
  return 0;
}
