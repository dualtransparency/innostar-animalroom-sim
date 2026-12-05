#ifndef SVTROBO_SWERVE_KINEMATICS_HPP_
#define SVTROBO_SWERVE_KINEMATICS_HPP_

#include <algorithm>
#include <array>
#include <cmath>

namespace svtrobo_swerve {

constexpr double kPi = 3.14159265358979323846;

inline double wrap_to_pi(double a) {
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
  return a;
}

struct Twist2D {
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct WheelIk {
  double steer_rad{0.0};
  double drive_rpm{0.0};
};

struct RobotGeometry {
  double fl_x{0.0}, fl_y{0.0};
  double fr_x{0.0}, fr_y{0.0};
  double rl_x{0.0}, rl_y{0.0};
  double rr_x{0.0}, rr_y{0.0};
  double wheel_perimeter{0.647};
  double max_rpm{100.0};
};

struct IkOptions {
  // 反轮优化：θ+π 且轮速取负。小车易误触发「突然倒车感」，默认关，一律转舵
  bool enable_flip{false};
  double flip_prefer_rad{2.9};      // 仅斜移/复合运动；原地转走最短舵角，不看此值
  double flip_stick_rad{0.45};      // 滞回：已选支要多出这么多才允许改支
  double cmd_deadzone{0.02};        // m/s，过小指令当停止
  double wz_deadzone{0.05};         // rad/s，抑制纯平移/旋转模式抖切
};

inline RobotGeometry make_square_geometry(double chassis_radius, double wheel_perimeter) {
  RobotGeometry g;
  const double a = chassis_radius * 0.707107;
  g.fl_x = a;
  g.fl_y = a;
  g.fr_x = a;
  g.fr_y = -a;
  g.rl_x = -a;
  g.rl_y = a;
  g.rr_x = -a;
  g.rr_y = -a;
  g.wheel_perimeter = wheel_perimeter;
  return g;
}

/**
 * 两支选优（相对上一拍舵角）：
 *   A: 航向 θ，轮速 +|v|
 *   B: 航向 θ+π，轮速 -|v|
 * 斜向「右前→右后」差约 90° → 必选转舵（A），不会反轮造成沿右前倒退。
 * 真正对穿掉头差约 180° → 选 B，舵几乎不动、轮速反号。
 */
inline void pick_steer_branch(double desired_unflipped, double speed_abs,
                              double last_steer, bool &flip_latched,
                              double flip_prefer, double flip_stick,
                              double &out_steer, double &out_rpm,
                              bool enable_flip = true) {
  if (!enable_flip) {
    flip_latched = false;
    const double err_a = wrap_to_pi(desired_unflipped - last_steer);
    out_steer = last_steer + err_a;
    out_rpm = speed_abs;
    return;
  }

  const double err_a = wrap_to_pi(desired_unflipped - last_steer);
  const double err_b = wrap_to_pi(desired_unflipped + kPi - last_steer);
  const double cost_a = std::fabs(err_a);
  const double cost_b = std::fabs(err_b);

  // 默认走更近的一支；已锁存时要另一支明显更优才切换（防来回切）
  bool use_b = flip_latched;
  if (flip_latched) {
    if (cost_a + flip_stick < cost_b) {
      use_b = false;
    }
  } else {
    // 未锁存：B 更近且（接近掉头 / 或航向跳变≥90°）才进反轮支
    if (cost_b + 1e-9 < cost_a && cost_a >= flip_prefer) {
      use_b = true;
    } else if (cost_b + 1e-9 <= cost_a && cost_a >= (kPi * 0.5)) {
      use_b = true;
    }
  }
  flip_latched = use_b;

  if (use_b) {
    out_steer = last_steer + err_b;
    out_rpm = -speed_abs;
  } else {
    out_steer = last_steer + err_a;
    out_rpm = speed_abs;
  }
}

inline std::array<WheelIk, 4> inverse_kinematics(
    const Twist2D &twist, const RobotGeometry &geo,
    const std::array<double, 4> &start_angle,
    const std::array<double, 4> &last_steer,
    std::array<bool, 4> &flip_latched,
    bool &shared_flip_latched,
    const IkOptions &opt = {},
    bool allow_flip_change = true) {
  const double rpm_ratio = 60.0 / std::max(1e-6, geo.wheel_perimeter);
  const std::array<std::pair<double, double>, 4> r{{
      {geo.fl_x, geo.fl_y},
      {geo.fr_x, geo.fr_y},
      {geo.rl_x, geo.rl_y},
      {geo.rr_x, geo.rr_y},
  }};

  const double cmd_speed = std::hypot(twist.vx, twist.vy);
  const double wz_dz = std::max(1e-3, opt.wz_deadzone);
  const double r_wh = std::hypot(geo.fl_x, geo.fl_y);
  const double rot_lin = std::fabs(twist.wz) * std::max(1e-6, r_wh);
  const bool nearly_stopped =
      cmd_speed < opt.cmd_deadzone && std::fabs(twist.wz) < wz_dz;
  const bool pure_translation =
      std::fabs(twist.wz) < wz_dz && cmd_speed >= opt.cmd_deadzone;
  // 原地转 / 旋转主导：最短舵角；允许少量平移残差（行走刚停下时滤波尾巴）
  const bool pure_rotation =
      std::fabs(twist.wz) >= wz_dz &&
      cmd_speed < std::max(opt.cmd_deadzone, 0.4 * rot_lin);
  const double shared_heading =
      pure_translation ? std::atan2(twist.vy, twist.vx) : 0.0;

  std::array<WheelIk, 4> out{};
  double max_abs_rpm = 0.0;

  // 纯平移：四轮同一航向、同一选支，避免左右轮各自翻造成「一边倒退一边右前」
  if (pure_translation) {
    const double speed_abs = cmd_speed * rpm_ratio;
    // 圆周均值，避免 ±π 附近算术平均把 mean_rel 拉向 0 导致误选反轮支
    double sum_sin = 0.0;
    double sum_cos = 0.0;
    for (int i = 0; i < 4; ++i) {
      const double rel = wrap_to_pi(last_steer[i] - start_angle[i]);
      sum_sin += std::sin(rel);
      sum_cos += std::cos(rel);
    }
    const double mean_rel = std::atan2(sum_sin, sum_cos);
    const double desired_rel = shared_heading;

    bool use_b = false;
    if (opt.enable_flip) {
      const double err_a = wrap_to_pi(desired_rel - mean_rel);
      const double err_b = wrap_to_pi(desired_rel + kPi - mean_rel);
      const double cost_a = std::fabs(err_a);
      const double cost_b = std::fabs(err_b);

      use_b = shared_flip_latched;
      if (allow_flip_change) {
        if (shared_flip_latched) {
          if (cost_a + opt.flip_stick_rad < cost_b) {
            use_b = false;
          }
        } else if (cost_b + 1e-9 < cost_a && cost_a >= opt.flip_prefer_rad) {
          use_b = true;
        } else if (cost_b + 1e-9 <= cost_a && cost_a >= (kPi * 0.5)) {
          // 航向跳变 ≥90°：允许短路径反轮（如右前→后退），减轻大转舵扫过
          use_b = true;
        }
      }
    }
    shared_flip_latched = use_b;
    for (int i = 0; i < 4; ++i) {
      flip_latched[i] = use_b;
    }

    const double rpm = use_b ? -speed_abs : speed_abs;
    const double heading_cmd =
        use_b ? wrap_to_pi(shared_heading + kPi) : shared_heading;

    for (int i = 0; i < 4; ++i) {
      const double desired = heading_cmd + start_angle[i];
      double delta = wrap_to_pi(desired - last_steer[i]);
      if (std::fabs(delta) < 0.015) {
        delta = 0.0;
      }
      out[i].steer_rad = last_steer[i] + delta;
      out[i].drive_rpm = rpm;
      max_abs_rpm = std::max(max_abs_rpm, std::fabs(rpm));
    }
  } else if (nearly_stopped) {
    // 无指令：保持当前舵角、轮速清零（回零由节点在空闲延时后处理，避免与指令抢舵）
    for (int i = 0; i < 4; ++i) {
      out[i].steer_rad = last_steer[i];
      out[i].drive_rpm = 0.0;
    }
  } else if (pure_rotation) {
    // 原地转/旋转主导：最短舵角；不受斜移 flip_prefer、也不受翻支冷却锁死
    shared_flip_latched = false;
    for (int i = 0; i < 4; ++i) {
      const double vx_i = twist.vx - twist.wz * r[i].second;
      const double vy_i = twist.vy + twist.wz * r[i].first;
      const double speed_abs = std::hypot(vx_i, vy_i) * rpm_ratio;
      if (speed_abs < 1e-6) {
        out[i].steer_rad = last_steer[i];
        out[i].drive_rpm = 0.0;
        flip_latched[i] = false;
        continue;
      }
      const double desired = std::atan2(vy_i, vx_i) + start_angle[i];
      bool latch = flip_latched[i];
      if (!opt.enable_flip) {
        latch = false;
        const double err = wrap_to_pi(desired - last_steer[i]);
        double delta = err;
        if (std::fabs(delta) < 0.015) {
          delta = 0.0;
        }
        out[i].steer_rad = last_steer[i] + delta;
        out[i].drive_rpm = speed_abs;
        flip_latched[i] = false;
      } else {
        double steer = last_steer[i];
        double rpm = 0.0;
        // prefer=0：从直行切入原地转走 ~±45°；忽略 allow_flip_change
        pick_steer_branch(desired, speed_abs, last_steer[i], latch, 0.0,
                          opt.flip_stick_rad, steer, rpm, true);
        flip_latched[i] = latch;
        double delta = wrap_to_pi(steer - last_steer[i]);
        if (std::fabs(delta) < 0.015) {
          delta = 0.0;
        }
        out[i].steer_rad = last_steer[i] + delta;
        out[i].drive_rpm = rpm;
      }
      max_abs_rpm = std::max(max_abs_rpm, std::fabs(out[i].drive_rpm));
    }
  } else {
    for (int i = 0; i < 4; ++i) {
      const double vx_i = twist.vx - twist.wz * r[i].second;
      const double vy_i = twist.vy + twist.wz * r[i].first;
      const double speed_abs = std::hypot(vx_i, vy_i) * rpm_ratio;
      if (speed_abs < 1e-6) {
        out[i].steer_rad = last_steer[i];
        out[i].drive_rpm = 0.0;
        continue;
      }
      const double desired = std::atan2(vy_i, vx_i) + start_angle[i];
      bool latch = flip_latched[i];
      if (!opt.enable_flip) {
        latch = false;
        const double err = wrap_to_pi(desired - last_steer[i]);
        double delta = err;
        if (std::fabs(delta) < 0.015) {
          delta = 0.0;
        }
        out[i].steer_rad = last_steer[i] + delta;
        out[i].drive_rpm = speed_abs;
        flip_latched[i] = false;
      } else if (!allow_flip_change) {
        // 冷却中：保持原支
        const double err = latch
                               ? wrap_to_pi(desired + kPi - last_steer[i])
                               : wrap_to_pi(desired - last_steer[i]);
        double delta = err;
        if (std::fabs(delta) < 0.015) {
          delta = 0.0;
        }
        out[i].steer_rad = last_steer[i] + delta;
        out[i].drive_rpm = latch ? -speed_abs : speed_abs;
      } else {
        double steer = last_steer[i];
        double rpm = 0.0;
        pick_steer_branch(desired, speed_abs, last_steer[i], latch,
                          opt.flip_prefer_rad, opt.flip_stick_rad, steer, rpm,
                          true);
        flip_latched[i] = latch;
        double delta = wrap_to_pi(steer - last_steer[i]);
        if (std::fabs(delta) < 0.015) {
          delta = 0.0;
        }
        out[i].steer_rad = last_steer[i] + delta;
        out[i].drive_rpm = rpm;
      }
      max_abs_rpm = std::max(max_abs_rpm, std::fabs(out[i].drive_rpm));
    }
  }

  if (max_abs_rpm > geo.max_rpm && max_abs_rpm > 1e-9) {
    const double s = geo.max_rpm / max_abs_rpm;
    for (auto &w : out) {
      w.drive_rpm *= s;
    }
  }
  return out;
}

inline double alignment_scale(const std::array<double, 4> &target,
                              const std::array<double, 4> &current) {
  double s = 1.0;
  double max_abs_err = 0.0;
  for (int i = 0; i < 4; ++i) {
    const double err = wrap_to_pi(target[i] - current[i]);
    const double abs_err = std::fabs(err);
    max_abs_err = std::max(max_abs_err, abs_err);
    s = std::min(s, std::max(0.0, std::cos(err)));
  }
  // 舵还差得多：先停轮再转舵，避免换向时沿旧航向「继续往右蹭」
  if (max_abs_err > 0.70) {  // ~40°
    return 0.0;
  }
  return s * s;
}

}  // namespace svtrobo_swerve

#endif  // SVTROBO_SWERVE_KINEMATICS_HPP_
