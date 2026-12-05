// Offline state/geometry checks. Does not create ROS nodes or open any devices.
// Include paths are the same ROS/package include paths as svtrobo_swerve_node.
#include "svtrobo_swerve/swerve_node.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

using svtrobo_swerve::SteeringPrepareState;
using svtrobo_swerve::wrap_to_pi;

static const std::array<double, 4> zeros{{6.0768, 8.1967, 3.7062, 12.0477}};

static void feedback(SteeringPrepareState& s, double now, double error = 0.) {
  for (size_t i = 0; i < 4; ++i)
    s.sample(i, zeros[i]+s.target_headings[i]+error, now, false);
}

int main() {
  {
    // 2 RPM plus the existing .1 RPM margin must also move at 45 degrees.
    const double speed = 2.1*.647/60.;
    const svtrobo_swerve::Twist2D diagonal{speed/std::sqrt(2.), speed/std::sqrt(2.), 0.};
    const svtrobo_swerve::IkOptions options{};
    assert(std::fabs(diagonal.vx) < options.cmd_deadzone);
    assert(std::fabs(diagonal.vy) < options.cmd_deadzone);
    assert(svtrobo_swerve::drive_command_is_moving(diagonal, options));
    assert(!svtrobo_swerve::drive_command_is_moving({.01, .01, 0.}, options));
    assert(!svtrobo_swerve::drive_command_is_moving({0., 0., options.wz_deadzone}, options));
    assert(svtrobo_swerve::drive_command_is_moving({0., 0., options.wz_deadzone+.001}, options));
    std::array<bool, 4> flips{};
    bool shared = false;
    const auto ik = svtrobo_swerve::inverse_kinematics(diagonal,
        svtrobo_swerve::make_square_geometry(.0875, .647), zeros, zeros, flips, shared, options);
    for (const auto& wheel : ik) assert(static_cast<int16_t>(wheel.drive_rpm) == 2);
  }
  {
    constexpr auto mask = SteeringPrepareState::feedback_filter_mask;
    static_assert(!(mask & CAN_ERR_FLAG), "Normal CAN feedback must not select the error filter");
    static_assert((mask & (CAN_EFF_FLAG | CAN_RTR_FLAG)) == (CAN_EFF_FLAG | CAN_RTR_FLAG));
    static_assert((mask & 0x1f00ff00U) == 0x1f00ff00U);
  }
  {
    SteeringPrepareState s;
    assert(!s.active && !s.ready && !s.stop_wheels());
    const auto generation = s.generation;
    for (int i = 0; i < 100; ++i) s.request(false, 0., i*.04);
    assert(s.generation == generation);  // Normal inactive heartbeat is a no-op.
  }
  {
    SteeringPrepareState s;
    s.request(true, 3.141592653589793, 10.);
    assert(s.active && s.stop_wheels());
    s.update(10., zeros);
    assert(!s.ready && !s.fresh(10.));  // A desired heading is not measured feedback.
    feedback(s, 10., .081);
    s.update(10., zeros);
    assert(!s.ready);
    feedback(s, 10.04, .02);
    s.update(10.04, zeros);
    assert(!s.ready);
    s.request(true, s.heading, 10.16);
    feedback(s, 10.16, .02);
    s.update(10.16, zeros);
    assert(!s.ready);
    feedback(s, 10.241, .02);
    s.update(10.241, zeros);
    assert(s.ready);
    s.request(true, s.heading, 10.32);
    s.update(10.392, zeros);
    assert(!s.ready && !s.fresh(10.392));  // Repeated lease does not refresh measurements.
    feedback(s, 10.40);
    s.update(10.40, zeros);
    assert(!s.ready);  // Freshness loss resets the continuous settling interval.
  }
  {
    SteeringPrepareState s;
    s.request(true, 0., 20.);
    feedback(s, 20.);
    s.update(20., zeros);
    s.request(true, 0., 20.20);
    feedback(s, 20.201);
    s.update(20.201, zeros);
    assert(s.ready);
    s.sample(3, zeros[3], 20.21, true);
    s.update(20.21, zeros);
    assert(!s.ready && !s.fresh(20.21));
    feedback(s, 20.22);
    s.update(20.22, zeros, false);
    assert(!s.ready);  // Hub failure never qualifies preparation.
  }
  {
    SteeringPrepareState s;
    s.request(true, 0., 30.);
    feedback(s, 30.);
    s.update(30.251, zeros);
    assert(!s.active && s.blocked && s.stop_wheels() && !s.ready);
    const auto generation = s.generation;
    s.request(true, 0., 30.26);
    assert(!s.active && s.blocked && s.generation == generation);
    s.request(false, 0., 30.27);
    assert(!s.stop_wheels() && s.generation != generation);
    const auto cleared = s.generation;
    s.request(false, 0., 30.28);
    assert(s.generation == cleared);
    s.request(true, 0., 30.29);
    assert(s.active && !s.blocked);
  }
  {
    SteeringPrepareState s;
    s.request(true, 0., 35.);
    s.request(true, 0., 35.251);  // A late heartbeat cannot hide a lost lease.
    assert(!s.active && s.blocked);
    s.request(false, 0., 35.3);
    s.request(true, 1e300, 35.4);
    assert(s.active && std::isfinite(s.heading) && std::fabs(s.heading) <= svtrobo_swerve::kPi);
  }
  {
    SteeringPrepareState s;
    s.request(true, .4, 40.);
    feedback(s, 40.);
    s.update(40., zeros);
    const auto generation = s.generation;
    s.request(true, .8, 40.1);
    assert(s.generation != generation && !s.ready && s.stable_since < 0.);
    s.cancel(true);
    assert(s.stop_wheels() && !s.active);
  }
  {
    SteeringPrepareState s;
    s.request(true, 3.141592653589793, 50.);
    const std::array<double, 4> previous{{2.1632, -.4295, 1.3623, 4.9681}};
    const auto targets = s.targets(zeros, previous);
    for (size_t i = 0; i < 4; ++i) {
      assert(std::fabs(targets[i]-previous[i]) <= 3.141592653589794);
      assert(std::fabs(wrap_to_pi(targets[i]-zeros[i]-s.heading)) < 1e-12);
    }
    // The previously observed wheel directions are not ready for translation.
    for (size_t i = 0; i < 4; ++i) s.sample(i, previous[i], 50., false);
    s.update(50., zeros);
    assert(!s.ready && s.max_error(zeros) > 2.3);
  }
  {
    SteeringPrepareState s;
    s.request(true, 0., 60.);
    feedback(s, 60.);
    s.sample(0, zeros[0]+1., 59., false);
    assert(s.actual[0] == zeros[0]);  // Older queued samples cannot replace newer ones.
    s.sample(0, zeros[0], 61., false);
    assert(!s.fresh(60.));
  }
  {
    SteeringPrepareState s;
    const std::array<double, 4> queued{{6.2, 8., 3., 12.}};
    s.sample(0, .1, 70., false);  // Equivalent actual angle nearest queued target.
    s.sample(1, 7.8, 69., false);  // Stale: preserve the last finite target.
    s.sample(2, 2.8, 70., true);  // Faulted: do not adopt as a new target.
    s.sample(3, 11.8, 70., false);
    const auto parked = s.park_targets(70.1, queued);
    assert(std::fabs(parked[0]-(.1+2.*svtrobo_swerve::kPi)) < 1e-12);
    assert(parked[1] == queued[1] && parked[2] == queued[2]);
    assert(std::fabs(parked[3]-11.8) < 1e-12);
    s.request(true, .4, 70.1);
    s.request(false, 0., 70.11);
    const auto generation = s.generation;
    s.request(false, 0., 70.12);
    assert(s.generation == generation);  // Repeated false cannot trigger reparking.
  }
  {
    SteeringPrepareState s;
    const double q = svtrobo_swerve::kPi/4.;
    s.request_frame({2., -q, q, q, -q}, 80.);
    assert(s.active && s.mode == 2 && s.heading == 0. && s.stop_wheels());
    for (size_t i = 0; i < 4; ++i) s.sample(i, zeros[i], 80., false);
    s.update(80., zeros);
    assert(!s.ready && s.max_error(zeros) > .7);  // Common forward feedback is not rotation-ready.
    feedback(s, 80.04); s.update(80.04, zeros);
    s.request_frame({2., -q, q, q, -q}, 80.20);
    feedback(s, 80.241); s.update(80.241, zeros);
    assert(s.ready);
    const auto generation = s.generation;
    s.request_frame({2., -q, q, q, -q}, 80.25);
    assert(s.generation == generation);  // Identical targets only renew the lease.
    s.sample(2, zeros[2]+q+.081, 80.26, false); s.update(80.26, zeros);
    assert(!s.ready);  // All four target-specific errors are required.
    feedback(s, 80.27); s.sample(0, zeros[0]-q, 80.27, true); s.update(80.27, zeros);
    assert(!s.ready && !s.fresh(80.27));
    feedback(s, 80.28); s.update(80.28, zeros);
    s.request_frame({2., -q, q, q, -q}, 80.4);
    s.update(80.431, zeros);
    assert(!s.ready && !s.fresh(80.431));  // Heartbeat cannot make old feedback fresh.
    s.update(80.651, zeros);
    assert(s.blocked && !s.active && s.stop_wheels());
    s.request_frame({1., 0.}, 80.66);
    assert(s.blocked && !s.active);  // Changing mode cannot bypass lost-lease lock.
    s.request_frame({0., 0.}, 80.67);
    assert(!s.stop_wheels());
  }
  {
    SteeringPrepareState s;
    s.request_frame({1., .2}, 90.);
    const auto generation = s.generation;
    s.request_frame({2., .2, .2, .2, .2}, 90.04);
    assert(s.mode == 2 && s.generation != generation && !s.ready);
    const auto mode_two = s.generation;
    s.request_frame({2., .2, .3, .2, .2}, 90.08);
    assert(s.generation != mode_two && s.stable_since < 0.);
    const auto changed = s.generation;
    s.request_frame({1., .2}, 90.12);
    assert(s.mode == 1 && s.generation != changed);
    for (double target : s.target_headings) assert(target == .2);
  }
  {
    SteeringPrepareState s;
    const double pi = svtrobo_swerve::kPi;
    s.request_frame({2., -.7, .7, .8, -.8}, 100.);
    auto previous = zeros;
    for (size_t i = 0; i < 4; ++i) previous[i] += 4.*pi;
    const auto targets = s.targets(zeros, previous);
    for (size_t i = 0; i < 4; ++i) {
      assert(std::fabs(targets[i]-previous[i]) <= pi);
      assert(std::fabs(wrap_to_pi(targets[i]-zeros[i]-s.target_headings[i])) < 1e-12);
      assert(std::fabs(wrap_to_pi(targets[i]-zeros[i]-s.target_headings[i]-pi)) > 3.);
    }
    s.request_frame({2., 0., 0., 0., 0.}, 99.9);
    assert(s.blocked && !s.active);  // Time reversal locks both modes.
  }
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const std::vector<std::vector<double>> invalid{{}, {2., 0.}, {1., 0., 0., 0., 0.},
      {2., 0., 0., 0.}, {2., 0., 0., 0., 0., 0.}, {3., 0., 0., 0., 0.},
      {2., 0., nan, 0., 0.}, {nan, 0.}, {0., nan}};
    for (const auto& message : invalid) {
      SteeringPrepareState s;
      s.request_frame({2., -.5, .5, .5, -.5}, 110.);
      s.request_frame(message, 110.04);
      assert(!s.active && s.blocked && !s.ready && s.stop_wheels());
    }
  }
  std::cout << "Steering preparation offline checks passed\n";
}
