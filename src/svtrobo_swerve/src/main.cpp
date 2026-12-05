#include "svtrobo_swerve/swerve_node.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<svtrobo_swerve::SwerveNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
