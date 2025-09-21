#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "ballistic_aim/ballistic_solver.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ballistic_aim_pkg::BallisticSolver>(rclcpp::NodeOptions{});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
