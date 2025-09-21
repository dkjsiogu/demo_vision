#include <rclcpp/rclcpp.hpp>
#include "pfa_ballistic/ballistic_solver_component.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  
  rclcpp::NodeOptions options;
  auto node = std::make_shared<pfa_ballistic::BallisticSolverComponent>(options);
  
  rclcpp::spin(node);
  rclcpp::shutdown();
  
  return 0;
}