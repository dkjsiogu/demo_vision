#pragma once

#include <rclcpp/rclcpp.hpp>
#include <ballistic_aim/msg/target.hpp>
#include <ballistic_aim/msg/aim.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace ballistic_aim_pkg {

class BallisticSolver : public rclcpp::Node {
public:
  explicit BallisticSolver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  rclcpp::Publisher<ballistic_aim::msg::Aim>::SharedPtr aim_pub_;
  rclcpp::Subscription<ballistic_aim::msg::Target>::SharedPtr target_sub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // parameters
  double v0_ = 30.0;
  double g_ = 9.80665;
  int max_iters_ = 50;
  double marker_scale_ = 1.0;
  bool publish_marker_ = true;

  void on_target(const ballistic_aim::msg::Target::SharedPtr msg);
};

} // namespace ballistic_aim_pkg
