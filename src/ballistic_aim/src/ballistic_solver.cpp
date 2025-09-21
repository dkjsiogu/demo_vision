// Componentized implementation
#include <cmath>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "ballistic_aim/ballistic_solver.hpp"
#include <tf2/LinearMath/Quaternion.h>

using std::placeholders::_1;

namespace ballistic_aim_pkg {

BallisticSolver::BallisticSolver(const rclcpp::NodeOptions & options)
: rclcpp::Node("ballistic_solver", options)
{
  // parameters with defaults
  this->declare_parameter<double>("v0", v0_);
  this->declare_parameter<double>("gravity", g_);
  this->declare_parameter<int>("max_iters", max_iters_);
  this->declare_parameter<double>("marker_scale", marker_scale_);
  this->declare_parameter<bool>("publish_marker", publish_marker_);

  this->get_parameter("v0", v0_);
  this->get_parameter("gravity", g_);
  this->get_parameter("max_iters", max_iters_);
  this->get_parameter("marker_scale", marker_scale_);
  this->get_parameter("publish_marker", publish_marker_);

  aim_pub_ = this->create_publisher<ballistic_aim::msg::Aim>("/aim", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("visualization_marker", 10);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
  target_sub_ = this->create_subscription<ballistic_aim::msg::Target>("/target", 10,
    std::bind(&BallisticSolver::on_target, this, _1));
  RCLCPP_INFO(this->get_logger(), "Ballistic solver component started (v0=%.2f, gravity=%.3f)", v0_, g_);
}

void BallisticSolver::on_target(const ballistic_aim::msg::Target::SharedPtr msg)
{
  ballistic_aim::msg::Aim out;
  out.header = msg->header;
  if (!msg->tracking) {
    out.yaw = 0.0;
    out.pitch = 0.0;
    aim_pub_->publish(out);
    return;
  }

  double x = msg->position.x;
  double y = msg->position.y;
  double z = msg->position.z + msg->dz;

  double yaw = std::atan2(y, x);

  const double g = g_;
  const double v0 = v0_;
  double horizontal_dist = std::hypot(x, y);
  (void)(msg->velocity.x + msg->velocity.y); // suppress unused warning if not used

  double t_flight = horizontal_dist / (v0 + 1e-9);
  double z_rel = z + msg->velocity.z * t_flight;

  double d = horizontal_dist;
  auto f = [&](double theta){
    double cos_t = std::cos(theta);
    double tan_t = std::tan(theta);
    if (std::abs(cos_t) < 1e-6) return 1e6;
    return tan_t * d - g * d * d / (2.0 * v0 * v0 * cos_t * cos_t) - z_rel;
  };

  double lo = -M_PI/4.0;
  double hi = M_PI/4.0;
  double flo = f(lo);
  double fhi = f(hi);
  double theta = 0.0;
  if (flo * fhi > 0) {
    theta = std::atan2(z_rel, d);
  } else {
    for (int i=0;i<max_iters_;i++) {
      double mid = 0.5*(lo+hi);
      double fm = f(mid);
      if (fm == 0.0) { theta = mid; break; }
      if (flo * fm <= 0) { hi = mid; fhi = fm; }
      else { lo = mid; flo = fm; }
      theta = mid;
    }
  }

  out.yaw = yaw;
  out.pitch = theta;
  aim_pub_->publish(out);

  // publish a visualization marker for the aim direction
  visualization_msgs::msg::Marker m;
  m.header = out.header;
  m.ns = "aim";
  m.id = 0;
  m.type = visualization_msgs::msg::Marker::ARROW;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.scale.x = marker_scale_; m.scale.y = 0.05 * marker_scale_; m.scale.z = 0.05 * marker_scale_;
  m.color.r = 1.0; m.color.g = 0.0; m.color.b = 0.0; m.color.a = 1.0;
  // set pose: arrow pointing along yaw/pitch from base_link
  m.pose.position.x = 0.0; m.pose.position.y = 0.0; m.pose.position.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(-theta, 0.0, yaw);
  m.pose.orientation.x = q.x(); m.pose.orientation.y = q.y(); m.pose.orientation.z = q.z(); m.pose.orientation.w = q.w();
  if (publish_marker_) {
    marker_pub_->publish(m);
  }

  // broadcast a TF frame representing aim direction
  geometry_msgs::msg::TransformStamped tf;
  tf.header = out.header;
  tf.header.frame_id = "base_link";
  tf.child_frame_id = "gimbal_aim";
  tf.transform.translation.x = 0.0;
  tf.transform.translation.y = 0.0;
  tf.transform.translation.z = 0.0;
  tf.transform.rotation.x = q.x(); tf.transform.rotation.y = q.y(); tf.transform.rotation.z = q.z(); tf.transform.rotation.w = q.w();
  tf_broadcaster_->sendTransform(tf);
}

} // namespace ballistic_aim_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(ballistic_aim_pkg::BallisticSolver)

