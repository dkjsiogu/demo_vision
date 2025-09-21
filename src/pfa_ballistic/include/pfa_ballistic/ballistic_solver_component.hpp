#ifndef PFA_BALLISTIC__BALLISTIC_SOLVER_COMPONENT_HPP_
#define PFA_BALLISTIC__BALLISTIC_SOLVER_COMPONENT_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <auto_aim_interfaces/msg/target.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <memory>
#include <chrono>
#include <cmath>

namespace pfa_ballistic
{

class BallisticSolverComponent : public rclcpp::Node
{
public:
  explicit BallisticSolverComponent(const rclcpp::NodeOptions & options);

private:
  void target_callback(const auto_aim_interfaces::msg::Target::SharedPtr msg);
  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  
  // 弹道解算核心函数
  double calculate_pitch_angle(
    const geometry_msgs::msg::Point & target_position,
    const geometry_msgs::msg::Vector3 & target_velocity,
    const geometry_msgs::msg::Point & barrel_tip_position) const;
  
  // 获取炮管末端位置
  bool get_barrel_tip_position(geometry_msgs::msg::Point & barrel_tip_pos) const;
  
  // 新增：坐标系约束和闭环控制函数
  std::pair<double, double> calculate_incremental_command(
    double target_yaw, double target_pitch) const;
  
  bool is_within_gimbal_limits(double yaw, double pitch) const;
  
  geometry_msgs::msg::Point transform_to_relative_coordinates(
    const geometry_msgs::msg::Point & world_target) const;

  
  // 弹道学计算辅助函数
  double solve_ballistic_angle(
    double horizontal_distance,
    double vertical_distance,
    double projectile_velocity,
    double gravity = 9.81) const;

  // 可视化辅助函数
  void publish_trajectory_visualization(
    const geometry_msgs::msg::Point & target_position,
    const geometry_msgs::msg::Point & barrel_tip_position,
    double pitch_angle) const;
  
  void publish_joint_command(double yaw_angle, double pitch_angle) const;

  // ROS2 subscribers and publishers
  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr target_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pitch_angle_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_traj_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viz_pub_;
  
  // TF2 for getting barrel tip position
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  
  // 新增：当前云台状态跟踪
  double current_yaw_position_;
  double current_pitch_position_;
  bool joint_state_received_;
  
  // 新增：云台运动限制参数
  double max_yaw_velocity_;
  double max_pitch_velocity_;
  double max_yaw_range_;
  double max_pitch_range_;
  double min_pitch_angle_;
  double max_pitch_angle_;
  
  // 新增：视野约束参数
  double camera_fov_h_;  // 水平视野角度 (rad)
  double camera_fov_v_;  // 垂直视野角度 (rad)
  double max_target_distance_;  // 最大目标距离
  
  // Parameters
  double projectile_velocity_;  // 弹丸初速度 (m/s)
  double gravity_;              // 重力加速度 (m/s²)
  double barrel_length_;        // 炮管长度 (m)
  std::string barrel_frame_;    // 炮管末端坐标系名称
  std::string world_frame_;     // 世界坐标系名称
  
  // 调试和状态
  bool debug_output_;
};

}  // namespace pfa_ballistic

#endif  // PFA_BALLISTIC__BALLISTIC_SOLVER_COMPONENT_HPP_