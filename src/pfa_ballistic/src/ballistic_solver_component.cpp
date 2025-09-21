#include "pfa_ballistic/ballistic_solver_component.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

namespace pfa_ballistic
{

BallisticSolverComponent::BallisticSolverComponent(const rclcpp::NodeOptions & options)
: Node("ballistic_solver", options)
{
// 声明参数
  this->declare_parameter("projectile_velocity", 30.0);  // 默认弹丸初速度 30 m/s
  this->declare_parameter("gravity", 9.81);               // 重力加速度
  this->declare_parameter("barrel_length", 0.15);         // 炮管长度 15cm
  this->declare_parameter("barrel_frame", "barrel");      // 炮管坐标系
  this->declare_parameter("world_frame", "world");        // 世界坐标系
  this->declare_parameter("debug_output", false);         // 调试输出
  
  // 新增：云台运动限制参数
  this->declare_parameter("max_yaw_velocity", 2.0);       // 最大yaw角速度 rad/s
  this->declare_parameter("max_pitch_velocity", 1.5);     // 最大pitch角速度 rad/s
  this->declare_parameter("max_yaw_range", 3.14);         // 最大yaw运动范围 ±π
  this->declare_parameter("max_pitch_range", 1.57);       // 最大pitch运动范围 ±π/2
  this->declare_parameter("min_pitch_angle", -1.57);      // 最小pitch角度
  this->declare_parameter("max_pitch_angle", 0.785);      // 最大pitch角度
  
  // 新增：视野约束参数
  this->declare_parameter("camera_fov_h", 1.047);         // 水平视野60° (rad)
  this->declare_parameter("camera_fov_v", 0.785);         // 垂直视野45° (rad)
  this->declare_parameter("max_target_distance", 10.0);   // 最大目标距离10m
  
  // 获取参数
  projectile_velocity_ = this->get_parameter("projectile_velocity").as_double();
  gravity_ = this->get_parameter("gravity").as_double();
  barrel_length_ = this->get_parameter("barrel_length").as_double();
  barrel_frame_ = this->get_parameter("barrel_frame").as_string();
  world_frame_ = this->get_parameter("world_frame").as_string();
  debug_output_ = this->get_parameter("debug_output").as_bool();
  
  // 初始化 TF2
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  
  // 创建订阅者和发布者
  // 订阅 tracker 输出，使用 SensorDataQoS（BestEffort）以与 armor_tracker 发布端匹配
  target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS(),
    std::bind(&BallisticSolverComponent::target_callback, this, std::placeholders::_1));
  
  pitch_angle_pub_ = this->create_publisher<std_msgs::msg::Float64>(
    "/ballistic/pitch_angle", 10);
    
  // 直接发布到云台控制器
  joint_traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
    "/joint_trajectory_controller/joint_trajectory", 10);
    
  // 可视化发布器
  viz_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/ballistic_visualization", 10);
  
  RCLCPP_INFO(this->get_logger(), 
    "Ballistic solver initialized with velocity=%.1f m/s, gravity=%.2f m/s²",
    projectile_velocity_, gravity_);
}

void BallisticSolverComponent::target_callback(const auto_aim_interfaces::msg::Target::SharedPtr msg)
{
  if (!msg->tracking) {
    if (debug_output_) {
      RCLCPP_DEBUG(this->get_logger(), "Target not being tracked, skipping calculation");
    }
    return;
  }
  
  // 获取炮管末端位置
  geometry_msgs::msg::Point barrel_tip_pos;
  if (!get_barrel_tip_position(barrel_tip_pos)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "Failed to get barrel tip position, using fallback calculation");
    // 使用默认位置作为备选方案
    barrel_tip_pos.x = 0.0;
    barrel_tip_pos.y = 0.0;
    barrel_tip_pos.z = 0.2;  // 假设炮管在地面上方20cm
  }
  
  // 计算目标角度
  double pitch_angle = -calculate_pitch_angle(msg->position, msg->velocity, barrel_tip_pos);
  
  // 计算 yaw 角度 (云台朝向目标的水平角度)
  double yaw_angle = std::atan2(msg->position.y - barrel_tip_pos.y, 
                                msg->position.x - barrel_tip_pos.x);
  
  // 发布角度命令
  auto angle_msg = std_msgs::msg::Float64();
  angle_msg.data = pitch_angle;
  pitch_angle_pub_->publish(angle_msg);
  
  // 发布关节轨迹命令 (直接控制云台)
  publish_joint_command(yaw_angle, pitch_angle);
  
  // 发布可视化
  publish_trajectory_visualization(msg->position, barrel_tip_pos, pitch_angle);
  
  if (debug_output_) {
    RCLCPP_INFO(this->get_logger(),
      "Target [%s]: pos(%.3f,%.3f,%.3f), calculated pitch=%.3f rad (%.1f deg)",
      msg->id.c_str(),
      msg->position.x, msg->position.y, msg->position.z,
      pitch_angle, pitch_angle * 180.0 / M_PI);
  }
}

bool BallisticSolverComponent::get_barrel_tip_position(geometry_msgs::msg::Point & barrel_tip_pos) const
{
  try {
    // 获取从世界坐标系到炮管坐标系的变换
    auto transform = tf_buffer_->lookupTransform(
      world_frame_, barrel_frame_,
      tf2::TimePointZero, tf2::durationFromSec(0.1));
    
    // 炮管末端在炮管坐标系中的位置（炮管沿着X轴正向，水平方向）
    geometry_msgs::msg::PointStamped barrel_tip_local;
    barrel_tip_local.header.frame_id = barrel_frame_;
    barrel_tip_local.point.x = barrel_length_;  // 炮管长度，沿X轴方向
    barrel_tip_local.point.y = 0.0;
    barrel_tip_local.point.z = 0.0;
    
    // 变换到世界坐标系
    geometry_msgs::msg::PointStamped barrel_tip_world;
    tf2::doTransform(barrel_tip_local, barrel_tip_world, transform);
    
    barrel_tip_pos = barrel_tip_world.point;
    return true;
    
  } catch (const tf2::TransformException & ex) {
    static auto last_error_time = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_error_time).count() > 1000) {
      RCLCPP_WARN(this->get_logger(), "Could not transform barrel tip position: %s", ex.what());
      last_error_time = now;
    }
    return false;
  }
}

double BallisticSolverComponent::calculate_pitch_angle(
  const geometry_msgs::msg::Point & target_position,
  [[maybe_unused]] const geometry_msgs::msg::Vector3 & target_velocity,
  const geometry_msgs::msg::Point & barrel_tip_position) const
{
  // 计算从炮管末端到目标的相对位置
  double dx = target_position.x - barrel_tip_position.x;
  double dy = target_position.y - barrel_tip_position.y;
  double dz = target_position.z - barrel_tip_position.z;
  
  // 水平距离
  double horizontal_distance = std::sqrt(dx * dx + dy * dy);
  
  // 垂直距离
  double vertical_distance = dz;
  
  // 简化弹道计算：忽略目标运动，使用基本抛物线弹道
  // 在实际应用中，可以加入目标运动预测和空气阻力等因素
  double pitch_angle = solve_ballistic_angle(
    horizontal_distance, vertical_distance, projectile_velocity_, gravity_);
  
  // 限制角度范围（根据 pfa_control 中的 pitch_joint 限制）
  const double min_pitch = -1.57;  // -90度
  const double max_pitch = 0.785;  // 45度
  
  pitch_angle = std::max(min_pitch, std::min(max_pitch, pitch_angle));
  
  return pitch_angle;
}

double BallisticSolverComponent::solve_ballistic_angle(
  double horizontal_distance,
  double vertical_distance,
  double projectile_velocity,
  double gravity) const
{
  if (horizontal_distance <= 0.0) {
    // 目标在正上方或正下方
    return (vertical_distance > 0) ? M_PI / 2.0 : -M_PI / 2.0;
  }
  
  // 弹道学公式求解发射角度
  // 考虑抛物线运动：y = x*tan(θ) - (g*x²)/(2*v₀²*cos²(θ))
  // 整理后得到关于 tan(θ) 的二次方程
  
  double v2 = projectile_velocity * projectile_velocity;
  double g = gravity;
  double x = horizontal_distance;
  double y = vertical_distance;
  
  // 判别式
  double discriminant = v2 * v2 - g * (g * x * x + 2 * y * v2);
  
  if (discriminant < 0) {
    // 无解，目标超出射程
    static auto last_error_time = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_error_time).count() > 1000) {
      RCLCPP_WARN(this->get_logger(), "Target out of range: distance=%.2f m, height=%.2f m", x, y);
      last_error_time = now;
    }
    return 0.0;  // 返回水平射击角度
  }
  
  // 两个解：高弹道和低弹道
  double sqrt_discriminant = std::sqrt(discriminant);
  double tan_theta1 = (v2 + sqrt_discriminant) / (g * x);  // 高弹道
  double tan_theta2 = (v2 - sqrt_discriminant) / (g * x);  // 低弹道
  
  double theta1 = std::atan(tan_theta1);
  double theta2 = std::atan(tan_theta2);
  
  // 选择低弹道角度（通常更实用）
  // 但如果低弹道角度为负且目标在上方，则选择高弹道
  if (theta2 >= 0 || vertical_distance <= 0) {
    return theta2;
  } else {
    return theta1;
  }
}

void BallisticSolverComponent::publish_joint_command(double yaw_angle, double pitch_angle) const
{
  auto trajectory = trajectory_msgs::msg::JointTrajectory();
  trajectory.header.stamp = this->now();
  trajectory.joint_names = {"yaw_joint", "pitch_joint"};
  
  auto point = trajectory_msgs::msg::JointTrajectoryPoint();
  point.positions = {yaw_angle, pitch_angle};
  point.time_from_start = rclcpp::Duration::from_seconds(0.5);  // 0.5秒到达目标位置
  
  trajectory.points.push_back(point);
  joint_traj_pub_->publish(trajectory);
}

void BallisticSolverComponent::publish_trajectory_visualization(
  const geometry_msgs::msg::Point & target_position,
  const geometry_msgs::msg::Point & barrel_tip_position,
  double pitch_angle) const
{
  auto marker_array = visualization_msgs::msg::MarkerArray();
  
  // 目标位置标记
  auto target_marker = visualization_msgs::msg::Marker();
  target_marker.header.frame_id = "world";
  target_marker.header.stamp = this->now();
  target_marker.ns = "target";
  target_marker.id = 0;
  target_marker.type = visualization_msgs::msg::Marker::SPHERE;
  target_marker.action = visualization_msgs::msg::Marker::ADD;
  target_marker.pose.position = target_position;
  target_marker.pose.orientation.w = 1.0;
  target_marker.scale.x = target_marker.scale.y = target_marker.scale.z = 0.2;
  target_marker.color.r = 1.0; target_marker.color.g = 0.0; target_marker.color.b = 0.0; target_marker.color.a = 0.8;
  marker_array.markers.push_back(target_marker);
  
  // 弹道轨迹线
  auto trajectory_marker = visualization_msgs::msg::Marker();
  trajectory_marker.header.frame_id = "world";
  trajectory_marker.header.stamp = this->now();
  trajectory_marker.ns = "trajectory";
  trajectory_marker.id = 1;
  trajectory_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  trajectory_marker.action = visualization_msgs::msg::Marker::ADD;
  trajectory_marker.pose.orientation.w = 1.0;
  trajectory_marker.scale.x = 0.02;  // 线宽
  trajectory_marker.color.g = 1.0; trajectory_marker.color.a = 0.8;
  
  // 计算弹道轨迹点
  double dx = target_position.x - barrel_tip_position.x;
  double dy = target_position.y - barrel_tip_position.y;
  double horizontal_distance = std::sqrt(dx * dx + dy * dy);
  
  for (int i = 0; i <= 50; ++i) {
    double t = i / 50.0;  // 参数化时间 [0, 1]
    double x = barrel_tip_position.x + dx * t;
    double y = barrel_tip_position.y + dy * t;
    
    // 抛物线高度计算
    double horizontal_dist = horizontal_distance * t;
    double z = barrel_tip_position.z + 
               horizontal_dist * std::tan(-pitch_angle) - 
               (gravity_ * horizontal_dist * horizontal_dist) / 
               (2 * projectile_velocity_ * projectile_velocity_ * std::cos(-pitch_angle) * std::cos(-pitch_angle));
    
    geometry_msgs::msg::Point point;
    point.x = x; point.y = y; point.z = z;
    trajectory_marker.points.push_back(point);
  }
  
  marker_array.markers.push_back(trajectory_marker);
  
  // 瞄准线 (从炮管到目标的直线)
  auto aim_line = visualization_msgs::msg::Marker();
  aim_line.header.frame_id = "world";
  aim_line.header.stamp = this->now();
  aim_line.ns = "aim_line";
  aim_line.id = 2;
  aim_line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  aim_line.action = visualization_msgs::msg::Marker::ADD;
  aim_line.pose.orientation.w = 1.0;
  aim_line.scale.x = 0.01;
  aim_line.color.b = 1.0; aim_line.color.a = 0.5;
  
  aim_line.points.push_back(barrel_tip_position);
  aim_line.points.push_back(target_position);
  marker_array.markers.push_back(aim_line);
  
  viz_pub_->publish(marker_array);
}

}  // namespace pfa_ballistic

// 注册组件
RCLCPP_COMPONENTS_REGISTER_NODE(pfa_ballistic::BallisticSolverComponent)