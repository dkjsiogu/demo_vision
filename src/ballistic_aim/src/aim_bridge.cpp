#include <memory>
#include <vector>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <ballistic_aim/msg/aim.hpp>

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

class AimBridge : public rclcpp::Node {
public:
  AimBridge(): Node("aim_bridge_action_client") {
    this->declare_parameter<std::string>("action_name", "/position_controller/follow_joint_trajectory");
    this->declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{"yaw_joint","pitch_joint"});
    this->get_parameter("action_name", action_name_);
    this->get_parameter("joints", joint_names_);

    action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(this, action_name_);

    // Start a timer that periodically checks for the action server. When it
    // becomes available we send a single short test trajectory to verify end-to-end
    // operation. This avoids race conditions with controller_manager startup.
    check_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      [this]() {
        if (action_server_available_) return;
        if (action_client_->wait_for_action_server(std::chrono::seconds(1))) {
          action_server_available_ = true;
          RCLCPP_INFO(this->get_logger(), "Connected to action server: %s", action_name_.c_str());
          // send a tiny test trajectory: stay at current position (0,0) for 0.1s
          auto goal_msg = FollowJointTrajectory::Goal();
          goal_msg.trajectory.joint_names = joint_names_;
          trajectory_msgs::msg::JointTrajectoryPoint pt;
          pt.positions = {0.0, 0.0};
          pt.time_from_start = rclcpp::Duration::from_seconds(0.1);
          goal_msg.trajectory.points.push_back(pt);

          auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
          send_goal_options.result_callback = [this](const auto & result) {
            RCLCPP_INFO(this->get_logger(), "Test trajectory result received");
          };
          action_client_->async_send_goal(goal_msg, send_goal_options);

          // cancel the timer after first success
          check_timer_->cancel();
        } else {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Action server still not available: %s", action_name_.c_str());
        }
      }
    );

    aim_sub_ = this->create_subscription<ballistic_aim::msg::Aim>("/aim", 10, std::bind(&AimBridge::on_aim, this, std::placeholders::_1));
  }

private:
  std::string action_name_;
  std::vector<std::string> joint_names_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr action_client_;
  rclcpp::TimerBase::SharedPtr check_timer_;
  rclcpp::Subscription<ballistic_aim::msg::Aim>::SharedPtr aim_sub_;
  bool action_server_available_ = false;

  void on_aim(const ballistic_aim::msg::Aim::SharedPtr msg) {
    // Avoid waiting on every callback; try a short reconnect attempt if we previously failed
    if (!action_server_available_) {
      action_server_available_ = action_client_->wait_for_action_server(std::chrono::seconds(1));
      if (!action_server_available_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Action server still not available: %s", action_name_.c_str());
        return;
      }
    }

    auto goal_msg = FollowJointTrajectory::Goal();
    goal_msg.trajectory.joint_names = joint_names_;
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = {msg->yaw, msg->pitch};
    pt.time_from_start = rclcpp::Duration::from_seconds(0.5);
    goal_msg.trajectory.points.push_back(pt);

    auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
    send_goal_options.result_callback = [this](const auto & result) {
      RCLCPP_INFO(this->get_logger(), "Trajectory result received");
    };

    action_client_->async_send_goal(goal_msg, send_goal_options);
  }
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<AimBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
