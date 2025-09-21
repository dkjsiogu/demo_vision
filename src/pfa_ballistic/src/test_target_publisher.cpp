#include <rclcpp/rclcpp.hpp>
#include <auto_aim_interfaces/msg/target.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <chrono>
#include <cmath>

class TestTargetPublisher : public rclcpp::Node
{
public:
  TestTargetPublisher() : Node("test_target_publisher"), count_(0)
  {
  publisher_ = this->create_publisher<auto_aim_interfaces::msg::Target>("/tracker/target", 10);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000),
      std::bind(&TestTargetPublisher::timer_callback, this));
    
    RCLCPP_INFO(this->get_logger(), "Test target publisher started");
  }

private:
  void timer_callback()
  {
  auto message = auto_aim_interfaces::msg::Target();
    
    // 填充测试数据
    message.header.stamp = this->now();
    message.header.frame_id = "world";
    message.tracking = true;
    message.id = "test_target_" + std::to_string(count_);
    message.armors_num = 4;
    
    // 模拟运动目标（圆周运动）
    double t = count_ * 0.1;
    message.position.x = 3.0 + 1.5 * std::cos(t);  // 距离3-4.5米
    message.position.y = 1.5 * std::sin(t);        // 左右摆动
    message.position.z = 1.0 + 0.5 * std::sin(t * 2); // 高度0.5-1.5米
    
    // 模拟速度
    message.velocity.x = -1.5 * 0.1 * std::sin(t);
    message.velocity.y = 1.5 * 0.1 * std::cos(t);
    message.velocity.z = 0.5 * 0.2 * std::cos(t * 2);
    
    message.yaw = t;
    message.v_yaw = 0.1;
    message.radius_1 = 0.15;
    message.radius_2 = 0.12;
    message.dz = 0.1;
    
    publisher_->publish(message);
    
    if (count_ % 10 == 0) {
      RCLCPP_INFO(this->get_logger(), 
        "Published target at position (%.2f, %.2f, %.2f)",
        message.position.x, message.position.y, message.position.z);
    }
    
    count_++;
  }

  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  size_t count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TestTargetPublisher>());
  rclcpp::shutdown();
  return 0;
}