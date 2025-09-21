#include <rclcpp/rclcpp.hpp>
#include <ballistic_aim/msg/target.hpp>

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("target_demo");
  auto pub = node->create_publisher<ballistic_aim::msg::Target>("/target", 10);
  rclcpp::WallRate rate(1.0);
  while (rclcpp::ok()) {
    ballistic_aim::msg::Target t;
    t.header.stamp = node->now();
    t.header.frame_id = "base_link";
    t.tracking = true;
    t.id = "demo";
    t.armors_num = 1;
    t.position.x = 5.0;
    t.position.y = 0.5;
    t.position.z = 0.0;
    t.velocity.x = 0.0; t.velocity.y = 0.0; t.velocity.z = 0.0;
    t.yaw = 0.0; t.v_yaw = 0.0;
    t.radius_1 = 0.0; t.radius_2 = 0.0; t.dz = 0.0;
    pub->publish(t);
    rclcpp::spin_some(node);
    rate.sleep();
  }
  rclcpp::shutdown();
  return 0;
}
