#include "pfa_control/pfa_gimbal_hardware.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pfa_control
{

hardware_interface::CallbackReturn PfaGimbalHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 获取关节名称
  joint_names_.resize(info_.joints.size());
  hw_positions_.resize(info_.joints.size(), 0.0);
  hw_velocities_.resize(info_.joints.size(), 0.0);
  hw_commands_.resize(info_.joints.size(), 0.0);

  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    joint_names_[i] = info_.joints[i].name;
    
    // 验证关节配置
    if (info_.joints[i].command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("PfaGimbalHardware"),
        "Joint '%s' has %zu command interfaces found. 1 expected.",
        info_.joints[i].name.c_str(), info_.joints[i].command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (info_.joints[i].command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("PfaGimbalHardware"),
        "Joint '%s' has %s command interface. '%s' expected.",
        info_.joints[i].name.c_str(), info_.joints[i].command_interfaces[0].name.c_str(),
        hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (info_.joints[i].state_interfaces.size() != 2)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("PfaGimbalHardware"),
        "Joint '%s' has %zu state interface. 2 expected.",
        info_.joints[i].name.c_str(), info_.joints[i].state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // 读取参数
  position_tolerance_ = 0.01;  // 1cm tolerance
  velocity_limit_ = 2.0;       // 2 rad/s max velocity

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> PfaGimbalHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> PfaGimbalHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]));
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn PfaGimbalHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("PfaGimbalHardware"), "Activating PFA Gimbal Hardware...");

  // 初始化命令为当前位置
  for (std::size_t i = 0; i < hw_commands_.size(); i++)
  {
    hw_commands_[i] = hw_positions_[i];
  }

  RCLCPP_INFO(rclcpp::get_logger("PfaGimbalHardware"), "Successfully activated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PfaGimbalHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("PfaGimbalHardware"), "Deactivating PFA Gimbal Hardware...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type PfaGimbalHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  // 简单的模拟：位置跟随命令，速度基于位置变化计算
  for (std::size_t i = 0; i < hw_positions_.size(); i++)
  {
    double position_error = hw_commands_[i] - hw_positions_[i];
    
    // 限制每个周期的最大位置变化（模拟速度限制）
    double max_position_change = velocity_limit_ * period.seconds();
    
    if (std::abs(position_error) > max_position_change)
    {
      // 按最大速度向目标移动
      double direction = (position_error > 0) ? 1.0 : -1.0;
      hw_positions_[i] += direction * max_position_change;
      hw_velocities_[i] = direction * velocity_limit_;
    }
    else
    {
      // 直接到达目标
      hw_positions_[i] = hw_commands_[i];
      hw_velocities_[i] = position_error / period.seconds();
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type PfaGimbalHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // 命令已通过 command_interfaces 接收，无需额外处理
  // 在实际硬件中，这里会发送命令到电机驱动器
  
  return hardware_interface::return_type::OK;
}

}  // namespace pfa_control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(pfa_control::PfaGimbalHardware, hardware_interface::SystemInterface)