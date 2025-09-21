cmake_minimum_required(VERSION 3.10)
project(pfa_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Set C++17 standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# PFA Gimbal Hardware Interface
add_library(pfa_gimbal_hardware SHARED
  src/pfa_gimbal_hardware.cpp
)

target_include_directories(pfa_gimbal_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(pfa_gimbal_hardware PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(pfa_gimbal_hardware
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

# Export hardware plugin
pluginlib_export_plugin_description_file(hardware_interface pfa_gimbal_hardware.xml)

install(TARGETS pfa_gimbal_hardware
  EXPORT export_pfa_gimbal_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY urdf config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/send_demo_trajectory.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES pfa_gimbal_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_pfa_gimbal_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)

ament_package()
