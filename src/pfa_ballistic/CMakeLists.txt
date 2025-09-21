cmake_minimum_required(VERSION 3.8)
project(pfa_ballistic)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Set C++17 standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
# messages
find_package(rosidl_default_generators REQUIRED)
find_package(auto_aim_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Generate messages for this package
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Aim.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

# Ballistic solver component
add_library(ballistic_solver_component SHARED
  src/ballistic_solver_component.cpp
)

target_include_directories(ballistic_solver_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(ballistic_solver_component PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(ballistic_solver_component
  rclcpp
  rclcpp_components
  auto_aim_interfaces
  geometry_msgs
  std_msgs
  trajectory_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

rclcpp_components_register_nodes(ballistic_solver_component "pfa_ballistic::BallisticSolverComponent")

# Standalone executable
add_executable(ballistic_solver_node
  src/ballistic_solver_node.cpp
)

target_link_libraries(ballistic_solver_node ballistic_solver_component)

ament_target_dependencies(ballistic_solver_node
  rclcpp
)

# Test target publisher
add_executable(test_target_publisher
  src/test_target_publisher.cpp
)

ament_target_dependencies(test_target_publisher
  rclcpp
  auto_aim_interfaces
  geometry_msgs
)

# Install
install(TARGETS ballistic_solver_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS ballistic_solver_node test_target_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY include/
  DESTINATION include/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()