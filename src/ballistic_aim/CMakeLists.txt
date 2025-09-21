cmake_minimum_required(VERSION 3.5)
project(ballistic_aim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 使用 ament_auto 自动管理
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# 生成接口
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Target.msg"
  "msg/Aim.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

# 设置组件目标名称
set(component_target ${PROJECT_NAME}_component)

# 添加组件库
add_library(${component_target} SHARED
  src/ballistic_solver.cpp
)

# 包含目录
target_include_directories(${component_target} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp  # 添加生成的接口头文件
)

# 添加所有依赖（使用自动找到的依赖）
ament_target_dependencies(${component_target}
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  tf2_ros
  visualization_msgs
  tf2_geometry_msgs
)

# 链接生成的 rosidl 类型支持目标
rosidl_get_typesupport_target(rosidl_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${component_target} ${rosidl_typesupport_target})

# 注册组件节点
rclcpp_components_register_nodes(${component_target} "ballistic_aim_pkg::BallisticSolver")

# 添加可执行文件
add_executable(ballistic_solver_node src/ballistic_solver_node.cpp)
target_link_libraries(ballistic_solver_node ${component_target})
ament_target_dependencies(ballistic_solver_node
  rclcpp
)

add_executable(aim_bridge src/aim_bridge.cpp)
target_link_libraries(aim_bridge ${component_target})
ament_target_dependencies(aim_bridge
  rclcpp
  trajectory_msgs
  control_msgs
  rclcpp_action
)

add_executable(target_demo src/target_demo.cpp)
target_link_libraries(target_demo ${component_target})
ament_target_dependencies(target_demo
  rclcpp
)

# 安装目标
install(TARGETS
  ${component_target}
  ballistic_solver_node
  aim_bridge
  target_demo
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# 安装头文件
install(DIRECTORY include/
  DESTINATION include
)

# 安装配置文件
install(FILES
  config/aim_bridge.yaml
  DESTINATION share/${PROJECT_NAME}/config
)

# 安装启动文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()