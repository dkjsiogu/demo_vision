# PFA Ballistic 弹道解算组件

## 概述
`pfa_ballistic` 是一个专为 PFA 云台控制系统设计的弹道解算组件。它接收目标信息，计算从炮管末端到目标的弹道轨迹，并发布相应的 pitch_joint 目标角度。

## 主要特性
- **C++17 ROS2 组件**: 使用现代 C++ 和 ROS2 组件架构
- **实时弹道计算**: 基于经典弹道学公式计算发射角度
- **TF2 集成**: 自动获取炮管末端位置用于精确计算
- **可配置参数**: 支持配置弹丸初速度、重力等参数
- **调试模式**: 提供详细的计算过程输出

## 系统架构

### 输入接口
- **话题**: `/target`
- **消息类型**: `ballistic_aim/msg/Target`
- **功能**: 接收目标位置、速度等信息

### 输出接口
- **话题**: `/ballistic/pitch_angle`
- **消息类型**: `std_msgs/msg/Float64`
- **功能**: 发布计算得出的 pitch_joint 目标角度（弧度）

### 参数配置
- `projectile_velocity`: 弹丸初速度 (m/s)，默认 800.0
- `gravity`: 重力加速度 (m/s²)，默认 9.81
- `barrel_length`: 炮管长度 (m)，默认 0.15
- `barrel_frame`: 炮管坐标系名称，默认 "barrel"
- `world_frame`: 世界坐标系名称，默认 "world"
- `debug_output`: 是否启用调试输出，默认 false

## 使用方法

### 1. 构建包
```bash
cd /home/pfa6/ros2_ws
colcon build --packages-select pfa_ballistic --symlink-install
source install/setup.bash
```

### 2. 启动弹道解算器
```bash
# 基本启动
ros2 launch pfa_ballistic ballistic_solver.launch.py

# 启用调试输出
ros2 launch pfa_ballistic ballistic_solver.launch.py debug_output:=true

# 自定义弹丸速度
ros2 launch pfa_ballistic ballistic_solver.launch.py projectile_velocity:=600.0
```

### 3. 完整系统启动 (pfa_control + pfa_ballistic)
```bash
ros2 launch pfa_ballistic full_system.launch.py
```

### 4. 测试模式
```bash
# 启动测试目标发布器
ros2 run pfa_ballistic test_target_publisher

# 查看计算结果
ros2 topic echo /ballistic/pitch_angle
```

## 弹道计算原理

组件使用经典的抛物线弹道模型：

1. **距离计算**: 计算炮管末端到目标的水平和垂直距离
2. **弹道方程**: y = x·tan(θ) - (g·x²)/(2·v₀²·cos²(θ))
3. **角度求解**: 求解二次方程得到最优发射角度
4. **角度限制**: 根据 pitch_joint 的物理限制（-90° 到 45°）约束输出

## 与 pfa_control 集成

弹道解算器输出的角度可以直接用于控制 `pfa_control` 系统中的 `pitch_joint`：

```bash
# 监听弹道角度并转发给关节控制器
ros2 topic echo /ballistic/pitch_angle | \
  ros2 topic pub /joint_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory ...
```

## 测试结果

在测试中，组件成功处理了模拟目标数据：
- 距离范围: 2.1m - 4.5m
- 高度范围: 0.5m - 1.5m
- 计算角度: 7.6° - 17.4°
- 响应频率: 1Hz（可配置）

## 故障排除

### 常见问题
1. **TF变换失败**: 确保 `pfa_control` 的 TF 树正确发布
2. **目标超出射程**: 检查 projectile_velocity 参数设置
3. **角度计算异常**: 启用 debug_output 查看详细计算过程

### 调试命令
```bash
# 检查 TF 树
ros2 run tf2_tools view_frames

# 监听目标话题
ros2 topic echo /target

# 查看节点信息
ros2 node info /ballistic_solver
```

## 文件结构
```
pfa_ballistic/
├── package.xml
├── CMakeLists.txt
├── include/pfa_ballistic/
│   └── ballistic_solver_component.hpp
├── src/
│   ├── ballistic_solver_component.cpp
│   ├── ballistic_solver_node.cpp
│   └── test_target_publisher.cpp
└── launch/
    ├── ballistic_solver.launch.py
    └── full_system.launch.py
```

## 未来改进方向
- 加入目标运动预测算法
- 考虑空气阻力和风向影响
- 支持多目标优先级处理
- 集成机器学习优化算法