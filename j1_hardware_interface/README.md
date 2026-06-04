# J1 Hardware Interface

基于 Topic 的 ros2_control 硬件接口插件，用于 J1 人形机器人的力位混合控制。

## 功能特性

### 控制接口 (Command Interfaces)
每个关节提供 **5 个控制接口**：
- `position` - 期望位置 (q_des)
- `velocity` - 期望速度 (dq_des)  
- `effort` - 前馈力矩 (tau_ff)
- `stiffness` - 位置增益 (kp)
- `damping` - 速度增益 (kd)

### 状态接口 (State Interfaces)
每个关节提供 **3 个状态接口**：
- `position` - 实际位置
- `velocity` - 实际速度
- `effort` - 实际力矩

### 通信机制
- **发布** `j1_mujoco::msg::JointCommand` 到 `/ctrl/effort` (可配置)
- **订阅** `sensor_msgs::msg::JointState` 从 `/joint_states` (可配置)
- 线程安全的数据交换机制

## 安装与编译

```bash
cd ~/j1_ros2_ws
colcon build --packages-select j1_hardware_interface
source install/setup.bash
```

## URDF 配置示例

在你的机器人 URDF 中添加 `<ros2_control>` 标签：

```xml
<ros2_control name="j1_hardware" type="system">
  <hardware>
    <plugin>j1_hardware_interface/TopicBasedHardwareInterface</plugin>
    <!-- 可选: 自定义话题名称 -->
    <param name="command_topic">/ctrl/effort</param>
    <param name="state_topic">/joint_states</param>
  </hardware>

  <!-- 为每个关节定义命令和状态接口 -->
  <joint name="waist_yaw_joint">
    <command_interface name="position"/>
    <command_interface name="velocity"/>
    <command_interface name="effort"/>
    <command_interface name="stiffness"/>
    <command_interface name="damping"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
  </joint>

  <joint name="waist_pitch_joint">
    <command_interface name="position"/>
    <command_interface name="velocity"/>
    <command_interface name="effort"/>
    <command_interface name="stiffness"/>
    <command_interface name="damping"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
  </joint>

  <!-- 其他关节... -->
</ros2_control>
```

## Controller 配置示例

### 1. Joint Trajectory Controller (位置控制)

```yaml
joint_trajectory_controller:
  ros__parameters:
    joints:
      - waist_yaw_joint
      - waist_pitch_joint
      # ... 其他关节

    command_interfaces:
      - position
      
    state_interfaces:
      - position
      - velocity

    # PID 增益
    gains:
      waist_yaw_joint:
        p: 100.0
        d: 10.0
```

### 2. Admittance Controller (力位混合控制)

```yaml
admittance_controller:
  ros__parameters:
    joints:
      - waist_yaw_joint
      - waist_pitch_joint

    command_interfaces:
      - position
      - velocity
      - effort
      - stiffness  # kp
      - damping    # kd

    state_interfaces:
      - position
      - velocity
      - effort

    # 默认阻抗参数
    stiffness:
      waist_yaw_joint: 200.0
      waist_pitch_joint: 200.0
    
    damping:
      waist_yaw_joint: 20.0
      waist_pitch_joint: 20.0
```

## 启动流程

### 1. 启动 MuJoCo 仿真器
```bash
ros2 launch j1_mujoco j1_mujoco_sim.launch.py
```

### 2. 启动 Controller Manager
```bash
ros2 control load_controller --set-state active joint_trajectory_controller
```

### 3. 查看话题通信
```bash
# 查看控制指令
ros2 topic echo /ctrl/effort

# 查看关节状态
ros2 topic echo /joint_states

# 查看话题频率
ros2 topic hz /ctrl/effort
ros2 topic hz /joint_states
```

## 架构设计

```
┌─────────────────────────────────────────────────────────┐
│            ros2_control Controller Manager              │
│                                                         │
│  ┌───────────────┐         ┌──────────────────┐       │
│  │  Joint Traj   │         │   Admittance     │       │
│  │  Controller   │         │   Controller     │       │
│  └───────┬───────┘         └────────┬─────────┘       │
│          │                          │                  │
│          └──────────┬───────────────┘                  │
│                     ↓                                  │
│  ┌──────────────────────────────────────────────────┐ │
│  │   TopicBasedHardwareInterface (本插件)          │ │
│  │                                                  │ │
│  │  Command Interfaces → JointCommand Publisher    │ │
│  │  State Interfaces   ← JointState Subscriber     │ │
│  └──────────────────────────────────────────────────┘ │
└─────────────────────────────────────────────────────────┘
                          ↕
                 ROS 2 Topics
                          ↕
┌─────────────────────────────────────────────────────────┐
│               MuJoCo Simulator (j1_mujoco)              │
│                                                         │
│  ← /ctrl/effort (JointCommand)                         │
│  → /joint_states (JointState)                          │
└─────────────────────────────────────────────────────────┘
```

## 线程安全说明

- ✅ **订阅回调线程安全**：使用 `std::mutex` 保护 `latest_joint_state_`
- ✅ **读写分离**：`read()` 加锁读取状态，`write()` 直接发布命令
- ✅ **独立 executor**：ROS 2 通信在独立线程中运行，不阻塞 Controller Manager

## 性能优化

1. **降频发布**：MuJoCo 仿真器支持降频发布 (在 `simulate.yaml` 中配置)
2. **消息预分配**：`write()` 中使用 `reserve()` 减少内存分配
3. **多线程 executor**：避免回调阻塞

## 调试技巧

### 检查接口注册
```bash
ros2 control list_hardware_interfaces
```

### 检查控制器状态
```bash
ros2 control list_controllers
```

### 监控通信延迟
```bash
ros2 topic delay /ctrl/effort
ros2 topic delay /joint_states
```

## 常见问题

### Q: 关节名称不匹配怎么办？
**A**: 确保 URDF 中的 `<joint name="">` 与 MuJoCo 模型中的关节名称完全一致。

### Q: 如何调整控制频率？
**A**: 
- Controller Manager 的控制频率由 `update_rate` 参数控制
- MuJoCo 的发布频率在 `j1_mujoco/config/simulate.yaml` 中配置

### Q: 为什么状态更新延迟？
**A**: 检查以下几点：
1. MuJoCo 仿真器是否正在运行
2. `/joint_states` 话题是否正常发布
3. 网络 DDS 配置是否正确

## 许可证

Apache-2.0

## 维护者

Your Name (your_email@example.com)
