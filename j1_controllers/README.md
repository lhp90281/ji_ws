# J1 Controllers - 并联踝关节运动学控制器

## 📋 功能概述

这是一个专为 J1 人形机器人设计的 ROS 2 Controller 插件包，实现了**并联踝关节的运动学解算与阻抗控制**。

### 核心功能

1. **逆运动学 (IK)**: 将关节空间 `(pitch, roll)` 转换为电机空间 `(motor1, motor2)`
2. **正运动学 (FK)**: 将电机空间转换回关节空间
3. **实时控制**: 1000Hz 控制循环，确保高精度运动控制
4. **阻抗控制**: 支持 5 参数阻抗控制 `(position, velocity, effort, Kp, Kd)`

---

## 🏗️ 架构设计

### 文件结构

```
j1_controllers/
├── CMakeLists.txt                          # 编译配置
├── package.xml                             # 包依赖
├── j1_controllers.xml                      # Pluginlib 导出
├── include/j1_controllers/
│   ├── ankle_kinematics.hpp               # 纯 C++ 运动学库 (Eigen3)
│   └── j1_system_controller.hpp           # Controller 接口
└── src/
    └── j1_system_controller.cpp           # Controller 实现
```

### 核心类

#### 1. `AnkleKinematics` (纯数学库)

- **无 ROS 依赖**，可独立使用
- 基于 Eigen3 实现高效矩阵运算
- 提供 3 个核心 API:
  ```cpp
  bool inverseKinematics(double pitch, double roll, double& theta1, double& theta2);
  bool forwardKinematics(double theta1, double theta2, double pitch_ref, double roll_ref, 
                         double& pitch, double& roll);
  bool computeJacobian(double pitch, double roll, double theta1, double theta2, 
                       Eigen::Matrix2d& Jc);
  ```

#### 2. `J1SystemController` (ROS 2 Controller)

- 继承 `controller_interface::ControllerInterface`
- **实时安全通信**:
  - `realtime_tools::RealtimeBuffer` - 无锁缓存期望状态
  - `realtime_tools::RealtimePublisher` - 无锁发布真实状态

---

## 🔧 控制循环流水线 (1000Hz)

`update()` 函数严格执行以下 **7 步流水线**:

```cpp
1️⃣ [读状态] 从 State Interfaces 读取电机真实位置 (motor1, motor2)
2️⃣ [做正解] 调用 FK 计算真实关节角度 (pitch, roll)
3️⃣ [发状态] 通过 RealtimePublisher 发布到 /joint_states
4️⃣ [拿目标] 从 RealtimeBuffer 读取期望关节角度 (pitch_des, roll_des)
5️⃣ [做逆解] 调用 IK 计算期望电机位置 (motor1_des, motor2_des)
6️⃣ [定参数] 设定阻抗参数 (Kp=40.0, Kd=1.0)
7️⃣ [写指令] 将指令写入 Command Interfaces 并下发
```

---

## 🚀 使用方法

### 1. 编译

```bash
cd /root/j1_ros2_ws
colcon build --packages-select j1_controllers
source install/setup.bash
```

### 2. 配置 Controller

创建控制器配置文件 `config/j1_ankle_controller.yaml`:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 1000  # 1000Hz 控制频率

    j1_ankle_controller:
      type: j1_controllers/J1SystemController

j1_ankle_controller:
  ros__parameters:
    kp: 40.0  # 位置刚度
    kd: 1.0   # 速度阻尼
```

### 3. 配置 URDF

在 URDF 中定义踝关节电机的硬件接口:

```xml
<ros2_control name="left_ankle_hardware" type="system">
  <hardware>
    <plugin>j1_hardware_interface/TopicBasedHardwareInterface</plugin>
  </hardware>
  
  <!-- 电机 1 -->
  <joint name="left_ankle_motor1">
    <command_interface name="position"/>
    <command_interface name="velocity"/>
    <command_interface name="effort"/>
    <command_interface name="stiffness"/>
    <command_interface name="damping"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
  </joint>
  
  <!-- 电机 2 -->
  <joint name="left_ankle_motor2">
    <!-- 同上 -->
  </joint>
</ros2_control>
```

### 4. 启动系统

```bash
# 启动 Controller Manager
ros2 launch j1_bringup j1_control.launch.py

# 加载并激活控制器
ros2 control load_controller j1_ankle_controller
ros2 control set_controller_state j1_ankle_controller active
```

### 5. 发送期望关节位置

```bash
# 方式 1: 命令行发布
ros2 topic pub /desired_joint_states sensor_msgs/msg/JointState "{
  name: ['left_ankle_pitch', 'left_ankle_roll'],
  position: [0.1, -0.05]
}"

# 方式 2: Python 脚本
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class AnkleCommandPublisher(Node):
    def __init__(self):
        super().__init__('ankle_command_pub')
        self.pub = self.create_publisher(JointState, '/desired_joint_states', 10)
        self.timer = self.create_timer(0.01, self.publish_command)  # 100Hz
    
    def publish_command(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_ankle_pitch', 'left_ankle_roll']
        msg.position = [0.2, 0.0]  # 俯仰 20°, 横滚 0°
        self.pub.publish(msg)

rclpy.init()
node = AnkleCommandPublisher()
rclpy.spin(node)
```

---

## 📊 话题与接口

### 订阅的话题

| 话题名 | 类型 | 说明 |
|-------|------|------|
| `/desired_joint_states` | `sensor_msgs/msg/JointState` | 期望的关节位置 (pitch, roll) |

### 发布的话题

| 话题名 | 类型 | 说明 |
|-------|------|------|
| `/joint_states` | `sensor_msgs/msg/JointState` | 真实的关节状态 (通过FK计算) |

### Command Interfaces (每个电机 5 个)

- `<motor_name>/position` - 期望位置
- `<motor_name>/velocity` - 期望速度 (当前为0)
- `<motor_name>/effort` - 前馈力矩 (当前为0)
- `<motor_name>/stiffness` - 位置刚度 Kp
- `<motor_name>/damping` - 速度阻尼 Kd

### State Interfaces (每个电机 3 个)

- `<motor_name>/position` - 真实位置
- `<motor_name>/velocity` - 真实速度
- `<motor_name>/effort` - 真实力矩

---

## 🧪 测试与验证

### 1. 检查控制器是否加载

```bash
ros2 control list_controllers
# 应该看到: j1_ankle_controller [active]
```

### 2. 检查接口是否导出

```bash
ros2 control list_hardware_interfaces | grep ankle
# 应该看到:
# left_ankle_motor1/position [available] [claimed]
# left_ankle_motor1/velocity [available] [claimed]
# ...
```

### 3. 监控关节状态

```bash
ros2 topic echo /joint_states
# 应该看到实时更新的 pitch 和 roll
```

### 4. 性能测试

```bash
# 检查发布频率
ros2 topic hz /joint_states
# 应该接近 1000Hz (实际可能在 200-1000Hz)

# 检查延迟
ros2 topic delay /joint_states
```

---

## ⚠️ 注意事项

### 工作空间限制

- **Pitch 范围**: ±30° (-0.5236 ~ 0.5236 rad)
- **Roll 范围**: ±30° (-0.5236 ~ 0.5236 rad)
- 超出范围的指令会被限幅，并触发 IK 失败警告

### 奇异点

当关节接近机械奇异点时:
- FK 可能不收敛 → 保持上一时刻状态
- Jacobian 不可逆 → 跳过本次迭代
- 日志会输出警告 (5秒节流)

### 实时性

- Controller 必须在**实时线程**中运行
- 避免在 `update()` 中进行:
  - 动态内存分配
  - 文件 I/O
  - 网络通信
  - 耗时计算

---

## 🔬 数学原理

### 逆运动学求解

基于几何约束求解电机角度:

```
给定: pitch, roll
求解: θ₁, θ₂

约束:
1. 连杆长度不变: |C₁ - B₁| = L_rod1
2. 摇杆长度不变: |B₁ - A₁| = L_bar1
```

### 正运动学求解

使用牛顿迭代法:

```
给定: θ₁, θ₂
求解: pitch, roll

迭代:
x_{k+1} = x_k - J⁻¹(x_k) · f(x_k)

其中 f(x) = IK(x) - [θ₁, θ₂]
```

### 雅可比矩阵

速度映射:

```
[dθ₁]   [∂θ₁/∂roll  ∂θ₁/∂pitch] [droll ]
[dθ₂] = [∂θ₂/∂roll  ∂θ₂/∂pitch] [dpitch]

J = inv(J_θ) · J_x · G
```

---

## 📚 参考文献

- **论文**: "On the Comprehensive Kinematics Analysis of a Humanoid Parallel Ankle Mechanism"
- **原始代码**: `/root/j1_ros2_ws/parallelJoint_g1.py`
- **ROS 2 Control 文档**: https://control.ros.org/

---

## 🛠️ 未来扩展

### 短期 (可立即实现)

- [ ] 添加速度前馈 (通过 Jacobian 计算电机速度)
- [ ] 添加力矩前馈 (基于动力学模型)
- [ ] 支持动态调整 Kp/Kd 参数
- [ ] 添加软件限位保护

### 长期 (需要更多工作)

- [ ] 扩展到全身 29 个关节
- [ ] 实现模型预测控制 (MPC)
- [ ] 集成力觉传感器反馈
- [ ] 轨迹跟踪与碰撞避免

---

## 📞 故障排查

### 问题 1: Controller 启动失败

```
ERROR: Failed to load controller 'j1_ankle_controller'
```

**解决**:
1. 检查 URDF 中是否正确定义了电机名称
2. 确认 `j1_controllers.xml` 已正确安装
3. 运行 `ros2 pkg list | grep j1_controllers` 确认包可见

### 问题 2: IK/FK 频繁失败

```
WARN: Forward kinematics failed, using previous values
```

**解决**:
1. 检查目标关节角度是否在工作空间内 (±30°)
2. 减小期望位置的变化速度
3. 确认电机反馈数据正确

### 问题 3: 实时性能不足

```
ros2 topic hz /joint_states
average rate: 150.0 Hz (目标 1000Hz)
```

**解决**:
1. 提高 `controller_manager` 的线程优先级
2. 减小 `update_rate` (如降到 500Hz)
3. 优化硬件接口的通信频率

---

**作者**: J1 Robotics Team  
**日期**: 2026-04-13  
**版本**: v0.1.0
