# 力位混合控制使用说明

## 概述

仿真器使用**力位混合控制**（Position-Torque Hybrid Control），完全模拟真实电机控制板的行为。每个控制周期下发 **5 个参数**。

## 控制公式

```
tau = tau_ff + kp * (q_des - q_real) + kd * (dq_des - dq_real)
```

其中：
- `tau`: 最终发送给关节的力矩
- `tau_ff`: 前馈力矩（feedforward torque）
- `kp`: 位置增益（**每周期动态下发**）
- `kd`: 速度增益（**每周期动态下发**）
- `q_des`: 期望位置
- `q_real`: 实际位置（从传感器读取）
- `dq_des`: 期望速度
- `dq_real`: 实际速度（从传感器读取）

## 控制指令格式

通过 ROS 2 话题 `/ctrl/effort` 发送 `j1_mujoco::msg::JointCommand` 消息：

```python
from j1_mujoco.msg import JointCommand

cmd = JointCommand()
cmd.name = ['joint_name_1', 'joint_name_2', ...]

# 期望位置 (q_des)
cmd.q_des = [0.0, 0.5, ...]

# 期望速度 (dq_des)
cmd.dq_des = [0.0, 0.1, ...]

# 前馈力矩 (tau_ff)
cmd.tau_ff = [0.0, 1.0, ...]

# 位置增益 (kp) - 每周期动态设置
cmd.kp = [100.0, 50.0, ...]

# 速度增益 (kd) - 每周期动态设置
cmd.kd = [10.0, 5.0, ...]

publisher.publish(cmd)
```

## 消息定义

自定义消息 `j1_mujoco/msg/JointCommand.msg`：

```
string[] name       # 关节名称列表
float64[] q_des     # 期望位置 (rad)
float64[] dq_des    # 期望速度 (rad/s)
float64[] tau_ff    # 前馈力矩 (Nm)
float64[] kp        # 位置增益 (Nm/rad)
float64[] kd        # 速度增益 (Nm*s/rad)
```

## 使用场景

### 1. 纯位置控制
```python
cmd.q_des = [target_pos]
cmd.dq_des = [0.0]
cmd.tau_ff = [0.0]
cmd.kp = [100.0]
cmd.kd = [10.0]
```
等效于：`tau = kp * (target_pos - current_pos) - kd * current_vel`

### 2. 位置+速度控制
```python
cmd.q_des = [target_pos]
cmd.dq_des = [target_vel]
cmd.tau_ff = [0.0]
cmd.kp = [100.0]
cmd.kd = [10.0]
```
等效于：`tau = kp * pos_error + kd * vel_error`

### 3. 力位混合控制（完整形式）
```python
cmd.q_des = [target_pos]
cmd.dq_des = [target_vel]
cmd.tau_ff = [feedforward_torque]  # 例如重力补偿
cmd.kp = [100.0]
cmd.kd = [10.0]
```
完整公式：`tau = tau_ff + kp * pos_error + kd * vel_error`

### 4. 纯力矩控制
```python
cmd.q_des = [0.0]  # 或当前位置
cmd.dq_des = [0.0]
cmd.tau_ff = [desired_torque]
cmd.kp = [0.0]  # 关闭PD控制
cmd.kd = [0.0]
```
设置 `kp=0, kd=0`，则退化为纯力矩控制

### 5. 自适应增益控制
```python
# 每个周期根据状态动态调整 kp/kd
if velocity_high:
    cmd.kp = [50.0]   # 降低增益防止震荡
    cmd.kd = [20.0]   # 增加阻尼
else:
    cmd.kp = [200.0]  # 提高增益加快响应
    cmd.kd = [10.0]
```

## 仿真频率配置

在 `config/simulate.yaml` 中可以分别配置物理仿真频率和ROS话题发布频率：

```yaml
mujoco_simulator:
  # 物理仿真时间步长 (控制仿真精度)
  timestep: 0.001  # 1000Hz - 推荐保持高精度
  
  # ROS话题发布频率 (模拟真实机器人通信频率)
  publish_rate: 500  # 500Hz - 匹配真实电机通信频率
```

**配置说明**：
- `timestep`: 物理仿真步长，推荐保持 `0.001` (1000Hz) 以确保仿真精度
- `publish_rate`: ROS话题 (`/joint_states`, `/tf`) 的发布频率
  - `500` = 500Hz (适合高性能电机)
  - `200` = 200Hz (适合一般电机)
  - `100` = 100Hz (适合低速控制)
  - `0` 或不设置 = 与仿真频率相同

**验证发布频率**：
```bash
ros2 topic hz /joint_states
ros2 topic hz /tf
```

## 调试技巧

1. **查看启动信息**：启动时会输出仿真和发布频率配置
   ```
   仿真时间步长设置为: 0.0010 秒 (1000 Hz)
   ROS话题发布频率: 500 Hz (每 2 个物理步发布一次)
   力位混合控制已启用 - 使用动态 kp/kd 参数
   ```

2. **增益调整建议**：
   - 增大 `kp`：提高位置跟踪精度，但可能导致震荡
   - 增大 `kd`：增加阻尼，减少震荡，但可能降低响应速度

3. **推荐初始值**（根据关节类型调整）：
   - 大关节（髋、膝）：`kp=200, kd=20`
   - 小关节（踝、腕）：`kp=50, kd=5`
   - 动态场景（强化学习）：实时调整以适应不同任务阶段

## ROS 通信架构设计

为了保证实时性和稳定性，采用了以下架构：

```
PhysicsLoop (外部线程循环)
  │
  ├─> rclcpp::spin_some()  ← 统一处理 ROS 通信 (订阅、服务等)
  │     └─> JointCommandSubCallBack() 更新 jointCommands_ (带互斥锁)
  │
  └─> mj_step() 
        └─> PDControllerCallBack() (1000Hz)
              └─> GetJointCommands() (带互斥锁读取)
                    └─> 计算控制力矩
```

**关键设计决策**：
- ✅ **不在 `PDControllerCallBack` 中调用 `spin_some()`**
  - 避免在 1000Hz 高频循环中引入 ROS 通信开销
  - 防止 DDS 队列处理导致的时间抖动（Jitter）
  - 保证物理步长的准确性
  
- ✅ **使用互斥锁保护共享数据**
  - `GetJointCommands()` 和 `JointCommandSubCallBack()` 都使用互斥锁
  - 保证线程安全，避免数据竞争

- ✅ **统一在 `PhysicsLoop` 中处理 ROS 通信**
  - 在物理步之后、锁释放之前调用 `spin_some()`
  - 保证 ROS 消息及时处理，同时不影响物理仿真

## 与真实机器人的对应关系

```
┌─────────────────────┐          ┌─────────────────────┐
│  ROS 2 控制器       │          │  真实电机控制板      │
│  [q_des, dq_des,    │  ═════>  │  [q_des, dq_des,    │
│   tau_ff, kp, kd]   │          │   tau_ff, kp, kd]   │
└─────────────────────┘          └─────────────────────┘
         │                                 │
         v                                 v
┌─────────────────────┐          ┌─────────────────────┐
│  MuJoCo 仿真循环    │          │  真实电机           │
│  计算最终力矩       │          │  执行力矩           │
└─────────────────────┘          └─────────────────────┘
```

这样仿真环境就能准确反映真实机器人的行为！
