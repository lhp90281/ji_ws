# J1 Humanoid Robot MuJoCo Simulation Package

这是为J1人形机器人定制的MuJoCo仿真包，基于双臂项目的仿真环境改造而来。

## 📦 包结构

```
j1_mujoco/
├── CMakeLists.txt           # CMake构建配置
├── package.xml              # ROS2包描述文件
├── config/                  # 配置文件
│   └── simulate.yaml        # 仿真器配置
├── launch/                  # 启动文件
│   └── j1_mujoco_sim.launch.py
├── src/                     # 源代码
│   ├── mujoco_simulator_main.cpp
│   ├── simulate_bridge.cpp
│   └── demo/                # MuJoCo UI相关代码
├── include/                 # 头文件
│   ├── j1_mujoco/
│   │   └── simulate_bridge.hpp
│   └── demo/
└── third_party/             # 第三方库
    ├── mujoco/              # MuJoCo 3.3.0库
    ├── lodepng/             # PNG图像库
    └── tabulate/            # 表格输出库
```

## 🚀 编译

```bash
cd /root/j1_ros2_ws
colcon build --packages-select j1_mujoco --symlink-install
source install/setup.bash
```

## ▶️ 运行仿真

```bash
# 启动J1 MuJoCo仿真
ros2 launch j1_mujoco j1_mujoco_sim.launch.py
```

## ⚙️ 配置说明

编辑 `config/simulate.yaml` 来修改仿真参数：

```yaml
mujoco_simulator:
  modelFile: "/path/to/j1_model.xml"    # MJCF模型文件路径
  jointCommandsTopic: "/ctrl/effort"     # 关节控制命令话题
  unPauseService: "/unpause_physics"     # 解除暂停服务
  initPauseFlag: true                    # 启动时是否暂停
  modelTableFlag: true                   # 是否显示模型信息表格
```

## 🔌 ROS2接口

### 订阅话题
- `/ctrl/effort` (sensor_msgs/JointState) - 关节力矩控制命令

### 发布话题
- `/joint_states` (sensor_msgs/JointState) - 关节状态反馈

### 服务
- `/unpause_physics` (std_srvs/Empty) - 解除仿真暂停

### TF广播
- `world` → `base_link` - 机器人基座坐标系

## 🎮 使用MuJoCo GUI

仿真启动后会打开MuJoCo可视化窗口：
- 鼠标左键：旋转视角
- 鼠标右键：平移视角  
- 鼠标滚轮：缩放
- 空格键：暂停/继续仿真
- `Ctrl+L`：重新加载模型

## 📝 依赖项

- ROS2 (Humble/Foxy)
- MuJoCo 3.3.0 (已包含在third_party中)
- GLFW3
- yaml-cpp
- rclcpp
- sensor_msgs
- std_srvs
- geometry_msgs
- tf2_ros

## 🔧 特性

- ✅ 完整的MuJoCo物理仿真
- ✅ ROS2接口集成
- ✅ 关节位置、速度、力矩传感器
- ✅ IMU传感器支持（四元数、角速度、加速度）
- ✅ TF2坐标系广播
- ✅ 实时GUI可视化
- ✅ 支持浮动基座（freejoint）

## 🐛 故障排除

### 编译警告
编译时出现的 `missing-field-initializers` 警告是正常的，不影响功能。

### 无法找到模型文件
检查 `config/simulate.yaml` 中的 `modelFile` 路径是否正确。

### ROS2话题无数据
1. 确保仿真已解除暂停：`ros2 service call /unpause_physics std_srvs/srv/Empty`
2. 检查MJCF文件中是否包含必要的传感器定义

## 📄 许可证

Apache-2.0

## 👥 维护者

Based on buaa_eiri_dual_arm_robot project, adapted for J1 humanoid robot.
