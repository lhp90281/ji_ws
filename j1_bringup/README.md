# j1_bringup

J1 人形机器人启动包，集成 ros2_control 和 MuJoCo 仿真器。

## 📦 包含内容

### Launch 文件

1. **j1_control.launch.py** - 启动 Controller Manager 和硬件接口
2. **j1_system.launch.py** - 完整系统启动（MuJoCo + Controller Manager）

### 测试工具

1. **test_hardware_interface.py** - 硬件接口测试脚本

## 🚀 快速启动

### 方式 1: 分步启动（推荐用于调试）

```bash
# Terminal 1: 启动 MuJoCo 仿真器
ros2 launch j1_mujoco j1_mujoco_sim.launch.py

# Terminal 2: 启动 Controller Manager
ros2 launch j1_bringup j1_control.launch.py
```

### 方式 2: 一键启动整个系统

```bash
ros2 launch j1_bringup j1_system.launch.py
```

### 参数说明

- `update_rate`: Controller Manager 更新频率（默认: 200 Hz）

```bash
# 自定义控制频率
ros2 launch j1_bringup j1_control.launch.py update_rate:=100
```

## 🧪 测试

### 运行硬件接口测试

```bash
# 方式 1: 使用安装的命令
ros2 run j1_bringup test_hardware_interface

# 方式 2: 直接运行脚本
python3 src/j1_bringup/scripts/test_hardware_interface.py
```

### 验证系统状态

```bash
# 查看硬件组件
ros2 control list_hardware_components

# 查看所有接口
ros2 control list_hardware_interfaces

# 查看控制器
ros2 control list_controllers

# 监控话题
ros2 topic hz /joint_states
ros2 topic hz /ctrl/effort
```

## 📊 系统架构

```
┌────────────────────────────────────────────────┐
│         j1_system.launch.py                    │
│                                                │
│  ┌──────────────────┐  ┌──────────────────┐  │
│  │  MuJoCo Sim      │  │ Controller Mgr   │  │
│  │  (j1_mujoco)     │  │ (j1_bringup)     │  │
│  └────────┬─────────┘  └─────────┬────────┘  │
└───────────│────────────────────────│───────────┘
            │                        │
            ↓                        ↓
    /joint_states            /ctrl/effort
            ↑                        ↓
            │                        │
    ┌───────┴────────────────────────┴────────┐
    │   TopicBasedHardwareInterface           │
    │   (j1_hardware_interface)               │
    │                                         │
    │   29 joints × 8 interfaces = 232 IF    │
    └─────────────────────────────────────────┘
```

## 📁 文件结构

```
j1_bringup/
├── launch/
│   ├── j1_control.launch.py      # Controller Manager 启动
│   └── j1_system.launch.py       # 完整系统启动
├── scripts/
│   └── test_hardware_interface.py  # 测试脚本
├── j1_bringup/
│   ├── __init__.py
│   └── test_hardware_interface.py  # 测试模块
├── config/                         # 配置文件（预留）
├── package.xml
├── setup.py
└── README.md
```

## 🔧 依赖项

- rclpy
- j1_mujoco (自定义消息 JointCommand)
- j1_hardware_interface (硬件接口插件)
- controller_manager
- sensor_msgs

## 📚 相关包

- **j1_mujoco**: MuJoCo 仿真器
- **j1_hardware_interface**: Topic-based 硬件接口
- **buaa_ieir_j1_description**: 机器人 URDF 描述

## ⚙️ 配置

### 控制频率建议

- **MuJoCo 物理频率**: 1000 Hz（在 `j1_mujoco/config/simulate.yaml` 配置）
- **MuJoCo 发布频率**: 200 Hz（在 `j1_mujoco/config/simulate.yaml` 配置）
- **Controller Manager 频率**: 200 Hz（在 launch 文件中配置）

建议: `Controller 频率 ≤ MuJoCo 发布频率 ≤ MuJoCo 物理频率`

## 🐛 故障排查

### 问题: Controller Manager 找不到 URDF

确保 `buaa_ieir_j1_description` 包已安装：
```bash
ros2 pkg list | grep buaa_ieir_j1_description
```

### 问题: 硬件接口初始化失败

检查插件是否正确导出：
```bash
ros2 pkg list | grep j1_hardware_interface
ros2 plugin list hardware_interface
```

### 问题: 话题不通信

确保 MuJoCo 先启动并正常发布：
```bash
ros2 topic list
ros2 topic echo /joint_states --once
```

## 📖 更多信息

查看完整的快速启动指南：
```
/root/j1_ros2_ws/QUICK_START_GUIDE.md
```

---

**版本**: 0.1.0  
**许可证**: Apache-2.0
