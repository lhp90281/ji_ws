# j1_policy

50Hz Python ROS2 推理节点，加载 TWIST2 / legged_gym 训练出的 J1 humanoid 策略 (ONNX)，做 low-level 关节位置目标生成，交给 `J1WholeBodyController` 做 PD。

## 运行时依赖

```bash
pip install onnxruntime numpy   # CPU
# pip install onnxruntime-gpu   # 如需 GPU
```

不依赖 PyTorch，严格对齐 TWIST2 `server_low_level_g1_sim.py` 的 `load_onnx_policy` 范式。

## 拓扑

```
          /joint_states ─┐
          /imu ──────────┤
          /motion_cmd ───┤  (Float32MultiArray[35],
                         │   [vx_ref, vy_ref, z_ref, roll_ref, pitch_ref, yaw_ang_vel_ref, q_ref(29)] )
                         ▼
                  j1_policy_node  ── 50Hz ──►  /desired_joint_states (sensor_msgs/JointState[29])
                         │                         │
                         ▼                         ▼
                 onnxruntime infer           J1WholeBodyController (200Hz PD)
```

## 模型导出

在训练机上：

```bash
cd /home/ubuntu/TWIST2
bash to_onnx.sh $PATH_TO/model_2400.pt
# 产物在原目录 model_2400.onnx
scp model_2400.onnx <deploy-host>:/root/j1_ros2_ws/model_2400.onnx
```

## 启动

独立启动（需要 MuJoCo + 控制器已经在跑）：

```bash
ros2 launch j1_policy j1_policy.launch.py \
    ckpt_path:=/root/j1_ros2_ws/model_2400.onnx \
    run_stub:=true
```

或通过 j1_bringup 一键起：

```bash
ros2 launch j1_bringup j1_system.launch.py enable_policy:=true run_stub:=true
```

关闭 stub、你自己发 `/motion_cmd`：

```bash
ros2 launch j1_bringup j1_system.launch.py enable_policy:=true
# 另一终端
ros2 topic pub /motion_cmd std_msgs/Float32MultiArray \
  "{data: [0,0,1.0, 0,0,0, -0.2,0,0,0.4,-0.2,0, -0.2,0,0,0.4,-0.2,0, 0,0,0, 0,0.4,0,1.2,0,0,0, 0,-0.4,0,1.2,0,0,0]}"
```

## 配置

- `config/joint_order.yaml`：训练时 DOF 顺序（`L_leg(6)+R_leg(6)+Waist(3)+L_arm(7)+R_arm(7)`）和 `default_dof_pos`（`default_joint_angles`）。
- `config/policy.yaml`：ckpt 路径、scales、ankle idx、warmup 等。

## 观测结构

和 `J1MimicStuCfg` 一致：

```
n_mimic_obs_single = 6 + 29 = 35    (tar_motion_steps = [1])
n_proprio          = 3 + 2 + 3 * 29 = 92
  = [ang_vel*0.25 (3), roll/pitch (2),
     dof_pos - default_dof_pos (29),
     dof_vel*0.05 with ankle zeroed (29),
     last_action (29)]
n_obs_single       = 127
num_observations   = 127 * (history_len + 1) = 127 * 11 = 1397
```

动作后处理：`target_dof_pos = clip(action, -5, 5) * 0.5 + default_dof_pos`。
