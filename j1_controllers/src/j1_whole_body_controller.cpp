#include "j1_controllers/j1_whole_body_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace j1_controllers
{

J1WholeBodyController::J1WholeBodyController()
: controller_interface::ControllerInterface(),
  default_kp_(40.0),
  default_kd_(1.0),
  use_parallel_kinematics_(false)
{
}

controller_interface::CallbackReturn J1WholeBodyController::on_init()
{
  try {
    // ========== 初始化29个关节名称 (标准顺序) ==========
    all_joint_names_ = {
      // 腰部 (3 DOF)
      "waist_yaw_joint",
      "waist_pitch_joint",
      "waist_roll_joint",

      // 左臂 (7 DOF)
      "left_shoulder_pitch_joint",
      "left_shoulder_roll_joint",
      "left_shoulder_yaw_joint",
      "left_elbow_joint",
      "left_wrist_roll_joint",
      "left_wrist_pitch_joint",
      "left_wrist_yaw_joint",

      // 右臂 (7 DOF)
      "right_shoulder_pitch_joint",
      "right_shoulder_roll_joint",
      "right_shoulder_yaw_joint",
      "right_elbow_joint",
      "right_wrist_roll_joint",
      "right_wrist_pitch_joint",
      "right_wrist_yaw_joint",

      // 左腿 (6 DOF)
      "left_hip_pitch_joint",
      "left_hip_roll_joint",
      "left_hip_yaw_joint",
      "left_knee_joint",
      "left_ankle_pitch_joint",
      "left_ankle_roll_joint",

      // 右腿 (6 DOF)
      "right_hip_pitch_joint",
      "right_hip_roll_joint",
      "right_hip_yaw_joint",
      "right_knee_joint",
      "right_ankle_pitch_joint",
      "right_ankle_roll_joint"
    };

    // ========== 配置并联机构关节 ==========
    
    // 腰部 (pitch, roll → motor1, motor2)
    waist_.pitch_name = "waist_pitch_joint";
    waist_.roll_name = "waist_roll_joint";
    waist_.motor1_name = "waist_motor1";
    waist_.motor2_name = "waist_motor2";
    waist_.pitch_idx = 1;  // 在all_joint_names_中的索引
    waist_.roll_idx = 2;
    waist_.current_pitch = 0.0;
    waist_.current_roll = 0.0;

    // 左踝 (pitch, roll → motor1, motor2)
    left_ankle_.pitch_name = "left_ankle_pitch_joint";
    left_ankle_.roll_name = "left_ankle_roll_joint";
    left_ankle_.motor1_name = "left_ankle_motor1";
    left_ankle_.motor2_name = "left_ankle_motor2";
    left_ankle_.pitch_idx = 21;
    left_ankle_.roll_idx = 22;
    left_ankle_.current_pitch = 0.0;
    left_ankle_.current_roll = 0.0;

    // 右踝 (pitch, roll → motor1, motor2)
    right_ankle_.pitch_name = "right_ankle_pitch_joint";
    right_ankle_.roll_name = "right_ankle_roll_joint";
    right_ankle_.motor1_name = "right_ankle_motor1";
    right_ankle_.motor2_name = "right_ankle_motor2";
    right_ankle_.pitch_idx = 27;
    right_ankle_.roll_idx = 28;
    right_ankle_.current_pitch = 0.0;
    right_ankle_.current_roll = 0.0;

    // ========== 配置直接转发关节 (25个) ==========
    direct_joints_.clear();
    
    for (size_t i = 0; i < all_joint_names_.size(); ++i) {
      const auto& joint_name = all_joint_names_[i];
      
      // 跳过并联机构的pitch和roll关节 (它们由电机控制)
      if (joint_name == "waist_pitch_joint" || joint_name == "waist_roll_joint" ||
          joint_name == "left_ankle_pitch_joint" || joint_name == "left_ankle_roll_joint" ||
          joint_name == "right_ankle_pitch_joint" || joint_name == "right_ankle_roll_joint") {
        continue;
      }
      
      // 其他关节直接转发
      DirectJoint dj;
      dj.joint_name = joint_name;
      dj.motor_name = joint_name;  // 电机名 = 关节名
      dj.joint_idx = i;
      direct_joints_.push_back(dj);
    }

    // ========== 创建运动学求解器 ==========
    waist_kinematics_ = std::make_unique<ParallelKinematics>("waist");
    left_ankle_kinematics_ = std::make_unique<ParallelKinematics>("ankle");
    right_ankle_kinematics_ = std::make_unique<ParallelKinematics>("ankle");

    RCLCPP_INFO(
      get_node()->get_logger(),
      "J1 Whole Body Controller initialized: %zu total joints, %zu parallel joints, %zu direct joints",
      all_joint_names_.size(), 6, direct_joints_.size());

  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      get_node()->get_logger(), 
      "Exception during init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn J1WholeBodyController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto node = get_node();
  
  // 获取参数
  node->get_parameter_or("kp", default_kp_, 40.0);
  node->get_parameter_or("kd", default_kd_, 1.0);
  node->get_parameter_or("use_parallel_kinematics", use_parallel_kinematics_, false);

  // ====== 填充 per-joint kp/kd ======
  // 槽位顺序: [0]waist_pitch [1]waist_roll [2]l_ankle_pitch [3]l_ankle_roll
  //           [4]r_ankle_pitch [5]r_ankle_roll [6..30]direct_joints
  const std::vector<std::string> parallel_slot_names = {
    waist_.pitch_name, waist_.roll_name,
    left_ankle_.pitch_name, left_ankle_.roll_name,
    right_ankle_.pitch_name, right_ankle_.roll_name
  };

  const size_t total_slots = parallel_slot_names.size() + direct_joints_.size();  // 6 + 25 = 31
  kp_per_joint_.resize(total_slots);
  kd_per_joint_.resize(total_slots);

  for (size_t i = 0; i < parallel_slot_names.size(); ++i) {
    const std::string& jname = parallel_slot_names[i];
    node->get_parameter_or("joint_kp." + jname, kp_per_joint_[i], default_kp_);
    node->get_parameter_or("joint_kd." + jname, kd_per_joint_[i], default_kd_);
  }
  for (size_t i = 0; i < direct_joints_.size(); ++i) {
    const std::string& jname = direct_joints_[i].joint_name;
    node->get_parameter_or("joint_kp." + jname, kp_per_joint_[6 + i], default_kp_);
    node->get_parameter_or("joint_kd." + jname, kd_per_joint_[6 + i], default_kd_);
  }

  RCLCPP_INFO(
    node->get_logger(),
    "Configured with default Kp=%.1f, Kd=%.1f, use_parallel_kinematics=%s",
    default_kp_, default_kd_, use_parallel_kinematics_ ? "true" : "false");

  // 创建订阅者
  desired_joint_state_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
    "/desired_joint_states",
    10,
    std::bind(&J1WholeBodyController::desiredJointStateCallback, this, std::placeholders::_1));

  // 创建发布者 (用独立 topic 避免与 j1_mujoco/joint_state_broadcaster 冲突)
  auto joint_state_publisher = node->create_publisher<sensor_msgs::msg::JointState>(
    "/wbc/joint_states", 10);
  real_joint_state_pub_ = std::make_shared<
    realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
      joint_state_publisher);

  // 初始化发布消息
  real_joint_state_pub_->msg_.name = all_joint_names_;
  real_joint_state_pub_->msg_.position.resize(all_joint_names_.size(), 0.0);
  real_joint_state_pub_->msg_.velocity.resize(all_joint_names_.size(), 0.0);
  real_joint_state_pub_->msg_.effort.resize(all_joint_names_.size(), 0.0);

  // 初始化缓存为空 - update()中读不到有效position时自动fallback到当前位置(hold)
  desired_joint_state_buffer_.writeFromNonRT(sensor_msgs::msg::JointState{});

  RCLCPP_INFO(node->get_logger(), "J1 Whole Body Controller configured");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn J1WholeBodyController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 清空状态
  waist_.current_pitch = 0.0;
  waist_.current_roll = 0.0;
  left_ankle_.current_pitch = 0.0;
  left_ankle_.current_roll = 0.0;
  right_ankle_.current_pitch = 0.0;
  right_ankle_.current_roll = 0.0;

  RCLCPP_INFO(get_node()->get_logger(), "J1 Whole Body Controller activated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn J1WholeBodyController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_node()->get_logger(), "J1 Whole Body Controller deactivated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration 
J1WholeBodyController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  auto add_joint_cmd = [&](const std::string& name) {
    config.names.push_back(name + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(name + "/" + hardware_interface::HW_IF_VELOCITY);
    config.names.push_back(name + "/" + hardware_interface::HW_IF_EFFORT);
    config.names.push_back(name + "/stiffness");
    config.names.push_back(name + "/damping");
  };

  if (use_parallel_kinematics_) {
    // 真机模式: 并联机构用电机接口
    for (const auto& name : {
      waist_.motor1_name, waist_.motor2_name,
      left_ankle_.motor1_name, left_ankle_.motor2_name,
      right_ankle_.motor1_name, right_ankle_.motor2_name}) {
      add_joint_cmd(name);
    }
  } else {
    // 仿真模式: 并联机构用直接关节接口 (pitch/roll)
    for (const auto& name : {
      waist_.pitch_name, waist_.roll_name,
      left_ankle_.pitch_name, left_ankle_.roll_name,
      right_ankle_.pitch_name, right_ankle_.roll_name}) {
      add_joint_cmd(name);
    }
  }

  // 直接转发关节 (两种模式相同)
  for (const auto & dj : direct_joints_) {
    add_joint_cmd(dj.motor_name);
  }

  return config;
}

controller_interface::InterfaceConfiguration 
J1WholeBodyController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  auto add_joint_state = [&](const std::string& name) {
    config.names.push_back(name + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(name + "/" + hardware_interface::HW_IF_VELOCITY);
    config.names.push_back(name + "/" + hardware_interface::HW_IF_EFFORT);
  };

  if (use_parallel_kinematics_) {
    // 真机模式: 并联机构用电机接口
    for (const auto& name : {
      waist_.motor1_name, waist_.motor2_name,
      left_ankle_.motor1_name, left_ankle_.motor2_name,
      right_ankle_.motor1_name, right_ankle_.motor2_name}) {
      add_joint_state(name);
    }
  } else {
    // 仿真模式: 并联机构用直接关节接口
    for (const auto& name : {
      waist_.pitch_name, waist_.roll_name,
      left_ankle_.pitch_name, left_ankle_.roll_name,
      right_ankle_.pitch_name, right_ankle_.roll_name}) {
      add_joint_state(name);
    }
  }

  // 直接转发关节状态 (两种模式相同)
  for (const auto & dj : direct_joints_) {
    add_joint_state(dj.motor_name);
  }

  return config;
}

controller_interface::return_type J1WholeBodyController::update(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  // ========== 步骤1: 处理并联机构 (腰部 + 左踝 + 右踝) ==========
  
  // 读取期望关节位置 (一次性读取，全程复用)
  const auto desired = desired_joint_state_buffer_.readFromRT();

  // 辅助函数：处理单个并联机构，只写入 pub_msg，不发布
  // state_interfaces 排列: [motor1_pos, motor1_vel, motor1_eff, motor2_pos, motor2_vel, motor2_eff, ...]
  // command_interfaces 排列: [motor1_pos, motor1_vel, motor1_eff, motor1_kp, motor1_kd, motor2_pos, ...]
  auto process_parallel_joint = [&](
    ParallelJoint& joint,
    ParallelKinematics* kinematics,
    size_t motor1_state_idx,   // state_interfaces 中 motor1/position 的起始下标
    size_t motor1_cmd_idx,     // command_interfaces 中 motor1/position 的起始下标
    size_t kp_kd_slot,         // kp_per_joint_ 中 pitch 槽位 (roll = slot+1)
    sensor_msgs::msg::JointState& pub_msg)
  {
    // [读状态] 读取两个电机的真实位置
    const double motor1_pos = state_interfaces_[motor1_state_idx].get_value();
    const double motor2_pos = state_interfaces_[motor1_state_idx + 3].get_value();

    // [做正解] 计算真实关节角度
    double real_pitch = joint.current_pitch;
    double real_roll  = joint.current_roll;
    const bool fk_ok = kinematics->forwardKinematics(
      motor1_pos, motor2_pos,
      joint.current_pitch, joint.current_roll,
      real_pitch, real_roll);

    if (fk_ok) {
      joint.current_pitch = real_pitch;
      joint.current_roll = real_roll;
    }
    // [写pub缓存] 写入发布消息 (最终统一发布)
    pub_msg.position[joint.pitch_idx] = joint.current_pitch;
    pub_msg.position[joint.roll_idx]  = joint.current_roll;

    // [拿目标] 从 RealtimeBuffer 读取期望关节位置
    double desired_pitch = joint.current_pitch;
    double desired_roll  = joint.current_roll;
    if (desired && desired->position.size() > joint.roll_idx) {
      if (!std::isnan(desired->position[joint.pitch_idx]))
        desired_pitch = desired->position[joint.pitch_idx];
      if (!std::isnan(desired->position[joint.roll_idx]))
        desired_roll  = desired->position[joint.roll_idx];
    }

    // [做逆解] 计算期望电机位置
    double desired_motor1, desired_motor2;
    const bool ik_ok = kinematics->inverseKinematics(
      desired_pitch, desired_roll,
      desired_motor1, desired_motor2);
    if (!ik_ok) {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 5000,
        "IK failed for joint [%s/%s], holding current position",
        joint.pitch_name.c_str(), joint.roll_name.c_str());
      desired_motor1 = motor1_pos;
      desired_motor2 = motor2_pos;
    }

    // [写指令] 写入命令接口 (motor1 使用 pitch 槽位的 kp/kd)
    command_interfaces_[motor1_cmd_idx    ].set_value(desired_motor1);
    command_interfaces_[motor1_cmd_idx + 1].set_value(0.0);
    command_interfaces_[motor1_cmd_idx + 2].set_value(0.0);
    command_interfaces_[motor1_cmd_idx + 3].set_value(kp_per_joint_[kp_kd_slot]);
    command_interfaces_[motor1_cmd_idx + 4].set_value(kd_per_joint_[kp_kd_slot]);
    // (motor2 使用 roll 槽位的 kp/kd)
    command_interfaces_[motor1_cmd_idx + 5].set_value(desired_motor2);
    command_interfaces_[motor1_cmd_idx + 6].set_value(0.0);
    command_interfaces_[motor1_cmd_idx + 7].set_value(0.0);
    command_interfaces_[motor1_cmd_idx + 8].set_value(kp_per_joint_[kp_kd_slot + 1]);
    command_interfaces_[motor1_cmd_idx + 9].set_value(kd_per_joint_[kp_kd_slot + 1]);
  };

  // 准备发布消息缓存 (统一写完再发布一次)
  sensor_msgs::msg::JointState pub_msg;
  pub_msg.header.stamp = time;
  pub_msg.name = all_joint_names_;
  pub_msg.position.resize(all_joint_names_.size(), 0.0);
  pub_msg.velocity.resize(all_joint_names_.size(), 0.0);
  pub_msg.effort.resize(all_joint_names_.size(), 0.0);

  // ========== 步骤1: 处理并联机构 ==========
  // 两种模式下接口顺序相同 (6个接口组), 只是映射的名称不同
  // state: [parallel[0](0~2), parallel[1](3~5), ..., parallel[5](15~17)]
  // cmd:   [parallel[0](0~4), parallel[1](5~9), ..., parallel[5](25~29)]

  if (use_parallel_kinematics_) {
    // 真机模式: 读电机角度 → FK → 发布关节角度，拿期望关节角度 → IK → 写电机指令
    process_parallel_joint(waist_,       waist_kinematics_.get(),       0,  0,  0, pub_msg);
    process_parallel_joint(left_ankle_,  left_ankle_kinematics_.get(),  6,  10, 2, pub_msg);
    process_parallel_joint(right_ankle_, right_ankle_kinematics_.get(), 12, 20, 4, pub_msg);
  } else {
    // 仿真模式: 并联机构关节也直接透传 (跳过IK/FK)
    const std::array<std::pair<size_t,size_t>, 3> sim_parallel_idx = {{
      {waist_.pitch_idx,       waist_.roll_idx},
      {left_ankle_.pitch_idx,  left_ankle_.roll_idx},
      {right_ankle_.pitch_idx, right_ankle_.roll_idx}
    }};
    for (size_t g = 0; g < 3; ++g) {
      const size_t state_base = g * 6;  // 每组 2个关节 × 3
      const size_t cmd_base   = g * 10; // 每组 2个关节 × 5
      const size_t pitch_ji   = sim_parallel_idx[g].first;
      const size_t roll_ji    = sim_parallel_idx[g].second;

      // [pitch 关节]
      const double real_pitch = state_interfaces_[state_base    ].get_value();
      pub_msg.position[pitch_ji] = real_pitch;
      double des_pitch = real_pitch;
      if (desired && desired->position.size() > pitch_ji &&
          !std::isnan(desired->position[pitch_ji])) {
        des_pitch = desired->position[pitch_ji];
      }
      command_interfaces_[cmd_base    ].set_value(des_pitch);
      command_interfaces_[cmd_base + 1].set_value(0.0);
      command_interfaces_[cmd_base + 2].set_value(0.0);
      command_interfaces_[cmd_base + 3].set_value(kp_per_joint_[g * 2]);
      command_interfaces_[cmd_base + 4].set_value(kd_per_joint_[g * 2]);

      // [roll 关节]
      const double real_roll = state_interfaces_[state_base + 3].get_value();
      pub_msg.position[roll_ji] = real_roll;
      double des_roll = real_roll;
      if (desired && desired->position.size() > roll_ji &&
          !std::isnan(desired->position[roll_ji])) {
        des_roll = desired->position[roll_ji];
      }
      command_interfaces_[cmd_base + 5].set_value(des_roll);
      command_interfaces_[cmd_base + 6].set_value(0.0);
      command_interfaces_[cmd_base + 7].set_value(0.0);
      command_interfaces_[cmd_base + 8].set_value(kp_per_joint_[g * 2 + 1]);
      command_interfaces_[cmd_base + 9].set_value(kd_per_joint_[g * 2 + 1]);
    }
  }

  // ========== 步骤2: 处理直接转发关节 (25个) ==========
  // state_interfaces:   offset=18 (6个并联关节组×3), 每关节3个
  // command_interfaces: offset=30 (6个并联关节组×5), 每关节5个
  constexpr size_t direct_state_offset = 18;
  constexpr size_t direct_cmd_offset   = 30;

  for (size_t i = 0; i < direct_joints_.size(); ++i) {
    const auto& dj = direct_joints_[i];
    const size_t state_idx = direct_state_offset + i * 3;
    const size_t cmd_idx   = direct_cmd_offset   + i * 5;

    // [读状态]
    const double real_pos = state_interfaces_[state_idx].get_value();
    pub_msg.position[dj.joint_idx] = real_pos;

    // [拿目标]
    double desired_pos = real_pos;
    if (desired && desired->position.size() > dj.joint_idx &&
        !std::isnan(desired->position[dj.joint_idx])) {
      desired_pos = desired->position[dj.joint_idx];
    }

    // [写指令]
    command_interfaces_[cmd_idx    ].set_value(desired_pos);
    command_interfaces_[cmd_idx + 1].set_value(0.0);
    command_interfaces_[cmd_idx + 2].set_value(0.0);
    command_interfaces_[cmd_idx + 3].set_value(kp_per_joint_[6 + i]);
    command_interfaces_[cmd_idx + 4].set_value(kd_per_joint_[6 + i]);
  }

  // ========== 步骤3: 统一发布一次 joint_states ==========
  if (real_joint_state_pub_ && real_joint_state_pub_->trylock()) {
    real_joint_state_pub_->msg_ = pub_msg;
    real_joint_state_pub_->unlockAndPublish();
  }

  return controller_interface::return_type::OK;
}

void J1WholeBodyController::desiredJointStateCallback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // 重新映射: 按 name 查找内部槽位，允许任意顺序和部分关节输入
  // 读取当前缓存作为基础 (未指定的关节保持上一次目标值)
  auto base = *desired_joint_state_buffer_.readFromNonRT();
  if (base.position.size() != all_joint_names_.size()) {
    base.name     = all_joint_names_;
    base.position.assign(all_joint_names_.size(), std::numeric_limits<double>::quiet_NaN());
  }

  for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
    auto it = std::find(all_joint_names_.begin(), all_joint_names_.end(), msg->name[i]);
    if (it != all_joint_names_.end()) {
      base.position[std::distance(all_joint_names_.begin(), it)] = msg->position[i];
    }
  }
  desired_joint_state_buffer_.writeFromNonRT(base);
}

}  // namespace j1_controllers

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  j1_controllers::J1WholeBodyController,
  controller_interface::ControllerInterface)
