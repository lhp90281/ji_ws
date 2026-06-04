#include "j1_controllers/j1_system_controller.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace j1_controllers
{

J1SystemController::J1SystemController()
: controller_interface::ControllerInterface(),
  default_kp_(40.0),
  default_kd_(1.0),
  current_pitch_(0.0),
  current_roll_(0.0)
{
}

controller_interface::CallbackReturn J1SystemController::on_init()
{
  try {
    // 创建运动学求解器
    kinematics_ = std::make_unique<ParallelKinematics>("ankle");

    // 硬编码电机和关节名称 (左脚踝)
    motor_names_ = {"left_ankle_motor1", "left_ankle_motor2"};
    joint_names_ = {"left_ankle_pitch", "left_ankle_roll"};

  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      get_node()->get_logger(), 
      "Exception during init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn J1SystemController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 获取参数 (使用默认值)
  auto node = get_node();
  
  node->get_parameter_or("kp", default_kp_, 40.0);
  node->get_parameter_or("kd", default_kd_, 1.0);

  RCLCPP_INFO(
    node->get_logger(),
    "Configured with Kp=%.1f, Kd=%.1f", default_kp_, default_kd_);

  // 创建订阅者: 接收期望关节状态 (来自高层策略)
  desired_joint_state_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
    "/desired_joint_states",  // 话题名
    10,
    std::bind(&J1SystemController::desiredJointStateCallback, this, std::placeholders::_1));

  // 创建发布者: 发布真实关节状态 (实时安全)
  auto joint_state_publisher = node->create_publisher<sensor_msgs::msg::JointState>(
    "/joint_states", 10);
  real_joint_state_pub_ = std::make_shared<
    realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
      joint_state_publisher);

  // 初始化发布消息结构
  real_joint_state_pub_->msg_.name = joint_names_;
  real_joint_state_pub_->msg_.position.resize(2, 0.0);
  real_joint_state_pub_->msg_.velocity.resize(2, 0.0);
  real_joint_state_pub_->msg_.effort.resize(2, 0.0);

  // 初始化 RealtimeBuffer (默认值: 零位)
  sensor_msgs::msg::JointState default_desired;
  default_desired.name = joint_names_;
  default_desired.position = {0.0, 0.0};  // pitch=0, roll=0
  desired_joint_state_buffer_.writeFromNonRT(default_desired);

  RCLCPP_INFO(node->get_logger(), "J1SystemController configured successfully");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn J1SystemController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 清空状态
  current_pitch_ = 0.0;
  current_roll_ = 0.0;

  RCLCPP_INFO(get_node()->get_logger(), "J1SystemController activated");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn J1SystemController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_node()->get_logger(), "J1SystemController deactivated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration 
J1SystemController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // 每个电机 5 个命令接口
  for (const auto & motor_name : motor_names_) {
    config.names.push_back(motor_name + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(motor_name + "/" + hardware_interface::HW_IF_VELOCITY);
    config.names.push_back(motor_name + "/" + hardware_interface::HW_IF_EFFORT);
    config.names.push_back(motor_name + "/stiffness");
    config.names.push_back(motor_name + "/damping");
  }

  return config;
}

controller_interface::InterfaceConfiguration 
J1SystemController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // 每个电机 3 个状态接口
  for (const auto & motor_name : motor_names_) {
    config.names.push_back(motor_name + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(motor_name + "/" + hardware_interface::HW_IF_VELOCITY);
    config.names.push_back(motor_name + "/" + hardware_interface::HW_IF_EFFORT);
  }

  return config;
}

controller_interface::return_type J1SystemController::update(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  // ==================== 步骤1: 读取电机状态 ====================
  // 从 State Interfaces 读取 motor1 和 motor2 的真实位置
  const double motor1_pos = state_interfaces_[0].get_value();  // motor1/position
  const double motor2_pos = state_interfaces_[3].get_value();  // motor2/position
  
  // (可选) 读取速度和力矩
  // const double motor1_vel = state_interfaces_[1].get_value();
  // const double motor2_vel = state_interfaces_[4].get_value();

  // ==================== 步骤2: 正运动学计算 ====================
  // 使用上一时刻的关节位置作为初值，计算真实的 pitch 和 roll
  double real_pitch, real_roll;
  bool fk_success = kinematics_->forwardKinematics(
    motor1_pos, motor2_pos,
    current_pitch_, current_roll_,  // 初值
    real_pitch, real_roll);

  if (!fk_success) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      5000,  // 5秒
      "Forward kinematics failed, using previous values");
  } else {
    // 更新当前状态 (作为下次迭代的初值)
    current_pitch_ = real_pitch;
    current_roll_ = real_roll;
  }

  // ==================== 步骤3: 发布真实关节状态 ====================
  if (real_joint_state_pub_ && real_joint_state_pub_->trylock()) {
    real_joint_state_pub_->msg_.header.stamp = time;
    real_joint_state_pub_->msg_.position[0] = real_pitch;
    real_joint_state_pub_->msg_.position[1] = real_roll;
    // velocity 和 effort 暂时设为 0 (可通过雅可比变换计算)
    real_joint_state_pub_->msg_.velocity[0] = 0.0;
    real_joint_state_pub_->msg_.velocity[1] = 0.0;
    real_joint_state_pub_->msg_.effort[0] = 0.0;
    real_joint_state_pub_->msg_.effort[1] = 0.0;
    
    real_joint_state_pub_->unlockAndPublish();
  }

  // ==================== 步骤4: 读取期望关节位置 ====================
  // 从 RealtimeBuffer 读取最新的期望关节状态 (来自高层策略)
  const auto desired_joint_state = desired_joint_state_buffer_.readFromRT();
  
  double desired_pitch = 0.0;
  double desired_roll = 0.0;
  
  if (desired_joint_state && desired_joint_state->name.size() >= 2) {
    // 假设顺序为 [pitch, roll]
    if (desired_joint_state->position.size() >= 2) {
      desired_pitch = desired_joint_state->position[0];
      desired_roll = desired_joint_state->position[1];
    }
  }

  // ==================== 步骤5: 逆运动学计算 ====================
  // 根据期望的 pitch 和 roll，计算期望的电机位置
  double desired_motor1, desired_motor2;
  bool ik_success = kinematics_->inverseKinematics(
    desired_pitch, desired_roll,
    desired_motor1, desired_motor2);

  if (!ik_success) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      5000,  // 5秒
      "Inverse kinematics failed for pitch=%.3f, roll=%.3f. Using current position.",
      desired_pitch, desired_roll);
    
    // 保持当前位置
    desired_motor1 = motor1_pos;
    desired_motor2 = motor2_pos;
  }

  // ==================== 步骤6: 设定阻抗参数 ====================
  const double kp = default_kp_;  // 位置刚度
  const double kd = default_kd_;  // 速度阻尼

  // ==================== 步骤7: 写入命令接口 ====================
  // Motor 1
  command_interfaces_[0].set_value(desired_motor1);  // position
  command_interfaces_[1].set_value(0.0);             // velocity (暂时为0)
  command_interfaces_[2].set_value(0.0);             // effort (前馈力矩, 暂时为0)
  command_interfaces_[3].set_value(kp);              // stiffness
  command_interfaces_[4].set_value(kd);              // damping

  // Motor 2
  command_interfaces_[5].set_value(desired_motor2);  // position
  command_interfaces_[6].set_value(0.0);             // velocity
  command_interfaces_[7].set_value(0.0);             // effort
  command_interfaces_[8].set_value(kp);              // stiffness
  command_interfaces_[9].set_value(kd);              // damping

  return controller_interface::return_type::OK;
}

void J1SystemController::desiredJointStateCallback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // 非实时线程: 安全地写入 RealtimeBuffer
  desired_joint_state_buffer_.writeFromNonRT(*msg);
}

}  // namespace j1_controllers

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  j1_controllers::J1SystemController,
  controller_interface::ControllerInterface)
