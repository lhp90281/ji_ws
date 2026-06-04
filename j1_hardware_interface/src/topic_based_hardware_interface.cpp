#include "j1_hardware_interface/topic_based_hardware_interface.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace j1_hardware_interface
{

TopicBasedHardwareInterface::~TopicBasedHardwareInterface()
{
  // 停止 executor 接收新的回调
  if (executor_) {
    executor_->cancel();
  }
  
  // 等待 executor 线程安全结束
  if (executor_thread_.joinable()) {
    executor_thread_.join();
  }
}

hardware_interface::CallbackReturn TopicBasedHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Read topic names from hardware parameters (with defaults)
  command_topic_ = "/ctrl/effort";  // Default topic
  state_topic_ = "/joint_states";   // Default topic

  // Check if custom topics are specified in URDF
  if (info_.hardware_parameters.find("command_topic") != info_.hardware_parameters.end()) {
    command_topic_ = info_.hardware_parameters["command_topic"];
  }
  if (info_.hardware_parameters.find("state_topic") != info_.hardware_parameters.end()) {
    state_topic_ = info_.hardware_parameters["state_topic"];
  }

  // Initialize command and state storage vectors
  const size_t num_joints = info_.joints.size();
  
  hw_command_positions_.resize(num_joints, 0.0);
  hw_command_velocities_.resize(num_joints, 0.0);
  hw_command_efforts_.resize(num_joints, 0.0);
  hw_command_stiffness_.resize(num_joints, 0.0);
  hw_command_damping_.resize(num_joints, 0.0);

  hw_state_positions_.resize(num_joints, 0.0);
  hw_state_velocities_.resize(num_joints, 0.0);
  hw_state_efforts_.resize(num_joints, 0.0);

  // Initialize state flag
  first_state_received_ = false;

  // Create ROS 2 node
  node_ = std::make_shared<rclcpp::Node>("topic_based_hw_node");

  // Create publisher for joint commands
  cmd_pub_ = node_->create_publisher<j1_mujoco::msg::JointCommand>(
    command_topic_, 10);

  // Create subscriber for joint states
  state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    state_topic_, 10,
    std::bind(&TopicBasedHardwareInterface::joint_state_callback, this, std::placeholders::_1));

  // Create executor and spin in separate thread
  executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor_->add_node(node_);
  executor_thread_ = std::thread([this]() { executor_->spin(); });

  RCLCPP_INFO(node_->get_logger(), 
    "Initialized TopicBasedHardwareInterface with %zu joints", num_joints);
  RCLCPP_INFO(node_->get_logger(), 
    "Publishing commands to: %s", command_topic_.c_str());
  RCLCPP_INFO(node_->get_logger(), 
    "Subscribing to states from: %s", state_topic_.c_str());

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TopicBasedHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(node_->get_logger(), "Configuring hardware interface...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TopicBasedHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(node_->get_logger(), "Cleaning up hardware interface...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TopicBasedHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(node_->get_logger(), "Activating hardware interface...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TopicBasedHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(node_->get_logger(), "Deactivating hardware interface...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> 
TopicBasedHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  // Register 3 state interfaces per joint: position, velocity, effort
  for (size_t i = 0; i < info_.joints.size(); ++i)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_state_positions_[i]));
    
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_state_velocities_[i]));
    
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_state_efforts_[i]));
  }

  RCLCPP_INFO(node_->get_logger(), 
    "Exported %zu state interfaces", state_interfaces.size());

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> 
TopicBasedHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  // Register 5 command interfaces per joint: 
  // position, velocity, effort, stiffness (kp), damping (kd)
  for (size_t i = 0; i < info_.joints.size(); ++i)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_command_positions_[i]));
    
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_command_velocities_[i]));
    
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_command_efforts_[i]));
    
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "stiffness", &hw_command_stiffness_[i]));
    
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "damping", &hw_command_damping_[i]));
  }

  RCLCPP_INFO(node_->get_logger(), 
    "Exported %zu command interfaces", command_interfaces.size());

  return command_interfaces;
}

hardware_interface::return_type TopicBasedHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Thread-safe read of latest joint state
  std::lock_guard<std::mutex> lock(joint_state_mutex_);

  // Skip if no message received yet (避免启动时的警告)
  if (!first_state_received_) {
    return hardware_interface::return_type::OK;
  }

  // Update state interfaces from received joint states (使用索引映射优化)
  for (size_t i = 0; i < info_.joints.size(); ++i)
  {
    int idx = joint_index_map_[i];
    
    // 检查索引是否有效
    if (idx >= 0)
    {
      // Update position (O(1) 直接索引访问)
      if (static_cast<size_t>(idx) < latest_joint_state_.position.size()) {
        hw_state_positions_[i] = latest_joint_state_.position[idx];
      }

      // Update velocity
      if (static_cast<size_t>(idx) < latest_joint_state_.velocity.size()) {
        hw_state_velocities_[i] = latest_joint_state_.velocity[idx];
      }

      // Update effort
      if (static_cast<size_t>(idx) < latest_joint_state_.effort.size()) {
        hw_state_efforts_[i] = latest_joint_state_.effort[idx];
      }
    }
    // 如果索引无效，说明首次映射时就没找到该关节（已在回调中警告过）
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type TopicBasedHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // 收到第一帧真实状态前不发送任何命令，防止以全零位置+高刚度打飞机器人
  if (!first_state_received_) {
    return hardware_interface::return_type::OK;
  }

  // Create and populate JointCommand message
  auto cmd_msg = j1_mujoco::msg::JointCommand();

  // Reserve space for efficiency
  const size_t num_joints = info_.joints.size();
  cmd_msg.name.reserve(num_joints);
  cmd_msg.q_des.reserve(num_joints);
  cmd_msg.dq_des.reserve(num_joints);
  cmd_msg.tau_ff.reserve(num_joints);
  cmd_msg.kp.reserve(num_joints);
  cmd_msg.kd.reserve(num_joints);

  // Pack all 5 parameters for each joint
  for (size_t i = 0; i < num_joints; ++i)
  {
    cmd_msg.name.push_back(info_.joints[i].name);
    cmd_msg.q_des.push_back(hw_command_positions_[i]);
    cmd_msg.dq_des.push_back(hw_command_velocities_[i]);
    cmd_msg.tau_ff.push_back(hw_command_efforts_[i]);
    cmd_msg.kp.push_back(hw_command_stiffness_[i]);
    cmd_msg.kd.push_back(hw_command_damping_[i]);
  }

  // Publish command
  cmd_pub_->publish(cmd_msg);

  return hardware_interface::return_type::OK;
}

void TopicBasedHardwareInterface::joint_state_callback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // Thread-safe storage of received joint state
  std::lock_guard<std::mutex> lock(joint_state_mutex_);
  latest_joint_state_ = *msg;
  
  // 首次收到消息时，建立索引映射（性能优化）
  if (!first_state_received_) {
    joint_index_map_.resize(info_.joints.size(), -1);
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      const std::string & joint_name = info_.joints[i].name;
      auto it = std::find(msg->name.begin(), msg->name.end(), joint_name);
      if (it != msg->name.end()) {
        joint_index_map_[i] = std::distance(msg->name.begin(), it);
      } else {
        RCLCPP_WARN(node_->get_logger(), 
          "Joint '%s' not found in received JointState message", joint_name.c_str());
      }
    }
    first_state_received_ = true;  // 标记已收到第一条消息
  }
}

}  // namespace j1_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  j1_hardware_interface::TopicBasedHardwareInterface, 
  hardware_interface::SystemInterface)
