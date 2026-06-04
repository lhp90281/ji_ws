#pragma once

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include "sensor_msgs/msg/joint_state.hpp"

#include "j1_controllers/ankle_kinematics.hpp"

namespace j1_controllers
{

/**
 * @brief J1 系统控制器 - 踝关节运动学与阻抗控制
 * 
 * 功能:
 * 1. 订阅高层策略发送的期望关节位置 (pitch, roll)
 * 2. 读取电机真实位置 (motor1, motor2)
 * 3. 正运动学计算真实关节位置
 * 4. 发布真实关节状态
 * 5. 逆运动学计算期望电机位置
 * 6. 下发阻抗控制指令 (位置, 速度, 力矩, Kp, Kd)
 * 
 * 实时性: 使用 realtime_tools 保证 1000Hz 控制循环的确定性
 */
class J1SystemController : public controller_interface::ControllerInterface
{
public:
  J1SystemController();

  /**
   * @brief 初始化控制器
   */
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  controller_interface::CallbackReturn on_init() override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

private:
  /**
   * @brief 订阅回调: 接收高层策略的期望关节位置
   */
  void desiredJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  // 运动学求解器
  std::unique_ptr<ParallelKinematics> kinematics_;

  // ROS 2 通信 (实时安全)
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr desired_joint_state_sub_;
  realtime_tools::RealtimeBuffer<sensor_msgs::msg::JointState> desired_joint_state_buffer_;
  
  std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> 
    real_joint_state_pub_;

  // 电机和关节名称 (硬编码，简化开发)
  std::vector<std::string> motor_names_;   // {"left_ankle_motor1", "left_ankle_motor2"}
  std::vector<std::string> joint_names_;   // {"left_ankle_pitch", "left_ankle_roll"}

  // 阻抗控制参数
  double default_kp_;  // 位置增益
  double default_kd_;  // 速度增益

  // 当前关节状态 (用于正运动学的初值)
  double current_pitch_;
  double current_roll_;
};

}  // namespace j1_controllers
