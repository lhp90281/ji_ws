#pragma once

#include <memory>
#include <string>
#include <vector>
#include <map>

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
 * @brief J1 全身控制器 - 29 自由度
 * 
 * 功能分区:
 * 1. 并联机构关节 (4个): 腰部pitch/roll + 左踝pitch/roll + 右踝pitch/roll
 *    - 需要运动学解算 (IK/FK)
 *    - 控制 2x3 = 6 个电机
 * 
 * 2. 直接转发关节 (25个): 其他所有关节
 *    - 直接透传上层策略指令
 *    - 控制 25 个电机
 * 
 * 总计: 29关节 → 31电机 (waist_yaw + 6并联电机 + 24直传电机)
 */
class J1WholeBodyController : public controller_interface::ControllerInterface
{
public:
  J1WholeBodyController();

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
   * @brief 订阅回调: 接收上层策略的期望关节状态
   */
  void desiredJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  // 运动学求解器 (3个并联机构)
  std::unique_ptr<ParallelKinematics> waist_kinematics_;        // 腰部
  std::unique_ptr<ParallelKinematics> left_ankle_kinematics_;   // 左踝
  std::unique_ptr<ParallelKinematics> right_ankle_kinematics_;  // 右踝

  // ROS 2 通信 (实时安全)
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr desired_joint_state_sub_;
  realtime_tools::RealtimeBuffer<sensor_msgs::msg::JointState> desired_joint_state_buffer_;
  
  std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> 
    real_joint_state_pub_;

  // ========== 关节和电机映射 ==========
  
  // 29个关节名称 (按标准顺序)
  std::vector<std::string> all_joint_names_;
  
  // 并联机构关节 (4个关节 → 6个电机)
  struct ParallelJoint {
    std::string pitch_name;   // pitch关节名
    std::string roll_name;    // roll关节名  
    std::string motor1_name;  // 电机1名
    std::string motor2_name;  // 电机2名
    size_t pitch_idx;         // pitch在all_joint_names_中的索引
    size_t roll_idx;          // roll在all_joint_names_中的索引
    double current_pitch;     // 当前pitch (FK初值)
    double current_roll;      // 当前roll (FK初值)
  };
  
  ParallelJoint waist_;
  ParallelJoint left_ankle_;
  ParallelJoint right_ankle_;
  
  // 直接转发关节 (25个)
  struct DirectJoint {
    std::string joint_name;   // 关节名
    std::string motor_name;   // 电机名 (通常相同)
    size_t joint_idx;         // 在all_joint_names_中的索引
  };
  
  std::vector<DirectJoint> direct_joints_;

  // 阻抗控制参数 (全局默认值，未单独配置的关节使用此值)
  double default_kp_;
  double default_kd_;

  // Per-joint kp/kd, 在 on_configure 中按如下顺序填充:
  //   [0..5]  : 并联机构 6个关节槽 (waist_pitch/roll, l_ankle_pitch/roll, r_ankle_pitch/roll)
  //   [6..30] : 直接转发关节 25个 (与 direct_joints_ 顺序一致)
  std::vector<double> kp_per_joint_;
  std::vector<double> kd_per_joint_;

  // 模式开关: true=并联运动学(真机), false=直接关节控制(仿真)
  bool use_parallel_kinematics_;
};

}  // namespace j1_controllers
