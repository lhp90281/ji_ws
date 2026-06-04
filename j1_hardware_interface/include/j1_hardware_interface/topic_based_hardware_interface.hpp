#pragma once

#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <map>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "sensor_msgs/msg/joint_state.hpp"
#include "j1_mujoco/msg/joint_command.hpp"

namespace j1_hardware_interface
{

/**
 * @brief Topic-based hardware interface for ros2_control
 * 
 * This hardware interface acts as a communication bridge between ros2_control
 * controllers and MuJoCo simulator. It publishes 5-parameter impedance control
 * commands (position, velocity, effort, kp, kd) and subscribes to joint states.
 */
class TopicBasedHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(TopicBasedHardwareInterface)

  /**
   * @brief Destructor - ensures proper cleanup of executor and thread
   */
  ~TopicBasedHardwareInterface();

  /**
   * @brief Initialization of the hardware interface
   * 
   * Creates ROS 2 node, publisher and subscriber for communication
   * with MuJoCo simulator.
   */
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  /**
   * @brief Configure the hardware interface
   */
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Cleanup the hardware interface
   */
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Activate the hardware interface
   */
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Deactivate the hardware interface
   */
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Export command interfaces
   * 
   * Registers 5 command interfaces per joint:
   * - position (desired position)
   * - velocity (desired velocity)
   * - effort (feedforward torque)
   * - stiffness (kp gain)
   * - damping (kd gain)
   */
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  /**
   * @brief Export state interfaces
   * 
   * Registers 3 state interfaces per joint:
   * - position (actual position)
   * - velocity (actual velocity)
   * - effort (actual torque)
   */
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  /**
   * @brief Read data from hardware
   * 
   * Retrieves the latest joint states from the subscribed topic
   * and updates the state interfaces.
   */
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /**
   * @brief Write data to hardware
   * 
   * Publishes the command interfaces (5 parameters) as a JointCommand
   * message to the MuJoCo simulator.
   */
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /**
   * @brief Callback for joint state subscriber
   * 
   * Thread-safe storage of received joint states.
   */
  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);

  // ROS 2 communication
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<j1_mujoco::msg::JointCommand>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
  rclcpp::executors::MultiThreadedExecutor::SharedPtr executor_;
  std::thread executor_thread_;

  // Thread-safe joint state storage
  sensor_msgs::msg::JointState latest_joint_state_;
  std::mutex joint_state_mutex_;
  bool first_state_received_;  // 标志：是否已收到第一条状态消息
  std::vector<int> joint_index_map_;  // 索引映射：info_.joints[i] -> latest_joint_state_.name[index]

  // Command interfaces (5 per joint)
  std::vector<double> hw_command_positions_;
  std::vector<double> hw_command_velocities_;
  std::vector<double> hw_command_efforts_;
  std::vector<double> hw_command_stiffness_;  // kp
  std::vector<double> hw_command_damping_;    // kd

  // State interfaces (3 per joint)
  std::vector<double> hw_state_positions_;
  std::vector<double> hw_state_velocities_;
  std::vector<double> hw_state_efforts_;

  // Configuration
  std::string command_topic_;
  std::string state_topic_;
};

}  // namespace j1_hardware_interface
