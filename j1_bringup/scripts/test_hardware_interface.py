#!/usr/bin/env python3
"""
测试 TopicBasedHardwareInterface 的简单脚本
发送测试命令并监控状态反馈
"""

import rclpy
from rclpy.node import Node
from j1_mujoco.msg import JointCommand
from sensor_msgs.msg import JointState
import math


class HardwareInterfaceTest(Node):
    def __init__(self):
        super().__init__('hardware_interface_test')
        
        # 创建发布器 - 发送控制指令
        self.cmd_pub = self.create_publisher(
            JointCommand, 
            '/ctrl/effort', 
            10
        )
        
        # 创建订阅器 - 接收状态反馈
        self.state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.state_callback,
            10
        )
        
        # 测试关节列表 (只测试腰部3个关节)
        self.test_joints = [
            'waist_yaw_joint',
            'waist_pitch_joint',
            'waist_roll_joint'
        ]
        
        # 状态反馈计数
        self.state_count = 0
        self.latest_state = None
        
        # 测试模式
        self.test_mode = 'static'  # 'static', 'sine_wave'
        self.time = 0.0
        
        # 创建定时器 - 10Hz 发送命令
        self.timer = self.create_timer(0.1, self.send_test_command)
        
        self.get_logger().info('=== Hardware Interface Test Started ===')
        self.get_logger().info(f'Testing {len(self.test_joints)} joints')
        self.get_logger().info('Publishing to: /ctrl/effort')
        self.get_logger().info('Subscribing to: /joint_states')
        self.get_logger().info('Test mode: ' + self.test_mode)
    
    def send_test_command(self):
        """发送测试命令"""
        cmd = JointCommand()
        
        self.time += 0.1  # 增加时间
        
        # 填充所有5个参数
        for i, joint_name in enumerate(self.test_joints):
            cmd.name.append(joint_name)
            
            if self.test_mode == 'static':
                # 静态保持在零位
                cmd.q_des.append(0.0)
                cmd.dq_des.append(0.0)
                cmd.tau_ff.append(0.0)
                cmd.kp.append(100.0)  # 位置增益
                cmd.kd.append(10.0)   # 速度增益
                
            elif self.test_mode == 'sine_wave':
                # 正弦波运动
                amplitude = 0.1  # 10度
                frequency = 0.5  # 0.5 Hz
                desired_pos = amplitude * math.sin(2 * math.pi * frequency * self.time + i * math.pi / 3)
                desired_vel = amplitude * 2 * math.pi * frequency * math.cos(2 * math.pi * frequency * self.time + i * math.pi / 3)
                
                cmd.q_des.append(desired_pos)
                cmd.dq_des.append(desired_vel)
                cmd.tau_ff.append(0.0)
                cmd.kp.append(200.0)  # 较高的增益
                cmd.kd.append(20.0)
        
        self.cmd_pub.publish(cmd)
        
        # 每1秒打印一次
        if int(self.time * 10) % 10 == 0:
            self.get_logger().info(f'✓ Published command at t={self.time:.1f}s')
    
    def state_callback(self, msg):
        """接收状态反馈"""
        self.state_count += 1
        self.latest_state = msg
        
        # 每20次打印一次 (约2秒，如果状态是200Hz)
        if self.state_count % 40 == 0:
            # 检查测试关节是否在状态消息中
            found_joints = [j for j in self.test_joints if j in msg.name]
            
            self.get_logger().info(
                f'✓ Received state #{self.state_count}: '
                f'{len(msg.name)} total joints, '
                f'{len(found_joints)}/{len(self.test_joints)} test joints found'
            )
            
            # 打印所有测试关节的状态
            for joint in found_joints:
                try:
                    idx = msg.name.index(joint)
                    pos = msg.position[idx] if idx < len(msg.position) else float('nan')
                    vel = msg.velocity[idx] if idx < len(msg.velocity) else float('nan')
                    eff = msg.effort[idx] if idx < len(msg.effort) else float('nan')
                    
                    self.get_logger().info(
                        f'  {joint}: '
                        f'pos={pos:+.4f}, vel={vel:+.4f}, eff={eff:+.4f}'
                    )
                except (ValueError, IndexError) as e:
                    self.get_logger().warn(f'Error processing {joint}: {e}')


def main(args=None):
    rclpy.init(args=args)
    test_node = HardwareInterfaceTest()
    
    try:
        rclpy.spin(test_node)
    except KeyboardInterrupt:
        pass
    finally:
        test_node.get_logger().info('=== Test Stopped ===')
        test_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
