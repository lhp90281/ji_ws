#!/usr/bin/env python3
"""
测试脚本: 向踝关节控制器发送正弦波轨迹指令
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math


class AnkleCommandTester(Node):
    def __init__(self):
        super().__init__('ankle_command_tester')
        
        # 创建发布者
        self.publisher = self.create_publisher(
            JointState, 
            '/desired_joint_states', 
            10)
        
        # 定时器 (100Hz)
        self.timer = self.create_timer(0.01, self.publish_command)
        
        # 参数
        self.time = 0.0
        self.dt = 0.01
        
        # 正弦波参数
        self.pitch_amplitude = 0.3  # ±17°
        self.pitch_frequency = 0.5  # 0.5Hz
        self.roll_amplitude = 0.2   # ±11°
        self.roll_frequency = 1.0   # 1.0Hz
        
        self.get_logger().info('开始发送踝关节轨迹指令...')
        self.get_logger().info(f'Pitch: ±{math.degrees(self.pitch_amplitude):.1f}° @ {self.pitch_frequency}Hz')
        self.get_logger().info(f'Roll:  ±{math.degrees(self.roll_amplitude):.1f}° @ {self.roll_frequency}Hz')
    
    def publish_command(self):
        """发布期望的关节位置 (正弦波轨迹)"""
        # 计算正弦波
        pitch = self.pitch_amplitude * math.sin(2 * math.pi * self.pitch_frequency * self.time)
        roll = self.roll_amplitude * math.cos(2 * math.pi * self.roll_frequency * self.time)
        
        # 构造消息
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_ankle_pitch', 'left_ankle_roll']
        msg.position = [pitch, roll]
        
        # 发布
        self.publisher.publish(msg)
        
        # 打印状态 (每秒一次)
        if int(self.time * 10) % 10 == 0:
            self.get_logger().info(
                f't={self.time:.1f}s: pitch={math.degrees(pitch):+.1f}°, roll={math.degrees(roll):+.1f}°'
            )
        
        # 更新时间
        self.time += self.dt


def main(args=None):
    rclpy.init(args=args)
    
    node = AnkleCommandTester()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('停止发送指令')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
