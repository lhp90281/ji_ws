"""Stub high-level publisher: 以固定频率发 35 维 stand 指令到 /motion_cmd。

只是为了早期 pipeline 验证；真实 high-level 节点应自行发布 Float32MultiArray(35)：
    [ vx_ref, vy_ref, z_ref, roll_ref, pitch_ref, yaw_ang_vel_ref,
      q_ref_29 ]
"""

from __future__ import annotations

import os

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class StubMotionCmdNode(Node):
    def __init__(self) -> None:
        super().__init__('stub_motion_cmd_node')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('motion_cmd_topic', '/motion_cmd')
        # 0.72 = estimated natural pelvis height for J1 at default_dof_pos (legs微弯)
        # 不要用 1.0 (training 里 init_state.pos[2]=1.0 是悬空 -> 训练中机器人自由落体
        #   然后物理收敛, 但 deployment 直接以此为 cmd 会让 policy 一直以为"机器人应该往上飞到1m")
        self.declare_parameter('root_z_ref', 0.72)
        self.declare_parameter(
            'joint_order_config',
            os.path.join(
                get_package_share_directory('j1_policy'),
                'config',
                'joint_order.yaml',
            ),
        )

        rate_hz = float(self.get_parameter('rate_hz').value)
        topic = str(self.get_parameter('motion_cmd_topic').value)
        z_ref = float(self.get_parameter('root_z_ref').value)
        joint_order_config = str(self.get_parameter('joint_order_config').value)

        with open(joint_order_config, 'r') as f:
            cfg = yaml.safe_load(f)
        order = list(cfg['joint_order_policy'])
        default = cfg['default_dof_pos']
        if isinstance(default, dict):
            default_arr = np.array([float(default[n]) for n in order], dtype=np.float32)
        else:
            default_arr = np.array([float(x) for x in default], dtype=np.float32)

        # 35 = [vx, vy, z_ref, roll, pitch, yaw_vel, q_ref(29)]
        cmd = np.zeros(6 + len(order), dtype=np.float32)
        cmd[2] = z_ref
        cmd[6:] = default_arr
        self._cmd = cmd

        self._pub = self.create_publisher(Float32MultiArray, topic, 1)
        self.create_timer(1.0 / rate_hz, self._publish)
        self.get_logger().info(
            f'stub_motion_cmd 启动, {rate_hz:.1f} Hz -> {topic}, z_ref={z_ref}, '
            f'len={len(cmd)}'
        )

    def _publish(self) -> None:
        msg = Float32MultiArray()
        msg.data = self._cmd.tolist()
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = StubMotionCmdNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
