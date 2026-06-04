"""诊断工具 A: 不用 policy, 直接往 /desired_joint_states 发静态目标, 测试控制链路.

用法:
  Terminal 1: ros2 launch j1_bringup j1_system.launch.py enable_policy:=false
    (MuJoCo 启动默认暂停. WBC 加载. 不启动 policy 也不启动 motion_replay.)
  Terminal 2: ros2 service call /unpause_physics std_srvs/srv/Empty
    (手动解除暂停. 机器人开始掉.)
  Terminal 3: ros2 run j1_policy test_static_hold [--target motion_first|default|custom]
    (以 50Hz 向 /desired_joint_states 发 motion[0] / default_dof_pos 为目标.)
    
观察:
  - 机器人关节是否向目标姿态运动? (姿态对不对)
  - 如果目标是 motion[0], 机器人的朝向/手臂位置应该尝试接近图 1 那种侧身姿态
  - 如果乱飞/朝相反方向动 -> 关节 axis 问题 或 WBC PD 符号问题
  - 如果正常驱向目标但站不住 -> pipeline OK, 只是需要 balance (策略的职责)
"""

from __future__ import annotations

import argparse
import os
import sys

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState


class StaticHoldPublisher(Node):
    def __init__(self, target_mode: str, custom_joint: str | None, custom_value: float) -> None:
        super().__init__('test_static_hold')

        cfg_path = os.path.join(
            get_package_share_directory('j1_policy'), 'config', 'joint_order.yaml'
        )
        with open(cfg_path, 'r') as f:
            cfg = yaml.safe_load(f)
        self.policy_order = list(cfg['joint_order_policy'])
        default_cfg = cfg['default_dof_pos']
        self.default = np.array(
            [float(default_cfg[n]) for n in self.policy_order], dtype=np.float64
        )

        # 可选: motion[0] 目标 (clothesstand 第一帧)
        self.motion_first = self._try_load_motion_first()

        # 构造目标》
        target = self.default.copy()
        if target_mode == 'default':
            target = self.default.copy()
            label = 'default_dof_pos (bent-knee stand)'
        elif target_mode == 'motion_first':
            if self.motion_first is None:
                self.get_logger().error('motion_first 读取失败, fallback 到 default')
                target = self.default.copy()
                label = 'default (fallback)'
            else:
                target = self.motion_first.copy()
                label = 'motion[0] (clothesstand frame 0)'
        elif target_mode == 'custom':
            target = self.default.copy()
            if custom_joint:
                if custom_joint not in self.policy_order:
                    self.get_logger().error(
                        f'Unknown joint: {custom_joint}. Valid: {self.policy_order}'
                    )
                    sys.exit(1)
                idx = self.policy_order.index(custom_joint)
                target[idx] = float(custom_value)
                label = f'default + {custom_joint}={custom_value:+.3f}'
            else:
                label = 'default'
        else:
            self.get_logger().error(f'Unknown target_mode: {target_mode}')
            sys.exit(1)

        self.target = target
        self.get_logger().info(f'Target mode: {label}')
        self.get_logger().info(f'  target[0:6]  L_leg = {target[0:6].round(3)}')
        self.get_logger().info(f'  target[6:12] R_leg = {target[6:12].round(3)}')
        self.get_logger().info(f'  target[12:15] Waist = {target[12:15].round(3)}')
        self.get_logger().info(f'  target[15:22] L_arm = {target[15:22].round(3)}')
        self.get_logger().info(f'  target[22:29] R_arm = {target[22:29].round(3)}')

        self.pub = self.create_publisher(JointState, '/desired_joint_states', 10)
        self.create_timer(1.0 / 50.0, self._tick)
        self.get_logger().info('Publishing @50Hz to /desired_joint_states')

    def _try_load_motion_first(self) -> np.ndarray | None:
        import pickle
        paths_to_try = [
            '/root/j1_ros2_ws/sub1_clothesstand_009.pkl',
        ]
        for p in paths_to_try:
            if not os.path.exists(p):
                continue
            try:
                try:
                    with open(p, 'rb') as f:
                        d = pickle.load(f)
                except Exception:
                    import joblib
                    d = joblib.load(p)
                dp = np.asarray(d['dof_pos'], dtype=np.float64)
                names = [str(n) for n in d['dof_names']]
                # Gather into policy_order
                name_to_idx = {n: i for i, n in enumerate(names)}
                gathered = np.array(
                    [dp[0, name_to_idx[n]] for n in self.policy_order],
                    dtype=np.float64,
                )
                return gathered
            except Exception as e:
                self.get_logger().warn(f'failed to load {p}: {e!r}')
        return None

    def _tick(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.policy_order)
        msg.position = [float(x) for x in self.target]
        self.pub.publish(msg)


def main() -> None:
    parser = argparse.ArgumentParser(description='诊断工具 A: 静态位置目标测试控制链路')
    parser.add_argument(
        '--target',
        choices=['default', 'motion_first', 'custom'],
        default='motion_first',
        help='目标姿态类型',
    )
    parser.add_argument(
        '--joint', default=None,
        help='custom 模式: 单独偏移的关节名 (如 left_hip_pitch_joint)',
    )
    parser.add_argument(
        '--value', type=float, default=0.3,
        help='custom 模式: 该关节的目标偏移值 (rad, 其他关节仍为 default)',
    )
    # ros2 run 会在 argv 里注入 --ros-args 等, 我们要过滤掉
    argv = rclpy.utilities.remove_ros_args(sys.argv)
    args = parser.parse_args(argv[1:])

    rclpy.init()
    node = StaticHoldPublisher(args.target, args.joint, args.value)
    try:
        rclpy.spin(node)》
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
