"""Replay TWIST2-style motion .pkl file as /motion_cmd (35-dim) at 50Hz.

对齐 legged_gym 训练端 J1MimicDistill._get_mimic_obs() (student):

    mimic_obs = [
        root_vel_local[:, :2],        # (2) world root lin vel -> local frame xy
        root_pos[:, 2:3],             # (1) world z
        roll, pitch,                  # (2) from root_rot (xyzw)
        root_ang_vel_local[:, 2:3],   # (1) world root ang vel -> local frame z
        dof_pos,                      # (29) reindexed from motion (URDF) order -> sim (legs-first) order
    ]

.pkl 字段 (来自 pose.utils.motion_lib_pkl.MotionLib):
    fps (int), root_pos (T,3), root_rot (T,4 xyzw),
    dof_pos (T,29, motion order = URDF order), dof_names (29,), ...

本节点**不依赖 torch / pose / legged_gym**，直接 pickle.load + numpy。
"""

from __future__ import annotations

import os
import pickle
from typing import List, Optional

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


# ------------------------------ quaternion utilities (xyzw) ------------------------------

def quat_conj(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q
    return np.array([-x, -y, -z, w], dtype=np.float64)


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ], dtype=np.float64)


def quat_rotate_inverse(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate v from world frame into body frame: v_local = R(q)^T · v."""
    x, y, z, w = q
    q_vec = np.array([x, y, z], dtype=np.float64)
    t = 2.0 * np.cross(q_vec, v)
    return v - w * t + np.cross(q_vec, t)


def quat_to_roll_pitch_yaw(q: np.ndarray) -> tuple[float, float, float]:
    """(roll, pitch, yaw) from quaternion (x,y,z,w), matching legged_gym's euler_from_quaternion."""
    x, y, z, w = q
    t0 = 2.0 * (w * x + y * z)
    t1 = 1.0 - 2.0 * (x * x + y * y)
    roll = np.arctan2(t0, t1)
    t2 = np.clip(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = np.arcsin(t2)
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    yaw = np.arctan2(t3, t4)
    return float(roll), float(pitch), float(yaw)


def quat_to_exp_map(q: np.ndarray) -> np.ndarray:
    """Quaternion (x,y,z,w) -> axis-angle vector (3,). Used to get angular velocity from quat derivative."""
    x, y, z, w = q
    w = max(-1.0, min(1.0, w))
    angle = 2.0 * np.arccos(w)
    s = np.sqrt(max(1.0 - w * w, 1e-12))
    if s < 1e-6:
        return np.array([0.0, 0.0, 0.0], dtype=np.float64)
    return angle * np.array([x / s, y / s, z / s], dtype=np.float64)


def compute_root_ang_vel_world(root_rot: np.ndarray, dt: float) -> np.ndarray:
    """Numerical world-frame angular velocity from quaternion time series.
    Mirrors MotionLib._compute_so3_derivative with central differences.
    root_rot: (T, 4) xyzw, returns (T, 3)."""
    T = root_rot.shape[0]
    omega = np.zeros((T, 3), dtype=np.float64)
    if T < 2:
        return omega
    if T < 3:
        rel = quat_mul(root_rot[1], quat_conj(root_rot[0]))
        omega[0] = quat_to_exp_map(rel) / dt
        omega[1] = omega[0]
        return omega
    # Central differences for interior
    for i in range(1, T - 1):
        rel = quat_mul(root_rot[i + 1], quat_conj(root_rot[i - 1]))
        omega[i] = quat_to_exp_map(rel) / (2.0 * dt)
    # Forward diff at start, backward at end
    rel0 = quat_mul(root_rot[1], quat_conj(root_rot[0]))
    omega[0] = quat_to_exp_map(rel0) / dt
    relN = quat_mul(root_rot[-1], quat_conj(root_rot[-2]))
    omega[-1] = quat_to_exp_map(relN) / dt
    return omega


# ------------------------------ motion frame builder ------------------------------

class MotionClip:
    """Preprocessed motion with derived velocities, cached mimic_obs per frame."""

    def __init__(self, pkl_path: str, sim_order: List[str]) -> None:
        # TWIST2 dataset files may be plain pickle or joblib-serialized
        try:
            with open(pkl_path, 'rb') as f:
                data = pickle.load(f)
        except Exception:
            import joblib
            data = joblib.load(pkl_path)
        self.fps = int(data['fps'])
        self.dt = 1.0 / self.fps
        self.root_pos = np.asarray(data['root_pos'], dtype=np.float64)     # (T,3)
        self.root_rot = np.asarray(data['root_rot'], dtype=np.float64)     # (T,4) xyzw
        dof_pos_motion = np.asarray(data['dof_pos'], dtype=np.float64)     # (T,29) motion order
        self.dof_names_motion = [str(n) for n in data['dof_names']]

        self.T = self.root_pos.shape[0]
        assert self.root_rot.shape == (self.T, 4)
        assert dof_pos_motion.shape == (self.T, len(self.dof_names_motion))
        self.duration = (self.T - 1) * self.dt

        # Reindex dof_pos: motion_order -> sim_order
        name_to_motion_idx = {n: i for i, n in enumerate(self.dof_names_motion)}
        missing = [n for n in sim_order if n not in name_to_motion_idx]
        if missing:
            raise ValueError(
                f'Motion file missing joints: {missing}. Available: {self.dof_names_motion}'
            )
        self.gather_idx = np.array(
            [name_to_motion_idx[n] for n in sim_order], dtype=np.int64
        )
        self.dof_pos_sim = dof_pos_motion[:, self.gather_idx]  # (T, 29) sim order

        # Numerical derivatives
        self.root_vel_world = np.gradient(self.root_pos, self.dt, axis=0)  # (T, 3)
        self.root_ang_vel_world = compute_root_ang_vel_world(self.root_rot, self.dt)
        # Boundary cleanup: forward-difference at frame 0 / backward at frame T-1
        # can produce spikes if motion starts from a transient pose. Replace with neighbor.
        if self.T >= 3:
            self.root_vel_world[0] = self.root_vel_world[1]
            self.root_vel_world[-1] = self.root_vel_world[-2]
            self.root_ang_vel_world[0] = self.root_ang_vel_world[1]
            self.root_ang_vel_world[-1] = self.root_ang_vel_world[-2]

    def get_mimic_obs(self, t_sec: float) -> np.ndarray:
        """Return the 35-dim motion_cmd for absolute time t_sec. Loops past end of clip."""
        if t_sec < 0:
            t_sec = 0.0
        # Loop
        t_sec = t_sec % max(self.duration, 1e-6)
        # Find frame indices with linear interpolation
        phase = t_sec / max(self.duration, 1e-6)
        phase = min(max(phase, 0.0), 1.0)
        f0f = phase * (self.T - 1)
        f0 = int(np.floor(f0f))
        f1 = min(f0 + 1, self.T - 1)
        b = float(f0f - f0)

        # Interpolate root pos, dof_pos linearly; root_rot with slerp-ish nlerp
        root_pos = (1 - b) * self.root_pos[f0] + b * self.root_pos[f1]
        # Normalized lerp (sufficient for adjacent motion frames)
        rr = (1 - b) * self.root_rot[f0] + b * self.root_rot[f1]
        rr_norm = np.linalg.norm(rr)
        root_rot = rr / rr_norm if rr_norm > 1e-9 else self.root_rot[f0]
        # For velocities we just take f0 (gradient is already smooth)
        root_vel = self.root_vel_world[f0]
        root_ang_vel = self.root_ang_vel_world[f0]
        dof_pos = (1 - b) * self.dof_pos_sim[f0] + b * self.dof_pos_sim[f1]

        # Compose
        root_vel_local = quat_rotate_inverse(root_rot, root_vel)
        root_ang_vel_local = quat_rotate_inverse(root_rot, root_ang_vel)
        roll, pitch, _yaw = quat_to_roll_pitch_yaw(root_rot)

        cmd = np.zeros(6 + 29, dtype=np.float32)
        cmd[0] = root_vel_local[0]
        cmd[1] = root_vel_local[1]
        cmd[2] = root_pos[2]
        cmd[3] = roll
        cmd[4] = pitch
        cmd[5] = root_ang_vel_local[2]
        cmd[6:] = dof_pos.astype(np.float32)
        return cmd


# ------------------------------ ROS2 node ------------------------------

class MotionReplayNode(Node):
    """Three-stage state machine publisher:

        [SETTLE]  0 .. settle_hold_s                         stand cmd (default pose, zero vel)
        [RAMP  ]  settle_hold_s .. settle_hold_s+ramp_s      lerp(stand, motion[0], alpha)
        [TRACK ]  settle_hold_s+ramp_s ..                    replay motion at (elapsed - settle - ramp)

    Reason: at sim t=0, robot is dropped from MJCF keyframe to natural standing pose
    (takes ~0.3s), IMU/joint_vel is non-zero for that transient, policy sees OOD.
    We give it a few seconds to settle with "stand" reference (policy -> ~0 residual),
    then smoothly ramp into motion tracking.
    """

    STAGE_HOLD_FIRST = 'HOLD_FIRST'   # 保持 motion[0] 作参考，等 physics 稳定
    STAGE_TRACK = 'TRACK'              # 正常回放 motion

    def __init__(self) -> None:
        super().__init__('motion_replay_node')
        self.declare_parameter('pkl_path', '/root/j1_ros2_ws/sub1_clothesstand_009.pkl')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('motion_cmd_topic', '/motion_cmd')
        self.declare_parameter('time_scale', 1.0)
        self.declare_parameter('settle_hold_s', 3.0)
        self.declare_parameter('ramp_s', 2.0)
        self.declare_parameter('stand_z_ref', 0.72)
        # 从 motion 的哪一帧开始 (秒). 默认 1.0s = frame 30, 避开 frame 0 的数值 artifact
        # (forward diff 在第一帧给出虚假大速度). 必须和 MJCF keyframe 的 qpos/qvel 对应帧一致.
        self.declare_parameter('start_time_s', 1.0)
        self.declare_parameter(
            'joint_order_config',
            os.path.join(
                get_package_share_directory('j1_policy'),
                'config',
                'joint_order.yaml',
            ),
        )

        pkl_path = str(self.get_parameter('pkl_path').value)
        rate = float(self.get_parameter('publish_rate_hz').value)
        topic = str(self.get_parameter('motion_cmd_topic').value)
        self.time_scale = float(self.get_parameter('time_scale').value)
        self.settle_hold = float(self.get_parameter('settle_hold_s').value)
        self.ramp = float(self.get_parameter('ramp_s').value)
        self.stand_z = float(self.get_parameter('stand_z_ref').value)
        self.start_time_s = float(self.get_parameter('start_time_s').value)
        cfg_path = str(self.get_parameter('joint_order_config').value)

        with open(cfg_path, 'r') as f:
            cfg = yaml.safe_load(f)
        sim_order = list(cfg['joint_order_policy'])
        default_cfg = cfg['default_dof_pos']
        if isinstance(default_cfg, dict):
            default_arr = np.array([float(default_cfg[n]) for n in sim_order], dtype=np.float32)
        else:
            default_arr = np.array([float(x) for x in default_cfg], dtype=np.float32)

        # Build "stand" mimic_obs: zero root vel + stand_z + flat orientation + default dof_pos
        self.stand_cmd = np.zeros(6 + len(sim_order), dtype=np.float32)
        self.stand_cmd[2] = self.stand_z   # z_ref
        self.stand_cmd[6:] = default_arr   # q_ref

        if not os.path.exists(pkl_path):
            raise FileNotFoundError(f'Motion file not found: {pkl_path}')
        self.clip = MotionClip(pkl_path, sim_order)

        # "First" motion reference for HOLD_FIRST 阶段 (和 MJCF keyframe 对应的同一帧)
        self.motion_first = self.clip.get_mimic_obs(self.start_time_s).astype(np.float32)
        self.get_logger().info(
            f'Using motion start_time={self.start_time_s:.2f}s (frame {int(self.start_time_s * self.clip.fps)}) '
            f'as keyframe reference'
        )

        self.get_logger().info(
            f'Loaded motion: {os.path.basename(pkl_path)}  '
            f'fps={self.clip.fps}  T={self.clip.T}  duration={self.clip.duration:.2f}s'
        )
        self.get_logger().info(
            f'State machine: SETTLE({self.settle_hold:.1f}s, stand z={self.stand_z:.2f}) '
            f'-> RAMP({self.ramp:.1f}s) -> TRACK (time_scale={self.time_scale})'
        )

        # 收敛后的 hold 时长 = settle_hold + ramp (两者都改为同质 "hold motion[0]" 功能)
        self.hold_first_duration = self.settle_hold + self.ramp

        self._pub = self.create_publisher(Float32MultiArray, topic, 1)
        self._t0: Optional[float] = None
        self._last_stage: Optional[str] = None
        self._rate = rate
        # 不要 policy 还没订阅就开始 state machine (否则 HOLD_FIRST 的时钟会在 policy 看不到
        # 消息的情况下空耗, HOLD_FIRST 结束后 policy 才刚好开始订阅, 看到的是 TRACK 中间).
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f'Publishing to {topic} at {rate:.1f} Hz')

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        # 只有当 /motion_cmd 有订阅者 (= policy 在听) 才启动 state machine 时钟,
        # 否则 HOLD_FIRST 会在 policy 还没接入的情况下空耗掉.
        if self._pub.get_subscription_count() < 1:
            # 启动前周期性心跳：发 motion[0] 保持最新消息 (policy 订阅上后能立即收到)
            self._t0 = None
            msg = Float32MultiArray()
            msg.data = self.motion_first.tolist()
            self._pub.publish(msg)
            return
        if self._t0 is None:
            self._t0 = now
            self.get_logger().info(
                'subscribed by policy, starting state machine clock'
            )
        elapsed = now - self._t0

        if elapsed < self.hold_first_duration:
            # HOLD_FIRST: 持续发 motion[0] 作参考。
            # motion[0] 是训练分布内的状态 (训练 _reset_ref_motion 就是把机器人放到这里);
            # 只要 MJCF keyframe 也是 motion[0] 的 qpos, 物理 ≈ 参考, policy 输出应该 ≈ 0 残差.
            stage = self.STAGE_HOLD_FIRST
            cmd = self.motion_first.copy()
        else:
            stage = self.STAGE_TRACK
            # TRACK 从 start_time_s 开始播放 (匹配 keyframe 的帧)
            t_in_clip = self.start_time_s + (elapsed - self.hold_first_duration) * self.time_scale
            cmd = self.clip.get_mimic_obs(t_in_clip).astype(np.float32)

        if stage != self._last_stage:
            self.get_logger().info(f'stage -> {stage}  (elapsed={elapsed:.2f}s)')
            self._last_stage = stage

        msg = Float32MultiArray()
        msg.data = cmd.tolist()
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = MotionReplayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
