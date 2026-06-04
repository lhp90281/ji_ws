"""TWIST2-style observation builder for the J1 humanoid low-level policy.

复刻 legged_gym 里 `J1MimicStuCfg` 的观测结构：

  n_mimic_obs_single = 6 + 29 = 35              # [root_vel_xy, root_z, roll/pitch, yaw_ang_vel, q_ref]
  n_mimic_obs        = 1 * 35 = 35              # tar_motion_steps = [1]
  n_proprio          = 3 + 2 + 3 * 29 = 92      # [ang_vel*0.25, roll/pitch, dof_pos-default,
                                                #  dof_vel*0.05 (ankle zeroed), last_action]
  n_obs_single       = 35 + 92 = 127
  num_observations   = 127 * (history_len + 1) = 127 * 11 = 1397

输出 1D float32 numpy array，直接喂给 onnxruntime。
"""

from __future__ import annotations

from collections import deque

import numpy as np


def quat_to_roll_pitch(w: float, x: float, y: float, z: float) -> tuple[float, float]:
    """四元数 (w, x, y, z) -> (roll, pitch)。和 TWIST2 `quatToEuler` 等价的前两维。"""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = float(np.arctan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = float(np.arcsin(sinp))
    return roll, pitch


class ObsBuilder:
    """组装策略观测、维护历史缓冲。线程不安全，仅在 timer 线程调用。"""

    def __init__(
        self,
        num_dof: int,
        n_mimic_obs: int,
        history_len: int,
        default_dof_pos: np.ndarray,
        ankle_indices: list[int],
        ang_vel_scale: float = 0.25,
        dof_vel_scale: float = 0.05,
    ) -> None:
        assert default_dof_pos.shape == (num_dof,), default_dof_pos.shape
        self.num_dof = num_dof
        self.n_mimic_obs = n_mimic_obs
        self.history_len = history_len
        self.default_dof_pos = default_dof_pos.astype(np.float32)
        self.ankle_indices = list(ankle_indices)
        self.ang_vel_scale = float(ang_vel_scale)
        self.dof_vel_scale = float(dof_vel_scale)

        self.n_proprio = 3 + 2 + 3 * num_dof
        self.n_obs_single = self.n_mimic_obs + self.n_proprio
        self.total_obs_size = self.n_obs_single * (history_len + 1)

        self.last_action = np.zeros(num_dof, dtype=np.float32)
        self._history: deque[np.ndarray] = deque(maxlen=history_len)
        self.reset()

    def reset(self) -> None:
        """重置历史缓冲和 last_action。启动/异常恢复时调用。"""
        self.last_action[:] = 0.0
        self._history.clear()
        for _ in range(self.history_len):
            self._history.append(np.zeros(self.n_obs_single, dtype=np.float32))
        self._history_primed = False  # 在首次真实 obs 到来后用它填充历史 (匹配训练 reset)

    def build_proprio(
        self,
        ang_vel: np.ndarray,
        roll: float,
        pitch: float,
        dof_pos: np.ndarray,
        dof_vel: np.ndarray,
    ) -> np.ndarray:
        """组 92 维本体感觉向量。DOF 顺序必须和 default_dof_pos 一致 (policy 顺序)。"""
        assert ang_vel.shape == (3,)
        assert dof_pos.shape == (self.num_dof,)
        assert dof_vel.shape == (self.num_dof,)

        dof_vel_zeroed = dof_vel.astype(np.float32).copy()
        for idx in self.ankle_indices:
            dof_vel_zeroed[idx] = 0.0

        return np.concatenate(
            [
                ang_vel.astype(np.float32) * self.ang_vel_scale,
                np.array([roll, pitch], dtype=np.float32),
                dof_pos.astype(np.float32) - self.default_dof_pos,
                dof_vel_zeroed * self.dof_vel_scale,
                self.last_action,
            ]
        ).astype(np.float32)

    def build_obs(
        self,
        ang_vel: np.ndarray,
        roll: float,
        pitch: float,
        dof_pos: np.ndarray,
        dof_vel: np.ndarray,
        motion_cmd: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """组完整 obs_buf (shape = (total_obs_size,))。返回 (obs_buf, obs_full)。

        `obs_full` 用来在推理后 append 到 history；调用方不需要自己 append，
        请用 `push_history(obs_full)` 在动作拿到后再 push，语义和 legged_gym 对齐
        （历史代表 "过去的 obs_full"，不含当前帧）。
        """
        assert motion_cmd.shape == (self.n_mimic_obs,), motion_cmd.shape

        obs_proprio = self.build_proprio(ang_vel, roll, pitch, dof_pos, dof_vel)
        obs_full = np.concatenate([motion_cmd.astype(np.float32), obs_proprio])

        hist_flat = np.concatenate(list(self._history))
        obs_buf = np.concatenate([obs_full, hist_flat]).astype(np.float32)
        assert obs_buf.shape == (self.total_obs_size,), (
            obs_buf.shape,
            self.total_obs_size,
        )
        return obs_buf, obs_full

    def push_history(self, obs_full: np.ndarray) -> None:
        # 首次被调用时, 将整个历史缓冲填充为当前 obs_full (匹配训练 reset_idx 行为:
        # obs_history_buf[reset_indices] = obs_buf[reset_indices].unsqueeze(1).expand(..., history_len, ...))
        # 后续帧则正常追加 (左移 + append right).
        if not getattr(self, '_history_primed', False):
            obs_full_f32 = obs_full.astype(np.float32)
            self._history.clear()
            for _ in range(self.history_len):
                self._history.append(obs_full_f32.copy())
            self._history_primed = True
        else:
            self._history.append(obs_full.astype(np.float32))

    def set_last_action(self, action: np.ndarray) -> None:
        assert action.shape == (self.num_dof,), action.shape
        self.last_action[:] = action.astype(np.float32)
