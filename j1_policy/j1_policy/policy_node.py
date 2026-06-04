"""50Hz ONNX 策略推理节点 (对齐 TWIST2 `server_low_level_g1_sim.py`).

Subscribes:
    /joint_states        sensor_msgs/JointState    (来自 joint_state_broadcaster)
    /imu                 sensor_msgs/Imu           (来自 j1_mujoco SimulateBridge)
    /motion_cmd          std_msgs/Float32MultiArray  [35]  高层参考指令

Publishes:
    /desired_joint_states sensor_msgs/JointState   [29]  关节位置目标 -> J1WholeBodyController
"""

from __future__ import annotations

import os
import threading
import time
from typing import Optional

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Empty

from .obs_builder import ObsBuilder, quat_to_roll_pitch


class PolicyNode(Node):
    def __init__(self) -> None:
        super().__init__('j1_policy_node')

        # ---------- 参数声明 ----------
        self.declare_parameter('ckpt_path', '/root/j1_ros2_ws/model_2400.onnx')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('policy_rate_hz', 50.0)
        self.declare_parameter('num_dof', 29)
        self.declare_parameter('n_mimic_obs', 35)
        self.declare_parameter('history_len', 10)
        self.declare_parameter('action_scale', 0.5)
        # 训练端 legged_robot.py:132 做的是 clip(raw_a, ±clip_actions/action_scale) = ±10.0
        # J1 config: normalization.clip_actions = 5.0, control.action_scale = 0.5 -> raw 范围 ±10
        self.declare_parameter('action_clip', 10.0)
        self.declare_parameter('ang_vel_scale', 0.25)
        self.declare_parameter('dof_vel_scale', 0.05)
        self.declare_parameter('ankle_indices', [4, 5, 10, 11])
        # default_dof_pos 和 joint_order_policy 从独立 yaml 加载
        self.declare_parameter(
            'joint_order_config',
            os.path.join(
                get_package_share_directory('j1_policy'),
                'config',
                'joint_order.yaml',
            ),
        )
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('motion_cmd_topic', '/motion_cmd')
        self.declare_parameter('desired_joint_states_topic', '/desired_joint_states')
        self.declare_parameter('warmup_steps', 10)
        self.declare_parameter('require_motion_cmd', False)

        ckpt_path = str(self.get_parameter('ckpt_path').value)
        device = str(self.get_parameter('device').value)
        self.policy_rate_hz = float(self.get_parameter('policy_rate_hz').value)
        self.num_dof = int(self.get_parameter('num_dof').value)
        self.n_mimic_obs = int(self.get_parameter('n_mimic_obs').value)
        history_len = int(self.get_parameter('history_len').value)
        self.action_scale = float(self.get_parameter('action_scale').value)
        self.action_clip = float(self.get_parameter('action_clip').value)
        ang_vel_scale = float(self.get_parameter('ang_vel_scale').value)
        dof_vel_scale = float(self.get_parameter('dof_vel_scale').value)
        ankle_indices = list(self.get_parameter('ankle_indices').value)
        self.warmup_steps = int(self.get_parameter('warmup_steps').value)
        self.require_motion_cmd = bool(self.get_parameter('require_motion_cmd').value)

        joint_order_config = str(self.get_parameter('joint_order_config').value)
        self.joint_order_policy, self.default_dof_pos = self._load_joint_order(
            joint_order_config
        )
        assert len(self.joint_order_policy) == self.num_dof

        # ---------- Obs Builder ----------
        self.obs_builder = ObsBuilder(
            num_dof=self.num_dof,
            n_mimic_obs=self.n_mimic_obs,
            history_len=history_len,
            default_dof_pos=self.default_dof_pos,
            ankle_indices=ankle_indices,
            ang_vel_scale=ang_vel_scale,
            dof_vel_scale=dof_vel_scale,
        )
        self.get_logger().info(
            f'Obs builder: num_dof={self.num_dof}, n_mimic_obs={self.n_mimic_obs}, '
            f'history_len={history_len}, total_obs_size={self.obs_builder.total_obs_size}'
        )

        # ---------- 加载 ONNX 策略 ----------
        self._load_onnx_policy(ckpt_path, device)

        # ---------- 传感器数据缓存 ----------
        self._lock = threading.Lock()
        self._latest_joint_state: Optional[JointState] = None
        self._latest_imu: Optional[Imu] = None
        # motion_cmd 默认值：站立（前 6 维全 0 + 29 维 default_dof_pos）
        self._default_motion_cmd = np.concatenate(
            [np.zeros(self.n_mimic_obs - self.num_dof, dtype=np.float32), self.default_dof_pos]
        ).astype(np.float32)
        self._latest_motion_cmd: np.ndarray = self._default_motion_cmd.copy()
        self._motion_cmd_received = False

        # /joint_states 里关节名 -> policy 顺序的 gather 索引
        # 只在第一次收到 JointState 时构建
        self._js_name_to_idx: Optional[dict[str, int]] = None
        self._js_gather_idx: Optional[np.ndarray] = None

        # ---------- ROS 通信 ----------
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            JointState,
            str(self.get_parameter('joint_states_topic').value),
            self._js_cb,
            sensor_qos,
        )
        self.create_subscription(
            Imu,
            str(self.get_parameter('imu_topic').value),
            self._imu_cb,
            sensor_qos,
        )
        self.create_subscription(
            Float32MultiArray,
            str(self.get_parameter('motion_cmd_topic').value),
            self._cmd_cb,
            cmd_qos,
        )

        self.desired_pub = self.create_publisher(
            JointState,
            str(self.get_parameter('desired_joint_states_topic').value),
            cmd_qos,
        )

        self._step_count = 0
        self._last_log_t = time.time()
        self._log_interval = 2.0

        # ============ 启动协同 (startup orchestration) ============
        # 架构原则: MuJoCo 默认暂停, 控制链路完全就绪后才 unpause.
        # 我们分阶段等待:
        #
        #   [PHASE_WAIT_CTRL]   轮询 /controller_manager/list_controllers 直到
        #                       j1_whole_body_controller AND joint_state_broadcaster
        #                       都处于 'active' 状态.
        #                       (注意必须等两个都 active, 否则 broadcaster 慢的时候
        #                       MuJoCo unpause 后没有 /joint_states, WBC 没有目标,
        #                       只剩阻尼扶不住倒立摆, 机器人倒下)
        #   [PHASE_UNPAUSE]     call /unpause_physics 让 MuJoCo 物理开始运行.
        #   [PHASE_WAIT_SENSOR] 等 /joint_states 和 /imu 都至少收到一条真实消息.
        #   [PHASE_RUN]         启动 50Hz inference timer.
        self.declare_parameter('required_controllers',
                               ['j1_whole_body_controller', 'joint_state_broadcaster'])
        self.declare_parameter('wait_for_wbc_timeout_s', 60.0)
        self.declare_parameter('controller_manager_node', '/controller_manager')
        self.declare_parameter('wbc_controller_name', 'j1_whole_body_controller')
        self.declare_parameter('unpause_service', '/unpause_physics')
        self.declare_parameter('auto_unpause', True)

        self._wait_timeout = float(self.get_parameter('wait_for_wbc_timeout_s').value)
        self._cm_name = str(self.get_parameter('controller_manager_node').value).rstrip('/')
        self._wbc_name = str(self.get_parameter('wbc_controller_name').value)
        self._unpause_service_name = str(self.get_parameter('unpause_service').value)
        self._auto_unpause = bool(self.get_parameter('auto_unpause').value)
        self._required_controllers = [
            str(n) for n in list(self.get_parameter('required_controllers').value)
        ]

        self._list_ctrl_client = self.create_client(
            ListControllers, f'{self._cm_name}/list_controllers'
        )
        self._unpause_client = self.create_client(Empty, self._unpause_service_name)

        self._startup_phase = 'WAIT_CTRL'
        self._pending_list_call = None  # track in-flight async service call
        self._pending_unpause_call = None
        self._unpause_called = False
        self._readiness_t0 = time.time()
        self._readiness_timer = self.create_timer(0.5, self._check_readiness)
        self._inference_timer = None

        self.get_logger().info(
            f'PolicyNode loaded. Startup phases: WAIT_CTRL({self._required_controllers}) '
            f'-> UNPAUSE -> WAIT_SENSOR -> RUN. (timeout per phase 总 {self._wait_timeout:.0f}s)'
        )

    # ---------------- startup orchestration ----------------
    def _check_readiness(self) -> None:
        elapsed = time.time() - self._readiness_t0

        if elapsed >= self._wait_timeout:
            self.get_logger().error(
                f'Readiness timeout at phase {self._startup_phase} ({elapsed:.0f}s). '
                f'Starting inference anyway; expect garbage output.'
            )
            self._start_inference_timer(elapsed)
            return

        if self._startup_phase == 'WAIT_CTRL':
            self._poll_ctrl_state(elapsed)
            return
        if self._startup_phase == 'UNPAUSE':
            self._poll_unpause(elapsed)
            return
        if self._startup_phase == 'WAIT_SENSOR':
            if self._latest_joint_state is not None and self._latest_imu is not None:
                self.get_logger().info(
                    f'First sensor msgs received at t+{elapsed:.1f}s '
                    f'(joint_state.name[0]={self._latest_joint_state.name[0] if self._latest_joint_state.name else "?"}). '
                    f'Starting inference.'
                )
                self._start_inference_timer(elapsed)
            elif int(elapsed) % 2 == 0 and elapsed % 1.0 < 0.5:
                self.get_logger().info(
                    f'  [WAIT_SENSOR] js={self._latest_joint_state is not None} imu={self._latest_imu is not None}',
                    throttle_duration_sec=1.9,
                )
            return

    def _poll_ctrl_state(self, elapsed: float) -> None:
        """Poll /controller_manager/list_controllers: 等所有 required_controllers 都 active."""
        if not self._list_ctrl_client.service_is_ready():
            self.get_logger().info(
                f'  [WAIT_CTRL] controller_manager service not yet available (t+{elapsed:.1f}s)',
                throttle_duration_sec=1.9,
            )
            return
        if self._pending_list_call is None:
            req = ListControllers.Request()
            self._pending_list_call = self._list_ctrl_client.call_async(req)
            self._pending_list_call.add_done_callback(self._on_list_controllers_done)

    def _on_list_controllers_done(self, future) -> None:
        self._pending_list_call = None
        try:
            resp = future.result()
        except Exception as e:
            self.get_logger().warn(f'list_controllers failed: {e!r}')
            return
        states = {c.name: c.state for c in resp.controller}
        missing = []
        inactive = []
        for name in self._required_controllers:
            st = states.get(name)
            if st is None:
                missing.append(name)
            elif st != 'active':
                inactive.append(f'{name}:{st}')
        if not missing and not inactive:
            self.get_logger().info(
                f'[WAIT_CTRL] all required controllers ACTIVE: {self._required_controllers} -> UNPAUSE'
            )
            self._startup_phase = 'UNPAUSE'
            return
        self.get_logger().info(
            f'  [WAIT_CTRL] missing={missing} inactive={inactive} '
            f'(have {len(resp.controller)} controllers total)',
            throttle_duration_sec=1.9,
        )

    def _poll_unpause(self, elapsed: float) -> None:
        if not self._auto_unpause:
            self.get_logger().info('[UNPAUSE] skipping (auto_unpause=false), proceed to WAIT_SENSOR')
            self._startup_phase = 'WAIT_SENSOR'
            return
        if not self._unpause_client.service_is_ready():
            self.get_logger().info(
                f'  [UNPAUSE] service {self._unpause_service_name} not yet available',
                throttle_duration_sec=1.9,
            )
            return
        if self._unpause_called:
            # Give MuJoCo a beat to start publishing before proceeding
            self.get_logger().info('[UNPAUSE] done -> WAIT_SENSOR')
            self._startup_phase = 'WAIT_SENSOR'
            return
        self._pending_unpause_call = self._unpause_client.call_async(Empty.Request())
        self._unpause_called = True
        self.get_logger().info(f'[UNPAUSE] called {self._unpause_service_name} service')

    def _start_inference_timer(self, elapsed: float) -> None:
        self._startup_phase = 'RUN'
        self._readiness_timer.cancel()
        self._inference_timer = self.create_timer(1.0 / self.policy_rate_hz, self._step)
        self.get_logger().info(
            f'[RUN] inference timer started at t+{elapsed:.1f}s, rate={self.policy_rate_hz:.0f}Hz'
        )

    # ---------------------------------------------------------------
    # 初始化辅助
    # ---------------------------------------------------------------
    def _load_joint_order(self, path: str) -> tuple[list[str], np.ndarray]:
        with open(path, 'r') as f:
            cfg = yaml.safe_load(f)
        order = list(cfg['joint_order_policy'])
        default = cfg['default_dof_pos']
        if isinstance(default, dict):
            default_arr = np.array([float(default[name]) for name in order], dtype=np.float32)
        else:
            default_arr = np.array([float(x) for x in default], dtype=np.float32)
        assert default_arr.shape == (len(order),)
        return order, default_arr

    def _load_onnx_policy(self, ckpt_path: str, device: str) -> None:
        try:
            import onnxruntime as ort
        except ImportError as e:
            raise RuntimeError(
                'onnxruntime 未安装，请 `pip install onnxruntime` 或 `pip install onnxruntime-gpu`'
            ) from e

        if not os.path.exists(ckpt_path):
            raise FileNotFoundError(f'ONNX 模型文件不存在: {ckpt_path}')

        providers = []
        available = ort.get_available_providers()
        if device.startswith('cuda') and 'CUDAExecutionProvider' in available:
            providers.append('CUDAExecutionProvider')
        providers.append('CPUExecutionProvider')

        self._session = ort.InferenceSession(ckpt_path, providers=providers)
        self._input_name = self._session.get_inputs()[0].name
        in_shape = self._session.get_inputs()[0].shape
        out_shape = self._session.get_outputs()[0].shape
        self.get_logger().info(
            f'ONNX loaded: providers={self._session.get_providers()}, '
            f'input={self._input_name}{in_shape}, output{out_shape}'
        )

    # ---------------------------------------------------------------
    # 订阅回调
    # ---------------------------------------------------------------
    def _js_cb(self, msg: JointState) -> None:
        with self._lock:
            self._latest_joint_state = msg

    def _imu_cb(self, msg: Imu) -> None:
        with self._lock:
            self._latest_imu = msg

    def _cmd_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) != self.n_mimic_obs:
            self.get_logger().warn(
                f'/motion_cmd 维度错误: 期望 {self.n_mimic_obs}, 收到 {len(msg.data)}，忽略'
            )
            return
        with self._lock:
            self._latest_motion_cmd = np.asarray(msg.data, dtype=np.float32)
            self._motion_cmd_received = True

    # ---------------------------------------------------------------
    # 主定时器步
    # ---------------------------------------------------------------
    def _step(self) -> None:
        try:
            self._step_impl()
        except Exception as e:
            self.get_logger().error(f'policy step 异常: {e!r}')

    def _step_impl(self) -> None:
        with self._lock:
            js = self._latest_joint_state
            imu = self._latest_imu
            motion_cmd = self._latest_motion_cmd.copy()
            cmd_received = self._motion_cmd_received

        if js is None or imu is None:
            return
        if self.require_motion_cmd and not cmd_received:
            return

        # ---------- 从 JointState 取 dof_pos / dof_vel，按 policy 顺序重排 ----------
        if self._js_gather_idx is None or list(js.name) != list(
            getattr(self, '_last_js_name', [])
        ):
            self._last_js_name = list(js.name)
            name_to_idx = {n: i for i, n in enumerate(js.name)}
            missing = [n for n in self.joint_order_policy if n not in name_to_idx]
            if missing:
                self.get_logger().warn(
                    f'/joint_states 缺少以下关节，等待：{missing}', throttle_duration_sec=2.0
                )
                return
            self._js_gather_idx = np.array(
                [name_to_idx[n] for n in self.joint_order_policy], dtype=np.int64
            )

        if len(js.position) < len(self.joint_order_policy) or len(js.velocity) < len(
            self.joint_order_policy
        ):
            return

        pos_raw = np.asarray(js.position, dtype=np.float32)
        vel_raw = np.asarray(js.velocity, dtype=np.float32)
        dof_pos = pos_raw[self._js_gather_idx]
        dof_vel = vel_raw[self._js_gather_idx]

        # ---------- IMU ----------
        q = imu.orientation
        roll, pitch = quat_to_roll_pitch(q.w, q.x, q.y, q.z)
        ang_vel = np.array(
            [imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z],
            dtype=np.float32,
        )

        # ---------- 组 obs ----------
        obs_buf, obs_full = self.obs_builder.build_obs(
            ang_vel=ang_vel,
            roll=roll,
            pitch=pitch,
            dof_pos=dof_pos,
            dof_vel=dof_vel,
            motion_cmd=motion_cmd,
        )

        # ---------- ONNX 推理 ----------
        obs_np = obs_buf.astype(np.float32).reshape(1, -1)
        outputs = self._session.run(None, {self._input_name: obs_np})
        raw_action = np.asarray(outputs[0], dtype=np.float32).squeeze()
        if raw_action.shape != (self.num_dof,):
            self.get_logger().error(
                f'策略输出形状异常: {raw_action.shape}, 期望 ({self.num_dof},)'
            )
            return

        # ---------- 动作后处理 ----------
        # 训练端 action_history_buf 存的是"raw 未 clip"的策略输出 (legged_robot.py:120)，
        # self.actions (用于 PD) 是 clip 后的。所以 last_action (obs 里) 用 raw，
        # 发给 WBC 的目标用 clip 后的。
        raw_for_history = raw_action.astype(np.float32)
        action_clipped = np.clip(raw_action, -self.action_clip, self.action_clip)
        target_dof_pos = action_clipped * self.action_scale + self.default_dof_pos

        # ---------- Warmup：前 N 步不发，避免 history 全零引入跳变 ----------
        self._step_count += 1
        if self._step_count <= self.warmup_steps:
            # 仍然推进历史，让策略内部状态热起来
            self.obs_builder.push_history(obs_full)
            self.obs_builder.set_last_action(raw_for_history)
            return

        # ---------- 发布目标位置 ----------
        self._publish_target(target_dof_pos)

        # ---------- 更新历史 / last_action ----------
        self.obs_builder.push_history(obs_full)
        self.obs_builder.set_last_action(raw_for_history)

        # 周期性日志
        now = time.time()
        if now - self._last_log_t >= self._log_interval:
            self._last_log_t = now
            self.get_logger().info(
                f'step={self._step_count}, |a_clip|_max={float(np.abs(action_clipped).max()):.3f}, '
                f'|raw_a|_max={float(np.abs(raw_action).max()):.3f}, cmd_received={cmd_received}'
            )

    def _publish_target(self, target_dof_pos: np.ndarray) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_order_policy)
        msg.position = target_dof_pos.astype(np.float64).tolist()
        # velocity / effort 不填（WBC 只用 position）
        self.desired_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = PolicyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
