# 力位混合控制指令 (Position-Torque Hybrid Control Command)
# 包含5个控制参数，模拟真实电机控制板的接口
# 
# 控制公式: tau = tau_ff + kp * (q_des - q_real) + kd * (dq_des - dq_real)

# 关节名称列表
string[] name

# 期望位置 (rad)
float64[] q_des

# 期望速度 (rad/s)
float64[] dq_des

# 前馈力矩 (Nm)
float64[] tau_ff

# 位置增益 (Nm/rad)
float64[] kp

# 速度增益 (Nm*s/rad)
float64[] kd
