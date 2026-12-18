# 一帧图像中能量机关的全部观测结果

std_msgs/Header header

TargetObservation[] targets

uint8 pending_count
uint8 active_count

# 估计的旋转盘角度（rad，mod 72°；仅用于可视化 5 个靶位，不参与控制）
float32 hub_angle_est
bool    hub_angle_valid

# 当前待激活靶的旋转角速度估计（rad/s），由视觉连续帧估计
float32 omega
bool    omega_valid
