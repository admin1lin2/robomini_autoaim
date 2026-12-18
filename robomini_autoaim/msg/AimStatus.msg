# 自瞄控制状态（调试/可视化用）

std_msgs/Header header

string state            # ACQUIRE / TRACK / FIRE / VERIFY
bool   has_target

float32 current_yaw     # 云台实测偏航（rad）
float32 current_pitch   # 云台实测俯仰（rad）
float32 target_yaw      # 解算的目标偏航（rad）
float32 target_pitch    # 解算的目标俯仰（rad）
float32 yaw_error       # target_yaw - current_yaw（rad）
float32 pitch_error     # target_pitch - current_pitch（rad）

float32 target_theta    # 仅 HUD：由 PnP 靶心世界坐标反算的极角（rad，不参与控制）
float32 distance        # 弹道解算使用的水平距离（m）
float32 flight_time     # 弹丸飞行时间（s）
float32 omega           # 仅 HUD：由靶心世界速度换算的角速度（rad/s，不参与控制）

float32 pixel_u          # 待激活靶中心像素
float32 pixel_v
float32 pixel_v_des      # 期望瞄准像素 v
float32 lead_yaw         # 提前量（rad）
float32 lead_pitch
bool   firing           # 本帧是否下发开火
uint32 shots_total      # 本局累计发弹数（来自云台反馈）
uint32 shots_target     # 当前靶已发弹数
uint32 hits             # 本节点通过视觉确认的有效命中次数

string referee_mode     # 裁判模式（仅显示，不参与控制）
string referee_score    # 裁判比分（仅显示，不参与控制）
