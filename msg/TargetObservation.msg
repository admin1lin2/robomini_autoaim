# 单个能量机关靶的视觉观测结果（相机图像 -> 灯条检测 -> 位姿解算）
#
# state          : 0=off（未点亮/未选中）, 1=pending（待激活）, 2=active（已激活）
# bar_count      : 本帧检测到的灯条数量（pending 正常为 4，active 正常为 2）
# center_u/v     : 靶面中心在图像中的像素坐标（灯条中心均值）
# world_x/y/z    : 解算得到的靶面中心世界坐标（m）
# normal_x/y/z   : 靶面法向（指向本方发射架）
# theta          : 靶心在能量机关旋转圆上的极角（rad, atan2(dz-hub_z, dx-hub_x)）
# distance       : 靶心到相机光心的距离（m）
# reproj_error   : 圆约束位姿解算的灯条中心重投影 RMS 误差（px）
# pnp_*          : 独立 PnP（IPPE + LM）解算的靶心世界坐标与重投影误差（px），
#                  未执行/失败时 pnp_valid=false
# pose_delta     : PnP 与圆约束位姿的靶心距离差（m）

std_msgs/Header header

uint8 STATE_OFF=0
uint8 STATE_PENDING=1
uint8 STATE_ACTIVE=2

uint8 state
uint8 bar_count

float32 center_u
float32 center_v

float32 world_x
float32 world_y
float32 world_z

float32 normal_x
float32 normal_y
float32 normal_z

float32 theta
float32 distance

float32 reproj_error

bool    pnp_valid
float32 pnp_x
float32 pnp_y
float32 pnp_z
float32 pnp_error

float32 pose_delta
