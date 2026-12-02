// =============================================================================
//  aim_controller.hpp — 自瞄控制器
//
//  职责：
//    1. 从视觉位姿结果中选择当前唯一的“待激活”靶（pending）；
//    2. 估计靶的角速度、判断目标切换、维护当前靶的射击状态；
//    3. 解算弹道/提前量，生成云台 yaw/pitch 指令与速度前馈；
//    4. 通过“停稳再更新 + 指令平滑 + 死区”抑制云台抖动与图像时延振荡；
//    5. 给出开火门控（FIRE/TRACK）与命中确认统计。
//
//  设计说明：
//    * 控制器只依赖视觉结果（TargetSolution）与云台反馈，不依赖裁判状态；
//    * 静止靶与运动靶采用两套略有差异的瞄准策略：
//        - 静止靶：世界坐标弹道解算 + 云台停稳后更新，精度最高；
//        - 运动靶：yaw 用像素误差视觉伺服，pitch 用“预测目标位置 + 世界弹道”
//          以消除垂直方向的像素伺服过冲；
//    * 所有云台指令都经过一阶平滑 + 速度/加速度限幅 + 死区，避免抖动。
// =============================================================================
#pragma once

#include <cstdint>
#include <deque>
#include <utility>
#include <string>
#include <vector>

#include "robomini_autoaim/common.hpp"
#include "robomini_autoaim/kinematics.hpp"
#include "robomini_autoaim/pose_solver.hpp"

namespace robomini_autoaim
{

/**
 * @brief 自瞄控制参数（由 ROS 参数加载，实车可按标定结果调整）。
 *
 * 角度单位：rad（字段名带 Deg 的除外）；长度单位：m。
 */
struct AimParams
{
  /// 是否允许开火（false 时只识别/显示/跟踪，用于调试与展示视频）。
  bool enableFire = true;

  /// 是否启用运动提前量（用云台实测角速度补偿弹丸飞行时间内的目标位移）。
  bool lead = true;

  /// 图像/处理/伺服额外延迟补偿（s）。
  double latency = 0.04;

  /// 静止靶：枪管实际角与指令角的允许偏差（deg）。
  double fireToleranceDeg = 0.7;

  /// 运动靶：枪管实际角与指令角的允许偏差（deg）。
  double fireToleranceMovingDeg = 2.2;

  /// 静止靶：目标偏离期望瞄准像素的容差（px）。
  double firePixelTolerance = 15.0;

  /// 运动靶：目标偏离期望瞄准像素（扣除提前量残差）的容差（px）。
  double firePixelToleranceMoving = 45.0;

  /// 静止靶云台指令最大角速度（rad/s）。
  double maxCmdRate = 1.2;

  /// 运动靶云台指令最大角速度（rad/s）。
  double maxCmdRateMoving = 1.8;

  /// 云台指令死区（deg）：小于该角度差的更新被忽略，避免零漂式微抖。
  double cmdDeadbandDeg = 0.15;

  /// 云台指令一阶平滑时间常数（s）：越小越灵敏，越大越稳。
  double cmdTimeConstant = 0.10;

  /// 云台指令角加速度上限（rad/s²）：限制启停的冲击。
  double cmdMaxAccel = 5.0;

  /// 单个待激活靶最多允许发射的弹丸数。
  int maxShotsPerTarget = 4;

  /// 是否单发点射：每次满足开火条件只发 1 颗，等待冷却后再决定下一发。
  bool singleShot = true;

  /// 单发点射冷却时间（s）：覆盖弹丸飞行 + 裁判判定 + 视觉确认。
  double shotCooldown = 1.00;

  /// 连续稳定瞄准实际描点的帧数（达到后才允许开火）。
  int fireStableFrames = 10;

  /// 待激活靶切换前停止开火的时间（s）。
  double switchGuard = 2.7;

  /// 低于该角速度视为静止靶（rad/s）。
  double staticOmega = 0.12;

  /// 仅当位姿重投影误差低于该值时才更新角速度（px）。
  double maxReprojOmega = 8.0;

  /// 标定补偿：yaw 零位（deg）。
  double yawOffsetDeg = 0.0;

  /// 标定补偿：pitch 零位（deg）。
  double pitchOffsetDeg = 0.0;

  /// 无目标时的搜索俯仰（rad）。
  double acquirePitch = 0.30;

  /// 无目标 2 s 后的小幅扫描：偏航幅度（rad）。
  double scanYawAmp = 0.10;

  /// 无目标 2 s 后的小幅扫描：偏航角频率（rad/s）。
  double scanYawRate = 0.9;

  /// 无目标 2 s 后的小幅扫描：俯仰幅度（rad）。
  double scanPitchAmp = 0.08;

  /// 无目标 2 s 后的小幅扫描：俯仰角频率（rad/s）。
  double scanPitchRate = 0.55;
};

/**
 * @brief 来自 /gimbal_to_vision 的云台反馈（由 ROS 节点填充）。
 *
 * yaw/pitch 为图像时刻的云台关节角（节点用 IMU/历史样本做过时延补偿），
 * yawVel/pitchVel 为 gz 状态反馈的关节角速度，bulletCount 为累计发弹数。
 */
struct GimbalFeedback
{
  bool valid = false;          ///< 反馈是否有效
  double yaw = 0.0;            ///< 图像时刻云台偏航角（rad）
  double pitch = 0.0;          ///< 图像时刻云台俯仰角（rad）
  double yawVel = 0.0;         ///< 云台偏航角速度（rad/s）
  double pitchVel = 0.0;       ///< 云台俯仰角速度（rad/s）
  uint16_t bulletCount = 0;    ///< 累计发弹数（uint16，会回绕）
};

/**
 * @brief 控制器每帧的输出：云台指令、开火标志、调试信息。
 */
struct AimDecision
{
  int mode = 1;                ///< 0/1/2，语义与 VisionToGimbal.mode 相同
  bool hasTarget = false;      ///< 本帧是否存在待激活靶
  bool fire = false;           ///< 本帧是否开火
  double yaw = 0.0;            ///< 云台偏航指令（rad）
  double pitch = 0.0;          ///< 云台俯仰指令（rad）
  double yawVel = 0.0;         ///< 偏航速度前馈（rad/s）
  double pitchVel = 0.0;       ///< 俯仰速度前馈（rad/s）

  double targetTheta = 0.0;    ///< 待激活靶在旋转圆上的极角（rad）
  double eu = 0.0;             ///< 目标中心相对期望瞄准点的像素 u 误差
  double ev = 0.0;             ///< 目标中心相对期望瞄准点的像素 v 误差
  double vDes = 0.0;           ///< 期望瞄准像素 v
  double leadYaw = 0.0;        ///< 偏航提前量（rad）
  double leadPitch = 0.0;      ///< 俯仰提前量（rad）
  double distance = 0.0;       ///< 目标距离（m）
  double flightTime = 0.0;     ///< 弹丸飞行时间（s）
  double predLead = 0.0;       ///< 预测点/瞄准使用的提前时间（s，含图像时延）
  double omega = 0.0;          ///< 目标角速度估计（rad/s）
  double yawAcc = 0.0;         ///< 偏航角加速度（rad/s²）
  double pitchAcc = 0.0;       ///< 俯仰角加速度（rad/s²）
  double predU = 0.0;          ///< 预测落点像素 u
  double predV = 0.0;          ///< 预测落点像素 v
  double aimU = 0.0;           ///< 实际描点（相机光轴）像素 u
  double aimV = 0.0;           ///< 实际描点（相机光轴）像素 v
  double expU = 0.0;           ///< 目标 yaw/pitch 下的实际落点像素 u
  double expV = 0.0;           ///< 目标 yaw/pitch 下的实际落点像素 v
  int alignedFrames = 0;       ///< 已连续稳定对准的帧数
  std::string state = "ACQUIRE";  ///< ACQUIRE / TRACK / FIRE

  TargetSolution target;       ///< 本帧选中的待激活靶位姿结果（调试用）
};

/**
 * @brief 能量机关自瞄控制器。
 *
 * 线程模型：非线程安全，所有接口应在同一个 ROS executor 线程中调用。
 * 典型用法：
 * @code
 *   AimController ctrl(params, geom);
 *   ctrl.setCamera(cam);
 *   auto decision = ctrl.update(solutions, image_stamp, dt, image_age, feedback);
 *   publishVisionToGimbal(decision);
 * @endcode
 */
class AimController
{
public:
  /**
   * @brief 构造控制器。
   * @param params 控制参数
   * @param geom   发射架/能量机关几何参数
   */
  AimController(const AimParams &params, const LauncherGeometry &geom);

  /**
   * @brief 更新控制参数（运行期可动态调整）。
   * @param params 新参数
   */
  void setParams(const AimParams &params) { params_ = params; }

  /**
   * @brief 更新发射架几何参数（切换红/蓝方或重新标定后调用）。
   * @param geom 新几何参数
   */
  void setGeometry(const LauncherGeometry &geom) { geom_ = geom; }

  /**
   * @brief 更新相机内参。
   * @param cam 相机内参
   */
  void setCamera(const CameraIntrinsics &cam) { cam_ = cam; }

  /**
   * @brief 读取当前控制参数。
   * @return 参数常量引用
   */
  const AimParams &params() const { return params_; }

  /**
   * @brief 每帧更新一次控制器。
   * @param targets  本帧所有待激活靶的位姿解算结果（通常 0 或 1 个）
   * @param t        本帧图像对应的仿真时刻（s）
   * @param dt       距上一帧的时间（s）
   * @param imageAge 图像采集到当前处理时刻的时延（s）
   * @param gimbal   图像时刻的云台反馈
   * @return 云台指令、开火标志与调试信息
   */
  AimDecision update(const std::vector<TargetSolution> &targets,
                     double t,
                     double dt,
                     double imageAge,
                     const GimbalFeedback &gimbal
                    );

  /**
   * @brief 复位全部内部状态（切换场地/重开一局时调用）。
   *
   * 会清空目标跟踪、角速度估计、发弹/命中计数、云台指令平滑状态。
   */
  void reset();

  /** @brief 视觉确认的累计命中数。 */
  uint32_t hits() const { return hits_; }

  /** @brief 累计发弹数（来自云台反馈 bullet_count）。 */
  uint32_t shotsTotal() const { return shotsTotal_; }

  /** @brief 当前靶已发弹数。 */
  uint32_t shotsTarget() const { return shotsTarget_; }

private:
  /**
   * @brief 判断新角度是否偏离预测值超过门限（用于目标切换检测）。
   * @param theta     当前测量角度（rad）
   * @param predicted 预测角度（rad）
   * @param gate      门限（rad）
   * @return true 表示可视为新目标
   */
  static bool isNewTargetAngle(double theta, double predicted, double gate);

  /**
   * @brief 云台指令整形：死区 + 一阶平滑 + 速度/加速度限幅。
   *
   * 该函数是抑制云台抖动的核心：
   *   * 误差小于死区且指令速度很小时保持不动；
   *   * 期望速度 = 误差 / 时间常数，并限制到 maxRate；
   *   * 指令速度按 maxAccel 限幅后积分得到新指令角。
   *
   * @param desiredYaw   期望偏航角（rad）
   * @param desiredPitch 期望俯仰角（rad）
   * @param dt           控制周期（s）
   * @param maxRate      最大指令角速度（rad/s）
   * @param allowUpdate  false 时只做减速/保持，不跟踪新目标（用于“停稳再更新”）
   */
  void updateShapedCommand(double desiredYaw, double desiredPitch, double dt,
                           double maxRate, bool allowUpdate);

  AimParams params_;            ///< 控制参数
  LauncherGeometry geom_;       ///< 发射架/能量机关几何
  CameraIntrinsics cam_;        ///< 相机内参

  // ---- 目标跟踪 / 角速度估计 ----
  bool havePrevPending_ = false;   ///< 上一帧是否有待激活靶
  double prevTheta_ = 0.0;         ///< 上一帧靶极角（rad）
  double prevT_ = 0.0;             ///< 上一帧时刻（s）
  cv::Point2f prevPendingPx_{0.0f, 0.0f};  ///< 上一帧靶中心像素
  double lastSeenT_ = -1.0;        ///< 最近一次看到靶的时刻（s）
  double omega_ = 0.0;             ///< 能量机关角速度估计（rad/s）
  bool omegaValid_ = false;        ///< 角速度估计是否有效
  double lastOmegaT_ = -1.0;       ///< 最近一次角速度更新的时刻（s）

  // ---- 靶世界位置/速度的稳定估计（避免云台晃动经位姿反馈到预测点） ----
  bool haveThetaEst_ = false;      ///< 是否已初始化稳定极角估计
  double thetaEst_ = 0.0;          ///< 稳定极角估计（rad，按角速度外推，缓慢修正）
  double omegaEst_ = 0.0;          ///< 稳定角速度估计（rad/s）
  double thetaEstT_ = 0.0;         ///< 稳定极角估计的更新时间（s）
  std::deque<std::pair<double, double>> thetaHist_;  ///< 位姿可信时的 (t, theta) 采样
  double lastThetaRegressT_ = -1.0; ///< 上次角速度回归时刻

  // ---- 当前靶射击管理 ----
  double targetStartT_ = 0.0;      ///< 当前靶首次被看到的时刻（s）
  int alignedFrames_ = 0;          ///< 连续满足开火条件的帧数
  int shotsTarget_ = 0;            ///< 当前靶已发弹数
  uint32_t shotsTotal_ = 0;        ///< 累计发弹数
  uint32_t hits_ = 0;              ///< 视觉确认命中数
  bool haveBulletCount_ = false;   ///< 是否已初始化累计发弹数
  uint16_t lastBulletCount_ = 0;   ///< 上一帧累计发弹数

  // ---- 搜索与云台指令整形 ----
  double scanT_ = 0.0;             ///< 搜索计时（s）
  double acquireStartT_ = 0.0;     ///< 进入 ACQUIRE 的时刻；0 表示尚未进入
  double lastCmdYaw_ = 0.0;        ///< 整形后的偏航指令（rad）
  double lastCmdPitch_ = 0.0;      ///< 整形后的俯仰指令（rad）
  double cmdVelYaw_ = 0.0;         ///< 整形后的偏航指令角速度（rad/s）
  double cmdVelPitch_ = 0.0;       ///< 整形后的俯仰指令角速度（rad/s）
  bool haveCmd_ = false;           ///< 是否已初始化云台指令
  bool hitLatched_ = false;        ///< 当前靶的命中是否已计数（防重复）
  int trackFrames_ = 0;            ///< 当前靶连续跟踪帧数

  // ---- 速度前馈 / 平滑估计 ----
  bool havePrevSol_ = false;       ///< 是否有上一帧解算角
  double prevSolYaw_ = 0.0;        ///< 上一帧 yaw 解算角（rad）
  double prevSolPitch_ = 0.0;      ///< 上一帧 pitch 解算角（rad）
  double cmdYawRate_ = 0.0;        ///< 解算 yaw 角速度的平滑估计（rad/s）
  double cmdPitchRate_ = 0.0;      ///< 解算 pitch 角速度的平滑估计（rad/s）
  double rangeEma_ = 1.95;         ///< 目标距离的滑动平均（m）
  double lastHitTheta_ = 100.0;    ///< 最近一次命中的极角（去重）
  double lastShotCmdT_ = -1.0;     ///< 最近一次下发开火指令的时刻（s）

  // ---- 固定靶靶心低通（避免原始位姿中心抖动直接驱动云台） ----
  bool haveFixedCenter_ = false;   ///< 是否已初始化固定靶平滑靶心
  Vec3 fixedCenterLp_{0.0, 0.0, 0.0};  ///< 固定靶平滑后的靶心（世界坐标）

  // ---- 直接描点控制（预测落点 -> 实际描点 -> 云台相对角） ----
  bool haveSet_ = false;           ///< 是否有上一帧描点指令
  double lastYawSet_ = 0.0;        ///< 上一帧偏航描点指令（rad）
  double lastPitchSet_ = 0.0;      ///< 上一帧俯仰描点指令（rad）
  double lastYawVel_ = 0.0;        ///< 上一帧偏航角速度（rad/s）
  double lastPitchVel_ = 0.0;      ///< 上一帧俯仰角速度（rad/s）
};

}  // namespace robomini_autoaim
