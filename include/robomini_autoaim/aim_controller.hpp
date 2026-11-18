// 自瞄控制器：目标选择、角速度估计、提前量、弹道解算、开火门控与状态机。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "robomini_autoaim/common.hpp"
#include "robomini_autoaim/kinematics.hpp"
#include "robomini_autoaim/pose_solver.hpp"

namespace robomini_autoaim
{

struct AimParams
{
  bool enableFire = true;
  bool lead = true;
  double latency = 0.04;             // 图像/处理/伺服额外延迟补偿（s）
  double fireToleranceDeg = 1.2;     // 枪管与解算角度的允许偏差（静止靶）
  double fireToleranceMovingDeg = 2.2;  // 运动靶允许偏差
  double firePixelTolerance = 38.0;  // 静止靶：目标偏离期望瞄准像素的容差
  double maxCmdRate = 1.0;          // 云台指令最大角速度（rad/s），抑制图像时延引起的振荡
  int maxShotsPerTarget = 4;
  double switchGuard = 2.0;          // 待激活靶切换前不再开火（s）
  double staticOmega = 0.12;         // 低于该角速度视为静止
  double maxReprojOmega = 8.0;       // 仅当位姿重投影误差低于该值时更新角速度
  double yawOffsetDeg = 0.0;         // 标定补偿
  double pitchOffsetDeg = 0.0;

  double acquirePitch = 0.30;        // 搜索时俯仰
  double scanYawAmp = 0.10;
  double scanYawRate = 0.9;
  double scanPitchAmp = 0.08;
  double scanPitchRate = 0.55;
};

struct GimbalFeedback
{
  bool valid = false;
  double yaw = 0.0;
  double pitch = 0.0;
  double yawVel = 0.0;
  double pitchVel = 0.0;
  uint16_t bulletCount = 0;
};

struct AimDecision
{
  int mode = 1;  // 0/1/2（与 VisionToGimbal.mode 相同）
  bool hasTarget = false;
  bool fire = false;
  double yaw = 0.0;
  double pitch = 0.0;
  double yawVel = 0.0;
  double pitchVel = 0.0;

  double targetTheta = 0.0;
  double eu = 0.0;
  double ev = 0.0;
  double vDes = 0.0;
  double leadYaw = 0.0;
  double leadPitch = 0.0;
  double distance = 0.0;
  double flightTime = 0.0;
  double omega = 0.0;
  std::string state = "ACQUIRE";

  TargetSolution target;
};

class AimController
{
public:
  AimController(const AimParams &params, const LauncherGeometry &geom);

  void setParams(const AimParams &params) { params_ = params; }
  void setGeometry(const LauncherGeometry &geom) { geom_ = geom; }
  void setCamera(const CameraIntrinsics &cam) { cam_ = cam; }
  const AimParams &params() const { return params_; }

  /// 每帧调用。t 为当前仿真时刻，imageAge 为图像采集到现在的时延。
  AimDecision update(const std::vector<TargetSolution> &targets,
                     double t,
                     double dt,
                     double imageAge,
                     const GimbalFeedback &gimbal);

  void reset();

  uint32_t hits() const { return hits_; }
  uint32_t shotsTotal() const { return shotsTotal_; }
  uint32_t shotsTarget() const { return shotsTarget_; }

private:
  static bool isNewTargetAngle(double theta, double predicted, double gate);

  AimParams params_;
  LauncherGeometry geom_;
  CameraIntrinsics cam_;

  // 目标跟踪 / 角速度估计
  bool havePrevPending_ = false;
  double prevTheta_ = 0.0;
  double prevT_ = 0.0;
  cv::Point2f prevPendingPx_{0.0f, 0.0f};
  double lastSeenT_ = -1.0;
  double omega_ = 0.0;
  bool omegaValid_ = false;
  double lastOmegaT_ = -1.0;

  // 当前靶射击管理
  double targetStartT_ = 0.0;
  int alignedFrames_ = 0;
  int shotsTarget_ = 0;
  uint32_t shotsTotal_ = 0;
  uint32_t hits_ = 0;
  bool haveBulletCount_ = false;
  uint16_t lastBulletCount_ = 0;

  // 扫描
  double scanT_ = 0.0;
  double lastCmdYaw_ = 0.0;
  double lastCmdPitch_ = 0.0;
  bool haveCmd_ = false;
  bool hitLatched_ = false;
  int trackFrames_ = 0;
  bool havePrevSol_ = false;
  double prevSolYaw_ = 0.0;
  double prevSolPitch_ = 0.0;
  double cmdYawRate_ = 0.0;
  double cmdPitchRate_ = 0.0;
  double rangeEma_ = 1.95;
  double lastHitTheta_ = 100.0;
};

}  // namespace robomini_autoaim
