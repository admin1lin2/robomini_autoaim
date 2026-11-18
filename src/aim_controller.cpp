#include "robomini_autoaim/aim_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robomini_autoaim
{

AimController::AimController(const AimParams &params, const LauncherGeometry &geom)
: params_(params), geom_(geom) {}

void AimController::reset()
{
  havePrevPending_ = false;
  prevTheta_ = 0.0;
  prevT_ = 0.0;
  lastSeenT_ = -1.0;
  omega_ = 0.0;
  omegaValid_ = false;
  lastOmegaT_ = -1.0;
  targetStartT_ = 0.0;
  alignedFrames_ = 0;
  shotsTarget_ = 0;
  shotsTotal_ = 0;
  hits_ = 0;
  haveBulletCount_ = false;
  lastBulletCount_ = 0;
  scanT_ = 0.0;
  lastCmdYaw_ = 0.0;
  lastCmdPitch_ = 0.0;
  haveCmd_ = false;
  hitLatched_ = false;
  trackFrames_ = 0;
  havePrevSol_ = false;
  prevSolYaw_ = 0.0;
  prevSolPitch_ = 0.0;
  cmdYawRate_ = 0.0;
  cmdPitchRate_ = 0.0;
  rangeEma_ = 1.95;
  lastHitTheta_ = 100.0;
}

bool AimController::isNewTargetAngle(double theta, double predicted, double gate)
{
  return std::abs(angleDiff(theta, predicted)) > gate;
}

AimDecision AimController::update(const std::vector<TargetSolution> &targets,
                                  double t,
                                  double dt,
                                  double imageAge,
                                  const GimbalFeedback &gimbal)
{
  AimDecision out;
  dt = clampd(dt, 1e-3, 0.25);
  const double tolStatic = params_.fireToleranceDeg * kDeg2Rad;
  const double tolMoving = params_.fireToleranceMovingDeg * kDeg2Rad;

  // ---------------- 弹丸计数 ----------------
  if (gimbal.valid) {
    if (!haveBulletCount_) {
      lastBulletCount_ = gimbal.bulletCount;
      haveBulletCount_ = true;
    } else {
      int delta = static_cast<int>(gimbal.bulletCount) - static_cast<int>(lastBulletCount_);
      if (delta < -30000) {
        delta += 65536;  // uint16 回绕
      }
      if (delta > 0) {
        shotsTotal_ += static_cast<uint32_t>(delta);
        shotsTarget_ += delta;
      }
      lastBulletCount_ = gimbal.bulletCount;
    }
  }

  // ---------------- 选择待激活靶（仅依赖视觉） ----------------
  const TargetSolution *pending = nullptr;
  for (const auto &s : targets) {
    if (s.state != 1) {
      continue;
    }
    if (pending == nullptr || s.reprojError < pending->reprojError ||
        (std::abs(s.reprojError - pending->reprojError) < 0.05 && s.barCount > pending->barCount)) {
      pending = &s;
    }
  }

  // ---------------- 命中确认（原待激活靶位置出现已激活灯效） ----------------
  if (havePrevPending_ && shotsTarget_ > 0 && !hitLatched_) {
    for (const auto &s : targets) {
      if (s.state != 2) {
        continue;
      }
      const double dx = s.centerPx.x - prevPendingPx_.x;
      const double dy = s.centerPx.y - prevPendingPx_.y;
      if (std::hypot(dx, dy) < 130.0) {
        ++hits_;
        hitLatched_ = true;
        break;
      }
    }
  }

  // ---------------- 目标切换 / 角速度估计 ----------------
  const bool poseGoodNow = (pending != nullptr) && pending->reprojError < params_.maxReprojOmega;
  bool newTarget = false;
  if (pending != nullptr) {
    const double theta = pending->theta;
    if (!havePrevPending_) {
      newTarget = true;
    } else {
      const double predicted = prevTheta_ + omega_ * (t - prevT_);
      const double pxJump = std::hypot(pending->centerPx.x - prevPendingPx_.x,
                                       pending->centerPx.y - prevPendingPx_.y);
      // 目标切换判据：像素大幅跳变，或位姿可信时角度大幅偏离预测
      if (pxJump > 220.0 || (poseGoodNow && isNewTargetAngle(theta, predicted, 0.55))) {
        newTarget = true;
      } else if (dt > 1e-3 && poseGoodNow) {
        const double inst = angleDiff(theta, prevTheta_) / dt;
        if (std::abs(inst) < 3.6) {
          omega_ = 0.65 * omega_ + 0.35 * inst;
          omegaValid_ = true;
          lastOmegaT_ = t;
        }
      }
    }
    if (newTarget) {
      shotsTarget_ = 0;
      alignedFrames_ = 0;
      trackFrames_ = 0;
      havePrevSol_ = false;
      cmdYawRate_ = 0.0;
      cmdPitchRate_ = 0.0;
      hitLatched_ = false;
      targetStartT_ = t;
      // 保留上次角速度（同一机关），过久则清零
      if (lastOmegaT_ < 0.0 || t - lastOmegaT_ > 0.8) {
        omega_ = 0.0;
        omegaValid_ = false;
      }
    }
    prevTheta_ = theta;
    prevPendingPx_ = pending->centerPx;
    prevT_ = t;
    lastSeenT_ = t;
    havePrevPending_ = true;
  } else {
    if (havePrevPending_ && lastSeenT_ >= 0.0 && t - lastSeenT_ > 0.35) {
      havePrevPending_ = false;
    }
    if (omegaValid_ && lastOmegaT_ >= 0.0 && t - lastOmegaT_ > 0.7) {
      omega_ = 0.0;
      omegaValid_ = false;
    }
  }

  const bool poseGood = poseGoodNow;
  const double omegaUse = (poseGood && std::abs(omega_) > params_.staticOmega) ? omega_ : 0.0;
  out.omega = omegaUse;

  // ---------------- 无目标：搜索 ----------------
  if (pending == nullptr) {
    scanT_ += dt;
    out.state = "ACQUIRE";
    out.hasTarget = false;
    out.fire = false;
    out.mode = 1;
    double desiredYaw = params_.scanYawAmp * std::sin(params_.scanYawRate * scanT_);
    double desiredPitch = params_.acquirePitch +
                          params_.scanPitchAmp * std::sin(params_.scanPitchRate * scanT_ + 1.0);
    if (!haveCmd_) {
      lastCmdYaw_ = gimbal.yaw;
      lastCmdPitch_ = gimbal.pitch;
      haveCmd_ = true;
    }
    const double maxStep = params_.maxCmdRate * dt;
    lastCmdYaw_ = wrapPi(lastCmdYaw_ + clampd(wrapPi(desiredYaw - lastCmdYaw_), -maxStep, maxStep));
    lastCmdPitch_ = clampd(lastCmdPitch_ + clampd(desiredPitch - lastCmdPitch_, -maxStep, maxStep),
                           geom_.pitchMin, geom_.pitchMax);
    out.yaw = lastCmdYaw_;
    out.pitch = lastCmdPitch_;
    trackFrames_ = 0;
    return out;
  }

  // ---------------- 视觉伺服式瞄准（像素误差反馈 + 弹道下坠补偿） ----------------
  // 期望像素：枪管与相机固连，瞄准时目标相对于相机光轴应位于
  //   u_des = cx
  //   v_des = cy + fy * (dz + drop) / (R + dy)
  // 其中 dz = 相机相对枪口的高度差，dy = 枪口相对相机的纵向差，drop 为弹道下坠。
  // 以像素误差作为反馈量，不依赖世界位姿/云台绝对角的精度。
  const Vec3 pcam = geom_.cameraPosition(gimbal.yaw, gimbal.pitch);
  double range = clampd(length(pending->centerWorld - pcam), 1.2, 3.2);
  rangeEma_ = 0.8 * rangeEma_ + 0.2 * range;
  const double rangeSmooth = clampd(rangeEma_, 1.4, 2.6);

  // 弹道下坠由飞行时间决定（用世界位姿解算的飞行时间；靶在圆上，距离误差很小）
  const AimSolution worldSol = solveAim(geom_, pending->centerWorld, lastCmdYaw_, lastCmdPitch_,
                                        params_.yawOffsetDeg * kDeg2Rad,
                                        params_.pitchOffsetDeg * kDeg2Rad);
  double flightTime = worldSol.ok ? worldSol.flightTime : 0.16;
  const double drop = 0.5 * geom_.gravity * flightTime * flightTime;
  const double dz = geom_.cameraOffset[2] - geom_.muzzleOffset[2];
  const double dy = geom_.muzzleOffset[1] - geom_.cameraOffset[1];
  const double vDes = cam_.cy + cam_.fy * (dz + drop) / (rangeSmooth + dy);
  const double eu = pending->centerPx.x - cam_.cx;
  const double ev = pending->centerPx.y - vDes;

  // 提前量：云台正以目标角速度跟踪时，用实测关节角速度外推飞行时间内的目标位移
  // 提前量只补偿弹丸飞行时间内目标的运动；图像/处理时延已由云台速度前馈跟踪
  const double tLead = flightTime;
  const bool useStatic = (omegaUse == 0.0);
  const bool useWorldAim = useStatic && poseGood;
  const bool movingStatic = std::abs(gimbal.yawVel) > 0.12 || std::abs(gimbal.pitchVel) > 0.12;
  // 视觉伺服采用部分增益，抑制"图像时延 + 云台高增益"造成的极限环
  constexpr double kVisualGain = 0.35;
  const double yawAim = gimbal.yaw - kVisualGain * eu / cam_.fx;
  const double pitchAim = gimbal.pitch - kVisualGain * ev / cam_.fy;
  // 仅在已经基本对准时才加提前量，避免把"纠正大偏差"误当成目标角速度
  const bool leadActive = params_.lead && std::hypot(eu, ev) < 50.0;
  const double leadYaw = leadActive ? gimbal.yawVel * tLead : 0.0;
  const double leadPitch = leadActive ? gimbal.pitchVel * tLead : 0.0;

  const bool holdStatic = useStatic && haveCmd_ && !useWorldAim &&
                          std::hypot(eu, ev) < 120.0;
  AimSolution sol;
  sol.ok = true;
  if (useWorldAim) {
    // 静止靶 + 高质量位姿：世界坐标弹道解算，配合"停稳再更新"可获得最高精度
    sol = worldSol;
    sol.yaw = clampd(sol.yaw + params_.yawOffsetDeg * kDeg2Rad, -geom_.yawLimit, geom_.yawLimit);
    sol.pitch = clampd(sol.pitch - params_.pitchOffsetDeg * kDeg2Rad, geom_.pitchMin, geom_.pitchMax);
  } else if (holdStatic) {
    // 静止靶、已接近瞄准但位姿暂不可信（云台运动中）：保持上一次指令，等云台停稳
    sol.yaw = lastCmdYaw_;
    sol.pitch = lastCmdPitch_;
    sol.flightTime = flightTime;
    sol.horizontalDistance = rangeSmooth;
  } else {
    sol.yaw = clampd(yawAim + leadYaw, -geom_.yawLimit, geom_.yawLimit);
    sol.pitch = clampd(pitchAim + leadPitch, geom_.pitchMin, geom_.pitchMax);
    sol.flightTime = flightTime;
    sol.horizontalDistance = rangeSmooth;
  }

  out.target = *pending;
  out.targetTheta = pending->theta;
  out.eu = eu;
  out.ev = ev;
  out.vDes = vDes;
  out.leadYaw = leadYaw;
  out.leadPitch = leadPitch;
  out.distance = rangeSmooth;
  out.flightTime = flightTime;
  out.hasTarget = true;
  out.omega = omegaUse;

  // 速度前馈：对解算瞄准角做差分，得到目标相对云台的角速度，
  // 直接送给云台伺服，可显著减小运动目标的稳态跟踪滞后。
  double yawVel = 0.0;
  double pitchVel = 0.0;
  if (havePrevSol_ && dt > 1e-3) {
    const double instYaw = wrapPi(yawAim - prevSolYaw_) / dt;
    const double instPitch = (pitchAim - prevSolPitch_) / dt;
    if (std::abs(instYaw) < 5.0) {
      cmdYawRate_ = 0.75 * cmdYawRate_ + 0.25 * instYaw;
    }
    if (std::abs(instPitch) < 4.0) {
      cmdPitchRate_ = 0.75 * cmdPitchRate_ + 0.25 * instPitch;
    }
  }
  prevSolYaw_ = yawAim;
  prevSolPitch_ = pitchAim;
  havePrevSol_ = true;
  if (trackFrames_ >= 4 && !useWorldAim) {
    yawVel = clampd(cmdYawRate_, -2.5, 2.5);
    pitchVel = clampd(cmdPitchRate_, -2.0, 2.0);
  }

  const bool moving = std::abs(gimbal.yawVel) > 0.35 || std::abs(gimbal.pitchVel) > 0.35;

  // ---------------- 指令更新（带角速度限幅，避免图像时延导致的大幅振荡） ----------------
  if (!haveCmd_) {
    lastCmdYaw_ = gimbal.yaw;
    lastCmdPitch_ = gimbal.pitch;
    haveCmd_ = true;
  }
  const bool updateCmd = useStatic ? ((useWorldAim && !movingStatic) || (!holdStatic) || !haveCmd_)
                                   : true;
  if (updateCmd) {
    const double maxStep = params_.maxCmdRate * dt;
    lastCmdYaw_ = wrapPi(lastCmdYaw_ + clampd(wrapPi(sol.yaw - lastCmdYaw_), -maxStep, maxStep));
    lastCmdPitch_ = clampd(lastCmdPitch_ + clampd(sol.pitch - lastCmdPitch_, -maxStep, maxStep),
                           geom_.pitchMin, geom_.pitchMax);
  }

  // ---------------- 开火门控（像素误差 + 提前量残差） ----------------
  const double euRes = eu - leadYaw * cam_.fx;
  const double evRes = ev - leadPitch * cam_.fy;
  const double pixelErr = std::hypot(euRes, evRes);
  const bool pixelAimOk = pixelErr < params_.firePixelTolerance;
  ++trackFrames_;
  const bool trackingMotion = std::abs(gimbal.yawVel) > 0.2 || std::abs(gimbal.pitchVel) > 0.2;
  const bool movingMode = (omegaUse != 0.0) || (trackingMotion && trackFrames_ > 6);
  bool aligned = false;
  if (useWorldAim) {
    const double errYaw = std::abs(wrapPi(gimbal.yaw - lastCmdYaw_));
    const double errPitch = std::abs(gimbal.pitch - lastCmdPitch_);
    aligned = gimbal.valid && poseGood && !movingStatic && trackFrames_ >= 5 &&
              errYaw < tolStatic && errPitch < tolStatic;
  } else {
    aligned = gimbal.valid && trackFrames_ >= 5 && pixelAimOk;
  }
  if (aligned) {
    ++alignedFrames_;
  } else {
    alignedFrames_ = 0;
  }
  const bool nearSwitch = movingMode && (t - targetStartT_ > params_.switchGuard);
  const bool canFire = params_.enableFire && sol.ok && aligned && alignedFrames_ >= 3 &&
                       shotsTarget_ < params_.maxShotsPerTarget && !nearSwitch;

  out.fire = canFire;
  out.mode = canFire ? 2 : 1;
  out.yaw = lastCmdYaw_;
  out.pitch = lastCmdPitch_;
  out.yawVel = yawVel;
  out.pitchVel = pitchVel;
  out.state = canFire ? "FIRE" : "TRACK";
  return out;
}

}  // namespace robomini_autoaim
