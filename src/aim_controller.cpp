// =============================================================================
//  aim_controller.cpp — 自瞄控制器实现
//
//  控制流程（每帧）：
//    弹丸计数 → 选待激活靶 → 命中确认 → 目标切换/角速度估计
//    → 弹道/视觉伺服解算 → 云台指令整形 → 开火门控
//
//  稳定性设计：
//    * 云台指令经过 updateShapedCommand()：死区 + 一阶平滑 + 速度/加速度限幅；
//    * 静止靶采用“停稳再更新”，避免图像时延造成的极限环；
//    * 运动靶的俯仰采用“预测目标位置 + 世界弹道解算”，避免像素伺服的垂直过冲；
//    * 速度前馈直接使用整形后的指令角速度，不再叠加原始抖动速度。
// =============================================================================
#include "robomini_autoaim/aim_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robomini_autoaim
{

/**
 * @brief 构造控制器。
 * @param params 控制参数
 * @param geom   发射架/能量机关几何
 */
AimController::AimController(const AimParams &params, const LauncherGeometry &geom)
: params_(params), geom_(geom) {}

/**
 * @brief 复位全部内部状态。
 *
 * 在切换场地、重开一局或人工干预后调用，保证不会沿用上一局的目标/计数。
 */
void AimController::reset()
{
  havePrevPending_ = false;
  prevT_ = 0.0;
  lastSeenT_ = -1.0;
  prevCenterWorld_ = Vec3(0.0, 0.0, 0.0);
  worldVel_ = Vec3(0.0, 0.0, 0.0);
  haveWorldVel_ = false;
  lastWorldVelT_ = -1.0;
  thetaHist_.clear();
  targetStartT_ = 0.0;
  alignedFrames_ = 0;
  shotsTarget_ = 0;
  shotsTotal_ = 0;
  hits_ = 0;
  haveBulletCount_ = false;
  lastBulletCount_ = 0;
  scanT_ = 0.0;
  acquireStartT_ = 0.0;
  lastCmdYaw_ = 0.0;
  lastCmdPitch_ = 0.0;
  cmdVelYaw_ = 0.0;
  cmdVelPitch_ = 0.0;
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
  lastShotCmdT_ = -1.0;
}

/**
 * @brief 云台指令整形：死区 + 一阶平滑 + 速度/加速度限幅。
 *
 * 这是抑制云台抖动的核心函数。相比“每帧把指令直接设为解算角”，它保证：
 *   1. 误差小于死区时不再修正，消除零漂式微抖；
 *   2. 指令角速度连续（受 maxAccel 限幅），启停没有冲击；
 *   3. 指令角速度被限制在 maxRate 内，避免大角度跳变；
 *   4. allowUpdate=false 时只平滑减速，用于静止靶的“停稳再更新”。
 *
 * @param desiredYaw   期望偏航角（rad）
 * @param desiredPitch 期望俯仰角（rad）
 * @param dt           控制周期（s），内部会裁剪到 [1ms, 250ms]
 * @param maxRate      最大指令角速度（rad/s）
 * @param allowUpdate  false 表示本帧不跟踪新目标，只减速/保持
 */
void AimController::updateShapedCommand(double desiredYaw, double desiredPitch, double dt,
                                        double maxRate, bool allowUpdate)
{
  dt = clampd(dt, 1e-3, 0.25);
  if (!haveCmd_) {
    lastCmdYaw_ = wrapPi(desiredYaw);
    lastCmdPitch_ = clampd(desiredPitch, geom_.pitchMin, geom_.pitchMax);
    cmdVelYaw_ = 0.0;
    cmdVelPitch_ = 0.0;
    haveCmd_ = true;
    return;
  }

  const double deadband = params_.cmdDeadbandDeg * kDeg2Rad;
  const double tau = std::max(1e-3, params_.cmdTimeConstant);
  const double accel = std::max(0.1, params_.cmdMaxAccel);
  const double maxStepVel = accel * dt;

  double errYaw = wrapPi(desiredYaw - lastCmdYaw_);
  double errPitch = desiredPitch - lastCmdPitch_;

  if (!allowUpdate) {
    // 不跟踪新目标：指令角速度平滑降到 0，指令角保持不变。
    cmdVelYaw_ += clampd(-cmdVelYaw_, -maxStepVel, maxStepVel);
    cmdVelPitch_ += clampd(-cmdVelPitch_, -maxStepVel, maxStepVel);
  } else {
    // 死区：误差很小且当前速度很小时，直接冻结，避免持续微抖。
    if (std::abs(errYaw) < deadband && std::abs(cmdVelYaw_) < 0.05) {
      errYaw = 0.0;
      cmdVelYaw_ = 0.0;
    }
    if (std::abs(errPitch) < deadband && std::abs(cmdVelPitch_) < 0.05) {
      errPitch = 0.0;
      cmdVelPitch_ = 0.0;
    }
    const double desiredVelYaw = clampd(errYaw / tau, -maxRate, maxRate);
    const double desiredVelPitch = clampd(errPitch / tau, -maxRate, maxRate);
    cmdVelYaw_ += clampd(desiredVelYaw - cmdVelYaw_, -maxStepVel, maxStepVel);
    cmdVelPitch_ += clampd(desiredVelPitch - cmdVelPitch_, -maxStepVel, maxStepVel);
  }

  lastCmdYaw_ = wrapPi(lastCmdYaw_ + cmdVelYaw_ * dt);
  lastCmdPitch_ = clampd(lastCmdPitch_ + cmdVelPitch_ * dt, geom_.pitchMin, geom_.pitchMax);

  // 到达关节限位时清零对应方向的速度，避免“顶住限位继续积分”。
  if ((lastCmdYaw_ <= -geom_.yawLimit + 1e-6 && cmdVelYaw_ < 0.0) ||
      (lastCmdYaw_ >= geom_.yawLimit - 1e-6 && cmdVelYaw_ > 0.0)) {
    lastCmdYaw_ = clampd(lastCmdYaw_, -geom_.yawLimit, geom_.yawLimit);
    cmdVelYaw_ = 0.0;
  }
  if ((lastCmdPitch_ <= geom_.pitchMin + 1e-6 && cmdVelPitch_ < 0.0) ||
      (lastCmdPitch_ >= geom_.pitchMax - 1e-6 && cmdVelPitch_ > 0.0)) {
    cmdVelPitch_ = 0.0;
  }
}

/**
 * @brief 每帧更新控制器（核心入口）。
 *
 * 处理顺序与 @ref aim_controller.hpp 中的类注释一致；函数内部按块注释划分。
 *
 * @param targets  本帧所有待激活靶的位姿解算结果（通常 0 或 1 个）
 * @param t        本帧图像对应的仿真时刻（s）
 * @param dt       距上一帧的时间（s）
 * @param imageAge 图像采集到当前处理时刻的时延（s）
 * @param gimbal   图像时刻的云台反馈
 * @return 云台指令、开火标志与调试信息
 */
AimDecision AimController::update(const std::vector<TargetSolution> &targets,
                                  double t,
                                  double dt,
                                  double imageAge,
                                  const GimbalFeedback &gimbal)
{
  AimDecision out;
  dt = clampd(dt, 1e-3, 0.25);
  const double tolStatic = params_.fireToleranceDeg * kDeg2Rad;

  // ------------------------------------------------------------------
  // 1) 弹丸计数
  // ------------------------------------------------------------------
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

  // ------------------------------------------------------------------
  // 2) 选择待激活靶（仅依赖视觉；通常同一时刻只有一个）
  // ------------------------------------------------------------------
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

  // ------------------------------------------------------------------
  // 3) 命中确认：原待激活靶位置出现“已激活”灯效
  // ------------------------------------------------------------------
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

  // ------------------------------------------------------------------
  // 4) 目标切换检测 + 靶心世界速度估计
  // ------------------------------------------------------------------
  // 待激活靶必须 4 根灯条完整且重投影可信，位姿才可用于更新世界速度/开火；
  // 部分遮挡帧只保留上一帧的稳定估计，等灯条恢复后再重新用完整位姿修正。
  const bool poseGoodNow = (pending != nullptr) && pending->barCount >= 4 &&
                           pending->reprojError < params_.maxReprojOmega;
  // 云台快速运动时，图像/云台时延会让 PnP 世界坐标产生假位移，不能用于速度估计。
  const double gimbalSpeed = std::hypot(gimbal.yawVel, gimbal.pitchVel);
  bool newTarget = false;
  if (pending != nullptr) {
    if (!havePrevPending_) {
      newTarget = true;
    } else {
      const double pxJump = std::hypot(pending->centerPx.x - prevPendingPx_.x,
                                       pending->centerPx.y - prevPendingPx_.y);
      const double worldJump = length(pending->centerWorld - prevCenterWorld_);
      // 目标切换判据：像素大幅跳变，或位姿可信时靶心世界坐标大幅跳变
      // （相邻靶间距约 0.41 m，阈值取 0.30 m 避免云台运动造成的假跳变）。
      if (pxJump > 220.0 || (poseGoodNow && worldJump > 0.30)) {
        newTarget = true;
      }
    }
    if (!newTarget && poseGoodNow && gimbalSpeed < 1.5) {
      // 靶心必在旋转圆上，回归其极角比直接回归世界坐标更稳（径向噪声被消除）。
      const double thetaNow = std::atan2(pending->centerWorld[2] - geom_.runeHub[2],
                                         pending->centerWorld[0] - geom_.runeHub[0]);
      if (!thetaHist_.empty() &&
          std::abs(angleDiff(thetaNow, thetaHist_.back().second)) > 0.5) {
        thetaHist_.clear();  // 位姿跳变，视为目标切换
      }
      thetaHist_.emplace_back(t, thetaNow);
      while (!thetaHist_.empty() && t - thetaHist_.front().first > 0.6) {
        thetaHist_.pop_front();
      }
      if (thetaHist_.size() >= 6) {
        const double t0 = thetaHist_.front().first;
        const double theta0 = thetaHist_.front().second;
        const double n = static_cast<double>(thetaHist_.size());
        double sumT = 0.0;
        double sumTT = 0.0;
        double sumTh = 0.0;
        double sumTTh = 0.0;
        for (const auto &sample : thetaHist_) {
          const double ds = sample.first - t0;
          const double dth = wrapPi(sample.second - theta0);
          sumT += ds;
          sumTT += ds * ds;
          sumTh += dth;
          sumTTh += ds * dth;
        }
        const double denom = n * sumTT - sumT * sumT;
        if (std::abs(denom) > 1e-8) {
          double omega = (n * sumTTh - sumT * sumTh) / denom;
          omega = clampd(omega, -3.5, 3.5);
          if (std::abs(omega) < params_.staticOmega) {
            omega = 0.0;
          }
          const Vec3 tangent(-std::sin(thetaNow), 0.0, std::cos(thetaNow));
          worldVel_ = tangent * (omega * geom_.runeRadius);
          haveWorldVel_ = true;
          lastWorldVelT_ = t;
        }
      }
    } else if (gimbalSpeed >= 1.5) {
      thetaHist_.clear();
      worldVel_ = Vec3(0.0, 0.0, 0.0);
      haveWorldVel_ = false;
    }
    if (newTarget) {
      shotsTarget_ = 0;
      alignedFrames_ = 0;
      trackFrames_ = 0;
      havePrevSol_ = false;
      cmdYawRate_ = 0.0;
      cmdPitchRate_ = 0.0;
      hitLatched_ = false;
      haveFixedCenter_ = false;
      worldVel_ = Vec3(0.0, 0.0, 0.0);
      haveWorldVel_ = false;
      lastWorldVelT_ = -1.0;
      thetaHist_.clear();
      haveSet_ = false;
      targetStartT_ = t;
    }
    acquireStartT_ = 0.0;
    prevCenterWorld_ = pending->centerWorld;
    prevPendingPx_ = pending->centerPx;
    prevT_ = t;
    lastSeenT_ = t;
    havePrevPending_ = true;
  } else {
    if (havePrevPending_ && lastSeenT_ >= 0.0 && t - lastSeenT_ > 0.35) {
      havePrevPending_ = false;
    }
    if (haveWorldVel_ && lastWorldVelT_ >= 0.0 && t - lastWorldVelT_ > 0.3) {
      worldVel_ = Vec3(0.0, 0.0, 0.0);
      haveWorldVel_ = false;
    }
  }

  const bool poseGood = poseGoodNow;
  // 由世界速度判定静止/运动：至少 0.10 m/s（small 靶约 0.37 m/s，仍有足够区分度）。
  const double staticSpeed = std::max(0.10, params_.staticOmega * geom_.runeRadius);
  const bool movingMode = haveWorldVel_ && length(worldVel_) > staticSpeed;

  // ------------------------------------------------------------------
  // 5) 无目标：回到环中心姿态（2 s 后再小幅扫描）
  // ------------------------------------------------------------------
  if (pending == nullptr) {
    scanT_ += dt;
    if (acquireStartT_ <= 0.0) {
      acquireStartT_ = t;
    }
    haveSet_ = false;
    out.state = "ACQUIRE";
    out.hasTarget = false;
    out.fire = false;
    out.mode = 1;

    // 先直接回到“能看见全部 5 个靶”的环中心姿态；2 s 后仍无目标再小幅扫描
    double desiredYaw = 0.0;
    double desiredPitch = params_.acquirePitch;
    if (t - acquireStartT_ > 2.0) {
      const double ts = t - acquireStartT_ - 2.0;
      desiredYaw = params_.scanYawAmp * std::sin(params_.scanYawRate * ts);
      desiredPitch = params_.acquirePitch +
                     params_.scanPitchAmp * std::sin(params_.scanPitchRate * ts + 1.0);
    }
    updateShapedCommand(desiredYaw, desiredPitch, dt, params_.maxCmdRate, true);
    out.yaw = lastCmdYaw_;
    out.pitch = lastCmdPitch_;
    out.yawVel = cmdVelYaw_;
    out.pitchVel = cmdVelPitch_;
    trackFrames_ = 0;
    return out;
  }

  // ------------------------------------------------------------------
  // 6) 预测落点 + 云台位置 -> 抛物线反解目标 yaw/pitch/vel/acc
  // ------------------------------------------------------------------
  const Vec3 pcam = geom_.cameraPosition(gimbal.yaw, gimbal.pitch);
  const Mat3 Rcam = geom_.cameraRotation(gimbal.yaw, gimbal.pitch);
  // 靶心极角仅用于 HUD/发布的兼容输出（由世界坐标反算，不参与预测外推）。
  const double targetTheta = wrap2Pi(std::atan2(pending->centerWorld[2] - geom_.runeHub[2],
                                                pending->centerWorld[0] - geom_.runeHub[0]));
  const Vec3 tangent(-std::sin(targetTheta), 0.0, std::cos(targetTheta));
  out.omega = geom_.runeRadius > 1e-6 ? worldVel_.dot(tangent) / geom_.runeRadius : 0.0;

  const AimSolution aimAtNow = solveAim(geom_, pending->centerWorld, gimbal.yaw, gimbal.pitch,
                                        params_.yawOffsetDeg * kDeg2Rad,
                                        params_.pitchOffsetDeg * kDeg2Rad);
  const double flightTime = aimAtNow.ok ? aimAtNow.flightTime : 0.16;
  // 总提前时间 = 图像时延 + 处理/伺服延迟 + 弹丸飞行时间。
  const double leadTime = clampd(imageAge, 0.0, 0.15) + params_.latency + flightTime;
  // 预测落点：运动靶 = 靶心世界坐标 + 世界速度 × 总提前时间；
  // 静止靶 = 靶心世界坐标的低通值（保留 fixed 低通，抑制位姿抖动）。
  Vec3 impactWorld = fixedCenterLp_;
  if (movingMode) {
    impactWorld = pending->centerWorld + worldVel_ * leadTime;
  } else {
    if (!haveFixedCenter_) {
      fixedCenterLp_ = pending->centerWorld;
      haveFixedCenter_ = true;
    } else if (gimbalSpeed < 0.30 && poseGood) {
      // 云台停稳时才更新固定靶中心：云台运动时 PnP 世界坐标会被时延带偏，
      // 直接跟随会形成“云台动 -> 目标看起来动 -> 云台更动”的正反馈。
      const double alpha = dt / (0.30 + dt);
      fixedCenterLp_ += (pending->centerWorld - fixedCenterLp_) * alpha;
    }
    impactWorld = fixedCenterLp_;
  }

  // 抛物线（低速平射解）反解：云台需要指向预测落点的目标 yaw/pitch。
  const AimSolution aimImpact = solveAim(geom_, impactWorld, gimbal.yaw, gimbal.pitch,
                                         params_.yawOffsetDeg * kDeg2Rad,
                                         params_.pitchOffsetDeg * kDeg2Rad);
  if (!aimImpact.ok) {
    out.state = "TRACK";
    out.hasTarget = true;
    out.fire = false;
    out.mode = 1;
    out.target = *pending;
    out.targetTheta = targetTheta;
    return out;
  }
  const double yawSet = aimImpact.yaw;
  const double pitchSet = aimImpact.pitch;

  // 速度/加速度：把预测落点按目标世界速度前移 dt，再解一次抛物线，差分得到
  // 目标 yaw/pitch 的角速度；角加速度由相邻帧角速度差分得到。
  const AimSolution aimNext = solveAim(geom_, impactWorld + worldVel_ * dt,
                                       gimbal.yaw, gimbal.pitch,
                                       params_.yawOffsetDeg * kDeg2Rad,
                                       params_.pitchOffsetDeg * kDeg2Rad);
  double yawVel = 0.0;
  double pitchVel = 0.0;
  double yawAcc = 0.0;
  double pitchAcc = 0.0;
  if (aimNext.ok && dt > 1e-3) {
    yawVel = clampd(wrapPi(aimNext.yaw - yawSet) / dt, -3.5, 3.5);
    pitchVel = clampd((aimNext.pitch - pitchSet) / dt, -2.5, 2.5);
    if (haveSet_) {
      yawAcc = clampd((yawVel - lastYawVel_) / dt, -40.0, 40.0);
      pitchAcc = clampd((pitchVel - lastPitchVel_) / dt, -40.0, 40.0);
    }
  }
  lastYawVel_ = yawVel;
  lastPitchVel_ = pitchVel;
  haveSet_ = true;

  // 实际描点 = 相机光轴（在目标 yaw/pitch 下）与靶面所在平面的交点。
  // 它在图像上的位置就是相机光轴本身，即主点 (cx, cy)。
  const Mat3 Rset = geom_.cameraRotation(yawSet, pitchSet);
  const Vec3 pSet = geom_.cameraPosition(yawSet, pitchSet);
  const Vec3 opticalAxis(Rset(0, 2), Rset(1, 2), Rset(2, 2));
  const Vec3 planeNormal = pending->normal;  // 靶面外法向（Rworld 的 Z 轴）
  const double denom = opticalAxis.dot(planeNormal);
  Vec3 actualWorld = impactWorld;
  if (std::abs(denom) > 1e-6) {
    actualWorld = pSet + opticalAxis *
        ((impactWorld - pSet).dot(planeNormal) / denom);
  }
  (void)actualWorld;  // 实际描点世界坐标（调试可扩展输出）

  const Vec3 impactCam = mulT(Rcam, impactWorld - pcam);
  if (impactCam[2] <= 0.2) {
    out.state = "TRACK";
    out.hasTarget = true;
    out.fire = false;
    out.mode = 1;
    out.target = *pending;
    out.targetTheta = targetTheta;
    return out;
  }
  const cv::Point2d predPx = cam_.project(impactCam);
  // 实际落点：目标 yaw/pitch（抛物线解）下，预测落点会落在相机画面的哪个像素。
  // 实际描点（相机光轴）永远是主点 (cx,cy)；开火判据用“当前预测像素 vs 实际落点像素”。
  const Vec3 impactSetCam = mulT(Rset, impactWorld - pSet);
  cv::Point2d expPx = predPx;
  if (impactSetCam[2] > 0.2) {
    expPx = cam_.project(impactSetCam);
  }
  const double aimU = cam_.cx;
  const double aimV = cam_.cy;
  const double ex = predPx.x - expPx.x;
  const double ey = predPx.y - expPx.y;

  out.target = *pending;
  out.targetTheta = targetTheta;
  out.yaw = yawSet;
  out.pitch = pitchSet;
  out.yawVel = yawVel;
  out.pitchVel = pitchVel;
  out.yawAcc = yawAcc;
  out.pitchAcc = pitchAcc;
  out.predU = predPx.x;
  out.predV = predPx.y;
  out.aimU = aimU;
  out.aimV = aimV;
  out.expU = expPx.x;
  out.expV = expPx.y;
  out.eu = ex;
  out.ev = ey;
  out.vDes = aimV;
  out.predLead = leadTime;
  out.distance = length(impactWorld - pcam);
  out.flightTime = flightTime;
  out.hasTarget = true;

  // ------------------------------------------------------------------
  // 7) 开火门控：预测落点连续 N 帧落在相机光轴（实际描点）上才开火
  // ------------------------------------------------------------------
  const double pixelErr = std::hypot(ex, ey);
  const double pixelTol = movingMode ? params_.firePixelToleranceMoving
                                     : params_.firePixelTolerance;
  ++trackFrames_;
  const bool aligned = gimbal.valid && poseGood && trackFrames_ >= 5 && pixelErr < pixelTol;
  if (aligned) {
    ++alignedFrames_;
  } else {
    alignedFrames_ = 0;
  }
  const bool nearSwitch = movingMode && (t - targetStartT_ > params_.switchGuard);
  const bool canFire = params_.enableFire && aligned &&
                       alignedFrames_ >= params_.fireStableFrames &&
                       shotsTarget_ < params_.maxShotsPerTarget && !nearSwitch;
  const bool cooldownOk = (lastShotCmdT_ < 0.0) ||
                          (t - lastShotCmdT_ >= std::max(0.05, params_.shotCooldown));
  const bool trigger = canFire && (!params_.singleShot || cooldownOk);
  if (trigger) {
    lastShotCmdT_ = t;
  }
  out.alignedFrames = alignedFrames_;
  out.fire = trigger;
  out.mode = trigger ? 2 : 1;
  out.state = trigger ? "FIRE" : "TRACK";
  return out;
}

}  // namespace robomini_autoaim
