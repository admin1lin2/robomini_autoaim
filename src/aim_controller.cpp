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
  prevTheta_ = 0.0;
  prevT_ = 0.0;
  lastSeenT_ = -1.0;
  omega_ = 0.0;
  omegaValid_ = false;
  lastOmegaT_ = -1.0;
  haveThetaEst_ = false;
  thetaEst_ = 0.0;
  omegaEst_ = 0.0;
  thetaEstT_ = 0.0;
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
 * @brief 判断新角度是否偏离预测值超过门限。
 * @param theta     当前测量角度（rad）
 * @param predicted 预测角度（rad）
 * @param gate      门限（rad）
 * @return true 表示可视为新目标
 */
bool AimController::isNewTargetAngle(double theta, double predicted, double gate)
{
  return std::abs(angleDiff(theta, predicted)) > gate;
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
  // 4) 目标切换检测 + 角速度估计
  // ------------------------------------------------------------------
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
    // 小能量机关规则转速为 pi/3 rad/s；估计值接近时吸附到该已知值，抑制噪声。
    if (poseGoodNow && std::abs(omega_ + kPi / 3.0) < 0.20) {
      omega_ = -kPi / 3.0;
      omegaValid_ = true;
      lastOmegaT_ = t;
    }
    if (newTarget) {
      shotsTarget_ = 0;
      alignedFrames_ = 0;
      trackFrames_ = 0;
      havePrevSol_ = false;
      cmdYawRate_ = 0.0;
      cmdPitchRate_ = 0.0;
      hitLatched_ = false;
      haveThetaEst_ = false;
      targetStartT_ = t;
      // 保留上次角速度（同一机关），过久则清零
      if (lastOmegaT_ < 0.0 || t - lastOmegaT_ > 0.8) {
        omega_ = 0.0;
        omegaValid_ = false;
      }
    }
    acquireStartT_ = 0.0;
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
  // 静止靶“停稳”判据：云台关节角速度足够小
  const bool movingStatic = std::abs(gimbal.yawVel) > 0.12 || std::abs(gimbal.pitchVel) > 0.12;

  // 目标世界极角/角速度的稳定估计：
  //   * 平时按角速度外推，不直接跟随每帧位姿 theta（云台晃动时位姿会抖）；
  //   * 只有“位姿可信 + 云台停稳”时才用 15% 的慢修正回拉，避免把抖动引入预测点。
  const bool omegaRecent = omegaValid_ && lastOmegaT_ >= 0.0 && (t - lastOmegaT_ < 0.6);
  const double omegaRaw = (omegaRecent && std::abs(omega_) > params_.staticOmega) ? omega_ : 0.0;
  if (!haveThetaEst_ || newTarget) {
    thetaEst_ = pending->theta;
    omegaEst_ = omegaRaw;
    thetaEstT_ = t;
    haveThetaEst_ = true;
  } else {
    thetaEst_ = wrap2Pi(thetaEst_ + omegaEst_ * (t - thetaEstT_));
    thetaEstT_ = t;
    if (poseGood && !movingStatic && std::abs(angleDiff(pending->theta, thetaEst_)) < 0.30) {
      thetaEst_ = wrap2Pi(thetaEst_ + 0.15 * angleDiff(pending->theta, thetaEst_));
    }
    if (poseGood && !movingStatic && omegaValid_) {
      omegaEst_ = 0.90 * omegaEst_ + 0.10 * omega_;
    }
  }
  if (std::abs(omegaEst_ + kPi / 3.0) < 0.20) {
    omegaEst_ = -kPi / 3.0;  // small 规则转速已知，吸附到该值
  }
  const bool movingMode = std::abs(omegaEst_) > params_.staticOmega;
  const bool useStatic = !movingMode;
  out.omega = omegaEst_;

  // ------------------------------------------------------------------
  // 5) 无目标：回到环中心姿态（2 s 后再小幅扫描）
  // ------------------------------------------------------------------
  if (pending == nullptr) {
    scanT_ += dt;
    if (acquireStartT_ <= 0.0) {
      acquireStartT_ = t;
    }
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
  // 6) 弹道/视觉伺服解算
  // ------------------------------------------------------------------
  // 期望像素：枪管与相机固连，瞄准时目标相对于相机光轴应位于
  //   u_des = cx
  //   v_des = cy + fy * (dz + drop) / (R + dy)
  // 其中 dz = 相机相对枪口的高度差，dy = 枪口相对相机的纵向差，drop 为弹道下坠。
  const Vec3 pcam = geom_.cameraPosition(gimbal.yaw, gimbal.pitch);
  // 当前瞄准用“位姿解算的靶心”（灯条拟合，比单看 theta 更准）；稳定 theta 只用于
  // 预测点/提前量/标注，避免把位姿抖动反馈进云台。
  const Vec3 targetCenterWorld = pending->centerWorld;
  const double range = clampd(length(targetCenterWorld - pcam), 1.2, 3.2);
  rangeEma_ = 0.8 * rangeEma_ + 0.2 * range;
  const double rangeSmooth = clampd(rangeEma_, 1.4, 2.6);

  const AimSolution worldSol = solveAim(geom_, targetCenterWorld, lastCmdYaw_, lastCmdPitch_,
                                        params_.yawOffsetDeg * kDeg2Rad,
                                        params_.pitchOffsetDeg * kDeg2Rad);
  double flightTime = worldSol.ok ? worldSol.flightTime : 0.16;

  // 运动靶的俯仰提前量：按稳定角速度外推飞行时刻的目标位置（主要补偿 z 方向运动）
  const double tLeadWorld = clampd(imageAge, 0.0, 0.15) + params_.latency + flightTime;
  const double thetaLeadWorld = wrap2Pi(thetaEst_ + omegaEst_ * tLeadWorld);
  const AimSolution worldSolLead = solveAim(geom_, geom_.targetCenter(thetaLeadWorld),
                                            lastCmdYaw_, lastCmdPitch_,
                                            params_.yawOffsetDeg * kDeg2Rad,
                                            params_.pitchOffsetDeg * kDeg2Rad);

  const double drop = 0.5 * geom_.gravity * flightTime * flightTime;
  const double dz = geom_.cameraOffset[2] - geom_.muzzleOffset[2];
  const double dy = geom_.muzzleOffset[1] - geom_.cameraOffset[1];
  const double vDes = cam_.cy + cam_.fy * (dz + drop) / (rangeSmooth + dy);
  const double eu = pending->centerPx.x - cam_.cx;
  const double ev = pending->centerPx.y - vDes;

  // 视觉伺服增益：只取误差的一部分，抑制“图像时延 + 云台高增益”的极限环
  constexpr double kVisualGain = 0.35;
  const double yawAim = gimbal.yaw - kVisualGain * eu / cam_.fx;
  const double pitchAim = gimbal.pitch - kVisualGain * ev / cam_.fy;

  // 目标角速度平滑估计（用于提前量；仅采用解算角的变化，不含云台反馈噪声）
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

  const double tLead = flightTime;
  // 提前量只来自“目标自身的世界速度”，不使用云台反馈/解算角差分，
  // 因此云台晃动不会通过提前量再反馈回云台。
  const bool leadActive = params_.lead && movingMode && std::hypot(eu, ev) < 80.0;
  double leadYaw = 0.0;
  if (leadActive) {
    const Vec3 targetVel(omegaEst_ * (-std::sin(thetaEst_)), 0.0,
                         omegaEst_ * std::cos(thetaEst_));
    const Vec3 rel = targetCenterWorld - pcam;
    const double rangeH = std::max(0.8, std::hypot(rel[0], rel[1]));
    const double yawTangentX = -std::cos(gimbal.yaw);
    const double yawTangentY = -std::sin(gimbal.yaw);
    const double bearingRate = (targetVel[0] * yawTangentX + targetVel[1] * yawTangentY) / rangeH;
    leadYaw = clampd(bearingRate * tLead, -0.05, 0.05);
  }
  const double leadPitch = 0.0;

  const bool useWorldAim = useStatic && poseGood;
  const bool holdStatic = useStatic && haveCmd_ && !useWorldAim &&
                          std::hypot(eu, ev) < 60.0;

  AimSolution sol;
  sol.ok = true;
  if (useWorldAim) {
    // 静止靶 + 高质量位姿：世界坐标弹道解算，配合“停稳再更新”获得最高精度
    sol = worldSol;
    sol.yaw = clampd(sol.yaw + params_.yawOffsetDeg * kDeg2Rad, -geom_.yawLimit, geom_.yawLimit);
    sol.pitch = clampd(sol.pitch - params_.pitchOffsetDeg * kDeg2Rad,
                       geom_.pitchMin, geom_.pitchMax);
  } else if (holdStatic) {
    // 静止靶已接近瞄准、但位姿暂不可信：保持当前指令，等云台停稳后再更新
    sol.yaw = lastCmdYaw_;
    sol.pitch = lastCmdPitch_;
    sol.flightTime = flightTime;
    sol.horizontalDistance = rangeSmooth;
  } else {
    // 运动靶：yaw 继续用像素伺服 + 目标速度提前量（small 跟踪主要靠它）；
    // pitch 用“预测目标位置 + 世界弹道”，抑制垂直方向过冲。
    sol.yaw = clampd(yawAim + leadYaw, -geom_.yawLimit, geom_.yawLimit);
    if (movingMode && poseGood && worldSolLead.ok) {
      sol.pitch = clampd(worldSolLead.pitch - params_.pitchOffsetDeg * kDeg2Rad,
                         geom_.pitchMin, geom_.pitchMax);
    } else {
      sol.pitch = clampd(pitchAim + leadPitch, geom_.pitchMin, geom_.pitchMax);
    }
    sol.flightTime = flightTime;
    sol.horizontalDistance = rangeSmooth;
  }

  out.target = *pending;
  out.targetTheta = thetaEst_;
  out.eu = eu;
  out.ev = ev;
  out.vDes = vDes;
  out.leadYaw = leadYaw;
  out.leadPitch = leadPitch;
  out.distance = rangeSmooth;
  out.flightTime = flightTime;
  out.predLead = 0.0;  // 绿色点显示“当前稳定靶心”，不再画到未来位置
  out.hasTarget = true;

  // ------------------------------------------------------------------
  // 7) 云台指令整形
  // ------------------------------------------------------------------
  const double rate = useStatic ? params_.maxCmdRate : params_.maxCmdRateMoving;
  // 静止靶：只有云台停稳后才跟踪新指令；运动靶：每帧跟踪
  const bool allowUpdate = useStatic ? ((useWorldAim && !movingStatic) || (!holdStatic))
                                     : true;
  updateShapedCommand(sol.yaw, sol.pitch, dt, rate, allowUpdate);

  // ------------------------------------------------------------------
  // 8) 开火门控
  // ------------------------------------------------------------------
  const double euRes = eu - leadYaw * cam_.fx;
  const double evRes = ev - leadPitch * cam_.fy;
  const double pixelErr = std::hypot(euRes, evRes);

  ++trackFrames_;
  bool aligned = false;
  if (useWorldAim) {
    const double errYaw = std::abs(wrapPi(gimbal.yaw - lastCmdYaw_));
    const double errPitch = std::abs(gimbal.pitch - lastCmdPitch_);
    aligned = gimbal.valid && poseGood && !movingStatic && trackFrames_ >= 5 &&
              errYaw < tolStatic && errPitch < tolStatic &&
              pixelErr < params_.firePixelTolerance;
  } else {
    const double pixelTol = movingMode ? params_.firePixelToleranceMoving
                                       : params_.firePixelTolerance;
    aligned = gimbal.valid && trackFrames_ >= 5 && pixelErr < pixelTol;
  }
  if (aligned) {
    ++alignedFrames_;
  } else {
    alignedFrames_ = 0;
  }

  const bool nearSwitch = movingMode && (t - targetStartT_ > params_.switchGuard);
  const bool canFire = params_.enableFire && sol.ok && aligned && alignedFrames_ >= 3 &&
                       shotsTarget_ < params_.maxShotsPerTarget && !nearSwitch;

  // 单发点射：满足开火条件时只下发一帧 mode=2，然后冷却 shotCooldown 秒再评估。
  // 这样不会在短时间内连发两颗，给弹丸飞行/裁判判定/视觉确认留出时间。
  const bool cooldownOk = (lastShotCmdT_ < 0.0) ||
                          (t - lastShotCmdT_ >= std::max(0.05, params_.shotCooldown));
  const bool trigger = canFire && (!params_.singleShot || cooldownOk);
  if (trigger) {
    lastShotCmdT_ = t;
  }
  out.fire = trigger;
  out.mode = trigger ? 2 : 1;
  out.yaw = lastCmdYaw_;
  out.pitch = lastCmdPitch_;
  out.yawVel = cmdVelYaw_;
  out.pitchVel = cmdVelPitch_;
  out.state = trigger ? "FIRE" : "TRACK";
  return out;
}

}  // namespace robomini_autoaim
