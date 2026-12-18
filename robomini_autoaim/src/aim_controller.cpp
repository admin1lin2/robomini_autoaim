// =============================================================================
//  aim_controller.cpp — 自瞄控制器实现
//
//  控制流程（每帧）：
//    弹丸计数 → 选待激活靶 → 命中确认
//    → 目标切换 + 靶心世界速度估计（PnP 靶心世界坐标回归）
//    → 预测落点（世界坐标）→ 抛物线反解 yaw/pitch → 差分速度/加速度
//    → 预测落点按 yaw/pitch 重投影得到实际描点 → 开火门控
//
//  定义（队伍确认版）：
//    * 预测落点：弹丸到达时刻靶心所在的世界坐标；
//        静止靶 = 靶心低通；运动靶 = 靶心世界坐标 + 靶心世界速度 × 总提前时间；
//    * 实际描点：预测落点按目标 yaw/pitch 重投影到相机的像素点；
//    * 目标 yaw/pitch：由预测落点与枪口位置用抛物线（低速平射解）反解；
//    * 开火：当前画面里的预测落点像素追上实际描点并连续稳定 N 帧。
// =============================================================================
#include "robomini_autoaim/aim_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robomini_autoaim
{

namespace
{
/// 靶心世界速度回归窗口（s）。仿真在 CPU 渲染下约 8~10 Hz，窗口需覆盖 4~8 帧。
constexpr double kVelWindow = 0.8;
/// 速度回归最少样本数。
constexpr int kVelMinSamples = 4;
/// 速度回归最少时间跨度（s，仿真时间）。仿真帧间隔随渲染负载在 0.02~0.2 s 变化，
/// 只按样本数（4 个）会在高帧率仿真时间下只用 ~0.1 s 的数据回归，PnP 质心抖动会被
/// 放大成 0.2~0.4 m/s 的假速度（切靶后预测落点乱飘）；要求窗口覆盖 ≥0.55 s 再回归。
constexpr double kVelMinSpan = 0.55;
/// 只有云台角速度低于该值时才把 PnP 靶心采样进世界速度回归（rad/s）。
constexpr double kVelGimbalGate = 1.5;
/// 只有云台已基本对准目标（当前图像时刻云台角 vs 上一帧目标 yaw/pitch 的误差和）时才采样。
/// 切靶/云台快速对准阶段 PnP 靶心受图像-云台时延残差影响，会回归出假世界速度，
/// 使预测落点乱飘；稳态跟踪（含 small）时该误差很小（实测 p75≈0.04 rad），采样照常。
constexpr double kVelAimErrGate = 0.08;
/// 允许的最大靶心世界速度（m/s）。
constexpr double kMaxWorldSpeed = 1.2;
/// 判定运动靶的进入/退出速度（m/s）。
constexpr double kMovingEnterSpeed = 0.14;
constexpr double kMovingLeaveSpeed = 0.07;
/// 固定靶靶心低通时间常数（s）。
constexpr double kFixedCenterTau = 0.30;
}  // namespace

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
  prevPendingPx_ = cv::Point2f(0.0f, 0.0f);
  prevCenterWorld_ = Vec3(0.0, 0.0, 0.0);
  lastSeenT_ = -1.0;
  centerHist_.clear();
  worldVel_ = Vec3(0.0, 0.0, 0.0);
  haveWorldVel_ = false;
  lastWorldVelT_ = -1.0;
  movingMode_ = false;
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
  haveFixedCenter_ = false;
  fixedCenterLp_ = Vec3(0.0, 0.0, 0.0);
  haveSet_ = false;
  lastYawSet_ = 0.0;
  lastPitchSet_ = 0.0;
  lastYawVel_ = 0.0;
  lastPitchVel_ = 0.0;
}

/**
 * @brief 云台指令整形：死区 + 一阶平滑 + 速度/加速度限幅。
 *
 * 主要用于无目标时的搜索/回中；跟踪状态下的指令直接取抛物线解 + 前馈。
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
    cmdVelYaw_ += clampd(-cmdVelYaw_, -maxStepVel, maxStepVel);
    cmdVelPitch_ += clampd(-cmdVelPitch_, -maxStepVel, maxStepVel);
  } else {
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
  // 待激活靶必须 4 根灯条完整且重投影可信，位姿才可用于更新世界速度/开火。
  const bool poseGoodNow = (pending != nullptr) && pending->barCount >= 4 &&
                           pending->reprojError < params_.maxReprojOmega;
  const double gimbalSpeed = std::hypot(gimbal.yawVel, gimbal.pitchVel);
  bool newTarget = false;
  if (pending != nullptr) {
    if (!havePrevPending_) {
      newTarget = true;
    } else {
      const double pxJump = std::hypot(pending->centerPx.x - prevPendingPx_.x,
                                       pending->centerPx.y - prevPendingPx_.y);
      const double worldJump = length(pending->centerWorld - prevCenterWorld_);
      // 目标切换判据：像素大幅跳变（相邻靶约 0.41 m），或云台较稳时
      // 靶心世界坐标大幅跳变。云台快速运动时 PnP 世界坐标受时延影响，不用于切换判据。
      if (pxJump > 180.0 || (poseGoodNow && gimbalSpeed < 1.2 && worldJump > 0.30)) {
        newTarget = true;
      }
    }

    // 云台是否已对准目标：用上一帧下发的目标 yaw/pitch 与当前图像时刻云台角比较。
    // 新切换目标 / 大角度调转时误差大，不采样；稳态跟踪时误差小，正常采样。
    double aimErr = 1e9;
    if (haveSet_) {
      aimErr = std::abs(wrapPi(gimbal.yaw - lastYawSet_)) +
               std::abs(gimbal.pitch - lastPitchSet_);
    }
    const bool settled = (gimbalSpeed < kVelGimbalGate) && (aimErr < kVelAimErrGate);

    if (!newTarget && poseGoodNow && settled) {
      // 靶心世界速度：对 PnP 靶心世界坐标 (x,z) 做线性回归（y 由靶面限制为常量）。
      if (!centerHist_.empty() &&
          length(pending->centerWorld - centerHist_.back().second) > 0.15) {
        centerHist_.clear();  // 位姿跳变，清空历史
        worldVel_ = Vec3(0.0, 0.0, 0.0);
        haveWorldVel_ = false;
      }
      centerHist_.emplace_back(t, pending->centerWorld);
      while (!centerHist_.empty() && t - centerHist_.front().first > kVelWindow) {
        centerHist_.pop_front();
      }
      const bool enoughSamples =
          static_cast<int>(centerHist_.size()) >= kVelMinSamples &&
          !centerHist_.empty() &&
          (t - centerHist_.front().first) >= kVelMinSpan;
      if (enoughSamples) {
        const double t0 = centerHist_.front().first;
        const double n = static_cast<double>(centerHist_.size());
        double sumT = 0.0, sumTT = 0.0, sumX = 0.0, sumZ = 0.0, sumTX = 0.0, sumTZ = 0.0;
        for (const auto &sample : centerHist_) {
          const double d = sample.first - t0;
          sumT += d;
          sumTT += d * d;
          sumX += sample.second[0];
          sumZ += sample.second[2];
          sumTX += d * sample.second[0];
          sumTZ += d * sample.second[2];
        }
        const double denom = n * sumTT - sumT * sumT;
        if (std::abs(denom) > 1e-8) {
          double vx = (n * sumTX - sumT * sumX) / denom;
          double vz = (n * sumTZ - sumT * sumZ) / denom;
          double speed = std::hypot(vx, vz);
          if (speed > kMaxWorldSpeed) {
            vx *= kMaxWorldSpeed / speed;
            vz *= kMaxWorldSpeed / speed;
            speed = kMaxWorldSpeed;
          }
          if (speed < kMovingLeaveSpeed) {
            vx = 0.0;
            vz = 0.0;
          }
          worldVel_ = Vec3(vx, 0.0, vz);
          haveWorldVel_ = true;
          lastWorldVelT_ = t;
        }
      }
    } else if (gimbalSpeed >= kVelGimbalGate) {
      // 云台快速运动时 PnP 靶心世界坐标受图像/云台时延影响，不能用于速度估计。
      centerHist_.clear();
      worldVel_ = Vec3(0.0, 0.0, 0.0);
      haveWorldVel_ = false;
    }
    if (haveWorldVel_ && lastWorldVelT_ >= 0.0 && t - lastWorldVelT_ > 0.5) {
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
      haveSet_ = false;
      centerHist_.clear();
      worldVel_ = Vec3(0.0, 0.0, 0.0);
      haveWorldVel_ = false;
      lastWorldVelT_ = -1.0;
      movingMode_ = false;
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
    if (haveWorldVel_ && lastWorldVelT_ >= 0.0 && t - lastWorldVelT_ > 0.5) {
      worldVel_ = Vec3(0.0, 0.0, 0.0);
      haveWorldVel_ = false;
    }
  }

  const bool poseGood = poseGoodNow;

  // 运动靶/静止靶状态：世界速度门限 + 迟滞，避免单帧噪声来回切换。
  if (!haveWorldVel_) {
    movingMode_ = false;
  } else {
    const double speed = length(worldVel_);
    if (speed > kMovingEnterSpeed) {
      movingMode_ = true;
    } else if (speed < kMovingLeaveSpeed) {
      movingMode_ = false;
    }
  }
  const bool movingMode = movingMode_;
  out.moving = movingMode;

  // 仅 HUD/消息使用的显示量（由靶心世界坐标换算，不参与预测/控制）。
  out.targetTheta = (pending != nullptr)
      ? wrap2Pi(std::atan2(pending->centerWorld[2] - geom_.runeHub[2],
                           pending->centerWorld[0] - geom_.runeHub[0]))
      : 0.0;
  {
    const Vec3 tangent(-std::sin(out.targetTheta), 0.0, std::cos(out.targetTheta));
    out.omega = geom_.runeRadius > 1e-6 ? worldVel_.dot(tangent) / geom_.runeRadius : 0.0;
  }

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
  // 6) 预测落点（世界坐标）+ 抛物线反解目标 yaw/pitch/vel/acc
  // ------------------------------------------------------------------
  const Vec3 pcam = geom_.cameraPosition(gimbal.yaw, gimbal.pitch);
  const Mat3 Rcam = geom_.cameraRotation(gimbal.yaw, gimbal.pitch);

  // 当前弹丸飞行时间（按当前靶心）；总提前时间 = 图像时延 + 处理/伺服延迟 + 飞行时间。
  const AimSolution aimAtNow = solveAim(geom_, pending->centerWorld, gimbal.yaw, gimbal.pitch,
                                        params_.yawOffsetDeg * kDeg2Rad,
                                        params_.pitchOffsetDeg * kDeg2Rad);
  const double flightTime = aimAtNow.ok ? aimAtNow.flightTime : 0.16;
  // 总提前时间 = 图像时刻到本帧决策的仿真时延（节点在检测/解算之后测量，含处理耗时）
  //           + 处理/舵机余量 latency
  //           + 弹丸飞行时间
  //           + 开火指令 -> 弹丸出膛的仿真时延（节点由 bullet_count 反馈测量；
  //             该时延是墙钟时间按仿真速率折算，随仿真快慢/启动方式变化，必须计入）。
  const double fireDelay = std::max(0.0, gimbal.fireDelay);
  const double tImpact = clampd(imageAge, 0.0, 0.45) + params_.latency + flightTime + fireDelay;

  // 预测落点：
  //   运动靶 = 靶心世界坐标 + 靶心世界速度 × 总提前时间；
  //   静止靶 = 靶心世界坐标的低通值（保留 fixed 的低通，抑制位姿抖动）。
  Vec3 impactWorld = fixedCenterLp_;
  if (movingMode) {
    impactWorld = pending->centerWorld + worldVel_ * tImpact;
  } else {
    if (!haveFixedCenter_) {
      fixedCenterLp_ = pending->centerWorld;
      haveFixedCenter_ = true;
    } else {
      const double alpha = dt / (kFixedCenterTau + dt);
      fixedCenterLp_ += (pending->centerWorld - fixedCenterLp_) * alpha;
    }
    impactWorld = fixedCenterLp_;
  }

  out.imageAge = imageAge;
  out.impactX = impactWorld[0];
  out.impactZ = impactWorld[2];
  out.worldVelX = worldVel_[0];
  out.worldVelZ = worldVel_[2];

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
    return out;
  }
  const double yawSet = aimImpact.yaw;
  const double pitchSet = aimImpact.pitch;

  // 速度/加速度：把预测落点按靶心世界速度前移 dt，再解一次抛物线，差分得到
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
  lastYawSet_ = yawSet;
  lastPitchSet_ = pitchSet;
  haveSet_ = true;

  // 预测落点在当前相机画面里的像素（PRED）。
  const Vec3 impactCam = mulT(Rcam, impactWorld - pcam);
  if (impactCam[2] <= 0.2) {
    out.state = "TRACK";
    out.hasTarget = true;
    out.fire = false;
    out.mode = 1;
    out.target = *pending;
    return out;
  }
  const cv::Point2d predPx = cam_.project(impactCam);

  // 实际描点：按目标 yaw/pitch（抛物线解）把预测落点重投影到相机，得到的像素点。
  const Mat3 Rset = geom_.cameraRotation(yawSet, pitchSet);
  const Vec3 pSet = geom_.cameraPosition(yawSet, pitchSet);
  const Vec3 impactSetCam = mulT(Rset, impactWorld - pSet);
  cv::Point2d expPx = predPx;
  if (impactSetCam[2] > 0.2) {
    expPx = cam_.project(impactSetCam);
  }
  const double ex = predPx.x - expPx.x;
  const double ey = predPx.y - expPx.y;

  out.target = *pending;
  out.yaw = yawSet;
  out.pitch = pitchSet;
  out.yawVel = yawVel;
  out.pitchVel = pitchVel;
  out.yawAcc = yawAcc;
  out.pitchAcc = pitchAcc;
  out.predU = predPx.x;
  out.predV = predPx.y;
  out.aimU = expPx.x;
  out.aimV = expPx.y;
  out.expU = expPx.x;
  out.expV = expPx.y;
  out.eu = ex;
  out.ev = ey;
  out.vDes = expPx.y;
  out.predLead = tImpact;
  out.distance = length(impactWorld - pcam);
  out.flightTime = flightTime;
  out.hasTarget = true;

  // ------------------------------------------------------------------
  // 7) 开火门控：当前预测落点像素追上实际描点并连续稳定 N 帧才开火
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
