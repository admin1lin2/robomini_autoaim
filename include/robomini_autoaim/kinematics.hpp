// 发射架正运动学 / 弹道解算 / 能量机关几何模型。
//
// 坐标系约定（与官方仿真模型一致，实车可按标定结果改写参数）：
//   * 世界系：Z 向上，x-y 为场地平面，蓝方在 -Y 侧；
//   * 发射架 base_link 原点、朝向由 side 决定：
//       blue: (0, -2.07, 0.31), yaw = 0
//       red : (0, +2.07, 0.31), yaw = pi
//   * yaw 关节绕 Z 轴，pitch 关节绕 X 轴；枪管在 pitch_link 中沿 +Y。
//   * pitch 轴位于 yaw_link 系 z=0.29，pitch_link 位于 z=0.145
//     （SDF 中 joint <pose> 相对 child link 定义，实测 FK 已用图像重投影验证）。
//   * 相机 sensor 相对 pitch_link：(0, 0.036, 0.075)，偏航 90°，光轴沿 pitch_link +Y。
//   * 能量机关：5 个靶心位于半径 R=0.35 m 的圆上，圆心 (0, ∓0.116, 0.928)；
//     靶面法向指向本方发射架；灯条相对靶面中心沿径向/切向各 ±0.0475 m，
//     并向本方发射架方向前移 0.007 m。
#pragma once

#include "robomini_autoaim/common.hpp"

namespace robomini_autoaim
{

struct LauncherGeometry
{
  // ---- 安装 ----
  std::string side = "blue";
  Vec3 basePosition{0.0, -2.07, 0.31};
  double baseYaw = 0.0;

  // ---- 云台连杆（yaw_link 系，单位 m）----
  double yawOffsetZ = 0.04;
  double pitchAxisZ = 0.29;
  double pitchLinkZ = 0.145;

  // ---- 相机/枪管外参（pitch_link 系）----
  Vec3 cameraOffset{0.0, 0.036, 0.075};
  Vec3 muzzleOffset{0.0, 0.095, 0.0};

  // ---- 弹道 ----
  double bulletSpeed = 12.0;
  double gravity = 9.8;
  double muzzleForwardOffset = 0.025;  // 仿真插件生成球时沿枪管前移的距离

  // ---- 能量机关 ----
  Vec3 runeHub{0.0, -0.116, 0.928};
  double runeRadius = 0.35;
  double barOffset = 0.0475;      // 灯条中心相对靶心的径向/切向偏移
  double barFaceOffset = 0.007;   // 灯条相对靶面前移量
  double plateRadius = 0.0975;    // 靶面半径（有效命中圆盘）
  double targetCount = 5.0;

  // ---- 关节限位 ----
  double yawLimit = 90.0 * kDeg2Rad;
  double pitchMin = -10.0 * kDeg2Rad;
  double pitchMax = 45.0 * kDeg2Rad;

  /// 应用 side 的默认安装参数。
  void configureSide(const std::string &s);

  /// 靶面外法向（指向本方发射架）。
  Vec3 outwardNormal() const
  {
    return Vec3(0.0, side == "blue" ? -1.0 : 1.0, 0.0);
  }

  Mat3 baseRot() const { return rotZ(baseYaw); }

  /// 云台关节角 -> 枪口世界坐标。
  Vec3 muzzlePosition(double yaw, double pitch) const;

  /// 云台关节角 -> 相机光心世界坐标。
  Vec3 cameraPosition(double yaw, double pitch) const;

  /// 云台关节角 -> 相机光学系（X 右 / Y 下 / Z 前）世界旋转。
  Mat3 cameraRotation(double yaw, double pitch) const;

  /// 云台关节角 -> 枪管方向（世界单位向量）。
  Vec3 barrelDirection(double yaw, double pitch) const;

  /// 旋转圆上极角 theta 处的靶心世界坐标。
  Vec3 targetCenter(double theta) const
  {
    return Vec3(runeHub[0] + runeRadius * std::cos(theta),
                runeHub[1],
                runeHub[2] + runeRadius * std::sin(theta));
  }

  /// 靶面坐标系：X = 切向，Y = 外法向，Z = X x Y。
  Mat3 targetFrame(double theta) const;

  /// 灯条中心世界坐标。state: 1=pending（4 根全亮），2=active（仅左右 2 根切向灯条）。
  std::vector<Vec3> barCenters(double theta, int state) const;

  /// 靶心到相机距离。
  double targetDistance(double theta, double yaw, double pitch) const
  {
    return length(targetCenter(theta) - cameraPosition(yaw, pitch));
  }
};

struct AimSolution
{
  bool ok = false;
  double yaw = 0.0;
  double pitch = 0.0;
  double flightTime = 0.0;
  double horizontalDistance = 0.0;
  Vec3 muzzle{0.0, 0.0, 0.0};
  double reachablePitchDeg = 0.0;
};

/// 给定目标世界坐标，解算云台关节角（含重力补偿）。
/// yaw0/pitch0 作为迭代初值（也用于抑制多解）。
AimSolution solveAim(const LauncherGeometry &g,
                     const Vec3 &targetWorld,
                     double yaw0,
                     double pitch0,
                     double yawOffset = 0.0,
                     double pitchOffset = 0.0);

/// 由图像中靶心像素 + 当前云台角解算瞄准角（相机相对法）。
/// 该方法只用"图像 bearing + 固定相机外参"，不依赖世界位姿；
/// 对相机/云台时间不同步、外参小误差的鲁棒性明显优于世界坐标法。
AimSolution solveAimFromBearing(const LauncherGeometry &g,
                                const CameraIntrinsics &cam,
                                double u,
                                double v,
                                double range,
                                double yaw,
                                double pitch);

/// 低速弹道（直接命中）俯仰角；返回 false 表示初速不足/超出射程。
bool ballisticPitch(double horizontalDistance,
                    double deltaZ,
                    double speed,
                    double gravity,
                    double &pitch);

/// 由云台反馈计算当前枪口/枪管。
inline Vec3 muzzleFromState(const LauncherGeometry &g, double yaw, double pitch)
{
  return g.muzzlePosition(yaw, pitch);
}

}  // namespace robomini_autoaim
