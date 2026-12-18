// =============================================================================
//  kinematics.hpp — 发射架正运动学 / 弹道 / 能量机关几何
//
//  坐标系与安装约定（与官方仿真模型一致，实车按标定结果改参数）：
//    * 世界系：Z 向上，x-y 为场地平面，蓝方在 -Y 侧；
//    * 发射架 base_link 原点/朝向由 side 决定：
//        blue: (0, -2.07, 0.31), yaw = 0
//        red : (0, +2.07, 0.31), yaw = pi
//    * yaw 关节绕 Z，pitch 关节绕 X；枪管在 pitch_link 中沿 +Y；
//    * SDF 中 pitch_joint 的 <pose> 相对 child link 定义，实测 FK：
//        pitch 轴在 yaw_link 系 z=0.29，pitch_link 在 yaw_link 系 z=0.145；
//    * 相机 sensor 相对 pitch_link：(0, 0.036, 0.075)，偏航 90°，光轴沿 +Y；
//    * 能量机关：靶心位于半径 R=0.35 m 的圆上，圆心 (0, ∓0.116, 0.928)；
//      靶面法向指向本方发射架；灯条沿径向/切向各 ±0.0475 m，前移 0.007 m。
// =============================================================================
#pragma once

#include "robomini_autoaim/common.hpp"

namespace robomini_autoaim
{

/**
 * @brief 发射架、相机、枪口与能量机关的几何/标定参数。
 *
 * 所有长度单位 m，角度单位 rad。实车部署时把这里的标定值替换为实测值即可。
 */
struct LauncherGeometry
{
  // ---- 安装 ----
  std::string side = "blue";             ///< 本方阵营（"blue" / "red"）
  Vec3 basePosition{0.0, -2.07, 0.31};   ///< base_link 世界坐标
  double baseYaw = 0.0;                  ///< base_link 世界偏航（蓝 0 / 红 pi）

  // ---- 云台连杆（yaw_link 系，单位 m）----
  double yawOffsetZ = 0.04;   ///< yaw_link 相对 base_link 的 z 偏置
  double pitchAxisZ = 0.29;   ///< pitch 轴在 yaw_link 系中的 z
  double pitchLinkZ = 0.145;  ///< pitch_link 在 yaw_link 系中的 z

  // ---- 相机/枪管外参（pitch_link 系）----
  Vec3 cameraOffset{0.0, 0.036, 0.075};  ///< 相机光心在 pitch_link 系的位置
  Vec3 muzzleOffset{0.0, 0.095, 0.0};    ///< 枪口在 pitch_link 系的位置

  // ---- 弹道 ----
  double bulletSpeed = 12.0;          ///< 弹丸初速（m/s）
  double gravity = 9.8;               ///< 重力加速度（m/s²）
  double muzzleForwardOffset = 0.025; ///< 仿真生成球时沿枪管前移的距离（m）

  // ---- 能量机关 ----
  Vec3 runeHub{0.0, -0.116, 0.928};  ///< 旋转圆心（蓝方；红方会由 side 设置）
  double runeRadius = 0.35;          ///< 靶心圆半径（m）
  double barOffset = 0.0475;         ///< 灯条中心相对靶心的径向/切向偏移（m）
  double barFaceOffset = 0.007;      ///< 灯条相对靶面前移量（m）
  double plateRadius = 0.0975;       ///< 靶面半径（有效命中圆盘，m）
  double targetCount = 5.0;          ///< 每侧靶数量

  // ---- 关节限位 ----
  double yawLimit = 90.0 * kDeg2Rad;   ///< 偏航限位（rad）
  double pitchMin = -10.0 * kDeg2Rad;  ///< 俯仰下限（rad）
  double pitchMax = 45.0 * kDeg2Rad;   ///< 俯仰上限（rad）

  /**
   * @brief 按阵营设置默认安装参数（base 位置/朝向、机关圆心）。
   * @param s "blue" 或 "red"（其他值按 blue 处理）
   */
  void configureSide(const std::string &s);

  /**
   * @brief 靶面外法向（指向本方发射架）。
   * @return 蓝方 (0,-1,0)，红方 (0,1,0)
   */
  Vec3 outwardNormal() const
  {
    return Vec3(0.0, side == "blue" ? -1.0 : 1.0, 0.0);
  }

  /**
   * @brief base_link 世界旋转。
   * @return Rz(baseYaw)
   */
  Mat3 baseRot() const { return rotZ(baseYaw); }

  /**
   * @brief 云台关节角 -> 枪口世界坐标。
   * @param yaw   偏航关节角（rad）
   * @param pitch 俯仰关节角（rad）
   * @return 枪口世界坐标（m）
   */
  Vec3 muzzlePosition(double yaw, double pitch) const;

  /**
   * @brief 云台关节角 -> 相机光心世界坐标。
   * @param yaw   偏航关节角（rad）
   * @param pitch 俯仰关节角（rad）
   * @return 相机光心世界坐标（m）
   */
  Vec3 cameraPosition(double yaw, double pitch) const;

  /**
   * @brief 云台关节角 -> 相机光学系世界旋转（X 右 / Y 下 / Z 前）。
   * @param yaw   偏航关节角（rad）
   * @param pitch 俯仰关节角（rad）
   * @return 相机->世界旋转矩阵
   */
  Mat3 cameraRotation(double yaw, double pitch) const;

  /**
   * @brief 云台关节角 -> 枪管方向（世界单位向量）。
   * @param yaw   偏航关节角（rad）
   * @param pitch 俯仰关节角（rad）
   * @return 枪管方向单位向量
   */
  Vec3 barrelDirection(double yaw, double pitch) const;

  /**
   * @brief 旋转圆上极角 theta 处的靶心世界坐标。
   * @param theta 靶心极角（rad）
   * @return 靶心世界坐标（m）
   */
  Vec3 targetCenter(double theta) const
  {
    return Vec3(runeHub[0] + runeRadius * std::cos(theta),
                runeHub[1],
                runeHub[2] + runeRadius * std::sin(theta));
  }

  /**
   * @brief 靶面坐标系（X=切向、Y=外法向、Z=X×Y）。
   * @param theta 靶心极角（rad）
   * @return 靶面->世界旋转矩阵
   */
  Mat3 targetFrame(double theta) const;

  /**
   * @brief 灯条中心世界坐标。
   * @param theta 靶心极角（rad）
   * @param state 1=pending（4 根全亮）；2=active（仅 2 根切向灯条）
   * @return 灯条中心世界坐标列表（pending 4 个 / active 2 个）
   */
  std::vector<Vec3> barCenters(double theta, int state) const;

  /**
   * @brief 靶心到相机光心的距离。
   * @param theta 靶心极角（rad）
   * @param yaw   当前偏航关节角（rad）
   * @param pitch 当前俯仰关节角（rad）
   * @return 距离（m）
   */
  double targetDistance(double theta, double yaw, double pitch) const
  {
    return length(targetCenter(theta) - cameraPosition(yaw, pitch));
  }
};

/**
 * @brief 一次瞄准解算的结果。
 */
struct AimSolution
{
  bool ok = false;                  ///< 是否解算成功（射程/弹道可达）
  double yaw = 0.0;                 ///< 云台偏航指令（rad）
  double pitch = 0.0;               ///< 云台俯仰指令（rad）
  double flightTime = 0.0;          ///< 弹丸飞行时间（s）
  double horizontalDistance = 0.0;  ///< 枪口到目标的水平距离（m）
  Vec3 muzzle{0.0, 0.0, 0.0};       ///< 解算使用的枪口世界坐标（m）
  double reachablePitchDeg = 0.0;   ///< 弹道俯仰角（deg，调试用）
};

/**
 * @brief 给定目标世界坐标，解算云台关节角（含重力补偿）。
 *
 * 采用“平射解”并迭代 3~6 次，以处理枪口位置随俯仰变化的问题。
 *
 * @param g            发射架几何
 * @param targetWorld  目标世界坐标（m）
 * @param yaw0         偏航迭代初值（rad）
 * @param pitch0       俯仰迭代初值（rad）
 * @param yawOffset    偏航标定补偿（rad）
 * @param pitchOffset  俯仰标定补偿（rad）
 * @return 瞄准解（ok=false 表示不可达）
 */
AimSolution solveAim(const LauncherGeometry &g,
                     const Vec3 &targetWorld,
                     double yaw0,
                     double pitch0,
                     double yawOffset = 0.0,
                     double pitchOffset = 0.0);

/**
 * @brief 由图像 bearing + 当前云台角解算瞄准角（相机相对法）。
 *
 * 只用“图像像素 + 固定相机外参 + 图像时刻云台角”，不依赖世界位姿；
 * 对相机/云台时间不同步、外参小误差的鲁棒性优于纯世界坐标法。
 *
 * @param g     发射架几何
 * @param cam   相机内参
 * @param u     目标中心像素 u
 * @param v     目标中心像素 v
 * @param range 目标距离估计（m）
 * @param yaw   图像时刻偏航关节角（rad）
 * @param pitch 图像时刻俯仰关节角（rad）
 * @return 瞄准解
 */
AimSolution solveAimFromBearing(const LauncherGeometry &g,
                                const CameraIntrinsics &cam,
                                double u,
                                double v,
                                double range,
                                double yaw,
                                double pitch);

/**
 * @brief 低速弹道（直接命中）俯仰角。
 *
 * 求解 tan(theta) = (v² - sqrt(v⁴ - g(g d² + 2 h v²))) / (g d) 的平射解。
 *
 * @param horizontalDistance 水平距离（m）
 * @param deltaZ             目标相对枪口的高度差（m）
 * @param speed              弹丸初速（m/s）
 * @param gravity            重力加速度（m/s²）
 * @param[out] pitch         解算出的俯仰角（rad）
 * @return 是否有解（初速不足/超出射程时返回 false）
 */
bool ballisticPitch(double horizontalDistance,
                    double deltaZ,
                    double speed,
                    double gravity,
                    double &pitch);

/**
 * @brief 由云台反馈计算当前枪口世界坐标（辅助函数）。
 * @param g     发射架几何
 * @param yaw   偏航关节角（rad）
 * @param pitch 俯仰关节角（rad）
 * @return 枪口世界坐标（m）
 */
inline Vec3 muzzleFromState(const LauncherGeometry &g, double yaw, double pitch)
{
  return g.muzzlePosition(yaw, pitch);
}

}  // namespace robomini_autoaim
