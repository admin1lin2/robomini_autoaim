#include "robomini_autoaim/kinematics.hpp"

namespace robomini_autoaim
{

void LauncherGeometry::configureSide(const std::string &s)
{
  side = (s == "red") ? "red" : "blue";
  if (side == "red") {
    basePosition = Vec3(0.0, 2.07, 0.31);
    baseYaw = kPi;
    runeHub = Vec3(0.0, 0.116, 0.928);
  } else {
    basePosition = Vec3(0.0, -2.07, 0.31);
    baseYaw = 0.0;
    runeHub = Vec3(0.0, -0.116, 0.928);
  }
}

Vec3 LauncherGeometry::muzzlePosition(double yaw, double pitch) const
{
  // yaw_link 系下：pitch 轴位置 + 绕 X 旋转后的 (pitch_link 偏移 + 枪口偏移)
  const Vec3 pitchLinkInYaw(
      0.0, 0.0, pitchAxisZ + 0.0);
  const Vec3 offsetInPitchYaw(
      0.0,
      muzzleOffset[1],
      pitchLinkZ - pitchAxisZ + muzzleOffset[2]);
  const Vec3 inYaw = pitchLinkInYaw + mul(rotX(pitch), offsetInPitchYaw);
  const Vec3 baseFrame = Vec3(0.0, 0.0, yawOffsetZ) + mul(rotZ(yaw), inYaw);
  return basePosition + mul(baseRot(), baseFrame);
}

Vec3 LauncherGeometry::cameraPosition(double yaw, double pitch) const
{
  const Vec3 pitchLinkInYaw(0.0, 0.0, pitchAxisZ);
  const Vec3 offsetInPitchYaw(
      cameraOffset[0],
      cameraOffset[1],
      pitchLinkZ - pitchAxisZ + cameraOffset[2]);
  const Vec3 inYaw = pitchLinkInYaw + mul(rotX(pitch), offsetInPitchYaw);
  const Vec3 baseFrame = Vec3(0.0, 0.0, yawOffsetZ) + mul(rotZ(yaw), inYaw);
  return basePosition + mul(baseRot(), baseFrame);
}

Mat3 LauncherGeometry::cameraRotation(double yaw, double pitch) const
{
  // pitch_link 光学系：X 右、Y 下、Z 前（ROS 光学系约定）。
  const Mat3 opticalFromPitch(1.0, 0.0, 0.0,
                              0.0, 0.0, 1.0,
                              0.0, -1.0, 0.0);
  return mul(mul(mul(baseRot(), rotZ(yaw)), rotX(pitch)), opticalFromPitch);
}

Vec3 LauncherGeometry::barrelDirection(double yaw, double pitch) const
{
  return mul(mul(mul(baseRot(), rotZ(yaw)), rotX(pitch)), Vec3(0.0, 1.0, 0.0));
}

Mat3 LauncherGeometry::targetFrame(double theta) const
{
  const Vec3 et(-std::sin(theta), 0.0, std::cos(theta));
  const Vec3 n = outwardNormal();
  const Vec3 z = et.cross(n);  // 蓝方: e_r；红方: -e_r（保持右手系）
  return Mat3(et[0], n[0], z[0],
              et[1], n[1], z[1],
              et[2], n[2], z[2]);
}

std::vector<Vec3> LauncherGeometry::barCenters(double theta, int state) const
{
  const Vec3 er(std::cos(theta), 0.0, std::sin(theta));
  const Vec3 et(-std::sin(theta), 0.0, std::cos(theta));
  const Vec3 base = targetCenter(theta) + outwardNormal() * barFaceOffset;
  std::vector<Vec3> bars;
  if (state == 1) {  // pending: 4 根全亮
    bars.push_back(base + er * barOffset);   // 径向外
    bars.push_back(base - er * barOffset);   // 径向内
    bars.push_back(base + et * barOffset);   // 切向 +
    bars.push_back(base - et * barOffset);   // 切向 -
  } else if (state == 2) {  // active: 仅切向左右两根
    bars.push_back(base + et * barOffset);
    bars.push_back(base - et * barOffset);
  }
  return bars;
}

bool ballisticPitch(double horizontalDistance,
                    double deltaZ,
                    double speed,
                    double gravity,
                    double &pitch)
{
  if (!(horizontalDistance > 1e-4) || !(speed > 1e-3)) {
    return false;
  }
  const double v2 = speed * speed;
  const double v4 = v2 * v2;
  const double disc = v4 - gravity * (gravity * horizontalDistance * horizontalDistance +
                                      2.0 * deltaZ * v2);
  if (disc < 0.0) {
    return false;
  }
  // 平射解（低伸弹道），另一解为高抛。
  const double tanTheta = (v2 - std::sqrt(disc)) / (gravity * horizontalDistance);
  pitch = std::atan(tanTheta);
  return std::isfinite(pitch);
}

AimSolution solveAimFromBearing(const LauncherGeometry &g,
                                const CameraIntrinsics &cam,
                                double u,
                                double v,
                                double range,
                                double yaw,
                                double pitch)
{
  AimSolution out;
  range = clampd(range, 0.8, 6.0);
  // 图像 bearing -> 相机光学系单位方向
  const Vec3 dCam((u - cam.cx) / cam.fx,
                  (v - cam.cy) / cam.fy,
                  1.0);
  const Vec3 dCamN = dCam * (1.0 / length(dCam));
  // 光学系 -> pitch_link 系（Rpo 的列：X=(1,0,0), Y=(0,0,-1), Z=(0,1,0)）
  const Vec3 dPitch(dCamN[0], dCamN[2], -dCamN[1]);
  // 靶点在 pitch 系中的位置（含相机安装偏置），再减去枪口偏置
  const Vec3 targetPitch = dPitch * range + g.cameraOffset;
  const Vec3 d = targetPitch - g.muzzleOffset;
  // pitch 系 -> yaw 系（用图像时刻的 pitch；该变换与图像严格配对时对时间同步不敏感）
  const Vec3 dYaw = mul(rotX(pitch), d);
  const double dh = std::hypot(dYaw[0], dYaw[1]);
  if (dh < 1e-3) {
    return out;
  }
  const double yawInc = std::atan2(-dYaw[0], dYaw[1]);
  out.yaw = clampd(wrapPi(yaw + yawInc), -g.yawLimit, g.yawLimit);
  double p = pitch;
  if (!ballisticPitch(dh, dYaw[2], g.bulletSpeed, g.gravity, p)) {
    return out;
  }
  out.pitch = clampd(p, g.pitchMin, g.pitchMax);
  out.horizontalDistance = dh;
  out.muzzle = g.muzzlePosition(out.yaw, out.pitch);
  out.flightTime = dh / std::max(1e-3, g.bulletSpeed * std::cos(out.pitch));
  out.ok = true;
  out.reachablePitchDeg = out.pitch * kRad2Deg;
  return out;
}

AimSolution solveAim(const LauncherGeometry &g,
                     const Vec3 &targetWorld,
                     double yaw0,
                     double pitch0,
                     double yawOffset,
                     double pitchOffset)
{
  AimSolution out;
  double yaw = yaw0;
  double pitch = pitch0;
  Vec3 muzzle = g.muzzlePosition(yaw, pitch);
  double dh = 0.0;
  bool ballisticOk = false;

  for (int iter = 0; iter < 6; ++iter) {
    muzzle = g.muzzlePosition(yaw, pitch);
    const Vec3 d = targetWorld - muzzle;
    dh = std::hypot(d[0], d[1]);
    if (dh < 1e-4) {
      break;
    }
    const double worldYaw = std::atan2(-d[0], d[1]);
    yaw = clampd(wrapPi(worldYaw - g.baseYaw), -g.yawLimit, g.yawLimit);

    ballisticOk = ballisticPitch(dh, d[2], g.bulletSpeed, g.gravity, pitch);
    if (!ballisticOk) {
      pitch = g.pitchMax;
      break;
    }
    pitch = clampd(pitch, g.pitchMin, g.pitchMax);
  }

  // 用最终关节角再算一次（枪口位置随俯仰变化）
  muzzle = g.muzzlePosition(yaw, pitch);
  const Vec3 d = targetWorld - muzzle;
  dh = std::hypot(d[0], d[1]);
  ballisticOk = ballisticPitch(dh, d[2], g.bulletSpeed, g.gravity, pitch);
  pitch = clampd(pitch, g.pitchMin, g.pitchMax);
  const double worldYaw = std::atan2(-d[0], d[1]);
  yaw = clampd(wrapPi(worldYaw - g.baseYaw), -g.yawLimit, g.yawLimit);

  out.ok = ballisticOk && dh > 0.3;
  out.yaw = clampd(yaw + yawOffset, -g.yawLimit, g.yawLimit);
  out.pitch = clampd(pitch + pitchOffset, g.pitchMin, g.pitchMax);
  out.horizontalDistance = dh;
  out.muzzle = muzzle;
  out.reachablePitchDeg = pitch * kRad2Deg;
  const double cosPitch = std::cos(out.pitch);
  out.flightTime = (cosPitch > 1e-3) ? dh / (g.bulletSpeed * cosPitch) : 0.0;
  return out;
}

}  // namespace robomini_autoaim
