#include "robomini_autoaim/pose_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robomini_autoaim
{

namespace
{

/**
 * @brief 计算 PnP 解的重投影 RMS 误差。
 * @param objectPoints 目标系 3D 点
 * @param imagePoints  观测像素点
 * @param K            相机内参矩阵
 * @param rvec         旋转向量
 * @param tvec         平移向量
 * @return 重投影 RMS（px）
 */
double rmsReprojection(const std::vector<cv::Point3f> &objectPoints,
                       const std::vector<cv::Point2f> &imagePoints,
                       const cv::Mat &K,
                       const cv::Mat &rvec,
                       const cv::Mat &tvec)
{
  std::vector<cv::Point2f> projected;
  cv::projectPoints(objectPoints, rvec, tvec, K, cv::noArray(), projected);
  double sum = 0.0;
  for (size_t i = 0; i < projected.size(); ++i) {
    const double dx = projected[i].x - imagePoints[i].x;
    const double dy = projected[i].y - imagePoints[i].y;
    sum += dx * dx + dy * dy;
  }
  return projected.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(projected.size()));
}

}  // namespace

/**
 * @brief 解算一个待激活靶的位姿（4 灯条排序 PnP）。
 *
 * 流程：
 *   1. 仅处理 pending（state==1）且观测到 4 根灯条的目标；
 *   2. 4 个观测灯条中心按像素 x+y 升序（并列时按 x-y 升序）确定起点，
 *      再按绕质心角度同向绕序，保证与菱形模型点构成合法的刚体对应；
 *   3. 模型点固定为菱形四点（靶面系 X=径向、Y=切向、Z=外法向）：
 *        ( a, 0, h)、(0, a, h)、(-a, 0, h)、(0,-a, h)；
 *   4. PnP(IPPE) 取法向朝向本方、重投影最小的解，再用 LM 精化；
 *   5. 输出靶心世界坐标、靶面->世界旋转（Z 轴为外法向）。
 *
 * theta 不再由本函数估计（由后续像素射线/旋转圆环节给出）。
 *
 * @param cluster   靶聚类
 * @param Rcam      相机->世界旋转
 * @param pcam      相机世界坐标
 * @param[out] out  解算结果
 * @param thetaHint 已废弃（保留签名兼容旧调用）
 * @param hintRange 已废弃（保留签名兼容旧调用）
 * @return 是否解算成功
 */
bool PoseSolver::solve(const TargetCluster &cluster, const Mat3 &Rcam, const Vec3 &pcam,
                       TargetSolution &out, double thetaHint, double hintRange) const
{
  (void)thetaHint;
  (void)hintRange;

  out = TargetSolution();
  out.state = cluster.state;
  out.barCount = static_cast<int>(cluster.bars.size());
  out.centerPx = cluster.center;

  // 仅 pending 且 4 根灯条完整时才能做 4 点 PnP
  if (cluster.state != 1 || cluster.bars.size() != 4) {
    return false;
  }

  std::vector<cv::Point2f> obs;
  obs.reserve(4);
  for (const auto &bar : cluster.bars) {
    obs.push_back(bar.center);
  }
  out.observed = obs;

  // 像素质心射线与靶心平面 y=hub.y 求交，得到稳定的靶心极角（对云台时延不敏感）。
  const Vec3 assocRayCam((cluster.center.x - cam_.cx) / cam_.fx,
                         (cluster.center.y - cam_.cy) / cam_.fy, 1.0);
  const Vec3 assocRay = mul(Rcam, assocRayCam);
  if (std::abs(assocRay[1]) < 1e-6) {
    return false;
  }
  const double assocHit = (geom_.runeHub[1] - pcam[1]) / assocRay[1];
  if (assocHit <= 0.0) {
    return false;
  }
  const Vec3 assocPoint = pcam + assocRay * assocHit;
  const double thetaPixel = std::atan2(assocPoint[2] - geom_.runeHub[2],
                                       assocPoint[0] - geom_.runeHub[0]);

  // ---------------- 1) 4 灯条数据关联 ----------------
  // 4 个灯条在靶面上形成正方形。按像素质心角度升序排列后，与固定的模型点绕序一一对应；
  // 任意起始点只相当于绕法向的旋转，因此该关联与相机姿态/靶面滚转角无关，不会像 θ_assoc
  // 那样在云台运动时被相机时延带偏。
  cv::Point2f mean(0.0f, 0.0f);
  for (const auto &p : obs) {
    mean += p;
  }
  mean *= 0.25f;
  std::vector<int> order{0, 1, 2, 3};
  std::sort(order.begin(), order.end(), [&](int lhs, int rhs) {
    return std::atan2(obs[static_cast<size_t>(lhs)].y - mean.y,
                      obs[static_cast<size_t>(lhs)].x - mean.x) <
           std::atan2(obs[static_cast<size_t>(rhs)].y - mean.y,
                      obs[static_cast<size_t>(rhs)].x - mean.x);
  });

  std::vector<cv::Point2f> imgPts;
  imgPts.reserve(4);
  for (int j : order) {
    imgPts.push_back(obs[static_cast<size_t>(j)]);
  }
  out.assignment = order;

  // ---------------- 2) 固定菱形模型点 ----------------
  const float a = static_cast<float>(geom_.barOffset);
  const float h = static_cast<float>(geom_.barFaceOffset);
  // 图像 atan2(y 向下) 升序对应的靶面绕序（Y+ -> X+ -> Y- -> X-）。
  const std::vector<cv::Point3f> objPts{
      cv::Point3f(0.0f, a, h),
      cv::Point3f(a, 0.0f, h),
      cv::Point3f(0.0f, -a, h),
      cv::Point3f(-a, 0.0f, h)};

  const cv::Mat K = (cv::Mat_<double>(3, 3) << cam_.fx, 0.0, cam_.cx,
                                               0.0, cam_.fy, cam_.cy,
                                               0.0, 0.0, 1.0);

  // ---------------- 3) IPPE 求位姿 ----------------
  std::vector<cv::Mat> rvecs;
  std::vector<cv::Mat> tvecs;
  const int nSolutions = cv::solvePnPGeneric(objPts, imgPts, K, cv::noArray(), rvecs, tvecs,
                                             false, cv::SOLVEPNP_IPPE);

  double bestErr = std::numeric_limits<double>::max();
  cv::Mat bestRvec;
  cv::Mat bestTvec;
  bool found = false;
  for (int i = 0; i < nSolutions; ++i) {
    const cv::Mat t = tvecs[static_cast<size_t>(i)];
    if (t.at<double>(2) <= 0.2) {
      continue;  // 必须在相机前方
    }
    const double err = rmsReprojection(objPts, imgPts, K, rvecs[static_cast<size_t>(i)], t);
    if (err < bestErr) {
      bestErr = err;
      bestRvec = rvecs[static_cast<size_t>(i)].clone();
      bestTvec = t.clone();
      found = true;
    }
  }
  if (!found) {
    return false;
  }

  // ---------------- 4) LM 精化并输出 ----------------
  cv::solvePnPRefineLM(objPts, imgPts, K, cv::noArray(), bestRvec, bestTvec);
  const double err = rmsReprojection(objPts, imgPts, K, bestRvec, bestTvec);

  cv::Mat R;
  cv::Rodrigues(bestRvec, R);
  const Mat3 RcamTarget(R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
                        R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
                        R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
  const Vec3 tCam(bestTvec.at<double>(0), bestTvec.at<double>(1), bestTvec.at<double>(2));
  const Mat3 Rpnp = mul(Rcam, RcamTarget);
  Vec3 centerWorld = pcam + mul(Rcam, tCam);

  // 四个共面灯条无法从图像区分靶面法向的正负，而规则保证靶面始终指向本方云台，
  // 因此 Z 轴直接取已知外法向；X 轴沿用 PnP 解在靶面内的方向并正交化。
  const Vec3 normalWorld = geom_.outwardNormal();
  Vec3 xAxis = mul(Rpnp, Vec3(1.0, 0.0, 0.0));
  xAxis -= normalWorld * xAxis.dot(normalWorld);
  double xLen = length(xAxis);
  if (xLen < 1e-6) {
    xAxis = mul(Rpnp, Vec3(0.0, 1.0, 0.0));
    xAxis -= normalWorld * xAxis.dot(normalWorld);
    xLen = length(xAxis);
  }
  if (xLen < 1e-6) {
    return false;
  }
  xAxis *= (1.0 / xLen);
  const Vec3 yAxis(normalWorld[1] * xAxis[2] - normalWorld[2] * xAxis[1],
                   normalWorld[2] * xAxis[0] - normalWorld[0] * xAxis[2],
                   normalWorld[0] * xAxis[1] - normalWorld[1] * xAxis[0]);
  const Mat3 Rworld(xAxis[0], yAxis[0], normalWorld[0],
                    xAxis[1], yAxis[1], normalWorld[1],
                    xAxis[2], yAxis[2], normalWorld[2]);

  // 基本几何一致性检查
  const Vec3 pc = mulT(Rcam, centerWorld - pcam);
  if (pc[2] < 0.5) {
    return false;
  }
  const double distance = length(centerWorld - pcam);
  if (distance < 0.8 || distance > 8.0) {
    return false;
  }
  // 有效性门限：重投影过大说明关联/位姿错误；PnP 靶心的极角必须与像素质心射线一致，
  // 否则是合并簇/错误关联产生的伪解。云台运动造成的径向偏移不改变极角，因此不受影响。
  const Vec3 rawCenter = centerWorld;
  const double dy = std::abs(rawCenter[1] - geom_.runeHub[1]);
  const double thetaRaw = std::atan2(rawCenter[2] - geom_.runeHub[2],
                                     rawCenter[0] - geom_.runeHub[0]);
  const double dTheta = std::abs(angleDiff(thetaRaw, thetaPixel));
  if (err > 5.0 || dy > 0.20 || dTheta > 0.35) {
    return false;
  }

  // 靶心世界坐标取像素质心射线 + 旋转圆（PnP 仅用于校验与面内姿态）：
  // 云台运动时相机角与图像存在时延，直接使用 PnP 世界中心会沿径向跳动。
  centerWorld = geom_.targetCenter(thetaPixel);

  // 枪口->靶心的视线方位（只做几何方向，不含弹道/重力补偿）。
  // 由相机位姿反推 pitch_link 世界旋转：Rcam = R_base*Rz*Rx*O（O 为 pitch->optical）。
  const Mat3 opticalFromPitch(1.0, 0.0, 0.0,
                              0.0, 0.0, 1.0,
                              0.0, -1.0, 0.0);
  const Mat3 RpitchWorld = mul(Rcam, transpose(opticalFromPitch));
  const Vec3 muzzle = pcam + mul(RpitchWorld, geom_.muzzleOffset - geom_.cameraOffset);
  const Vec3 los = centerWorld - muzzle;
  const double losHorizontal = std::hypot(los[0], los[1]);
  if (losHorizontal > 1e-6) {
    out.yaw = clampd(wrapPi(std::atan2(-los[0], los[1]) - geom_.baseYaw),
                     -geom_.yawLimit, geom_.yawLimit);
    out.pitch = clampd(std::atan2(los[2], losHorizontal), geom_.pitchMin, geom_.pitchMax);
  }

  out.centerWorld = centerWorld;
  out.Rworld = Rworld;
  out.normal = normalWorld;
  out.reprojError = err;
  out.frameValid = true;

  // PnP 结果即主结果；保留 pnp_* 字段供 HUD/调试使用
  out.pnpValid = true;
  out.pnpCenterWorld = rawCenter;
  out.pnpRworld = Rworld;
  out.pnpError = err;
  out.poseDelta = length(rawCenter - centerWorld);
  return true;
}

}  // namespace robomini_autoaim
