// =============================================================================
//  pose_solver.cpp — 待激活靶位姿解算（4 灯条排序 PnP）
//
//  核心思路（队伍确认版）：
//    * 4 个观测灯条中心按像素 x+y 升序取点，模型四点固定为
//      左上、右上、左下、右下（靶面系 X 右 / Y 上 / Z 指向云台）；
//    * 不再做圆约束 θ 搜索、不再做单射分配、不再用环上极角算世界坐标；
//    * 直接 PnP 求靶心世界坐标与 Z 轴（靶面法向朝云台），X/Y 方向不作要求；
//    * yaw/pitch 定义为“枪口 → 靶心”的方位角（不含弹道补偿）。
// =============================================================================
#include "robomini_autoaim/pose_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robomini_autoaim
{

namespace
{

/// PnP 重投影误差门限（px）。
constexpr double kMaxReprojError = 5.0;
/// 靶面中心平面与旋转圆平面 y=hub.y 的最大允许偏差（m）。
constexpr double kMaxPlaneYError = 0.20;
/// 靶心到相机的距离范围（m）。
constexpr double kMinDistance = 0.8;
constexpr double kMaxDistance = 8.0;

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

/**
 * @brief 一次 PnP 候选解的结果。
 */
struct PnpCandidate
{
  bool ok = false;                    ///< 是否得到通过几何检查的解
  double err = std::numeric_limits<double>::max();  ///< 重投影 RMS（px）
  Mat3 Rworld = Mat3::eye();          ///< 靶面->世界旋转（Z 为外法向，X/Y 由 PnP 面内方向决定）
  Vec3 centerWorld{0.0, 0.0, 0.0};    ///< 靶心世界坐标（m）
  Vec3 normalWorld{0.0, 0.0, 0.0};    ///< 靶面外法向（世界，指向云台）
};

/**
 * @brief 用给定对应顺序做 IPPE + LM PnP，并做几何一致性检查。
 *
 * @param obs     4 个观测灯条中心（像素）
 * @param objPts  与 order 同序的 4 个模型点（靶面系）
 * @param order   观测索引顺序（order[k] 对应 objPts[k]）
 * @param Rcam    相机->世界旋转
 * @param pcam    相机世界坐标
 * @param cam     相机内参
 * @param geom    发射架/能量机关几何
 * @return 候选解；ok=false 表示无有效解
 */
PnpCandidate solveOrderedPnp(const std::vector<cv::Point2f> &obs,
                             const std::vector<cv::Point3f> &objPts,
                             const std::vector<int> &order,
                             const Mat3 &Rcam,
                             const Vec3 &pcam,
                             const CameraIntrinsics &cam,
                             const LauncherGeometry &geom)
{
  PnpCandidate out;
  if (order.size() != objPts.size() || objPts.size() != 4) {
    return out;
  }

  std::vector<cv::Point2f> imgPts;
  imgPts.reserve(order.size());
  for (int idx : order) {
    imgPts.push_back(obs[static_cast<size_t>(idx)]);
  }

  const cv::Mat K = (cv::Mat_<double>(3, 3) << cam.fx, 0.0, cam.cx,
                                               0.0, cam.fy, cam.cy,
                                               0.0, 0.0, 1.0);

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
    // 模型 Z 指向云台（即指向相机一侧）：相机系下法向与 t 的点积应为负。
    cv::Mat R;
    cv::Rodrigues(rvecs[static_cast<size_t>(i)], R);
    const cv::Mat nCam = R * (cv::Mat_<double>(3, 1) << 0.0, 0.0, 1.0);
    const double dot = nCam.at<double>(0) * t.at<double>(0) +
                       nCam.at<double>(1) * t.at<double>(1) +
                       nCam.at<double>(2) * t.at<double>(2);
    if (dot >= 0.0) {
      continue;  // 法向背对云台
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
    return out;
  }

  cv::solvePnPRefineLM(objPts, imgPts, K, cv::noArray(), bestRvec, bestTvec);
  const double err = rmsReprojection(objPts, imgPts, K, bestRvec, bestTvec);
  if (err > kMaxReprojError) {
    return out;
  }

  cv::Mat R;
  cv::Rodrigues(bestRvec, R);
  const Mat3 RcamTarget(R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
                        R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
                        R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
  const Vec3 tCam(bestTvec.at<double>(0), bestTvec.at<double>(1), bestTvec.at<double>(2));
  // 模型点位于灯条平面（z=0）：IPPE 要求物点共面于 z=0，因此 PnP 原点取灯条平面中心；
  // 靶心（靶面中心）在灯条平面后方法向 h 处（灯条相对靶面前移 barFaceOffset）。
  // 最终靶心 = PnP 平面中心 - 外法向 * barFaceOffset。
  const Vec3 barPlaneCenter = pcam + mul(Rcam, tCam);
  const Vec3 knownNormal = geom.outwardNormal();
  const Vec3 centerWorld = barPlaneCenter - knownNormal * geom.barFaceOffset;

  // 基本几何检查
  const Vec3 pc = mulT(Rcam, centerWorld - pcam);
  if (pc[2] < 0.5) {
    return out;
  }
  const double distance = length(centerWorld - pcam);
  if (distance < kMinDistance || distance > kMaxDistance) {
    return out;
  }
  // 靶面中心必须在旋转圆平面 y = hub.y 附近（只做平面一致性检查，不做环上极角约束）。
  if (std::abs(centerWorld[1] - geom.runeHub[1]) > kMaxPlaneYError) {
    return out;
  }

  const Mat3 Rpnp = mul(Rcam, RcamTarget);

  // Z 轴：规则保证靶面法向朝云台，取已知外法向（X/Y 不作要求）。
  // 同时用 PnP 得到的 Z 方向做校验，防止错误对应产生的伪解。
  const Vec3 pnpZ = mul(Rpnp, Vec3(0.0, 0.0, 1.0));
  if (pnpZ.dot(knownNormal) < 0.5) {
    return out;
  }

  // X/Y 由 PnP 面内方向正交化得到（不要求指向，仅用于绘制/调试）。
  Vec3 xAxis = mul(Rpnp, Vec3(1.0, 0.0, 0.0));
  xAxis -= knownNormal * xAxis.dot(knownNormal);
  double xLen = length(xAxis);
  if (xLen < 1e-6) {
    xAxis = mul(Rpnp, Vec3(0.0, 1.0, 0.0));
    xAxis -= knownNormal * xAxis.dot(knownNormal);
    xLen = length(xAxis);
  }
  if (xLen < 1e-6) {
    return out;
  }
  xAxis *= (1.0 / xLen);
  const Vec3 yAxis(knownNormal[1] * xAxis[2] - knownNormal[2] * xAxis[1],
                   knownNormal[2] * xAxis[0] - knownNormal[0] * xAxis[2],
                   knownNormal[0] * xAxis[1] - knownNormal[1] * xAxis[0]);
  const Mat3 Rworld(xAxis[0], yAxis[0], knownNormal[0],
                    xAxis[1], yAxis[1], knownNormal[1],
                    xAxis[2], yAxis[2], knownNormal[2]);

  out.ok = true;
  out.err = err;
  out.Rworld = Rworld;
  out.centerWorld = centerWorld;
  out.normalWorld = knownNormal;
  return out;
}

}  // namespace

/**
 * @brief 解算一个待激活靶的位姿（4 灯条排序 PnP）。
 *
 * 流程：
 *   1. 仅处理 pending（state==1）且恰好 4 根灯条的目标；
 *   2. 4 个观测中心按像素 x+y 升序，模型点固定为左上、右上、左下、右下；
 *   3. IPPE + LM（物点取灯条平面 z=0，避免 IPPE 的非共面误差）求灯条平面中心，
 *      再减去外法向 * barFaceOffset 得到靶心世界坐标；Z 轴取朝云台外法向；
 *   4. 若 x+y 顺序与模型四点无法构成刚体对应（重投影超限），
 *      退回“从 x+y 最小点起按绕质心同向绕序”的固定绕序（仍不做最优单射分配）；
 *   5. yaw/pitch 取枪口 -> 靶心的方位角（不含弹道补偿）。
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

  // 模型四点（灯条平面 z=0，IPPE 要求共面于 z=0）：
  // 左上(-s,+s)、右上(+s,+s)、左下(-s,-s)、右下(+s,-s)，Z 轴指向云台。
  // 实际 4 根灯条位于 ±径向/±切向，等价于该正方形绕 Z 旋转 45°；X/Y 方向不要求。
  const double a = geom_.barOffset;
  const double s = a / std::sqrt(2.0);
  const float sf = static_cast<float>(s);
  // 读序：左上、右上、左下、右下
  const std::vector<cv::Point3f> objReading{
      cv::Point3f(-sf, sf, 0.0f),
      cv::Point3f(sf, sf, 0.0f),
      cv::Point3f(-sf, -sf, 0.0f),
      cv::Point3f(sf, -sf, 0.0f)};
  // 绕序：左上、右上、右下、左下（与图像 y 向下时绕质心 atan2 升序一致）
  const std::vector<cv::Point3f> objCyclic{
      cv::Point3f(-sf, sf, 0.0f),
      cv::Point3f(sf, sf, 0.0f),
      cv::Point3f(sf, -sf, 0.0f),
      cv::Point3f(-sf, -sf, 0.0f)};

  // ---------------- 1) 主顺序：像素 x+y 升序 ----------------
  // x+y 并列时取图像中更靠上者（y 小），再按 x。
  std::vector<int> xyOrder{0, 1, 2, 3};
  std::sort(xyOrder.begin(), xyOrder.end(), [&](int lhs, int rhs) {
    const cv::Point2f &p = obs[static_cast<size_t>(lhs)];
    const cv::Point2f &q = obs[static_cast<size_t>(rhs)];
    const float sp = p.x + p.y;
    const float sq = q.x + q.y;
    if (std::abs(sp - sq) > 1e-3f) {
      return sp < sq;
    }
    if (std::abs(p.y - q.y) > 1e-3f) {
      return p.y < q.y;
    }
    return p.x < q.x;
  });

  PnpCandidate best = solveOrderedPnp(obs, objReading, xyOrder, Rcam, pcam, cam_, geom_);
  std::vector<int> usedOrder = xyOrder;

  // ---------------- 2) 回退：固定绕序（仅在 x+y 对应无法构成刚体解时） ----------------
  if (!best.ok) {
    cv::Point2f mean(0.0f, 0.0f);
    for (const auto &p : obs) {
      mean += p;
    }
    mean *= 0.25f;
    const int start = xyOrder.front();
    const double startAngle = std::atan2(obs[static_cast<size_t>(start)].y - mean.y,
                                         obs[static_cast<size_t>(start)].x - mean.x);
    std::vector<int> cycOrder{0, 1, 2, 3};
    std::sort(cycOrder.begin(), cycOrder.end(), [&](int lhs, int rhs) {
      const double ra = wrap2Pi(std::atan2(obs[static_cast<size_t>(lhs)].y - mean.y,
                                           obs[static_cast<size_t>(lhs)].x - mean.x) - startAngle);
      const double rb = wrap2Pi(std::atan2(obs[static_cast<size_t>(rhs)].y - mean.y,
                                           obs[static_cast<size_t>(rhs)].x - mean.x) - startAngle);
      return ra < rb;
    });
    PnpCandidate fallback = solveOrderedPnp(obs, objCyclic, cycOrder, Rcam, pcam, cam_, geom_);
    if (fallback.ok && (!best.ok || fallback.err < best.err)) {
      best = fallback;
      usedOrder = cycOrder;
    }
  }

  if (!best.ok) {
    return false;
  }

  out.centerWorld = best.centerWorld;
  out.Rworld = best.Rworld;
  out.normal = best.normalWorld;
  out.reprojError = best.err;
  out.frameValid = true;
  out.assignment = usedOrder;
  out.theta = 0.0;  // 不再输出环上极角

  // 枪口->靶心的视线方位（只做几何方向，不含弹道/重力补偿）。
  // 由相机位姿反推 pitch_link 世界旋转：Rcam = R_base*Rz*Rx*O（O 为 pitch->optical）。
  const Mat3 opticalFromPitch(1.0, 0.0, 0.0,
                              0.0, 0.0, 1.0,
                              0.0, -1.0, 0.0);
  const Mat3 RpitchWorld = mul(Rcam, transpose(opticalFromPitch));
  const Vec3 muzzle = pcam + mul(RpitchWorld, geom_.muzzleOffset - geom_.cameraOffset);
  const Vec3 los = out.centerWorld - muzzle;
  const double losHorizontal = std::hypot(los[0], los[1]);
  if (losHorizontal > 1e-6) {
    out.yaw = clampd(wrapPi(std::atan2(-los[0], los[1]) - geom_.baseYaw),
                     -geom_.yawLimit, geom_.yawLimit);
    out.pitch = clampd(std::atan2(los[2], losHorizontal), geom_.pitchMin, geom_.pitchMax);
  }

  // PnP 结果即主结果；保留 pnp_* 字段供 HUD/调试使用
  out.pnpValid = true;
  out.pnpCenterWorld = out.centerWorld;
  out.pnpRworld = out.Rworld;
  out.pnpError = out.reprojError;
  out.poseDelta = 0.0;
  return true;
}

}  // namespace robomini_autoaim
