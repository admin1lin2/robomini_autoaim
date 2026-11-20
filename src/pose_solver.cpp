#include "robomini_autoaim/pose_solver.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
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
 * @brief 把某极角下的模型灯条投影到图像，并计算灯条长轴的投影像素方向。
 *
 * 灯条长轴方向用“中心点”和“中心 + 0.02 m 沿长轴”两点投影之差得到；
 * 该方向用于 assignmentCost() 的方向一致性项。
 *
 * @param theta 靶心极角（rad）
 * @param state 1=pending（4 根），2=active（2 根）
 * @param Rcam  相机->世界旋转
 * @param pcam  相机世界坐标
 * @return 投影结果（ok=false 表示有灯条在相机后方）
 */
PoseSolver::Projection PoseSolver::projectBars(double theta, int state,
                                               const Mat3 &Rcam, const Vec3 &pcam) const
{
  Projection out;
  const std::vector<Vec3> bars = geom_.barCenters(theta, state);
  std::vector<Vec3> axes;
  const Vec3 er(std::cos(theta), 0.0, std::sin(theta));
  const Vec3 et(-std::sin(theta), 0.0, std::cos(theta));
  if (state == 1) {
    axes = {er, er, et, et};
  } else {
    axes = {et, et};
  }
  out.points.reserve(bars.size());
  out.axes.reserve(bars.size());
  for (size_t i = 0; i < bars.size(); ++i) {
    const Vec3 pc = mulT(Rcam, bars[i] - pcam);
    const Vec3 pc2 = mulT(Rcam, bars[i] + axes[i] * 0.02 - pcam);
    if (pc[2] < 0.15 || pc2[2] < 0.15) {
      return out;  // 在相机后方，非法
    }
    out.points.push_back(cv::Point2f(static_cast<float>(cam_.fx * pc[0] / pc[2] + cam_.cx),
                                    static_cast<float>(cam_.fy * pc[1] / pc[2] + cam_.cy)));
    const cv::Point2f p2(static_cast<float>(cam_.fx * pc2[0] / pc2[2] + cam_.cx),
                         static_cast<float>(cam_.fy * pc2[1] / pc2[2] + cam_.cy));
    if (i < axes.size()) {
      out.axes.push_back(std::atan2(p2.y - out.points.back().y, p2.x - out.points.back().x));
    }
  }
  out.ok = true;
  return out;
}

/**
 * @brief 计算观测灯条到模型灯条的最优单射分配代价。
 *
 * 通过回溯枚举 n! 种分配（n<=4），代价为像素距离² + 方向误差²。
 * 方向项权重由 orientationWeight_ 控制，用于打破 90° 旋转对称。
 *
 * @param obs        观测灯条中心（px）
 * @param obsAxes    观测灯条长轴方向（rad）
 * @param model      模型灯条中心投影（px）
 * @param modelAxes  模型灯条长轴方向（rad）
 * @param[out] cost        最小代价
 * @param[out] assignment  观测->模型索引
 * @return 是否存在可行分配
 */
bool PoseSolver::assignmentCost(const std::vector<cv::Point2f> &obs,
                                const std::vector<double> &obsAxes,
                                const std::vector<cv::Point2f> &model,
                                const std::vector<double> &modelAxes,
                                double &cost,
                                std::vector<int> &assignment) const
{
  const size_t n = obs.size();
  const size_t m = model.size();
  if (n == 0 || n > m) {
    return false;
  }
  std::vector<int> idx(n);
  std::vector<bool> used(m, false);
  double best = std::numeric_limits<double>::max();
  std::vector<int> bestIdx(n);

  // 回溯枚举单射分配（n <= 4）
  std::function<void(size_t, double)> rec = [&](size_t k, double acc) {
    if (acc >= best) {
      return;
    }
    if (k == n) {
      best = acc;
      bestIdx = idx;
      return;
    }
    for (size_t j = 0; j < m; ++j) {
      if (used[j]) {
        continue;
      }
      used[j] = true;
      idx[k] = static_cast<int>(j);
      const double dx = obs[k].x - model[j].x;
      const double dy = obs[k].y - model[j].y;
      double term = dx * dx + dy * dy;
      if (k < obsAxes.size() && j < modelAxes.size()) {
        double da = std::fmod(obsAxes[k] - modelAxes[j], kPi);
        if (da < 0.0) {
          da += kPi;
        }
        da = std::min(da, kPi - da);  // 灯条无方向性，取 mod pi
        term += orientationWeight_ * da * da;
      }
      rec(k + 1, acc + term);
      used[j] = false;
    }
  };
  rec(0, 0.0);
  if (best == std::numeric_limits<double>::max()) {
    return false;
  }
  cost = best;
  assignment = bestIdx;
  return true;
}

/**
 * @brief 解算一个靶聚类的位姿（圆约束 + PnP 交叉验证）。
 *
 * 流程：
 *   1. 若有 theta 先验，做局部搜索；否则/局部不可信时做全局粗搜；
 *   2. 对最优 theta 做局部细化，得到靶心世界坐标/靶面旋转/重投影误差；
 *   3. 若为 pending 且观测到 4 根灯条，再做独立 PnP（IPPE + LM）交叉验证。
 *
 * @param cluster   靶聚类
 * @param Rcam      相机->世界旋转
 * @param pcam      相机世界坐标
 * @param[out] out  解算结果
 * @param thetaHint 极角先验（rad；<0 表示无先验）
 * @param hintRange 先验搜索半径（rad）
 * @return 是否解算成功
 */
bool PoseSolver::solve(const TargetCluster &cluster, const Mat3 &Rcam, const Vec3 &pcam,
                       TargetSolution &out, double thetaHint, double hintRange) const
{
  out = TargetSolution();
  out.state = cluster.state;
  out.barCount = static_cast<int>(cluster.bars.size());
  out.centerPx = cluster.center;
  if (cluster.bars.size() < 2 || cluster.state == 0) {
    return false;
  }

  std::vector<cv::Point2f> obs;
  std::vector<double> obsAxes;
  obs.reserve(cluster.bars.size());
  obsAxes.reserve(cluster.bars.size());
  for (const auto &bar : cluster.bars) {
    obs.push_back(bar.center);
    obsAxes.push_back(static_cast<double>(bar.angle));
  }
  out.observed = obs;

  // ---------------- 1) 圆约束位姿解算 ----------------
  double bestCost = std::numeric_limits<double>::max();
  double bestTheta = 0.0;
  std::vector<int> bestAssign;
  const int coarseSteps = 120;  // 3 度
  const double coarseStep = 2.0 * kPi / coarseSteps;

  // 1a) 有上一帧角度提示时先做局部搜索（显著降低计算量并抑制跳变）
  if (thetaHint >= 0.0 && hintRange > 0.0) {
    const int n = static_cast<int>(2.0 * hintRange / localSearchStep_);
    for (int i = 0; i <= n; ++i) {
      const double theta = wrap2Pi(thetaHint - hintRange + i * localSearchStep_);
      const Projection proj = projectBars(theta, cluster.state, Rcam, pcam);
      if (!proj.ok) {
        continue;
      }
      double cost = 0.0;
      std::vector<int> assign;
      if (!assignmentCost(obs, obsAxes, proj.points, proj.axes, cost, assign)) {
        continue;
      }
      if (cost < bestCost) {
        bestCost = cost;
        bestTheta = theta;
        bestAssign = assign;
      }
    }
    // 局部结果明显不可信（目标切换/提示过期）时回退全局
    if (bestCost / static_cast<double>(obs.size()) > 400.0) {
      bestCost = std::numeric_limits<double>::max();
    }
  }

  if (bestCost == std::numeric_limits<double>::max()) {
  for (int i = 0; i < coarseSteps; ++i) {
    const double theta = i * coarseStep;
    const Projection proj = projectBars(theta, cluster.state, Rcam, pcam);
    if (!proj.ok) {
      continue;
    }
    double cost = 0.0;
    std::vector<int> assign;
    if (!assignmentCost(obs, obsAxes, proj.points, proj.axes, cost, assign)) {
      continue;
    }
    if (cost < bestCost) {
      bestCost = cost;
      bestTheta = theta;
      bestAssign = assign;
    }
  }
  }

  if (bestCost == std::numeric_limits<double>::max()) {
    return false;
  }

  // 局部细化
  const double refineRange = coarseStep * 1.5;
  const int refineSteps = 100;
  for (int i = 0; i <= refineSteps; ++i) {
    const double theta = wrap2Pi(bestTheta - refineRange + 2.0 * refineRange * i / refineSteps);
    const Projection proj = projectBars(theta, cluster.state, Rcam, pcam);
    if (!proj.ok) {
      continue;
    }
    double cost = 0.0;
    std::vector<int> assign;
    if (!assignmentCost(obs, obsAxes, proj.points, proj.axes, cost, assign)) {
      continue;
    }
    if (cost < bestCost) {
      bestCost = cost;
      bestTheta = theta;
      bestAssign = assign;
    }
  }

  out.theta = bestTheta;
  out.centerWorld = geom_.targetCenter(bestTheta);
  out.Rworld = geom_.targetFrame(bestTheta);
  out.normal = geom_.outwardNormal();
  out.reprojError = std::sqrt(bestCost / static_cast<double>(obs.size()));
  out.assignment = bestAssign;

  // 基本几何一致性检查
  const Vec3 pc = mulT(Rcam, out.centerWorld - pcam);
  if (pc[2] < 0.5) {
    return false;
  }
  const double distance = length(out.centerWorld - pcam);
  if (distance < 0.8 || distance > 8.0) {
    return false;
  }

  // ---------------- 2) 独立 PnP（仅 pending，4 根灯条）----------------
  if (cluster.state == 1 && obs.size() == 4) {
    // 观测点按绕质心的角度排序，与正方形模型四个顶点同序对应
    cv::Point2f mean(0.0f, 0.0f);
    for (const auto &p : obs) {
      mean += p;
    }
    mean *= 0.25f;
    std::vector<int> order{0, 1, 2, 3};
    std::sort(order.begin(), order.end(), [&](int a, int b) {
      return std::atan2(obs[static_cast<size_t>(a)].y - mean.y, obs[static_cast<size_t>(a)].x - mean.x) <
             std::atan2(obs[static_cast<size_t>(b)].y - mean.y, obs[static_cast<size_t>(b)].x - mean.x);
    });
    std::vector<cv::Point2f> imgPts;
    for (int i : order) {
      imgPts.push_back(obs[static_cast<size_t>(i)]);
    }

    const double a = geom_.barOffset;
    const float y = static_cast<float>(geom_.barFaceOffset);
    // 目标系：X 切向、Y 法向、Z 径向；灯条中心 = (±a, y, 0) 或 (0, y, ±a)
    const std::vector<cv::Point3f> objPts{
        cv::Point3f(static_cast<float>(a), y, 0.0f),
        cv::Point3f(0.0f, y, static_cast<float>(a)),
        cv::Point3f(static_cast<float>(-a), y, 0.0f),
        cv::Point3f(0.0f, y, static_cast<float>(-a))};

    const cv::Mat K = (cv::Mat_<double>(3, 3) << cam_.fx, 0.0, cam_.cx,
                                                 0.0, cam_.fy, cam_.cy,
                                                 0.0, 0.0, 1.0);
    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;
    const int nSolutions = cv::solvePnPGeneric(objPts, imgPts, K, cv::noArray(), rvecs, tvecs,
                                               false, cv::SOLVEPNP_IPPE, cv::noArray(),
                                               cv::noArray(), cv::noArray());
    double bestErr = std::numeric_limits<double>::max();
    cv::Mat bestRvec;
    cv::Mat bestTvec;
    bool found = false;
    for (int i = 0; i < nSolutions; ++i) {
      cv::Mat R;
      cv::Rodrigues(rvecs[static_cast<size_t>(i)], R);
      const cv::Mat normalCam = R * (cv::Mat_<double>(3, 1) << 0.0, 1.0, 0.0);
      const cv::Mat t = tvecs[static_cast<size_t>(i)];
      const double dot = normalCam.at<double>(0) * t.at<double>(0) +
                         normalCam.at<double>(1) * t.at<double>(1) +
                         normalCam.at<double>(2) * t.at<double>(2);
      if (dot >= 0.0) {
        continue;  // 法向背对相机
      }
      const double err = rmsReprojection(objPts, imgPts, K, rvecs[static_cast<size_t>(i)], t);
      if (err < bestErr) {
        bestErr = err;
        bestRvec = rvecs[static_cast<size_t>(i)].clone();
        bestTvec = t.clone();
        found = true;
      }
    }
    if (found) {
      cv::solvePnPRefineLM(objPts, imgPts, K, cv::noArray(), bestRvec, bestTvec);
      const double err = rmsReprojection(objPts, imgPts, K, bestRvec, bestTvec);
      cv::Mat R;
      cv::Rodrigues(bestRvec, R);
      const Mat3 RcamTarget(R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
                            R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
                            R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
      const Vec3 tCam(bestTvec.at<double>(0), bestTvec.at<double>(1), bestTvec.at<double>(2));
      const Vec3 normalWorld = mul(Rcam, mul(RcamTarget, Vec3(0.0, 1.0, 0.0)));
      // 法向应指向本方发射架，否则视为解错误
      if (normalWorld.dot(geom_.outwardNormal()) > 0.5) {
        out.pnpValid = true;
        out.pnpCenterWorld = pcam + mul(Rcam, tCam);
        out.pnpRworld = mul(Rcam, RcamTarget);
        out.pnpError = err;
        out.poseDelta = length(out.pnpCenterWorld - out.centerWorld);
      }
    }
  }

  out.frameValid = true;
  return true;
}

}  // namespace robomini_autoaim
