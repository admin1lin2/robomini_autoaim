// 待激活靶位姿解算。
//
// 两条互补的位姿解算链路：
//   1) 圆约束位姿解算（model-constrained pose）：
//      利用规则已知的靶心轨迹（半径 350 mm 的圆）与灯条几何，对旋转角 theta
//      做一维搜索，使 4/2 根灯条中心的重投影误差最小。该结果精度高、无深度二义性，
//      作为瞄准使用的位姿。
//   2) 通用 PnP（IPPE + LM）：
//      把灯条中心作为共面特征点，用 cv::solvePnP 独立解算靶面 6DoF 位姿，
//      用于交叉验证圆约束结果（输出 pnp_* 字段）。
//
// 世界坐标 -> 相机：p_cam = R_cam^T * (p_world - t_cam)
#pragma once

#include <opencv2/calib3d.hpp>

#include <vector>

#include "robomini_autoaim/common.hpp"
#include "robomini_autoaim/kinematics.hpp"
#include "robomini_autoaim/light_detector.hpp"

namespace robomini_autoaim
{

struct TargetSolution
{
  int state = 0;              // 1=pending, 2=active
  int barCount = 0;
  cv::Point2f centerPx{0.0f, 0.0f};

  double theta = 0.0;         // 靶心在旋转圆上的极角
  Vec3 centerWorld{0.0, 0.0, 0.0};
  Mat3 Rworld = Mat3::eye();  // 靶面系（X 切向 / Y 法向 / Z 径向）
  Vec3 normal{0.0, 0.0, 0.0};
  double reprojError = 0.0;   // 圆约束解算的灯条重投影 RMS（px）

  bool pnpValid = false;
  Vec3 pnpCenterWorld{0.0, 0.0, 0.0};
  Mat3 pnpRworld = Mat3::eye();
  double pnpError = 0.0;
  double poseDelta = 0.0;

  std::vector<cv::Point2f> observed;  // 参与解算的灯条中心（调试）
  std::vector<int> assignment;        // 观测 -> 模型灯条索引
};

class PoseSolver
{
public:
  PoseSolver(const LauncherGeometry &geom, const CameraIntrinsics &cam)
  : geom_(geom), cam_(cam) {}

  void setGeometry(const LauncherGeometry &geom) { geom_ = geom; }
  void setCamera(const CameraIntrinsics &cam) { cam_ = cam; }

  /// 解算一个靶聚类。Rcam 为相机->世界旋转，pcam 为相机世界坐标。
  /// thetaHint > 0 时先在 hint 附近局部搜索；局部结果不可信时自动回退全局搜索。
  bool solve(const TargetCluster &cluster, const Mat3 &Rcam, const Vec3 &pcam,
             TargetSolution &out, double thetaHint = -1.0, double hintRange = 0.0) const;

private:
  struct Projection
  {
    bool ok = false;
    std::vector<cv::Point2f> points;
    std::vector<double> axes;  // 灯条长轴方向（rad，mod pi）
  };

  Projection projectBars(double theta, int state, const Mat3 &Rcam, const Vec3 &pcam) const;

  /// 观测灯条到模型灯条的最近分配代价（像素距离² + 方向一致性）。
  bool assignmentCost(const std::vector<cv::Point2f> &obs,
                      const std::vector<double> &obsAxes,
                      const std::vector<cv::Point2f> &model,
                      const std::vector<double> &modelAxes,
                      double &cost,
                      std::vector<int> &assignment) const;

  LauncherGeometry geom_;
  CameraIntrinsics cam_;
  double orientationWeight_ = 6000.0;  // px²/rad²，用于打破 90° 对称二义性
  double localSearchStep_ = 0.010;    // 局部搜索步长（rad）
};

}  // namespace robomini_autoaim
