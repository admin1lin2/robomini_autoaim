// =============================================================================
//  pose_solver.hpp — 待激活靶位姿解算
//
//  两条互补的位姿解算链路：
//    1) 圆约束位姿（model-constrained pose）：
//       利用规则已知的靶心轨迹（半径 350 mm 的圆）与灯条几何，对旋转角 theta
//       做一维搜索，使灯条中心的重投影误差最小；精度高、无深度二义性，
//       作为瞄准使用的位姿。
//    2) 通用 PnP（IPPE + LM）：
//       把灯条中心作为共面特征点，用 cv::solvePnP 独立解算靶面 6DoF 位姿，
//       用于交叉验证圆约束结果（输出 pnp_* 字段）。
//
//  世界坐标 -> 相机：p_cam = R_cam^T * (p_world - t_cam)
// =============================================================================
#pragma once

#include <opencv2/calib3d.hpp>

#include <vector>

#include "robomini_autoaim/common.hpp"
#include "robomini_autoaim/kinematics.hpp"
#include "robomini_autoaim/light_detector.hpp"

namespace robomini_autoaim
{

/**
 * @brief 单个靶的位姿解算结果。
 *
 * 圆约束结果（theta/centerWorld/Rworld/reprojError）用于瞄准；
 * PnP 结果（pnp*）作为独立交叉验证。
 */
struct TargetSolution
{
  int state = 0;                       ///< 1=pending，2=active
  int barCount = 0;                    ///< 参与解算的灯条数
  cv::Point2f centerPx{0.0f, 0.0f};    ///< 靶面中心像素

  double theta = 0.0;                  ///< 靶心在旋转圆上的极角（rad）
  Vec3 centerWorld{0.0, 0.0, 0.0};     ///< 靶心世界坐标（m）
  Mat3 Rworld = Mat3::eye();           ///< 靶面->世界旋转（X 切向 / Y 法向 / Z 径向）
  Vec3 normal{0.0, 0.0, 0.0};          ///< 靶面外法向（世界）
  double reprojError = 0.0;            ///< 圆约束解算的灯条重投影 RMS（px）
  bool frameValid = false;             ///< 是否已得到可用于绘制坐标系的靶面位姿

  bool pnpValid = false;               ///< PnP 是否成功
  Vec3 pnpCenterWorld{0.0, 0.0, 0.0};  ///< PnP 靶心世界坐标（m）
  Mat3 pnpRworld = Mat3::eye();        ///< PnP 靶面->世界旋转
  double pnpError = 0.0;               ///< PnP 重投影误差（px）
  double poseDelta = 0.0;              ///< PnP 与圆约束靶心距离差（m）

  std::vector<cv::Point2f> observed;   ///< 参与解算的灯条中心（调试）
  std::vector<int> assignment;         ///< 观测灯条 -> 模型灯条索引（调试）
};

/**
 * @brief 靶位姿解算器（圆约束 + PnP 交叉验证）。
 *
 * 非线程安全；每帧对每个 pending 聚类调用一次 solve()。
 */
class PoseSolver
{
public:
  /**
   * @brief 构造解算器。
   * @param geom 发射架/能量机关几何
   * @param cam  相机内参
   */
  PoseSolver(const LauncherGeometry &geom, const CameraIntrinsics &cam)
  : geom_(geom), cam_(cam) {}

  /**
   * @brief 更新几何参数（切换红/蓝方或重新标定）。
   * @param geom 新几何参数
   */
  void setGeometry(const LauncherGeometry &geom) { geom_ = geom; }

  /**
   * @brief 更新相机内参。
   * @param cam 新相机内参
   */
  void setCamera(const CameraIntrinsics &cam) { cam_ = cam; }

  /**
   * @brief 解算一个靶聚类的位姿。
   *
   * Rcam 为相机->世界旋转，pcam 为相机世界坐标；
   * thetaHint >= 0 且 hintRange > 0 时先在 hint 附近局部搜索，
   * 局部结果不可信（目标切换/先验过期）时自动回退全局搜索。
   *
   * @param cluster   靶聚类（灯条中心/方向）
   * @param Rcam      相机->世界旋转
   * @param pcam      相机世界坐标
   * @param[out] out  解算结果
   * @param thetaHint 极角先验（rad；<0 表示无先验）
   * @param hintRange 先验搜索半径（rad）
   * @return 是否解算成功
   */
  bool solve(const TargetCluster &cluster, const Mat3 &Rcam, const Vec3 &pcam,
             TargetSolution &out, double thetaHint = -1.0, double hintRange = 0.0) const;

private:
  /**
   * @brief 某极角下所有点亮灯条的投影结果。
   */
  struct Projection
  {
    bool ok = false;                  ///< 是否全部在相机前方
    std::vector<cv::Point2f> points;  ///< 灯条中心投影（px）
    std::vector<double> axes;         ///< 灯条长轴方向（rad，mod pi）
  };

  /**
   * @brief 把某极角下的模型灯条投影到图像。
   * @param theta 靶心极角（rad）
   * @param state 1=pending（4 根），2=active（2 根）
   * @param Rcam  相机->世界旋转
   * @param pcam  相机世界坐标
   * @return 投影结果（ok=false 表示有灯条在相机后方）
   */
  Projection projectBars(double theta, int state, const Mat3 &Rcam, const Vec3 &pcam) const;

  /**
   * @brief 计算观测灯条到模型灯条的最优分配代价。
   *
   * 代价 = 像素距离² + orientationWeight * 长轴方向误差²；
   * 方向项用于打破四根灯条构成的 90° 旋转对称。
   *
   * @param obs        观测灯条中心（px）
   * @param obsAxes    观测灯条长轴方向（rad）
   * @param model      模型灯条中心投影（px）
   * @param modelAxes  模型灯条长轴方向（rad）
   * @param[out] cost        最小代价
   * @param[out] assignment  观测->模型索引
   * @return 是否存在可行分配
   */
  bool assignmentCost(const std::vector<cv::Point2f> &obs,
                      const std::vector<double> &obsAxes,
                      const std::vector<cv::Point2f> &model,
                      const std::vector<double> &modelAxes,
                      double &cost,
                      std::vector<int> &assignment) const;

  LauncherGeometry geom_;    ///< 发射架/能量机关几何
  CameraIntrinsics cam_;     ///< 相机内参
  double orientationWeight_ = 6000.0;  ///< 方向项权重（px²/rad²）
  double localSearchStep_ = 0.010;     ///< 局部搜索步长（rad）
};

}  // namespace robomini_autoaim
