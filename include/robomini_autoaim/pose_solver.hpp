// =============================================================================
//  pose_solver.hpp — 待激活靶位姿解算
//
//  4 灯条排序 PnP：
//    pending 靶的 4 个灯条中心按像素 x+y 排序后，与固定的菱形模型点
//    （靶面系 X=径向、Y=切向、Z=外法向）一一对应，用 IPPE 解算靶面 6DoF
//    位姿，再用 LM 精化；输出靶心世界坐标与靶面 Z 轴（外法向）。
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
 * 主结果（centerWorld/Rworld/normal/reprojError）由 4 灯条排序 PnP 给出；
 * pnp_* 字段与主结果一致，保留供 HUD/调试使用。
 */
struct TargetSolution
{
  int state = 0;                       ///< 1=pending，2=active
  int barCount = 0;                    ///< 参与解算的灯条数
  cv::Point2f centerPx{0.0f, 0.0f};    ///< 靶面中心像素

  double theta = 0.0;                  ///< @deprecated 本解算器不再输出；保留供上游像素环节写入
  Vec3 centerWorld{0.0, 0.0, 0.0};     ///< 靶心世界坐标（m）
  Mat3 Rworld = Mat3::eye();           ///< 靶面->世界旋转（X 径向 / Y 切向 / Z 外法向）
  Vec3 normal{0.0, 0.0, 0.0};          ///< 靶面外法向（世界，即 Rworld 的 Z 轴，指向云台）
  double yaw = 0.0;                    ///< 枪口->靶心视线偏航（rad，世界系，已减 baseYaw）
  double pitch = 0.0;                  ///< 枪口->靶心视线俯仰（rad，上正，不含弹道补偿）
  double reprojError = 0.0;            ///< PnP 灯条重投影 RMS（px）
  bool frameValid = false;             ///< 是否已得到可用于绘制坐标系的靶面位姿

  bool pnpValid = false;               ///< PnP 是否成功
  Vec3 pnpCenterWorld{0.0, 0.0, 0.0};  ///< PnP 靶心世界坐标（m）
  Mat3 pnpRworld = Mat3::eye();        ///< PnP 靶面->世界旋转
  double pnpError = 0.0;               ///< PnP 重投影误差（px）
  double poseDelta = 0.0;              ///< 与 PnP 靶心距离差（m；主结果即 PnP，恒 0）

  std::vector<cv::Point2f> observed;   ///< 参与解算的灯条中心（调试）
  std::vector<int> assignment;         ///< 排序后的观测索引 -> 模型灯条索引（调试）
};

/**
 * @brief 靶位姿解算器（4 灯条排序 PnP）。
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
   * @brief 解算一个待激活靶的位姿（4 灯条排序 PnP）。
   *
   * 仅 pending（state==1）且恰好 4 根灯条时返回 true；
   * 4 个观测中心按像素 x+y 排序后与固定菱形模型点对应，IPPE 求靶面位姿。
   *
   * @param cluster   靶聚类（灯条中心/方向）
   * @param Rcam      相机->世界旋转
   * @param pcam      相机世界坐标
   * @param[out] out  解算结果
   * @param thetaHint 已废弃（保留签名兼容旧调用）
   * @param hintRange 已废弃（保留签名兼容旧调用）
   * @return 是否解算成功
   */
  bool solve(const TargetCluster &cluster, const Mat3 &Rcam, const Vec3 &pcam,
             TargetSolution &out, double thetaHint = -1.0, double hintRange = 0.0) const;

private:
  LauncherGeometry geom_;    ///< 发射架/能量机关几何
  CameraIntrinsics cam_;     ///< 相机内参
};

}  // namespace robomini_autoaim
