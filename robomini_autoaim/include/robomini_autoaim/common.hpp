// =============================================================================
//  common.hpp — 基础数学/几何工具
//
//  提供：
//    * 3D 向量与 3x3 旋转矩阵别名；
//    * 绕 X/Y/Z 轴的基本旋转、矩阵乘向量、转置；
//    * 角度归一化、角度差、限幅、向量长度、旋转矩阵转四元数；
//    * 理想针孔相机模型（仿真无畸变；实车可扩展畸变）。
//
//  约定：
//    * 世界系 Z 向上，x-y 为场地平面；
//    * 相机光学系采用 ROS 约定：X 右、Y 下、Z 前；
//    * 角度单位均为 rad。
// =============================================================================
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace robomini_autoaim
{

using Vec3 = cv::Vec3d;    ///< 3D 双精度向量
using Mat3 = cv::Matx33d;  ///< 3x3 双精度旋转/变换矩阵

constexpr double kPi = 3.14159265358979323846;  ///< 圆周率
constexpr double kDeg2Rad = kPi / 180.0;        ///< 角度 -> 弧度
constexpr double kRad2Deg = 180.0 / kPi;        ///< 弧度 -> 角度

/**
 * @brief 构造绕 X 轴的旋转矩阵。
 * @param a 旋转角（rad，右手定则）
 * @return 3x3 旋转矩阵
 */
inline Mat3 rotX(double a)
{
  const double c = std::cos(a);
  const double s = std::sin(a);
  return Mat3(1.0, 0.0, 0.0,
              0.0, c, -s,
              0.0, s, c);
}

/**
 * @brief 构造绕 Y 轴的旋转矩阵。
 * @param a 旋转角（rad，右手定则）
 * @return 3x3 旋转矩阵
 */
inline Mat3 rotY(double a)
{
  const double c = std::cos(a);
  const double s = std::sin(a);
  return Mat3(c, 0.0, s,
              0.0, 1.0, 0.0,
              -s, 0.0, c);
}

/**
 * @brief 构造绕 Z 轴的旋转矩阵。
 * @param a 旋转角（rad，右手定则）
 * @return 3x3 旋转矩阵
 */
inline Mat3 rotZ(double a)
{
  const double c = std::cos(a);
  const double s = std::sin(a);
  return Mat3(c, -s, 0.0,
              s, c, 0.0,
              0.0, 0.0, 1.0);
}

/**
 * @brief 旋转矩阵乘向量：v' = R * v。
 * @param R 旋转矩阵
 * @param v 输入向量
 * @return 旋转后的向量
 */
inline Vec3 mul(const Mat3 &R, const Vec3 &v)
{
  return Vec3(R(0, 0) * v[0] + R(0, 1) * v[1] + R(0, 2) * v[2],
              R(1, 0) * v[0] + R(1, 1) * v[1] + R(1, 2) * v[2],
              R(2, 0) * v[0] + R(2, 1) * v[1] + R(2, 2) * v[2]);
}

/**
 * @brief 旋转矩阵转置乘向量：v' = R^T * v（等价于世界->本体系）。
 * @param R 旋转矩阵
 * @param v 输入向量
 * @return 变换后的向量
 */
inline Vec3 mulT(const Mat3 &R, const Vec3 &v)
{
  return Vec3(R(0, 0) * v[0] + R(1, 0) * v[1] + R(2, 0) * v[2],
              R(0, 1) * v[0] + R(1, 1) * v[1] + R(2, 1) * v[2],
              R(0, 2) * v[0] + R(1, 2) * v[1] + R(2, 2) * v[2]);
}

/**
 * @brief 两个旋转矩阵相乘：C = A * B。
 * @param A 左矩阵
 * @param B 右矩阵
 * @return 乘积矩阵
 */
inline Mat3 mul(const Mat3 &A, const Mat3 &B)
{
  return Mat3(A * B);
}

/**
 * @brief 旋转矩阵转置。
 * @param R 输入矩阵
 * @return R^T
 */
inline Mat3 transpose(const Mat3 &R)
{
  return Mat3(R.t());
}

/**
 * @brief 把角度规整到 (-pi, pi]。
 * @param a 任意角度（rad）
 * @return 归一化后的角度
 */
inline double wrapPi(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

/**
 * @brief 把角度规整到 [0, 2*pi)。
 * @param a 任意角度（rad）
 * @return 归一化后的角度
 */
inline double wrap2Pi(double a)
{
  a = std::fmod(a, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a;
}

/**
 * @brief 两个角度之间的最小差值。
 * @param a 角度 a（rad）
 * @param b 角度 b（rad）
 * @return a-b 归一化到 (-pi, pi]
 */
inline double angleDiff(double a, double b)
{
  return wrapPi(a - b);
}

/**
 * @brief 3D 向量长度。
 * @param v 输入向量
 * @return |v|
 */
inline double length(const Vec3 &v)
{
  return std::sqrt(v.dot(v));
}

/**
 * @brief 把标量限制在 [lo, hi]。
 * @param v  输入值
 * @param lo 下界
 * @param hi 上界
 * @return 限幅后的值
 */
inline double clampd(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

/**
 * @brief 由旋转矩阵求四元数（w, x, y, z）。
 *
 * 用于把靶面姿态输出到 ROS 消息；采用数值稳定的分支实现。
 *
 * @param R 旋转矩阵
 * @param[out] w 四元数实部
 * @param[out] x 四元数 x 分量
 * @param[out] y 四元数 y 分量
 * @param[out] z 四元数 z 分量
 */
inline void matToQuat(const Mat3 &R, double &w, double &x, double &y, double &z)
{
  const double tr = R(0, 0) + R(1, 1) + R(2, 2);
  if (tr > 0.0) {
    const double s = std::sqrt(tr + 1.0) * 2.0;
    w = 0.25 * s;
    x = (R(2, 1) - R(1, 2)) / s;
    y = (R(0, 2) - R(2, 0)) / s;
    z = (R(1, 0) - R(0, 1)) / s;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
    w = (R(2, 1) - R(1, 2)) / s;
    x = 0.25 * s;
    y = (R(0, 1) + R(1, 0)) / s;
    z = (R(0, 2) + R(2, 0)) / s;
  } else if (R(1, 1) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
    w = (R(0, 2) - R(2, 0)) / s;
    x = (R(0, 1) + R(1, 0)) / s;
    y = 0.25 * s;
    z = (R(1, 2) + R(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
    w = (R(1, 0) - R(0, 1)) / s;
    x = (R(0, 2) + R(2, 0)) / s;
    y = (R(1, 2) + R(2, 1)) / s;
    z = 0.25 * s;
  }
}

/**
 * @brief 理想针孔相机模型。
 *
 * 仿真相机无畸变；实车可在此结构上扩展畸变系数与去畸变逻辑。
 * 相机光学系约定：X 右、Y 下、Z 前。
 */
struct CameraIntrinsics
{
  double fx = 1108.5119;  ///< 水平焦距（px）
  double fy = 1108.5119;  ///< 垂直焦距（px）
  double cx = 640.0;      ///< 主点 u（px）
  double cy = 360.0;      ///< 主点 v（px）
  int width = 1280;       ///< 图像宽度（px）
  int height = 720;       ///< 图像高度（px）

  /**
   * @brief 把相机系 3D 点投影到像素坐标。
   * @param pCamera 相机光学系下的点（X 右、Y 下、Z 前，m）
   * @return 像素坐标 (u, v)
   */
  cv::Point2d project(const Vec3 &pCamera) const
  {
    const double invZ = 1.0 / pCamera[2];
    return cv::Point2d(fx * pCamera[0] * invZ + cx,
                       fy * pCamera[1] * invZ + cy);
  }

  /**
   * @brief 把像素坐标反投影到给定深度的相机系 3D 点。
   * @param u     像素 u
   * @param v     像素 v
   * @param depth 深度（相机系 Z，m）
   * @return 相机光学系下的点
   */
  Vec3 unproject(double u, double v, double depth) const
  {
    return Vec3((u - cx) / fx * depth, (v - cy) / fy * depth, depth);
  }
};

}  // namespace robomini_autoaim
