// ROBOMINI 2027 机甲杯 —— 视觉自瞄算法包
// 基础数学工具：向量、旋转、角度、相机模型。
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

using Vec3 = cv::Vec3d;
using Mat3 = cv::Matx33d;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

inline Mat3 rotX(double a)
{
  const double c = std::cos(a);
  const double s = std::sin(a);
  return Mat3(1.0, 0.0, 0.0,
              0.0, c, -s,
              0.0, s, c);
}

inline Mat3 rotY(double a)
{
  const double c = std::cos(a);
  const double s = std::sin(a);
  return Mat3(c, 0.0, s,
              0.0, 1.0, 0.0,
              -s, 0.0, c);
}

inline Mat3 rotZ(double a)
{
  const double c = std::cos(a);
  const double s = std::sin(a);
  return Mat3(c, -s, 0.0,
              s, c, 0.0,
              0.0, 0.0, 1.0);
}

inline Vec3 mul(const Mat3 &R, const Vec3 &v)
{
  return Vec3(R(0, 0) * v[0] + R(0, 1) * v[1] + R(0, 2) * v[2],
              R(1, 0) * v[0] + R(1, 1) * v[1] + R(1, 2) * v[2],
              R(2, 0) * v[0] + R(2, 1) * v[1] + R(2, 2) * v[2]);
}

inline Vec3 mulT(const Mat3 &R, const Vec3 &v)
{
  return Vec3(R(0, 0) * v[0] + R(1, 0) * v[1] + R(2, 0) * v[2],
              R(0, 1) * v[0] + R(1, 1) * v[1] + R(2, 1) * v[2],
              R(0, 2) * v[0] + R(1, 2) * v[1] + R(2, 2) * v[2]);
}

inline Mat3 mul(const Mat3 &A, const Mat3 &B)
{
  return Mat3(A * B);
}

inline Mat3 transpose(const Mat3 &R)
{
  return Mat3(R.t());
}

/// 把角度规整到 (-pi, pi]
inline double wrapPi(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

/// 把角度规整到 [0, 2*pi)
inline double wrap2Pi(double a)
{
  a = std::fmod(a, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a;
}

/// 两个角度之间的最小差值（-pi, pi]
inline double angleDiff(double a, double b)
{
  return wrapPi(a - b);
}

inline double length(const Vec3 &v)
{
  return std::sqrt(v.dot(v));
}

inline double clampd(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

/// 由旋转矩阵求四元数（w, x, y, z），用于输出位姿。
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

/// 理想针孔相机模型（仿真相机无畸变；实车可在此扩展畸变模型）。
struct CameraIntrinsics
{
  double fx = 1108.5119;
  double fy = 1108.5119;
  double cx = 640.0;
  double cy = 360.0;
  int width = 1280;
  int height = 720;

  cv::Point2d project(const Vec3 &pCamera) const
  {
    const double invZ = 1.0 / pCamera[2];
    return cv::Point2d(fx * pCamera[0] * invZ + cx,
                       fy * pCamera[1] * invZ + cy);
  }

  Vec3 unproject(double u, double v, double depth) const
  {
    return Vec3((u - cx) / fx * depth, (v - cy) / fy * depth, depth);
  }
};

}  // namespace robomini_autoaim
