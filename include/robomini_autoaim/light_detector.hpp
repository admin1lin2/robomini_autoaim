// 能量机关灯条检测与灯效状态识别。
//
// 灯效规则（规则手册 5.5.4）：
//   * 未激活/未选中：4 条灯条全灭；
//   * 待激活 pending：4 条灯条全亮；
//   * 已激活 active：仅左右（切向）2 条灯条亮，上下（径向）熄灭。
//
// 因此本检测器：
//   1. 按本方灯色做颜色分割（蓝方青色、红方红色），
//   2. 连通域 + 形状过滤得到灯条，
//   3. 依据灯条中心距离聚类成靶，
//   4. 按灯条数量/几何构型判定 pending / active。
#pragma once

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <string>
#include <vector>

#include "robomini_autoaim/common.hpp"

namespace robomini_autoaim
{

struct LightBlob
{
  cv::Point2f center;    // 灯条中心（像素）
  float length = 0.0f;   // 长边
  float width = 0.0f;    // 短边
  float angle = 0.0f;    // 长轴方向（rad，mod pi）
  float area = 0.0f;
};

struct TargetCluster
{
  std::vector<LightBlob> bars;
  cv::Point2f center;    // 靶面中心（灯条中心均值，像素）
  int state = 0;         // 1=pending, 2=active
  float span = 0.0f;     // 灯条中心最大间距（像素）
};

struct DetectorConfig
{
  std::string side = "blue";

  int minArea = 35;
  int maxArea = 4000;
  float minLength = 7.0f;
  float maxLength = 90.0f;
  float minWidth = 3.0f;
  float maxWidth = 40.0f;
  float minAspect = 1.15f;
  float maxAspect = 4.8f;
  float minFill = 0.45f;

  float clusterLenFactor = 3.2f;   // 聚类距离 = factor * max(灯条长边)
  float clusterMinDist = 28.0f;
  float clusterMaxDist = 110.0f;
  float maxClusterSpan = 150.0f;

  bool debugMask = false;
};

class LightDetector
{
public:
  explicit LightDetector(const DetectorConfig &cfg);

  /// 检测一帧图像，输出靶聚类（按 pending 优先、面积从大到小排序）。
  void detect(const cv::Mat &bgr, std::vector<TargetCluster> &clusters, cv::Mat *maskOut = nullptr);

  const DetectorConfig &config() const { return cfg_; }
  void setConfig(const DetectorConfig &cfg) { cfg_ = cfg; }

private:
  void buildMask(const cv::Mat &bgr, cv::Mat &mask) const;
  DetectorConfig cfg_;
};

}  // namespace robomini_autoaim
