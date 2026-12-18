// =============================================================================
//  light_detector.hpp — 能量机关灯条检测与灯效状态识别
//
//  灯效规则（规则手册 5.5.4）：
//    * 未激活/未选中：4 条灯条全灭；
//    * 待激活 pending：4 条灯条全亮；
//    * 已激活 active：仅左右（切向）2 条灯条亮，上下（径向）熄灭。
//
//  检测流程：
//    1. 按本方灯色做颜色分割（蓝方青色、红方红色）；
//    2. 连通域 + 形状过滤得到灯条；
//    3. 依据灯条中心距离做并查集聚类成靶；
//    4. 按灯条数量判定 pending（≥3 根）/ active（2 根）。
// =============================================================================
#pragma once

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <string>
#include <vector>

#include "robomini_autoaim/common.hpp"

namespace robomini_autoaim
{

/**
 * @brief 单个灯条的检测结果。
 */
struct LightBlob
{
  cv::Point2f center;    ///< 灯条中心（像素）
  float length = 0.0f;   ///< 长边长度（px）
  float width = 0.0f;    ///< 短边长度（px）
  float angle = 0.0f;    ///< 长轴方向（rad，mod pi，用于位姿解算打破 90° 二义性）
  float area = 0.0f;     ///< 轮廓面积（px²）
};

/**
 * @brief 一个靶（由 2~4 根灯条聚类而成）。
 */
struct TargetCluster
{
  std::vector<LightBlob> bars;  ///< 属于该靶的灯条
  cv::Point2f center;           ///< 靶面中心（灯条中心均值，像素）
  int state = 0;                ///< 1=pending，2=active
  float span = 0.0f;            ///< 灯条中心最大间距（px）
};

/**
 * @brief 灯条检测参数（由 ROS 参数加载）。
 */
struct DetectorConfig
{
  std::string side = "blue";  ///< 本方阵营（决定灯色分割规则）

  int minArea = 35;        ///< 灯条最小轮廓面积（px²）
  int maxArea = 4000;      ///< 灯条最大轮廓面积（px²）
  float minLength = 7.0f;  ///< 灯条长边下限（px）
  float maxLength = 90.0f; ///< 灯条长边上限（px）
  float minWidth = 3.0f;   ///< 灯条短边下限（px）
  float maxWidth = 40.0f;  ///< 灯条短边上限（px）
  float minAspect = 1.15f; ///< 长宽比下限
  float maxAspect = 4.8f;  ///< 长宽比上限
  float minFill = 0.45f;   ///< 轮廓面积 / 外接矩形面积下限

  float clusterLenFactor = 3.2f;  ///< 聚类距离 = factor * max(灯条长边)
  float clusterMinDist = 28.0f;   ///< 聚类距离下限（px）
  float clusterMaxDist = 110.0f;  ///< 聚类距离上限（px）
  float maxClusterSpan = 150.0f;  ///< 单个靶内灯条最大间距（px）

  bool debugMask = false;  ///< 是否输出调试掩码
};

/**
 * @brief 灯条检测器：颜色分割 -> 形状过滤 -> 聚类 -> 灯效判定。
 *
 * 非线程安全；每帧调用 detect()。
 */
class LightDetector
{
public:
  /**
   * @brief 构造检测器。
   * @param cfg 检测参数
   */
  explicit LightDetector(const DetectorConfig &cfg);

  /**
   * @brief 检测一帧图像，输出靶聚类。
   *
   * 输出按 pending 优先、灯条数/面积从大到小排序，方便控制器直接取第一个。
   *
   * @param bgr      输入 BGR 图像
   * @param[out] clusters 检测到的靶聚类
   * @param[out] maskOut  可选：输出颜色分割掩码（调试用，可为 nullptr）
   */
  void detect(const cv::Mat &bgr, std::vector<TargetCluster> &clusters, cv::Mat *maskOut = nullptr);

  /**
   * @brief 读取当前检测参数。
   * @return 参数常量引用
   */
  const DetectorConfig &config() const { return cfg_; }

  /**
   * @brief 更新检测参数（运行期可动态调整）。
   * @param cfg 新参数
   */
  void setConfig(const DetectorConfig &cfg) { cfg_ = cfg; }

private:
  /**
   * @brief 按灯色构造二值掩码（蓝：B 主通道且 G≫R；红：R 主通道）。
   * @param bgr  输入 BGR 图像
   * @param[out] mask 输出 8U 单通道掩码
   */
  void buildMask(const cv::Mat &bgr, cv::Mat &mask) const;

  DetectorConfig cfg_;  ///< 检测参数
};

}  // namespace robomini_autoaim
