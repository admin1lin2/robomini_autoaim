#include "robomini_autoaim/light_detector.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace robomini_autoaim
{

namespace
{

/**
 * @brief 轻量并查集，用于按灯条中心距离聚类。
 */
struct UnionFind
{
  std::vector<int> parent;
  explicit UnionFind(int n) : parent(static_cast<size_t>(n))
  {
    std::iota(parent.begin(), parent.end(), 0);
  }
  /**
   * @brief 查找根节点（路径压缩）。
   * @param x 元素下标
   * @return 根节点下标
   */
  int find(int x)
  {
    while (parent[static_cast<size_t>(x)] != x) {
      parent[static_cast<size_t>(x)] = parent[static_cast<size_t>(parent[static_cast<size_t>(x)])];
      x = parent[static_cast<size_t>(x)];
    }
    return x;
  }
  /**
   * @brief 合并两个集合。
   * @param a 元素下标
   * @param b 元素下标
   */
  void unite(int a, int b)
  {
    a = find(a);
    b = find(b);
    if (a != b) {
      parent[static_cast<size_t>(b)] = a;
    }
  }
};

}  // namespace

/**
 * @brief 构造检测器。
 * @param cfg 检测参数
 */
LightDetector::LightDetector(const DetectorConfig &cfg) : cfg_(cfg) {}

/**
 * @brief 按灯色构造二值掩码。
 *
 * 直接用通道关系而不是 HSV：灯条是“本色 + 高亮 + 次通道偏大”，
 * 例如蓝灯条 BGR≈(255,159,0)，场地蓝色标线≈(248,0,0)；
 * 额外的 G-R>40 判据可稳定剔除场地标线及其抗锯齿边缘。
 *
 * @param bgr  输入 BGR 图像
 * @param[out] mask 输出 8U 单通道掩码
 */
void LightDetector::buildMask(const cv::Mat &bgr, cv::Mat &mask) const
{
  // 直接用通道关系分割，比 HSV 更抗曝光变化：
  //   * 灯条是“本色 + 高亮 + 带一点次通道”，例如蓝灯条 BGR≈(255,159,0)；
  //   * 场地蓝色标线是纯蓝 BGR≈(248,0,0)，G 通道≈0，会被排除；
  //   * 场地红色标线同理 B≈0、G≈0。
  std::vector<cv::Mat> ch;
  cv::split(bgr, ch);
  const cv::Mat &b = ch[0];
  const cv::Mat &g = ch[1];
  const cv::Mat &r = ch[2];

  cv::Mat primary, secondary, c1, c2, c3, m;
  if (cfg_.side == "red") {
    // R 为主通道，G 为次通道（排除纯红标线：G≈0）
    cv::compare(r, 140, primary, cv::CMP_GT);
    cv::compare(g, 25, secondary, cv::CMP_GT);
    m = primary & secondary;
    // g < 0.85 * r
    cv::Mat gf;
    g.convertTo(gf, CV_32F);
    cv::Mat rf;
    r.convertTo(rf, CV_32F);
    cv::Mat ratio = gf / (rf + 1.0f);
    cv::compare(ratio, 0.85, c1, cv::CMP_LT);
    cv::Mat bf;
    b.convertTo(bf, CV_32F);
    cv::Mat bratio = bf / (rf + 1.0f);
    cv::compare(bratio, 0.6, c2, cv::CMP_LT);
    cv::bitwise_and(m, c1, m);
    cv::bitwise_and(m, c2, m);
  } else {
    // B 为主通道，G 为次通道（排除纯蓝标线：G≈0）
    cv::compare(b, 140, primary, cv::CMP_GT);
    cv::compare(g, 35, secondary, cv::CMP_GT);
    m = primary & secondary;
    cv::Mat bf, gf, rf;
    b.convertTo(bf, CV_32F);
    g.convertTo(gf, CV_32F);
    r.convertTo(rf, CV_32F);
    cv::Mat ratioG = gf / (bf + 1.0f);
    cv::compare(ratioG, 0.85, c1, cv::CMP_LT);
    cv::Mat ratioR = rf / (bf + 1.0f);
    cv::compare(ratioR, 0.6, c2, cv::CMP_LT);
    cv::bitwise_and(m, c1, m);
    cv::bitwise_and(m, c2, m);
    // 关键：灯条是"青蓝色"（G 明显大于 R），而场地蓝色标线/其抗锯齿边缘
    // 是纯蓝或灰蓝（G≈R）。该判据能可靠剔除场地标线。
    cv::Mat gMinusR;
    cv::subtract(gf, rf, gMinusR);
    cv::compare(gMinusR, 40.0, c3, cv::CMP_GT);
    cv::bitwise_and(m, c3, m);
  }
  (void)c3;
  mask = m;
  // 去孤立噪点（3x3 开运算）
  const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
}

/**
 * @brief 检测一帧图像并输出靶聚类。
 *
 * 步骤：颜色掩码 -> 形态学开运算 -> 连通域/轮廓 -> 形状过滤 -> 并查集聚类
 * -> pending/active 判定 -> 排序。
 *
 * @param bgr      输入 BGR 图像
 * @param[out] clusters 靶聚类（pending 优先）
 * @param[out] maskOut  可选调试掩码
 */
void LightDetector::detect(const cv::Mat &bgr, std::vector<TargetCluster> &clusters, cv::Mat *maskOut)
{
  clusters.clear();
  if (bgr.empty()) {
    return;
  }
  cv::Mat mask;
  buildMask(bgr, mask);
  if (maskOut != nullptr) {
    *maskOut = mask.clone();
  }

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  std::vector<LightBlob> blobs;
  blobs.reserve(contours.size());
  for (const auto &contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < cfg_.minArea || area > cfg_.maxArea) {
      continue;
    }
    cv::RotatedRect rect = cv::minAreaRect(contour);
    const float len = std::max(rect.size.width, rect.size.height);
    const float wid = std::min(rect.size.width, rect.size.height);
    if (len < cfg_.minLength || len > cfg_.maxLength ||
        wid < cfg_.minWidth || wid > cfg_.maxWidth) {
      continue;
    }
    const float aspect = len / std::max(1.0f, wid);
    if (aspect < cfg_.minAspect || aspect > cfg_.maxAspect) {
      continue;
    }
    const float fill = static_cast<float>(area) / std::max(1.0f, len * wid);
    if (fill < cfg_.minFill) {
      continue;
    }
    const cv::Moments m = cv::moments(contour);
    if (m.m00 <= 1e-6) {
      continue;
    }
    LightBlob blob;
    blob.center = cv::Point2f(static_cast<float>(m.m10 / m.m00),
                             static_cast<float>(m.m01 / m.m00));
    blob.length = len;
    blob.width = wid;
    // 长轴方向：取 minAreaRect 的四个顶点中长边的方向（mod pi）
    cv::Point2f v[4];
    rect.points(v);
    const float d01 = std::hypot(v[0].x - v[1].x, v[0].y - v[1].y);
    const float d12 = std::hypot(v[1].x - v[2].x, v[1].y - v[2].y);
    const cv::Point2f dir = (d01 >= d12) ? (v[1] - v[0]) : (v[2] - v[1]);
    blob.angle = static_cast<float>(std::atan2(dir.y, dir.x));  // mod pi 使用
    blob.area = static_cast<float>(area);
    blobs.push_back(blob);
  }

  if (blobs.size() < 2) {
    return;
  }

  // ---- 按灯条中心距离聚类 ----
  UnionFind uf(static_cast<int>(blobs.size()));
  for (size_t i = 0; i < blobs.size(); ++i) {
    for (size_t j = i + 1; j < blobs.size(); ++j) {
      const float dx = blobs[i].center.x - blobs[j].center.x;
      const float dy = blobs[i].center.y - blobs[j].center.y;
      const float dist = std::hypot(dx, dy);
      const float threshold = clampd(
          static_cast<double>(cfg_.clusterLenFactor * std::max(blobs[i].length, blobs[j].length)),
          cfg_.clusterMinDist, cfg_.clusterMaxDist);
      if (dist < threshold) {
        uf.unite(static_cast<int>(i), static_cast<int>(j));
      }
    }
  }

  std::vector<std::vector<int>> groups;
  std::vector<int> groupIndex(blobs.size(), -1);
  for (size_t i = 0; i < blobs.size(); ++i) {
    const int root = uf.find(static_cast<int>(i));
    if (groupIndex[static_cast<size_t>(root)] < 0) {
      groupIndex[static_cast<size_t>(root)] = static_cast<int>(groups.size());
      groups.emplace_back();
    }
    groups[static_cast<size_t>(groupIndex[static_cast<size_t>(root)])].push_back(static_cast<int>(i));
  }

  for (const auto &group : groups) {
    if (group.size() < 2) {
      continue;
    }
    TargetCluster cluster;
    cv::Point2f mean(0.0f, 0.0f);
    for (int idx : group) {
      cluster.bars.push_back(blobs[static_cast<size_t>(idx)]);
      mean += blobs[static_cast<size_t>(idx)].center;
    }
    mean *= 1.0f / static_cast<float>(group.size());
    cluster.center = mean;

    float span = 0.0f;
    for (size_t a = 0; a < group.size(); ++a) {
      for (size_t b = a + 1; b < group.size(); ++b) {
        const float dx = blobs[static_cast<size_t>(group[a])].center.x -
                         blobs[static_cast<size_t>(group[b])].center.x;
        const float dy = blobs[static_cast<size_t>(group[a])].center.y -
                         blobs[static_cast<size_t>(group[b])].center.y;
        span = std::max(span, std::hypot(dx, dy));
      }
    }
    cluster.span = span;
    if (span > cfg_.maxClusterSpan) {
      continue;
    }

    // 规则 5.5.4：4 根全亮 = 待激活；仅左右 2 根亮 = 已激活。
    cluster.state = (group.size() >= 3) ? 1 : 2;
    clusters.push_back(std::move(cluster));
  }

  // pending 优先；同状态按证据（灯条数、灯条总面积）降序。
  std::sort(clusters.begin(), clusters.end(), [](const TargetCluster &a, const TargetCluster &b) {
    if (a.state != b.state) {
      return a.state < b.state;  // pending(1) 排前
    }
    if (a.bars.size() != b.bars.size()) {
      return a.bars.size() > b.bars.size();
    }
    float areaA = 0.0f;
    float areaB = 0.0f;
    for (const auto &bar : a.bars) {
      areaA += bar.area;
    }
    for (const auto &bar : b.bars) {
      areaB += bar.area;
    }
    return areaA > areaB;
  });
}

}  // namespace robomini_autoaim
