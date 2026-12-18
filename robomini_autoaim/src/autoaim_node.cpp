// 能量机关自瞄主节点：
//   /camera/image_raw + /camera/camera_info + /gimbal_to_vision
//     -> 灯效识别 -> 位姿解算 -> 弹道/提前量解算 -> /vision_to_gimbal
//   同时发布 /autoaim/annotated（标注图像）、/autoaim/rune、/autoaim/aim_status。
//
// 设计约束：
//   * 只使用官方对外的视觉<->云台接口（/camera/*、/gimbal_to_vision、/vision_to_gimbal）；
//   * /rune/state、/score 仅用于 HUD 显示，不参与任何控制决策；
//   * C++17 + ROS 2 + OpenCV，无其他第三方库。
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "robomini_interfaces/msg/gimbal_to_vision.hpp"
#include "robomini_interfaces/msg/rune_state.hpp"
#include "robomini_interfaces/msg/score_board.hpp"
#include "robomini_interfaces/msg/vision_to_gimbal.hpp"

#include "robomini_autoaim/aim_controller.hpp"
#include "robomini_autoaim/common.hpp"
#include "robomini_autoaim/kinematics.hpp"
#include "robomini_autoaim/light_detector.hpp"
#include "robomini_autoaim/pose_solver.hpp"
#include "robomini_autoaim/msg/aim_status.hpp"
#include "robomini_autoaim/msg/rune_observation.hpp"
#include "robomini_autoaim/msg/target_observation.hpp"

namespace robomini_autoaim
{

namespace
{

/**
 * @brief 四元数 (w,x,y,z) 转旋转矩阵。
 * @param w 实部
 * @param x x 分量
 * @param y y 分量
 * @param z z 分量
 * @return 归一化后的旋转矩阵
 */
Mat3 quatToMat(double w, double x, double y, double z)
{
  const double n = std::sqrt(w * w + x * x + y * y + z * z);
  if (n < 1e-9) {
    return Mat3::eye();
  }
  w /= n;
  x /= n;
  y /= n;
  z /= n;
  return Mat3(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
              2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
              2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y));
}

/**
 * @brief 把 double 格式化为固定小数位字符串（HUD 用）。
 * @param v    数值
 * @param prec 小数位数
 * @return 格式化字符串
 */
std::string fmt(double v, int prec = 2)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
  return std::string(buf);
}

/**
 * @brief 按靶灯态返回绘图颜色（pending 绿 / active 黄）。
 * @param state 0=off，1=pending，2=active
 * @return BGR 颜色
 */
cv::Scalar stateColor(int state)
{
  if (state == 1) {
    return cv::Scalar(0, 255, 0);  // pending: 绿色
  }
  if (state == 2) {
    return cv::Scalar(0, 215, 255);  // active: 金黄色
  }
  return cv::Scalar(150, 150, 150);
}

}  // namespace

/**
 * @brief 能量机关自瞄主节点。
 *
 * 订阅：/camera/image_raw、/camera/camera_info、/gimbal_to_vision；
 * 发布：/vision_to_gimbal、/autoaim/annotated、/autoaim/rune、/autoaim/aim_status。
 *
 * /rune/state 与 /score 只用于 HUD 显示和“停止条件”监测，不参与任何瞄准/开火决策。
 */
class AutoAimNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造节点：声明/加载参数、创建检测器/位姿解算器/控制器、建立 ROS 接口。
   */
  AutoAimNode() : rclcpp::Node("robomini_autoaim")
  {
    declareParameters();
    loadParameters();

    detector_ = std::make_unique<LightDetector>(detectorCfg_);
    poseSolver_ = std::make_unique<PoseSolver>(geom_, cam_);
    controller_ = std::make_unique<AimController>(aimParams_, geom_);
    controller_->setCamera(cam_);

    pubGimbal_ = create_publisher<robomini_interfaces::msg::VisionToGimbal>("/vision_to_gimbal", 10);
    pubAnnotated_ = create_publisher<sensor_msgs::msg::Image>("/autoaim/annotated", 2);
    pubRune_ = create_publisher<robomini_autoaim::msg::RuneObservation>("/autoaim/rune", 10);
    pubStatus_ = create_publisher<robomini_autoaim::msg::AimStatus>("/autoaim/aim_status", 10);

    subImage_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/image_raw", rclcpp::SensorDataQoS(),
        std::bind(&AutoAimNode::onImage, this, std::placeholders::_1));
    subInfo_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera/camera_info", rclcpp::SensorDataQoS(),
        std::bind(&AutoAimNode::onCameraInfo, this, std::placeholders::_1));
    subGimbal_ = create_subscription<robomini_interfaces::msg::GimbalToVision>(
        "/gimbal_to_vision", 20,
        std::bind(&AutoAimNode::onGimbal, this, std::placeholders::_1));
    subRuneState_ = create_subscription<robomini_interfaces::msg::RuneState>(
        "/rune/state", 10, std::bind(&AutoAimNode::onRuneState, this, std::placeholders::_1));
    subScore_ = create_subscription<robomini_interfaces::msg::ScoreBoard>(
        "/score", 10,
        [this](const robomini_interfaces::msg::ScoreBoard::SharedPtr msg) {
          refereeScore_ = msg->total;
          refereeBalls_ = msg->balls_fired;
        });

    RCLCPP_INFO(get_logger(),
                "robomini_autoaim 启动: side=%s fire=%d lead=%d display_publish=1",
                geom_.side.c_str(), aimParams_.enableFire ? 1 : 0, aimParams_.lead ? 1 : 0);
  }

private:
  /**
   * @brief 一帧云台反馈样本（用于按图像曝光时刻查表）。
   */
  struct GimbalSample
  {
    double t = 0.0;         ///< 接收时刻（仿真时间，s）
    double yaw = 0.0;       ///< 偏航角（rad，优先由 IMU 四元数提取）
    double pitch = 0.0;     ///< 俯仰角（rad，优先由 IMU 四元数提取）
    double yawVel = 0.0;    ///< 偏航角速度（rad/s）
    double pitchVel = 0.0;  ///< 俯仰角速度（rad/s）
    bool imuValid = false;  ///< IMU 四元数是否有效
    uint16_t count = 0;     ///< 累计发弹数
  };

  // ------------------------------------------------------------------ 参数
  /**
   * @brief 声明全部 ROS 参数及默认值。
   */
  void declareParameters()
  {
    declare_parameter<std::string>("side", "blue");
    declare_parameter<std::string>("camera_image_topic", "/camera/image_raw");
    declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");

    declare_parameter<std::vector<double>>("camera_offset", {0.0, 0.036, 0.075});
    declare_parameter<double>("yaw_offset_z", 0.04);
    declare_parameter<double>("pitch_axis_z", 0.29);
    declare_parameter<double>("pitch_link_z", 0.145);
    declare_parameter<std::vector<double>>("muzzle_offset", {0.0, 0.095, 0.0});
    declare_parameter<std::vector<double>>("base_pose", {0.0, -2.07, 0.31});
    declare_parameter<double>("rune_radius", 0.35);
    declare_parameter<std::vector<double>>("rune_hub", {0.0, -0.116, 0.928});
    declare_parameter<double>("bar_offset", 0.0475);
    declare_parameter<double>("bar_face_offset", 0.007);

    declare_parameter<double>("bullet_speed", 12.0);
    declare_parameter<double>("gravity", 9.8);

    declare_parameter<bool>("enable_fire", true);
    declare_parameter<bool>("lead", true);
    declare_parameter<double>("latency", 0.04);
    declare_parameter<double>("fire_tolerance_deg", 0.7);
    declare_parameter<double>("fire_tolerance_moving_deg", 2.2);
    declare_parameter<double>("max_cmd_rate", 1.2);
    declare_parameter<double>("max_cmd_rate_moving", 1.8);
    declare_parameter<double>("fire_pixel_tolerance", 15.0);
    declare_parameter<double>("fire_pixel_tolerance_moving", 45.0);
    declare_parameter<double>("cmd_deadband_deg", 0.15);
    declare_parameter<double>("cmd_time_constant", 0.10);
    declare_parameter<double>("cmd_max_accel", 5.0);
    declare_parameter<int>("max_shots_per_target", 4);
    declare_parameter<bool>("single_shot", true);
    declare_parameter<double>("shot_cooldown", 1.00);
    declare_parameter<int>("fire_stable_frames", 10);
    declare_parameter<double>("switch_guard", 2.7);
    declare_parameter<bool>("stop_on_small_stuck", true);
    declare_parameter<bool>("stop_on_big", true);
    declare_parameter<double>("small_stuck_time", 0.8);
    declare_parameter<double>("static_omega", 0.12);
    declare_parameter<double>("yaw_offset_deg", 0.0);
    declare_parameter<double>("pitch_offset_deg", 0.0);
    declare_parameter<double>("acquire_pitch", 0.30);
    declare_parameter<double>("scan_yaw_amp", 0.10);
    declare_parameter<double>("scan_yaw_rate", 0.9);
    declare_parameter<double>("scan_pitch_amp", 0.08);
    declare_parameter<double>("scan_pitch_rate", 0.55);

    declare_parameter<int>("min_area", 35);
    declare_parameter<int>("max_area", 4000);
    declare_parameter<double>("cluster_len_factor", 3.2);
    declare_parameter<double>("cluster_min_dist", 28.0);
    declare_parameter<double>("cluster_max_dist", 110.0);
    declare_parameter<double>("max_cluster_span", 150.0);

    declare_parameter<bool>("publish_debug_mask", false);
    declare_parameter<double>("gimbal_state_delay", -0.06);
    declare_parameter<double>("pose_gimbal_tau", 0.08);
    declare_parameter<int>("annotated_every_n", 2);
    declare_parameter<bool>("publish_annotated", true);
    declare_parameter<std::string>("record_path", "");
    declare_parameter<double>("record_fps", 15.0);
    declare_parameter<int>("record_width", 640);
    declare_parameter<int>("record_height", 360);
    declare_parameter<int>("record_decimation", 2);
    declare_parameter<double>("fps_log_period", 5.0);
  }

  /**
   * @brief 从 ROS 参数加载几何/检测/控制参数，并配置检测器与控制器。
   */
  void loadParameters()
  {
    const std::string side = get_parameter("side").as_string();
    geom_.configureSide(side);

    const auto camOffset = get_parameter("camera_offset").as_double_array();
    if (camOffset.size() == 3) {
      geom_.cameraOffset = Vec3(camOffset[0], camOffset[1], camOffset[2]);
    }
    const auto muzzleOffset = get_parameter("muzzle_offset").as_double_array();
    if (muzzleOffset.size() == 3) {
      geom_.muzzleOffset = Vec3(muzzleOffset[0], muzzleOffset[1], muzzleOffset[2]);
    }
    const auto basePose = get_parameter("base_pose").as_double_array();
    if (basePose.size() == 3) {
      geom_.basePosition = Vec3(basePose[0], basePose[1], basePose[2]);
    }
    const auto runeHub = get_parameter("rune_hub").as_double_array();
    if (runeHub.size() == 3) {
      geom_.runeHub = Vec3(runeHub[0], runeHub[1], runeHub[2]);
    }
    geom_.yawOffsetZ = get_parameter("yaw_offset_z").as_double();
    geom_.pitchAxisZ = get_parameter("pitch_axis_z").as_double();
    geom_.pitchLinkZ = get_parameter("pitch_link_z").as_double();
    geom_.runeRadius = get_parameter("rune_radius").as_double();
    geom_.barOffset = get_parameter("bar_offset").as_double();
    geom_.barFaceOffset = get_parameter("bar_face_offset").as_double();
    geom_.bulletSpeed = get_parameter("bullet_speed").as_double();
    geom_.gravity = get_parameter("gravity").as_double();

    detectorCfg_.side = geom_.side;
    detectorCfg_.minArea = get_parameter("min_area").as_int();
    detectorCfg_.maxArea = get_parameter("max_area").as_int();
    detectorCfg_.clusterLenFactor = static_cast<float>(get_parameter("cluster_len_factor").as_double());
    detectorCfg_.clusterMinDist = static_cast<float>(get_parameter("cluster_min_dist").as_double());
    detectorCfg_.clusterMaxDist = static_cast<float>(get_parameter("cluster_max_dist").as_double());
    detectorCfg_.maxClusterSpan = static_cast<float>(get_parameter("max_cluster_span").as_double());

    aimParams_.enableFire = get_parameter("enable_fire").as_bool();
    aimParams_.lead = get_parameter("lead").as_bool();
    aimParams_.latency = get_parameter("latency").as_double();
    aimParams_.fireToleranceDeg = get_parameter("fire_tolerance_deg").as_double();
    aimParams_.fireToleranceMovingDeg = get_parameter("fire_tolerance_moving_deg").as_double();
    aimParams_.maxCmdRate = get_parameter("max_cmd_rate").as_double();
    aimParams_.firePixelTolerance = get_parameter("fire_pixel_tolerance").as_double();
    aimParams_.maxShotsPerTarget = static_cast<int>(get_parameter("max_shots_per_target").as_int());
    aimParams_.singleShot = get_parameter("single_shot").as_bool();
    aimParams_.shotCooldown = get_parameter("shot_cooldown").as_double();
    aimParams_.fireStableFrames =
        static_cast<int>(get_parameter("fire_stable_frames").as_int());
    aimParams_.switchGuard = get_parameter("switch_guard").as_double();
    aimParams_.staticOmega = get_parameter("static_omega").as_double();
    aimParams_.yawOffsetDeg = get_parameter("yaw_offset_deg").as_double();
    aimParams_.pitchOffsetDeg = get_parameter("pitch_offset_deg").as_double();
    aimParams_.acquirePitch = get_parameter("acquire_pitch").as_double();
    aimParams_.scanYawAmp = get_parameter("scan_yaw_amp").as_double();
    aimParams_.scanYawRate = get_parameter("scan_yaw_rate").as_double();
    aimParams_.scanPitchAmp = get_parameter("scan_pitch_amp").as_double();
    aimParams_.scanPitchRate = get_parameter("scan_pitch_rate").as_double();

    publishDebugMask_ = get_parameter("publish_debug_mask").as_bool();
    fpsLogPeriod_ = get_parameter("fps_log_period").as_double();
    annotatedEveryN_ = std::max(1, static_cast<int>(get_parameter("annotated_every_n").as_int()));
    publishAnnotated_ = get_parameter("publish_annotated").as_bool();
    recordPath_ = get_parameter("record_path").as_string();
    recordFps_ = get_parameter("record_fps").as_double();
    recordWidth_ = static_cast<int>(get_parameter("record_width").as_int());
    recordHeight_ = static_cast<int>(get_parameter("record_height").as_int());
    recordDecimation_ = std::max(1, static_cast<int>(get_parameter("record_decimation").as_int()));
    if (!recordPath_.empty()) {
      video_.open(recordPath_, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), recordFps_,
                  cv::Size(recordWidth_, recordHeight_), true);
      if (!video_.isOpened()) {
        RCLCPP_ERROR(get_logger(), "无法打开录制文件: %s", recordPath_.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "内部录制 -> %s (%.1f fps, %dx%d)", recordPath_.c_str(),
                    recordFps_, recordWidth_, recordHeight_);
      }
    }
    gimbalStateDelay_ = get_parameter("gimbal_state_delay").as_double();
    poseGimbalTau_ = get_parameter("pose_gimbal_tau").as_double();
  }

  // ------------------------------------------------------------------ 回调
  /**
   * @brief 相机内参回调：更新针孔模型并同步给位姿解算器/控制器。
   * @param msg CameraInfo 消息
   */
  void onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (msg->k.size() < 9) {
      return;
    }
    cam_.fx = msg->k[0];
    cam_.fy = msg->k[4];
    cam_.cx = msg->k[2];
    cam_.cy = msg->k[5];
    cam_.width = static_cast<int>(msg->width);
    cam_.height = static_cast<int>(msg->height);
    if (!haveIntrinsics_) {
      haveIntrinsics_ = true;
      poseSolver_->setCamera(cam_);
      controller_->setCamera(cam_);
      RCLCPP_INFO(get_logger(), "相机内参: fx=%.3f fy=%.3f cx=%.3f cy=%.3f (%dx%d)",
                  cam_.fx, cam_.fy, cam_.cx, cam_.cy, cam_.width, cam_.height);
    }
  }

  /**
   * @brief 云台反馈回调。
   *
   * 用 IMU 四元数（200 Hz）提取 pitch_link 姿态，记录历史样本（按仿真时刻），
   * 供 onImage() 按图像曝光时刻查表，降低 20 Hz 关节状态的量化误差。
   *
   * @param msg GimbalToVision 消息
   */
  void onGimbal(const robomini_interfaces::msg::GimbalToVision::SharedPtr msg)
  {
    GimbalSample s;
    s.t = now().seconds();
    s.yaw = msg->yaw;
    s.pitch = msg->pitch;
    // IMU 四元数来自 200 Hz 的 pitch_link，比 20 Hz 云台状态更细；
    // 用其提取 yaw/pitch 可显著降低"图像时刻云台角"的量化误差。
    bool imuOk = false;
    if (msg->q[0] != 0.0 || msg->q[1] != 0.0 || msg->q[2] != 0.0 || msg->q[3] != 0.0) {
      const Mat3 R = quatToMat(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);
      const double yawWorld = std::atan2(R(1, 0), R(0, 0));
      const double pitchLink = std::atan2(R(2, 1), R(2, 2));
      if (std::isfinite(yawWorld) && std::isfinite(pitchLink) && std::abs(pitchLink) < 1.4) {
        s.yaw = wrapPi(yawWorld - geom_.baseYaw);
        s.pitch = pitchLink;
        imuOk = true;
      }
    }
    s.yawVel = msg->yaw_vel;
    s.pitchVel = msg->pitch_vel;
    s.count = msg->bullet_count;
    s.imuValid = imuOk;
    gimbalHistory_.push_back(s);
    while (gimbalHistory_.size() > 300) {
      gimbalHistory_.pop_front();
    }
    latestGimbal_ = s;
    haveGimbal_ = true;
    // 测量开火指令 -> 弹丸出膛的仿真时延：发弹计数增加时，用样本时刻减去开火时刻。
    if (fireCmdPending_ && s.count != fireCmdCount_) {
      const double d = s.t - fireCmdT_;
      if (d >= 0.0 && d < 1.5) {
        fireDelay_ = haveFireDelay_ ? 0.5 * fireDelay_ + 0.5 * d : d;
        haveFireDelay_ = true;
      }
      fireCmdPending_ = false;
    }
  }

  /**
   * @brief 查询图像时刻的云台姿态。
   *
   * 在历史样本中找与 (t + gimbal_state_delay) 最近的样本；找不到时退回最新样本。
   *
   * @param t   图像曝光时刻（仿真时间，s）
   * @param[out] out 云台样本
   * @return 是否有可用反馈
   */
  bool gimbalAt(double t, GimbalSample &out) const
  {
    if (!haveGimbal_) {
      return false;
    }
    if (gimbalHistory_.empty()) {
      out = latestGimbal_;
      return true;
    }
    // 相机渲染/传输相对云台状态存在固定时延：直接查"图像曝光时刻"的历史样本，
    // 比用最新样本外推更准确。
    const double tLookup = t + gimbalStateDelay_;
    const GimbalSample *best = nullptr;
    double bestDt = 1e9;
    for (const auto &s : gimbalHistory_) {
      const double d = std::abs(s.t - tLookup);
      if (d < bestDt) {
        bestDt = d;
        best = &s;
      }
    }
    if (best != nullptr && bestDt < 0.25) {
      out = *best;
    } else {
      out = latestGimbal_;
    }
    return true;
  }

  /**
   * @brief 处理裁判侧 /rune/state（只用于 HUD 显示与"停止条件"监测，不参与控制）。
   *
   * 停止条件（用户要求）：
   *   1. 小能量机关出现官方状态机卡死：4 个靶已激活、1 个熄灭、无 pending，
   *      持续 small_stuck_time 秒后直接关闭程序（不再空转）；
   *   2. 进入大能量机关（big）：不处理 big，直接关闭程序。
   *
   * 注意：该回调只做监测/退出，不改变任何瞄准/开火决策。
   *
   * @param msg 裁判状态消息
   */
  void onRuneState(const robomini_interfaces::msg::RuneState::SharedPtr msg)
  {
    refereeMode_ = msg->mode;
    refereeRound_ = msg->round;
    refereeValid_ = true;

    if (msg->mode == "big" && stopOnBig_) {
      RCLCPP_WARN(get_logger(), "检测到 big 模式：按配置不处理 big，停止程序");
      rclcpp::shutdown();
      return;
    }

    int pendingCount = 0;
    int activeCount = 0;
    int offCount = 0;
    for (const auto state : msg->target_states) {
      if (state == 1) {
        ++pendingCount;
      } else if (state == 2) {
        ++activeCount;
      } else {
        ++offCount;
      }
    }

    // 小能量机关官方状态机在“仅剩最后一个未激活靶超时”时会把它熄灭且不再选新靶，
    // 形成 4 active / 1 off / 0 pending 的死局。此时按用户要求直接停止程序。
    if (stopOnSmallStuck_ && msg->mode == "small" && activeCount == 4 &&
        pendingCount == 0 && offCount == 1) {
      const double t = msg->stamp.sec + msg->stamp.nanosec * 1e-9;
      if (smallStuckSince_ < 0.0) {
        smallStuckSince_ = t;
      } else if (t - smallStuckSince_ > smallStuckTime_) {
        RCLCPP_WARN(get_logger(),
                    "小能量机关卡死（4 active / 1 off / 0 pending）超过 %.1f s，停止程序",
                    smallStuckTime_);
        rclcpp::shutdown();
        return;
      }
    } else {
      smallStuckSince_ = -1.0;
    }
  }

  /**
   * @brief 主处理回调：图像 -> 检测 -> 位姿 -> 控制 -> 发布/标注。
   * @param msg 相机图像消息
   */
  void onImage(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    const auto tStart = std::chrono::steady_clock::now();
    cv_bridge::CvImagePtr cvPtr;
    try {
      cvPtr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge: %s", e.what());
      return;
    }
    cv::Mat image = cvPtr->image;

    double tImage = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    if (tImage <= 0.0) {
      tImage = now().seconds();
    }
    // 仿真速率估计（仿真时间/墙钟时间）：用于未见发射反馈前估算发射管线时延。
    {
      const double wallNow =
          std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (lastWallT_ > 0.0 && lastImageT_ > 0.0 && wallNow > lastWallT_ && tImage > lastImageT_) {
        const double r = (tImage - lastImageT_) / (wallNow - lastWallT_);
        if (r > 0.02 && r < 3.0) {
          simRate_ = (simRate_ > 0.02) ? 0.9 * simRate_ + 0.1 * r : r;
        }
      }
      lastWallT_ = wallNow;
    }
    if (fireCmdPending_ && fireCmdT_ > 0.0 && now().seconds() - fireCmdT_ > 1.5) {
      fireCmdPending_ = false;  // 超时未看到发弹反馈，丢弃本次测量
    }

    GimbalSample gimbalSample;
    const bool gimbalOk = gimbalAt(tImage, gimbalSample);
    GimbalFeedback fb;
    fb.valid = gimbalOk;
    fb.yaw = gimbalSample.yaw;
    fb.pitch = gimbalSample.pitch;
    fb.yawVel = gimbalSample.yawVel;
    fb.pitchVel = gimbalSample.pitchVel;
    fb.bulletCount = gimbalSample.count;

    if (!haveIntrinsics_) {
      cam_.width = image.cols;
      cam_.height = image.rows;
      poseSolver_->setCamera(cam_);
      controller_->setCamera(cam_);
    }

    // ---------------- 检测 + 位姿解算 ----------------
    std::vector<TargetCluster> clusters;
    detector_->detect(image, clusters, publishDebugMask_ ? &debugMask_ : nullptr);

    // 位姿解算用的相机位姿：默认直接用图像时刻的云台角（pose_gimbal_tau<=0），
    // 这样 PnP 靶心世界坐标与图像曝光时刻一致；需要额外平滑时才做低通。
    double poseYaw = fb.yaw;
    double posePitch = fb.pitch;
    if (poseGimbalTau_ > 1e-6) {
      const double lpDt = (lastImageT_ > 0.0) ? clampd(tImage - lastImageT_, 1e-3, 0.1) : 1.0 / 30.0;
      if (!havePoseGimbalLp_) {
        poseGimbalYawLp_ = fb.yaw;
        poseGimbalPitchLp_ = fb.pitch;
        havePoseGimbalLp_ = true;
      } else {
        const double alpha = lpDt / (poseGimbalTau_ + lpDt);
        poseGimbalYawLp_ = wrapPi(poseGimbalYawLp_ + alpha * wrapPi(fb.yaw - poseGimbalYawLp_));
        poseGimbalPitchLp_ += alpha * (fb.pitch - poseGimbalPitchLp_);
      }
      poseYaw = poseGimbalYawLp_;
      posePitch = poseGimbalPitchLp_;
    }
    const Mat3 Rcam = geom_.cameraRotation(poseYaw, posePitch);
    const Vec3 pcam = geom_.cameraPosition(poseYaw, posePitch);
    lastCameraPos_ = pcam;
    std::vector<TargetSolution> solutions;
    solutions.reserve(clusters.size());
    for (const auto &cluster : clusters) {
      if (cluster.state == 1) {
        // 待激活靶：4 灯条排序 PnP（x+y 升序 -> 固定左上/右上/左下/右下模型），
        // 输出靶心世界坐标（PnP 相机坐标经 IMU 相机位姿变换）与 Z 轴。
        // 不再使用圆约束 θ、单射分配或上一帧先验。
        TargetSolution sol;
        if (poseSolver_->solve(cluster, Rcam, pcam, sol)) {
          solutions.push_back(sol);
        }
      } else {
        // 已激活靶：命中确认只需要像素质心；保留灯条像素用于状态标注/调试。
        // 不再做环上极角/靶面坐标系。
        TargetSolution sol;
        sol.state = 2;
        sol.barCount = static_cast<int>(cluster.bars.size());
        sol.centerPx = cluster.center;
        sol.observed.reserve(cluster.bars.size());
        for (const auto &bar : cluster.bars) {
          sol.observed.push_back(bar.center);
        }
        solutions.push_back(sol);
      }
    }

    double dt = 1.0 / 30.0;
    if (lastImageT_ > 0.0) {
      dt = clampd(tImage - lastImageT_, 1e-3, 0.25);
    }
    lastImageT_ = tImage;

    // ---------------- 控制 ----------------
    // 图像时刻到本帧决策的仿真时延：在检测+位姿解算之后测量，自动包含处理耗时。
    double imageAge = clampd(now().seconds() - tImage, 0.0, 0.6);
    // 发射管线时延（开火指令 -> 弹丸出膛）：已测量则用测量值；未测量时按
    // 仿真速率 × 典型墙钟延迟 0.10 s 估算，保证换 launch 方式/帧率时首发的提前量。
    if (!haveFireDelay_) {
      const double rate = (simRate_ > 0.02) ? simRate_ : 0.2;
      fireDelay_ = clampd(rate * 0.10, 0.0, 0.30);
    }
    fb.fireDelay = fireDelay_;
    AimDecision decision = controller_->update(solutions, tImage, dt, imageAge, fb);
    if (decision.fire) {
      fireCmdPending_ = true;
      fireCmdT_ = now().seconds();
      fireCmdCount_ = latestGimbal_.count;
    }

    robomini_interfaces::msg::VisionToGimbal cmd;
    cmd.mode = decision.mode;
    cmd.yaw = decision.yaw;
    cmd.pitch = decision.pitch;
    cmd.yaw_vel = decision.yawVel;
    cmd.pitch_vel = decision.pitchVel;
    cmd.yaw_acc = decision.yawAcc;
    cmd.pitch_acc = decision.pitchAcc;
    pubGimbal_->publish(cmd);

    // ---------------- 标注 ----------------
    annotate(image, solutions, decision, fb, tImage, dt, clusters);

    // ---------------- 发布 ----------------
    if (publishAnnotated_ &&
        (annotatedCounter_++ % static_cast<uint64_t>(annotatedEveryN_)) == 0) {
      auto annotated = cv_bridge::CvImage(msg->header, sensor_msgs::image_encodings::BGR8, image);
      pubAnnotated_->publish(*annotated.toImageMsg());
    }
    if (video_.isOpened() &&
        (recordCounter_++ % static_cast<uint64_t>(recordDecimation_)) == 0) {
      cv::Mat out = image;
      if (image.cols != recordWidth_ || image.rows != recordHeight_) {
        cv::resize(image, out, cv::Size(recordWidth_, recordHeight_));
      }
      video_.write(out);
    }

    auto runeMsg = buildRuneMsg(msg->header, solutions, decision);
    pubRune_->publish(runeMsg);
    auto statusMsg = buildStatusMsg(msg->header, decision);
    pubStatus_->publish(statusMsg);

    // ---------------- 日志 ----------------
    ++frameCount_;
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count();
    lastProcessMs_ = 0.9 * lastProcessMs_ + 0.1 * elapsed * 1000.0;
    const double tNow = now().seconds();
    if (tNow - lastLogT_ > fpsLogPeriod_) {
      lastLogT_ = tNow;
      RCLCPP_INFO(get_logger(),
                  "state=%s targets=%zu pending=%d omega=%.2f depth=%.1fms hits=%u shots=%u",
                  decision.state.c_str(), solutions.size(), decision.hasTarget ? 1 : 0,
                  decision.omega, lastProcessMs_, controller_->hits(), controller_->shotsTotal());
    }
  }

  // ------------------------------------------------------------------ 标注
  /**
   * @brief 在图像上绘制灯条、靶框、状态标签、预测瞄准点与 HUD。
   * @param[in,out] image     待标注的 BGR 图像
   * @param solutions         本帧位姿解算结果
   * @param decision          控制器输出
   * @param fb                图像时刻云台反馈
   * @param tImage            图像时刻（s）
   * @param dt                帧间隔（s）
   * @param clusters          原始聚类（调试用）
   */
  void annotate(cv::Mat &image, const std::vector<TargetSolution> &solutions,
                const AimDecision &decision, const GimbalFeedback &fb,
                double tImage, double dt, const std::vector<TargetCluster> &clusters)
  {
    (void)clusters;
    const int H = image.rows;
    const int W = image.cols;
    const Mat3 Rcam = geom_.cameraRotation(fb.yaw, fb.pitch);
    const Vec3 pcam = geom_.cameraPosition(fb.yaw, fb.pitch);

    // ---- 灯效识别结果标注：待激活（4 灯亮）与已激活（2 灯亮）都画状态圆环 + 标签 ----
    // OFF 靶没有点亮灯条，不在检测结果中；由右上角图例说明。
    auto drawStateMarker = [&](const TargetSolution &sol) {
      const cv::Scalar color = stateColor(sol.state);
      // 用灯条中心到像素质心的平均像素距离估计靶面在图像中的半径：
      // 灯条中心相对靶心偏移 a=bar_offset，靶面半径 0.0975 m，
      // 像面半径 ≈ (0.0975 / a) * meanDist。
      double meanDist = 0.0;
      if (!sol.observed.empty()) {
        for (const auto &p : sol.observed) {
          meanDist += std::hypot(p.x - sol.centerPx.x, p.y - sol.centerPx.y);
        }
        meanDist /= static_cast<double>(sol.observed.size());
      }
      int radius = 62;
      if (meanDist > 1.0) {
        const double plateRadius = 0.0975;
        radius = static_cast<int>(std::lround(meanDist * (plateRadius / std::max(1e-3, geom_.barOffset))));
        radius = std::clamp(radius, 30, 110);
      }
      const cv::Point center(static_cast<int>(std::lround(sol.centerPx.x)),
                             static_cast<int>(std::lround(sol.centerPx.y)));
      cv::circle(image, center, radius, color, 2, cv::LINE_AA);
      cv::drawMarker(image, center, color, cv::MARKER_CROSS, 14, 2, cv::LINE_AA);

      const std::string label = (sol.state == 1) ? "PENDING" : "ACTIVE";
      const std::string sub = (sol.state == 1) ? "4 bars lit" : "2 bars lit";
      const int tx = std::max(4, center.x - radius);
      const int ty = std::max(24, center.y - radius - 10);
      const int sy = std::min(H - 6, center.y + radius + 18);
      cv::putText(image, label, cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX, 0.72,
                  cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
      cv::putText(image, label, cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX, 0.72, color, 2,
                  cv::LINE_AA);
      cv::putText(image, sub, cv::Point(tx, sy), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                  cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
      cv::putText(image, sub, cv::Point(tx, sy), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
                  cv::LINE_AA);
    };
    for (const auto &sol : solutions) {
      if (sol.state == 1 || sol.state == 2) {
        drawStateMarker(sol);
      }
    }

    // 待激活靶额外画靶面 Z 轴（指向本方云台）与 PnP 靶心。
    auto drawTargetZAxis = [&](const Vec3 &center, const Mat3 &R,
                               const cv::Scalar &color) {
      const double axisLen = 0.070;
      const Vec3 centerCam = mulT(Rcam, center - pcam);
      if (centerCam[2] <= 0.2) {
        return;
      }
      const cv::Point2d centerPx = cam_.project(centerCam);
      const cv::Point origin(static_cast<int>(std::lround(centerPx.x)),
                             static_cast<int>(std::lround(centerPx.y)));
      // 靶心（PnP 靶心投影）
      cv::drawMarker(image, origin, color, cv::MARKER_CROSS, 14, 2, cv::LINE_AA);
      // Z 轴（Rworld 第三列，指向本方云台）
      const Vec3 tipCam = mulT(Rcam, center + mul(R, Vec3(0.0, 0.0, axisLen)) - pcam);
      if (tipCam[2] <= 0.2) {
        return;
      }
      const cv::Point2d tipPx = cam_.project(tipCam);
      const cv::Point tip(static_cast<int>(std::lround(tipPx.x)),
                          static_cast<int>(std::lround(tipPx.y)));
      cv::line(image, origin, tip, cv::Scalar(255, 0, 0), 2, cv::LINE_AA);
      cv::putText(image, "Z", tip + cv::Point(3, -3), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                  cv::Scalar(255, 0, 0), 1, cv::LINE_AA);
    };
    for (const auto &sol : solutions) {
      if (sol.state != 1 || !sol.frameValid) {
        continue;
      }
      drawTargetZAxis(sol.centerWorld, sol.Rworld, stateColor(sol.state));
    }

    // 预测落点（橙）与实际描点（青）；两点之间的连线就是当前瞄准误差。
    if (decision.hasTarget) {
      const cv::Point pred(static_cast<int>(std::lround(decision.predU)),
                           static_cast<int>(std::lround(decision.predV)));
      const cv::Point aim(static_cast<int>(std::lround(decision.expU)),
                          static_cast<int>(std::lround(decision.expV)));
      const cv::Scalar predColor(0, 140, 255);
      const cv::Scalar aimColor(255, 255, 0);
      cv::line(image, pred, aim, cv::Scalar(180, 180, 180), 1, cv::LINE_AA);
      cv::circle(image, pred, 9, predColor, 2, cv::LINE_AA);
      cv::drawMarker(image, pred, predColor, cv::MARKER_CROSS, 12, 2, cv::LINE_AA);
      cv::circle(image, aim, 7, aimColor, 2, cv::LINE_AA);
      cv::drawMarker(image, aim, aimColor, cv::MARKER_CROSS, 10, 1, cv::LINE_AA);
      cv::putText(image, "PRED", pred + cv::Point(10, -10), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                  predColor, 1, cv::LINE_AA);
      cv::putText(image, "AIM", aim + cv::Point(10, 16), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                  aimColor, 1, cv::LINE_AA);
    }

    // 图像中心准星（枪管方向）
    cv::drawMarker(image, cv::Point(W / 2, H / 2), cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 22, 1,
                   cv::LINE_AA);

    // HUD
    int y = 26;
    const cv::Scalar white(235, 235, 235);
    const cv::Scalar green(0, 255, 0);
    const cv::Scalar yellow(0, 215, 255);
    auto line = [&](const std::string &text, const cv::Scalar &color) {
      cv::putText(image, text, cv::Point(14, y), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 0), 3,
                  cv::LINE_AA);
      cv::putText(image, text, cv::Point(14, y), cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 1, cv::LINE_AA);
      y += 24;
    };

    line("ROBOMINI 2027 AUTO-AIM  [" + geom_.side + "]", green);
    line("STATE: " + decision.state + (decision.fire ? "  (FIRING)" : ""), decision.fire ? red_ : white);

    if (decision.hasTarget) {
      const double yawDeg = decision.yaw * kRad2Deg;
      const double pitchDeg = decision.pitch * kRad2Deg;
      const double curYawDeg = fb.yaw * kRad2Deg;
      const double curPitchDeg = fb.pitch * kRad2Deg;
      line("target world: x=" + fmt(decision.target.centerWorld[0], 3) +
               " z=" + fmt(decision.target.centerWorld[2], 3) +
               "  yaw=" + fmt(decision.target.yaw * kRad2Deg, 2) +
               " pitch=" + fmt(decision.target.pitch * kRad2Deg, 2) + " deg  dist=" +
               fmt(decision.distance, 2) + " m",
           white);
      line("gimbal: yaw=" + fmt(curYawDeg, 2) + " -> " + fmt(yawDeg, 2) +
               "  pitch=" + fmt(curPitchDeg, 2) + " -> " + fmt(pitchDeg, 2) + " deg",
           white);
      line("aim delta: yaw=" + fmt(wrapPi(decision.yaw - fb.yaw) * kRad2Deg, 2) +
               " deg  pitch=" + fmt(decision.pitch - fb.pitch, 4) + " rad  t_flight=" +
               fmt(decision.flightTime * 1000.0, 0) + " ms",
           white);
      line("pose solve: PnP reproj=" + fmt(decision.target.reprojError, 2) +
               "px  moving=" + (decision.moving ? "yes" : "no") +
               "  omega(HUD)=" + fmt(decision.omega, 2) + " rad/s",
           white);
    } else {
      line("searching for PENDING target...", yellow);
    }

    line("hits=" + std::to_string(controller_->hits()) + "  shots=" +
             std::to_string(controller_->shotsTotal()) + "  pending_bars=" +
             std::to_string(decision.hasTarget ? decision.target.barCount : 0) + "  dt=" +
             fmt(dt * 1000.0, 0) + "ms",
         white);
    if (refereeValid_) {
      line("referee (display only): mode=" + refereeMode_ + " round=" + std::to_string(refereeRound_) +
               " score=" + std::to_string(refereeScore_) + " balls=" + std::to_string(refereeBalls_),
           cv::Scalar(180, 220, 255));
    }

    // 图例（灯效识别结果 + 瞄准点）
    cv::putText(image, "PENDING = 4 bars lit", cv::Point(W - 300, 30), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                green, 1, cv::LINE_AA);
    cv::putText(image, "ACTIVE  = 2 bars lit", cv::Point(W - 300, 52), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                stateColor(2), 1, cv::LINE_AA);
    cv::putText(image, "OFF     = 0 bars lit (not drawn)", cv::Point(W - 300, 74),
                cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(170, 170, 170), 1, cv::LINE_AA);
    cv::putText(image, "PRED = predicted impact, AIM = reprojected aim point",
                cv::Point(W - 350, 96), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                cv::Scalar(160, 255, 160), 1, cv::LINE_AA);

    if (publishDebugMask_ && !debugMask_.empty()) {
      cv::Mat small;
      cv::resize(debugMask_, small, cv::Size(W / 4, H / 4));
      cv::Mat roi = image(cv::Rect(0, H - small.rows, small.cols, small.rows));
      cv::cvtColor(small, small, cv::COLOR_GRAY2BGR);
      small.copyTo(roi);
    }
    (void)tImage;
  }

  // ------------------------------------------------------------------ 消息
  /**
   * @brief 构造 /autoaim/rune 观测消息。
   * @param header    图像头
   * @param solutions 本帧位姿解算结果
   * @param decision  控制器输出
   * @return RuneObservation 消息
   */
  robomini_autoaim::msg::RuneObservation buildRuneMsg(
      const std_msgs::msg::Header &header, const std::vector<TargetSolution> &solutions,
      const AimDecision &decision)
  {
    robomini_autoaim::msg::RuneObservation msg;
    msg.header = header;
    uint8_t pendingCount = 0;
    uint8_t activeCount = 0;
    for (const auto &sol : solutions) {
      robomini_autoaim::msg::TargetObservation t;
      t.header = header;
      t.state = static_cast<uint8_t>(sol.state);
      t.bar_count = static_cast<uint8_t>(sol.barCount);
      t.center_u = sol.centerPx.x;
      t.center_v = sol.centerPx.y;
      t.world_x = static_cast<float>(sol.centerWorld[0]);
      t.world_y = static_cast<float>(sol.centerWorld[1]);
      t.world_z = static_cast<float>(sol.centerWorld[2]);
      t.normal_x = static_cast<float>(sol.normal[0]);
      t.normal_y = static_cast<float>(sol.normal[1]);
      t.normal_z = static_cast<float>(sol.normal[2]);
      t.theta = static_cast<float>(sol.theta);
      t.distance = static_cast<float>(length(sol.centerWorld - lastCameraPos_));
      t.reproj_error = static_cast<float>(sol.reprojError);
      t.pnp_valid = sol.pnpValid;
      t.pnp_x = static_cast<float>(sol.pnpCenterWorld[0]);
      t.pnp_y = static_cast<float>(sol.pnpCenterWorld[1]);
      t.pnp_z = static_cast<float>(sol.pnpCenterWorld[2]);
      t.pnp_error = static_cast<float>(sol.pnpError);
      t.pose_delta = static_cast<float>(sol.poseDelta);
      msg.targets.push_back(t);
      if (sol.state == 1) {
        ++pendingCount;
      } else if (sol.state == 2) {
        ++activeCount;
      }
    }
    msg.pending_count = pendingCount;
    msg.active_count = activeCount;
    msg.omega = static_cast<float>(decision.omega);
    msg.omega_valid = std::abs(decision.omega) > 1e-3;
    msg.hub_angle_est = 0.0f;
    msg.hub_angle_valid = false;
    return msg;
  }

  /**
   * @brief 构造 /autoaim/aim_status 调试消息。
   * @param header   图像头
   * @param decision 控制器输出
   * @return AimStatus 消息
   */
  robomini_autoaim::msg::AimStatus buildStatusMsg(const std_msgs::msg::Header &header,
                                                  const AimDecision &decision)
  {
    robomini_autoaim::msg::AimStatus msg;
    msg.header = header;
    msg.state = decision.state;
    msg.has_target = decision.hasTarget;
    msg.current_yaw = static_cast<float>(latestGimbal_.yaw);
    msg.current_pitch = static_cast<float>(latestGimbal_.pitch);
    msg.target_yaw = static_cast<float>(decision.yaw);
    msg.target_pitch = static_cast<float>(decision.pitch);
    msg.yaw_error = static_cast<float>(wrapPi(decision.yaw - latestGimbal_.yaw));
    msg.pitch_error = static_cast<float>(decision.pitch - latestGimbal_.pitch);
    msg.target_theta = static_cast<float>(decision.targetTheta);
    msg.pixel_u = static_cast<float>(decision.target.centerPx.x);
    msg.pixel_v = static_cast<float>(decision.target.centerPx.y);
    msg.pixel_v_des = static_cast<float>(decision.vDes);
    msg.lead_yaw = static_cast<float>(decision.leadYaw);
    msg.lead_pitch = static_cast<float>(decision.leadPitch);
    msg.distance = static_cast<float>(decision.distance);
    msg.flight_time = static_cast<float>(decision.flightTime);
    msg.omega = static_cast<float>(decision.omega);
    msg.image_age = static_cast<float>(decision.imageAge);
    msg.t_impact = static_cast<float>(decision.predLead);
    msg.moving = decision.moving;
    msg.world_vel_x = static_cast<float>(decision.worldVelX);
    msg.world_vel_z = static_cast<float>(decision.worldVelZ);
    msg.impact_x = static_cast<float>(decision.impactX);
    msg.impact_z = static_cast<float>(decision.impactZ);
    msg.pred_u = static_cast<float>(decision.predU);
    msg.pred_v = static_cast<float>(decision.predV);
    msg.aim_u = static_cast<float>(decision.aimU);
    msg.aim_v = static_cast<float>(decision.aimV);
    msg.firing = decision.fire;
    msg.shots_total = controller_->shotsTotal();
    msg.shots_target = controller_->shotsTarget();
    msg.hits = controller_->hits();
    msg.referee_mode = refereeMode_;
    msg.referee_score = std::to_string(refereeScore_);
    return msg;
  }

  // ------------------------------------------------------------------ 成员
  LauncherGeometry geom_;
  CameraIntrinsics cam_;
  DetectorConfig detectorCfg_;
  AimParams aimParams_;
  bool publishDebugMask_ = false;
  double fpsLogPeriod_ = 5.0;
  int annotatedEveryN_ = 2;
  uint64_t annotatedCounter_ = 0;
  bool publishAnnotated_ = true;
  std::string recordPath_;
  double recordFps_ = 15.0;
  int recordWidth_ = 640;
  int recordHeight_ = 360;
  int recordDecimation_ = 2;
  uint64_t recordCounter_ = 0;
  cv::VideoWriter video_;
  double gimbalStateDelay_ = -0.06;
  // 发射管线时延（开火指令 -> 弹丸出膛，仿真时间）测量与仿真速率估计
  bool haveFireDelay_ = false;       ///< 是否已有实测 fireDelay_
  double fireDelay_ = 0.0;           ///< 最近测量/估算的发射管线时延（s，仿真时间）
  bool fireCmdPending_ = false;      ///< 已下发开火、等待发弹计数反馈
  double fireCmdT_ = -1.0;           ///< 下发开火指令的时刻（仿真时间）
  uint16_t fireCmdCount_ = 0;        ///< 下发开火时的累计发弹数
  double simRate_ = 0.0;             ///< 仿真速率（仿真时间/墙钟时间）估计
  double lastWallT_ = -1.0;          ///< 上一帧图像处理时的墙钟时间（s）

  std::unique_ptr<LightDetector> detector_;
  std::unique_ptr<PoseSolver> poseSolver_;
  std::unique_ptr<AimController> controller_;

  rclcpp::Publisher<robomini_interfaces::msg::VisionToGimbal>::SharedPtr pubGimbal_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pubAnnotated_;
  rclcpp::Publisher<robomini_autoaim::msg::RuneObservation>::SharedPtr pubRune_;
  rclcpp::Publisher<robomini_autoaim::msg::AimStatus>::SharedPtr pubStatus_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subImage_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr subInfo_;
  rclcpp::Subscription<robomini_interfaces::msg::GimbalToVision>::SharedPtr subGimbal_;
  rclcpp::Subscription<robomini_interfaces::msg::RuneState>::SharedPtr subRuneState_;
  rclcpp::Subscription<robomini_interfaces::msg::ScoreBoard>::SharedPtr subScore_;

  std::deque<GimbalSample> gimbalHistory_;
  GimbalSample latestGimbal_;
  bool haveGimbal_ = false;
  bool haveIntrinsics_ = false;

  bool refereeValid_ = false;
  std::string refereeMode_;
  uint32_t refereeRound_ = 0;
  bool stopOnSmallStuck_ = true;
  bool stopOnBig_ = true;
  double smallStuckTime_ = 0.8;
  double smallStuckSince_ = -1.0;
  int refereeScore_ = 0;
  uint32_t refereeBalls_ = 0;

  Vec3 lastCameraPos_{0.0, 0.0, 0.0};
  double poseGimbalTau_ = 0.08;
  bool havePoseGimbalLp_ = false;
  double poseGimbalYawLp_ = 0.0;
  double poseGimbalPitchLp_ = 0.0;
  double lastImageT_ = -1.0;
  double lastLogT_ = 0.0;
  double lastProcessMs_ = 0.0;
  uint64_t frameCount_ = 0;
  cv::Mat debugMask_;
  const cv::Scalar red_{0, 0, 255};
};

}  // namespace robomini_autoaim

/**
 * @brief 节点入口：初始化 ROS、创建节点并 spin。
 */
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robomini_autoaim::AutoAimNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
