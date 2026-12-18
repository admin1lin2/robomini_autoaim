// 相机实时显示 / 录制节点（考核题目 2：调用相机并实时显示相机画面）。
//
//   * 订阅 /camera/image_raw 显示原始相机画面；
//   * 订阅 /autoaim/annotated 显示算法标注结果；
//   * 可把标注画面录制成 mp4（无需 ffmpeg 命令，直接使用 OpenCV VideoWriter）。
//
// 注意：本节点只做显示/录制，不参与任何控制。
#include <chrono>
#include <memory>
#include <string>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace robomini_autoaim
{

/**
 * @brief 相机实时显示/录制节点（考核题目 2）。
 *
 * 订阅 /camera/image_raw（原始画面）与 /autoaim/annotated（算法标注画面），
 * 用 OpenCV 窗口实时显示；可选把标注画面录制成 mp4。
 * 本节点只做显示/录制，不参与任何控制。
 */
class CameraViewNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造节点：读取显示/录制参数、创建窗口与 VideoWriter、建立订阅。
   */
  CameraViewNode() : rclcpp::Node("camera_view")
  {
    display_ = declare_parameter<bool>("display", true);
    showRaw_ = declare_parameter<bool>("show_raw", true);
    showAnnotated_ = declare_parameter<bool>("show_annotated", true);
    recordPath_ = declare_parameter<std::string>("record_path", "");
    recordFps_ = declare_parameter<double>("record_fps", 30.0);
    recordWidth_ = declare_parameter<int>("record_width", 1280);
    recordHeight_ = declare_parameter<int>("record_height", 720);
    recordMaxFrames_ = declare_parameter<int>("record_max_frames", 0);
    recordDecimation_ = declare_parameter<int>("record_decimation", 2);
    scale_ = declare_parameter<double>("display_scale", 1.0);

    if (display_) {
      cv::namedWindow("ROBOMINI camera", cv::WINDOW_NORMAL);
      cv::resizeWindow("ROBOMINI camera", static_cast<int>(960 * scale_),
                       static_cast<int>(540 * scale_));
      cv::namedWindow("ROBOMINI autoaim", cv::WINDOW_NORMAL);
      cv::resizeWindow("ROBOMINI autoaim", static_cast<int>(960 * scale_),
                       static_cast<int>(540 * scale_));
    }

    if (!recordPath_.empty()) {
      video_.open(recordPath_, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), recordFps_,
                  cv::Size(recordWidth_, recordHeight_), true);
      if (!video_.isOpened()) {
        RCLCPP_ERROR(get_logger(), "无法打开录制文件: %s", recordPath_.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "录制标注画面 -> %s (%.1f fps, %dx%d)", recordPath_.c_str(),
                    recordFps_, recordWidth_, recordHeight_);
      }
    }

    subRaw_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/image_raw", rclcpp::SensorDataQoS(),
        std::bind(&CameraViewNode::onRaw, this, std::placeholders::_1));
    subAnnotated_ = create_subscription<sensor_msgs::msg::Image>(
        "/autoaim/annotated", rclcpp::SensorDataQoS(),
        std::bind(&CameraViewNode::onAnnotated, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "camera_view 启动: display=%d record=%s", display_ ? 1 : 0,
                recordPath_.empty() ? "(none)" : recordPath_.c_str());
  }

  /**
   * @brief 析构节点：释放录制文件、关闭 OpenCV 窗口。
   */
  ~CameraViewNode() override
  {
    if (video_.isOpened()) {
      video_.release();
    }
    if (display_) {
      cv::destroyAllWindows();
    }
  }

private:
  /**
   * @brief 原始相机画面回调：转换为 BGR 并显示。
   * @param msg 原始图像消息
   */
  void onRaw(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!display_ || !showRaw_) {
      return;
    }
    cv_bridge::CvImagePtr cvPtr;
    try {
      cvPtr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "raw cv_bridge: %s", e.what());
      return;
    }
    cv::Mat shown;
    if (scale_ != 1.0) {
      cv::resize(cvPtr->image, shown, cv::Size(), scale_, scale_);
    } else {
      shown = cvPtr->image;
    }
    cv::putText(shown, "CAMERA /camera/image_raw 1280x720", cv::Point(12, shown.rows - 14),
                cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    cv::imshow("ROBOMINI camera", shown);
    cv::waitKey(1);
  }

  /**
   * @brief 标注画面回调：显示，并按需写入录制文件。
   * @param msg 标注图像消息
   */
  void onAnnotated(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    cv_bridge::CvImagePtr cvPtr;
    try {
      cvPtr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "annotated cv_bridge: %s", e.what());
      return;
    }
    const cv::Mat &frame = cvPtr->image;

    const bool recordThis = video_.isOpened() && (recordMaxFrames_ <= 0 ||
                              recordedFrames_ < static_cast<uint64_t>(recordMaxFrames_)) &&
                           (recordInputCounter_++ % static_cast<uint64_t>(std::max(1, recordDecimation_)) == 0);
    if (recordThis) {
      cv::Mat out = frame;
      if (frame.cols != recordWidth_ || frame.rows != recordHeight_) {
        cv::resize(frame, out, cv::Size(recordWidth_, recordHeight_));
      }
      video_.write(out);
      ++recordedFrames_;
    }

    if (display_ && showAnnotated_) {
      cv::Mat shown;
      if (scale_ != 1.0) {
        cv::resize(frame, shown, cv::Size(), scale_, scale_);
      } else {
        shown = frame;
      }
      cv::imshow("ROBOMINI autoaim", shown);
      cv::waitKey(1);
    }
    ++frames_;
    const auto now = std::chrono::steady_clock::now();
    if (now - lastLog_ > std::chrono::seconds(5)) {
      lastLog_ = now;
      RCLCPP_INFO(get_logger(), "annotated frames=%llu recorded=%llu",
                  static_cast<unsigned long long>(frames_),
                  static_cast<unsigned long long>(recordedFrames_));
    }
  }

  bool display_ = true;
  bool showRaw_ = true;
  bool showAnnotated_ = true;
  std::string recordPath_;
  double recordFps_ = 30.0;
  int recordWidth_ = 1280;
  int recordHeight_ = 720;
  int recordMaxFrames_ = 0;
  int recordDecimation_ = 2;
  uint64_t recordInputCounter_ = 0;
  double scale_ = 1.0;

  cv::VideoWriter video_;
  uint64_t recordedFrames_ = 0;
  uint64_t frames_ = 0;
  std::chrono::steady_clock::time_point lastLog_ = std::chrono::steady_clock::now();

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subRaw_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subAnnotated_;
};

}  // namespace robomini_autoaim

/**
 * @brief 节点入口：初始化 ROS、创建节点并 spin。
 */
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robomini_autoaim::CameraViewNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
