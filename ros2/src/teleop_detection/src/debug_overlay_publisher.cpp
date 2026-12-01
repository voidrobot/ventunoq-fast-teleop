#include "teleop_detection/debug_overlay_publisher.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <utility>
#include <vector>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <unistd.h>
#endif

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace teleop_detection
{

namespace
{

struct HandEdge
{
  int a;
  int b;
  cv::Scalar bgr;
};

// MediaPipe / OpenMMLab 21-keypoint topology (colors in BGR for OpenCV drawing)
const std::array<HandEdge, 23> kHandEdges = {{
  // Thumb (orange)
  {0, 1, cv::Scalar(0, 165, 255)},
  {1, 2, cv::Scalar(0, 165, 255)},
  {2, 3, cv::Scalar(0, 165, 255)},
  {3, 4, cv::Scalar(0, 165, 255)},
  // Index (green)
  {0, 5, cv::Scalar(120, 220, 60)},
  {5, 6, cv::Scalar(120, 220, 60)},
  {6, 7, cv::Scalar(120, 220, 60)},
  {7, 8, cv::Scalar(120, 220, 60)},
  // Middle (cyan)
  {0, 9, cv::Scalar(255, 200, 60)},
  {9, 10, cv::Scalar(255, 200, 60)},
  {10, 11, cv::Scalar(255, 200, 60)},
  {11, 12, cv::Scalar(255, 200, 60)},
  // Ring (blue)
  {0, 13, cv::Scalar(255, 150, 120)},
  {13, 14, cv::Scalar(255, 150, 120)},
  {14, 15, cv::Scalar(255, 150, 120)},
  {15, 16, cv::Scalar(255, 150, 120)},
  // Pinky (magenta)
  {0, 17, cv::Scalar(235, 100, 235)},
  {17, 18, cv::Scalar(235, 100, 235)},
  {18, 19, cv::Scalar(235, 100, 235)},
  {19, 20, cv::Scalar(235, 100, 235)},
  // Palm bridge (light gray)
  {5, 9, cv::Scalar(200, 200, 200)},
  {9, 13, cv::Scalar(200, 200, 200)},
  {13, 17, cv::Scalar(200, 200, 200)},
}};

bool is_tip_or_wrist(int idx) noexcept
{
  return idx == 0 || idx == 4 || idx == 8 || idx == 12 || idx == 16 || idx == 20;
}

}  // namespace

DebugOverlayPublisher::DebugOverlayPublisher(rclcpp::Node & node, const Options & opts)
: opts_(opts),
  logger_(node.get_logger()),
  clock_(node.get_clock())
{
  opts_.jpeg_quality = std::clamp(opts_.jpeg_quality, 10, 100);
  jpeg_params_ = {cv::IMWRITE_JPEG_QUALITY, opts_.jpeg_quality};
  if (std::isfinite(opts_.max_fps) && opts_.max_fps > 0.0) {
    const double clamped_fps = std::clamp(opts_.max_fps, 0.1, 1000.0);
    min_interval_ns_ = static_cast<std::int64_t>(1e9 / clamped_fps);
  }

  auto qos = rclcpp::QoS(rclcpp::KeepLast(2)).reliable().durability_volatile();
  pub_ = node.create_publisher<sensor_msgs::msg::CompressedImage>(opts_.topic, qos);

#ifdef HAVE_OPENCV_FREETYPE
  static const std::array<const char *, 4> kMonoFontCandidates = {{
    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
    "/usr/share/fonts/truetype/ubuntu/UbuntuSansMono[wght].ttf",
    "/usr/share/fonts/truetype/noto/NotoMono-Regular.ttf",
  }};
  for (const char * font_path : kMonoFontCandidates) {
    std::error_code ec;
    if (std::filesystem::is_regular_file(font_path, ec) && !ec) {
      try {
        auto ft = cv::freetype::createFreeType2();
        ft->loadFontData(font_path, 0);
        ft2_ = ft;
        break;
      } catch (const std::exception & e) {
        RCLCPP_WARN(logger_, "Failed to load OSD font '%s': %s", font_path, e.what());
        ft2_.release();
      }
    }
  }
#endif

  worker_ = std::thread(&DebugOverlayPublisher::worker_loop, this);
}

DebugOverlayPublisher::~DebugOverlayPublisher()
{
  {
    std::lock_guard<std::mutex> lock(mtx_);
    stop_ = true;
  }
  cv_.notify_one();
  if (worker_.joinable()) {
    worker_.join();
  }
}

void DebugOverlayPublisher::submit(
  const std_msgs::msg::Header & header,
  const cv::Mat & frame_rgb,
  const HandPoseResult & result,
  const OverlayTelemetry & telemetry) noexcept
{
  try {
    if (!pub_ || frame_rgb.empty() || pub_->get_subscription_count() == 0) {
      return;
    }

    std::int64_t now_ns = 0;
    if (min_interval_ns_ > 0) {
      now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      const auto prev_ns = last_submit_ns_.load(std::memory_order_relaxed);
      if (prev_ns != 0 && (now_ns - prev_ns) < min_interval_ns_) {
        return;
      }
    }

    std::unique_lock<std::mutex> lock(mtx_, std::try_to_lock);
    if (!lock.owns_lock()) {
      return;
    }
    staging_.header = header;
    staging_.result = result;
    staging_.telemetry = telemetry;
    frame_rgb.copyTo(staging_.rgb);
    has_pending_ = true;
    if (min_interval_ns_ > 0) {
      last_submit_ns_.store(now_ns, std::memory_order_relaxed);
    }
    lock.unlock();
    cv_.notify_one();
  } catch (const std::exception & e) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "DebugOverlayPublisher::submit error: %s", e.what());
  } catch (...) {
  }
}

void DebugOverlayPublisher::worker_loop()
{
#ifdef __linux__
  pthread_setname_np(pthread_self(), "overlay_worker");
  if (!opts_.worker_cpu_affinity.empty()) {
    const long nproc = ::sysconf(_SC_NPROCESSORS_ONLN);
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    int added = 0;
    for (int cpu : opts_.worker_cpu_affinity) {
      if (cpu >= 0 && cpu < CPU_SETSIZE && (nproc <= 0 || cpu < nproc)) {
        CPU_SET(cpu, &cpuset);
        ++added;
      }
    }
    if (added > 0) {
      const int rc = pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
      if (rc != 0) {
        RCLCPP_WARN(
          logger_, "DebugOverlayPublisher failed to set worker CPU affinity: %s",
          std::strerror(rc));
      }
    }
  }
  if (opts_.worker_nice > 0) {
    const int nice_val = std::clamp(opts_.worker_nice, 0, 19);
    if (::setpriority(PRIO_PROCESS, 0, nice_val) != 0) {
      RCLCPP_WARN(
        logger_, "DebugOverlayPublisher failed to set worker nice=%d: %s",
        nice_val, std::strerror(errno));
    }
  }
#endif

  for (;;) {
    {
      std::unique_lock<std::mutex> lock(mtx_);
      cv_.wait(lock, [this]() {return stop_ || has_pending_;});
      if (stop_) {
        break;
      }
      std::swap(staging_, active_);
      has_pending_ = false;
    }

    try {
      if (pub_ && pub_->get_subscription_count() > 0 && !active_.rgb.empty()) {
        render_and_publish(active_);
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "DebugOverlayPublisher::worker error: %s", e.what());
    } catch (...) {
    }
  }
}

cv::Size DebugOverlayPublisher::measure_text(const char * text, int & baseline) const
{
#ifdef HAVE_OPENCV_FREETYPE
  if (ft2_) {
    return ft2_->getTextSize(text, 14, -1, &baseline);
  }
#endif
  return cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.48, 1, &baseline);
}

void DebugOverlayPublisher::draw_text(
  cv::Mat & dst, const char * text, cv::Point org, const cv::Scalar & color) const
{
#ifdef HAVE_OPENCV_FREETYPE
  if (ft2_) {
    ft2_->putText(dst, text, org, 14, color, -1, cv::LINE_AA, false);
    return;
  }
#endif
  cv::putText(dst, text, org, cv::FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv::LINE_AA);
}

void DebugOverlayPublisher::render_and_publish(const Slot & slot)
{
  const int src_w = slot.rgb.cols;
  const int src_h = slot.rgb.rows;
  if (src_w <= 0 || src_h <= 0) {
    return;
  }

  const cv::Mat * src_ptr = &slot.rgb;
  double scale = 1.0;
  if (opts_.display_width > 0 && src_w != opts_.display_width) {
    scale = static_cast<double>(opts_.display_width) / static_cast<double>(src_w);
    const int dst_h = std::max(1, static_cast<int>(std::lround(src_h * scale)));
    cv::resize(slot.rgb, resized_, cv::Size(opts_.display_width, dst_h), 0.0, 0.0, cv::INTER_LINEAR);
    src_ptr = &resized_;
  }

  if (src_ptr->channels() == 3) {
    cv::cvtColor(*src_ptr, bgr_, cv::COLOR_RGB2BGR);
  } else if (src_ptr->channels() == 1) {
    cv::cvtColor(*src_ptr, bgr_, cv::COLOR_GRAY2BGR);
  } else {
    return;
  }

  const auto & res = slot.result;
  if (res.detected) {
    bool all_finite = true;
    std::array<cv::Point, 21> pts{};
    for (std::size_t i = 0; i < 21; ++i) {
      const double px = static_cast<double>(res.keypoints_2d[i].x) * scale;
      const double py = static_cast<double>(res.keypoints_2d[i].y) * scale;
      if (!std::isfinite(px) || !std::isfinite(py)) {
        all_finite = false;
        break;
      }
      pts[i] = cv::Point(
        static_cast<int>(std::lround(std::clamp(px, -4096.0, 4096.0))),
        static_cast<int>(std::lround(std::clamp(py, -4096.0, 4096.0))));
    }
    if (all_finite) {
      for (const auto & e : kHandEdges) {
        cv::line(bgr_, pts[e.a], pts[e.b], e.bgr, 2, cv::LINE_AA);
      }
      for (int i = 0; i < 21; ++i) {
        const int radius = is_tip_or_wrist(i) ? 4 : 3;
        cv::circle(bgr_, pts[i], radius, cv::Scalar(255, 255, 255), -1, cv::LINE_AA);
        cv::circle(bgr_, pts[i], radius, cv::Scalar(30, 30, 30), 1, cv::LINE_AA);
      }
    }
  }

  constexpr double kOsdEmaAlpha = 0.2;
  if (!res.detected) {
    ema_retarget_e2e_.reset();
    ema_retarget_proc_.reset();
  } else if (!prev_detected_) {
    ema_retarget_e2e_.reset();
    ema_retarget_proc_.reset();
  }
  prev_detected_ = res.detected;

  const double xfer_e2e = ema_xfer_e2e_.update(slot.telemetry.xfer_e2e_ms, kOsdEmaAlpha);
  const double pose_e2e = ema_pose_e2e_.update(slot.telemetry.pose_e2e_ms, kOsdEmaAlpha);
  const double pose_proc = ema_pose_proc_.update(static_cast<double>(res.pipeline_ms), kOsdEmaAlpha);

  char line_det[64];
  char line_xfer[64];
  char line_pose[64];
  char line_rtgt[64];
  std::snprintf(
    line_det, sizeof(line_det),
    "DET: %s (score %.2f)",
    res.detected ? "ON " : "OFF",
    static_cast<double>(res.score));
  if (std::isfinite(xfer_e2e)) {
    std::snprintf(line_xfer, sizeof(line_xfer), "Xfer : %5.1f ms", xfer_e2e);
  } else {
    std::snprintf(line_xfer, sizeof(line_xfer), "Xfer :  --.- ms");
  }
  if (std::isfinite(pose_e2e)) {
    std::snprintf(
      line_pose, sizeof(line_pose),
      "Pose : %5.1f ms (%4.1f ms)", pose_e2e, pose_proc);
  } else {
    std::snprintf(
      line_pose, sizeof(line_pose),
      "Pose :  --.- ms (%4.1f ms)", pose_proc);
  }
  if (res.detected && std::isfinite(slot.telemetry.retarget_proc_ms)) {
    const double rtgt_proc = ema_retarget_proc_.update(slot.telemetry.retarget_proc_ms, kOsdEmaAlpha);
    const double rtgt_e2e = ema_retarget_e2e_.update(slot.telemetry.retarget_e2e_ms, kOsdEmaAlpha);
    if (std::isfinite(rtgt_e2e)) {
      std::snprintf(
        line_rtgt, sizeof(line_rtgt),
        "Rtgt : %5.1f ms (%4.1f ms)",
        rtgt_e2e, rtgt_proc);
    } else {
      std::snprintf(
        line_rtgt, sizeof(line_rtgt),
        "Rtgt :  --.- ms (%4.1f ms)", rtgt_proc);
    }
  } else {
    std::snprintf(line_rtgt, sizeof(line_rtgt), "Rtgt :  --.- ms");
  }

  const std::array<const char *, 4> lines = {line_det, line_xfer, line_pose, line_rtgt};
  const cv::Scalar det_color = res.detected ? cv::Scalar(120, 245, 130) : cv::Scalar(115, 115, 255);
  const std::array<cv::Scalar, 4> colors = {
    det_color, cv::Scalar(235, 238, 242), cv::Scalar(235, 238, 242), cv::Scalar(235, 238, 242)};

  constexpr int kMargin = 10;
  constexpr int kPadX = 12;
  constexpr int kPadY = 9;
  constexpr int kLineGap = 7;
  constexpr int kDotGap = 14;

  int max_w = 0;
  int line_h = 0;
  int baseline = 0;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    int bl = 0;
    const cv::Size sz = measure_text(lines[i], bl);
    const int row_w = sz.width + (i == 0 ? kDotGap : 0);
    max_w = std::max(max_w, row_w);
    line_h = std::max(line_h, sz.height);
    baseline = std::max(baseline, bl);
  }

  const bool use_ft2 =
#ifdef HAVE_OPENCV_FREETYPE
    static_cast<bool>(ft2_);
#else
    false;
#endif

  const int box_w = max_w + 2 * kPadX;
  const int box_h = 2 * kPadY + static_cast<int>(lines.size()) * line_h +
    (static_cast<int>(lines.size()) - 1) * kLineGap + (use_ft2 ? 2 : baseline);
  const cv::Rect raw_box(kMargin, kMargin, box_w, box_h);
  const cv::Rect img_bounds(0, 0, bgr_.cols, bgr_.rows);
  const cv::Rect osd_box = raw_box & img_bounds;
  if (osd_box.width > 0 && osd_box.height > 0) {
    cv::Mat roi = bgr_(osd_box);
    if (panel_.size() != osd_box.size() || panel_.type() != bgr_.type()) {
      panel_.create(osd_box.size(), bgr_.type());
      panel_.setTo(cv::Scalar(16, 18, 22));
    }
    cv::addWeighted(panel_, 0.62, roi, 0.38, 0.0, roi);
    cv::rectangle(bgr_, osd_box, cv::Scalar(82, 88, 98), 1, cv::LINE_AA);
  }

  int y = use_ft2 ? (kMargin + kPadY) : (kMargin + kPadY + line_h);
  for (std::size_t i = 0; i < lines.size(); ++i) {
    int text_x = kMargin + kPadX;
    if (i == 0) {
      const int dot_cy = use_ft2 ? (y + line_h / 2) : (y - line_h / 2);
      cv::circle(bgr_, cv::Point(text_x + 4, dot_cy), 4, det_color, -1, cv::LINE_AA);
      text_x += kDotGap;
    }
    draw_text(bgr_, lines[i], cv::Point(text_x, y), colors[i]);
    y += line_h + kLineGap;
  }

  auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
  msg->header = slot.header;
  msg->format = "jpeg";
  if (!cv::imencode(".jpg", bgr_, msg->data, jpeg_params_)) {
    return;
  }
  pub_->publish(std::move(msg));
}

}  // namespace teleop_detection
