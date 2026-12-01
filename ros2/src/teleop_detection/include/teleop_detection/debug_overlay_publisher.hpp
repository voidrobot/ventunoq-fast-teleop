#ifndef TELEOP_DETECTION__DEBUG_OVERLAY_PUBLISHER_HPP_
#define TELEOP_DETECTION__DEBUG_OVERLAY_PUBLISHER_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#ifdef HAVE_OPENCV_FREETYPE
#include <opencv2/freetype.hpp>
#endif

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "std_msgs/msg/header.hpp"
#include "teleop_detection/hand_pose_backend.hpp"

namespace teleop_detection
{

/**
 * Fire-and-forget background worker that renders 2D hand skeleton + HUD
 * onto the source frame and publishes JPEG sensor_msgs/msg/CompressedImage.
 *
 * Guarantees zero work when no subscriber is attached and never blocks the
 * caller thread (uses try_to_lock + latest-only 2-slot buffer reuse).
 */
class DebugOverlayPublisher
{
public:
  struct Options
  {
    std::string topic{"/teleop_debug/overlay/image/compressed"};
    int display_width{640};
    int jpeg_quality{80};
    double max_fps{30.0};
    std::vector<int> worker_cpu_affinity;
    int worker_nice{10};
  };

  struct OverlayTelemetry
  {
    double xfer_e2e_ms{std::numeric_limits<double>::quiet_NaN()};
    double pose_e2e_ms{std::numeric_limits<double>::quiet_NaN()};
    double retarget_e2e_ms{std::numeric_limits<double>::quiet_NaN()};
    double retarget_proc_ms{std::numeric_limits<double>::quiet_NaN()};
  };

  DebugOverlayPublisher(rclcpp::Node & node, const Options & opts);
  ~DebugOverlayPublisher();

  DebugOverlayPublisher(const DebugOverlayPublisher &) = delete;
  DebugOverlayPublisher & operator=(const DebugOverlayPublisher &) = delete;

  void submit(
    const std_msgs::msg::Header & header,
    const cv::Mat & frame_rgb,
    const HandPoseResult & result,
    const OverlayTelemetry & telemetry) noexcept;

  bool has_subscribers() const noexcept
  {
    return pub_ && pub_->get_subscription_count() > 0;
  }

private:
  struct Slot
  {
    std_msgs::msg::Header header;
    cv::Mat rgb;
    HandPoseResult result;
    OverlayTelemetry telemetry;
  };

  struct EmaMetric
  {
    double value{std::numeric_limits<double>::quiet_NaN()};
    bool initialized{false};

    void reset() noexcept
    {
      value = std::numeric_limits<double>::quiet_NaN();
      initialized = false;
    }

    double update(double sample, double alpha) noexcept
    {
      if (!std::isfinite(sample)) {
        return initialized ? value : std::numeric_limits<double>::quiet_NaN();
      }
      if (!initialized) {
        value = sample;
        initialized = true;
      } else {
        value = alpha * sample + (1.0 - alpha) * value;
      }
      return value;
    }
  };

  void worker_loop();
  void render_and_publish(const Slot & slot);
  cv::Size measure_text(const char * text, int & baseline) const;
  void draw_text(cv::Mat & dst, const char * text, cv::Point org, const cv::Scalar & color) const;

  Options opts_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  std::int64_t min_interval_ns_{0};
  std::atomic<std::int64_t> last_submit_ns_{0};
#ifdef HAVE_OPENCV_FREETYPE
  cv::Ptr<cv::freetype::FreeType2> ft2_;
#endif

  // Worker-thread-only reusable buffers (avoid per-frame heap allocations)
  cv::Mat resized_;
  cv::Mat bgr_;
  cv::Mat panel_;
  std::vector<int> jpeg_params_;
  EmaMetric ema_xfer_e2e_;
  EmaMetric ema_pose_e2e_;
  EmaMetric ema_pose_proc_;
  EmaMetric ema_retarget_e2e_;
  EmaMetric ema_retarget_proc_;
  bool prev_detected_{false};

  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_;

  std::mutex mtx_;
  std::condition_variable cv_;
  Slot staging_;
  Slot active_;
  bool has_pending_{false};
  bool stop_{false};
  std::thread worker_;
};

}  // namespace teleop_detection

#endif  // TELEOP_DETECTION__DEBUG_OVERLAY_PUBLISHER_HPP_
