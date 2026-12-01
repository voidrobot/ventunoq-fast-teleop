#include "teleop_detection/frame_input_adapter.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#ifdef BUILD_WITH_QIRP
#include "lib_mem_dmabuf/dmabuf.hpp"
#include "qrb_ros_transport_image_type/image.hpp"
#include "qrb_ros_transport_image_type/image_utils.hpp"
#include "realsense_qcom_bolt/dma_image_type.hpp"
#endif

namespace teleop_detection
{

InputTransport parse_input_transport(const std::string & value)
{
  if (value == "standard") {
    return InputTransport::Standard;
  }
  if (value == "qirp") {
#ifdef BUILD_WITH_QIRP
    return InputTransport::QirpDma;
#else
    throw std::invalid_argument(
      "input_transport='qirp' requested, but teleop_detection was built with BUILD_WITH_QIRP=OFF");
#endif
  }
  throw std::invalid_argument(
    "Unsupported input_transport: '" + value + "' (expected 'qirp' or 'standard')");
}

const char * input_transport_name(InputTransport t) noexcept
{
  switch (t) {
    case InputTransport::QirpDma:
      return "qirp";
    case InputTransport::Standard:
    default:
      return "standard";
  }
}

namespace
{

/**
 * RAII image view over either a QIRP DmaBuffer (zero-copy for rgb8 and mono8/8UC1)
 * or a standard sensor_msgs::msg::Image. Normalizes bgr8 and rgba8 to RGB8 inside
 * the adapter boundary while passing mono8/8UC1 through as zero-copy CV_8UC1.
 */
class ScopedRgbView
{
public:
  ScopedRgbView() = default;
  ~ScopedRgbView() { release(); }

  ScopedRgbView(const ScopedRgbView &) = delete;
  ScopedRgbView & operator=(const ScopedRgbView &) = delete;

#ifdef BUILD_WITH_QIRP
  bool bind(const qrb_ros::transport::type::Image & msg, bool lazy_cpu_sync = false)
  {
    if (msg.width <= 0 || msg.height <= 0) {
      release();
      return false;
    }
    const int stride = qrb_ros::transport::image_utils::get_image_stride(msg.width, msg.encoding);
    return bind_dmabuf(
      msg.dmabuf, msg.width, msg.height, msg.encoding,
      stride > 0 ? static_cast<size_t>(stride) : 0u, lazy_cpu_sync);
  }

  bool bind(const realsense_qcom_bolt::DmaImage & msg, bool lazy_cpu_sync = false)
  {
    if (msg.width == 0 || msg.height == 0 ||
      msg.width > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
      msg.height > static_cast<uint32_t>(std::numeric_limits<int>::max()))
    {
      release();
      return false;
    }
    // DmaImage rows are 64-byte aligned (msg.step >= width * bpp); always pass msg.step.
    return bind_dmabuf(
      msg.dmabuf, static_cast<int>(msg.width), static_cast<int>(msg.height),
      msg.encoding, static_cast<size_t>(msg.step), lazy_cpu_sync);
  }
#endif

  int raw_dmabuf_fd() const noexcept
  {
#ifdef BUILD_WITH_QIRP
    return dmabuf_ ? dmabuf_->fd() : -1;
#else
    return -1;
#endif
  }

  bool bind(const sensor_msgs::msg::Image & msg, bool /*lazy_cpu_sync*/ = false)
  {
    release();
    if (msg.data.empty() || msg.width == 0 || msg.height == 0 ||
      msg.width > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
      msg.height > static_cast<uint32_t>(std::numeric_limits<int>::max()))
    {
      return false;
    }
    const int w = static_cast<int>(msg.width);
    const int h = static_cast<int>(msg.height);
    void * ptr = const_cast<uint8_t *>(msg.data.data());
    if (!bind_raw(w, h, msg.encoding, ptr, static_cast<size_t>(msg.step), msg.data.size())) {
      return false;
    }
    width_ = w;
    height_ = h;
    step_bytes_ = static_cast<size_t>(rgb_mat_.step);
    src_channels_ = rgb_mat_.channels();
    return true;
  }

  const cv::Mat & ensure_cpu_rgb()
  {
    if (!rgb_mat_.empty()) {
      return rgb_mat_;
    }
#ifdef BUILD_WITH_QIRP
    if (dmabuf_ && !cpu_synced_) {
      if ((dmabuf_->addr() || dmabuf_->map()) && dmabuf_->sync_start()) {
        cpu_synced_ = true;
        void * ptr = dmabuf_->addr();
        if (ptr) {
          bind_raw(width_, height_, encoding_, ptr, step_bytes_, dmabuf_bytes_);
        }
      }
    }
#endif
    return rgb_mat_;
  }

  static const cv::Mat & ensure_cpu_rgb_thunk(void * ctx)
  {
    return static_cast<ScopedRgbView *>(ctx)->ensure_cpu_rgb();
  }

  FrameView frame_view()
  {
    FrameView fv;
    fv.rgb = rgb_mat_;
    fv.width = width_;
    fv.height = height_;
    fv.stride_bytes = static_cast<int>(step_bytes_);
    fv.src_channels = src_channels_;
#ifdef BUILD_WITH_QIRP
    if (dmabuf_ && owned_rgb_.empty()) {
      if (dmabuf_bytes_ > 0) {
        fv.dmabuf_fd = dmabuf_->fd();
        fv.dmabuf_size = dmabuf_bytes_;
      }
      if (rgb_mat_.empty()) {
        fv.ensure_rgb_fn = &ScopedRgbView::ensure_cpu_rgb_thunk;
        fv.ensure_rgb_ctx = this;
      }
    }
#endif
    return fv;
  }

  void release() noexcept
  {
#ifdef BUILD_WITH_QIRP
    if (dmabuf_) {
      if (cpu_synced_) {
        dmabuf_->sync_end();
        cpu_synced_ = false;
      }
      dmabuf_.reset();
    }
    dmabuf_bytes_ = 0;
#endif
    rgb_mat_.release();
    owned_rgb_.release();
    encoding_.clear();
    width_ = 0;
    height_ = 0;
    step_bytes_ = 0;
    src_channels_ = 3;
  }

private:
#ifdef BUILD_WITH_QIRP
  bool bind_dmabuf(
    const std::shared_ptr<lib_mem_dmabuf::DmaBuffer> & buf,
    int w, int h, const std::string & encoding, size_t step, bool lazy_cpu_sync)
  {
    release();
    if (!buf || w <= 0 || h <= 0) {
      return false;
    }
    const auto dmabuf_bytes = buf->size();
    if (dmabuf_bytes <= 0) {
      return false;
    }
    const size_t bytes = static_cast<size_t>(dmabuf_bytes);
    const bool direct_gpu_enc = (encoding == "rgb8" || encoding == "mono8" || encoding == "8UC1");
    if (lazy_cpu_sync && direct_gpu_enc) {
      const size_t bpp = (encoding == "rgb8") ? 3u : 1u;
      size_t resolved_step = step;
      if (!check_buffer_bounds(w, h, bpp, resolved_step, bytes)) {
        return false;
      }
      dmabuf_ = buf;
      dmabuf_bytes_ = bytes;
      encoding_ = encoding;
      width_ = w;
      height_ = h;
      step_bytes_ = resolved_step;
      src_channels_ = static_cast<int>(bpp);
      cpu_synced_ = false;
      return true;
    }

    if (!buf->addr() && !buf->map()) {
      return false;
    }
    if (!buf->sync_start()) {
      return false;
    }
    dmabuf_ = buf;
    dmabuf_bytes_ = bytes;
    cpu_synced_ = true;
    void * ptr = dmabuf_->addr();
    if (!ptr || !bind_raw(w, h, encoding, ptr, step, bytes)) {
      release();
      return false;
    }
    width_ = w;
    height_ = h;
    step_bytes_ = static_cast<size_t>(rgb_mat_.step);
    src_channels_ = rgb_mat_.channels();
    return true;
  }
#endif

  static bool check_buffer_bounds(
    int w, int h, size_t bpp, size_t & step, size_t buf_bytes) noexcept
  {
    if (w <= 0 || h <= 0) {
      return false;
    }
    const size_t min_row = static_cast<size_t>(w) * bpp;
    if (step == 0) {
      step = min_row;
    }
    if (step < min_row) {
      return false;
    }
    const size_t req_bytes = static_cast<size_t>(h - 1) * step + min_row;
    return buf_bytes >= req_bytes;
  }

  bool bind_raw(
    int w, int h, const std::string & encoding, void * ptr, size_t step, size_t buf_bytes)
  {
    if (encoding == "rgb8") {
      if (!check_buffer_bounds(w, h, 3u, step, buf_bytes)) {
        return false;
      }
      rgb_mat_ = cv::Mat(h, w, CV_8UC3, ptr, step);
      return true;
    }
    if (encoding == "bgr8") {
      if (!check_buffer_bounds(w, h, 3u, step, buf_bytes)) {
        return false;
      }
      cv::Mat bgr(h, w, CV_8UC3, ptr, step);
      cv::cvtColor(bgr, owned_rgb_, cv::COLOR_BGR2RGB);
      rgb_mat_ = owned_rgb_;
      return true;
    }
    if (encoding == "rgba8") {
      if (!check_buffer_bounds(w, h, 4u, step, buf_bytes)) {
        return false;
      }
      cv::Mat rgba(h, w, CV_8UC4, ptr, step);
      cv::cvtColor(rgba, owned_rgb_, cv::COLOR_RGBA2RGB);
      rgb_mat_ = owned_rgb_;
      return true;
    }
    if (encoding == "mono8" || encoding == "8UC1") {
      if (!check_buffer_bounds(w, h, 1u, step, buf_bytes)) {
        return false;
      }
      rgb_mat_ = cv::Mat(h, w, CV_8UC1, ptr, step);
      return true;
    }
    return false;
  }

#ifdef BUILD_WITH_QIRP
  std::shared_ptr<lib_mem_dmabuf::DmaBuffer> dmabuf_;
  size_t dmabuf_bytes_{0};
  bool cpu_synced_{false};
#endif
  cv::Mat rgb_mat_;
  cv::Mat owned_rgb_;
  std::string encoding_;
  int width_{0};
  int height_{0};
  size_t step_bytes_{0};
  int src_channels_{3};
};

CameraParams camera_params_from_info(
  const sensor_msgs::msg::CameraInfo & info,
  const std::string & name)
{
  CameraParams cam;
  cam.name = name;
  cam.K = cv::Mat(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      cam.K.at<double>(r, c) = info.k[static_cast<size_t>(r * 3 + c)];
    }
  }
  cam.dist = cv::Mat::zeros(1, 4, CV_64F);
  for (size_t i = 0; i < 4 && i < info.d.size(); ++i) {
    cam.dist.at<double>(0, static_cast<int>(i)) = info.d[i];
  }
  cam.R = cv::Mat(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      cam.R.at<double>(r, c) = info.r[static_cast<size_t>(r * 3 + c)];
    }
  }
  cam.P = cv::Mat(3, 4, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 4; ++c) {
      cam.P.at<double>(r, c) = info.p[static_cast<size_t>(r * 4 + c)];
    }
  }
  cv::Mat K_inv = cam.K.inv();
  cam.t = K_inv * cam.P.col(3);
  cv::Rodrigues(cam.R, cam.rvec);
  return cam;
}

void transform_stamped_to_rt(
  const geometry_msgs::msg::TransformStamped & tf,
  cv::Mat & out_R,
  cv::Mat & out_t)
{
  const double qx = tf.transform.rotation.x;
  const double qy = tf.transform.rotation.y;
  const double qz = tf.transform.rotation.z;
  const double qw = tf.transform.rotation.w;
  const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  const double s = (norm > 1e-12) ? (1.0 / norm) : 1.0;
  const double x = qx * s, y = qy * s, z = qz * s, w = qw * s;

  out_R = (cv::Mat_<double>(3, 3) <<
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
    2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y));
  out_t = (cv::Mat_<double>(3, 1) <<
    tf.transform.translation.x,
    tf.transform.translation.y,
    tf.transform.translation.z);
}

/**
 * Unified stereo IR1/IR2 + optional auxiliary RGB color guide input adapter.
 * Uses release/acquire atomics so once write-once calibrations are ready, the hot
 * frame path reads them lock-free with zero copies.
 */
template<typename StereoMsgT, typename ColorMsgT>
class StereoColorInputAdapter final : public IFrameInputAdapter
{
public:
  using StereoConstPtr = std::shared_ptr<const StereoMsgT>;
  using ColorConstPtr = std::shared_ptr<const ColorMsgT>;

  StereoColorInputAdapter(
    rclcpp::Node & node,
    const FrameInputAdapterConfig & cfg,
    const rclcpp::QoS & qos,
    const rclcpp::SubscriptionOptions & sub_opts,
    Callback cb)
  : logger_(node.get_logger()),
    clock_(node.get_clock()),
    left_info_topic_(cfg.left_info_topic),
    right_info_topic_(cfg.right_info_topic),
    enable_color_guide_(cfg.enable_color_guide),
    frame_stride_(cfg.frame_stride > 1 ? cfg.frame_stride : 1),
    lazy_dmabuf_cpu_sync_(cfg.lazy_dmabuf_cpu_sync),
    cb_(std::move(cb))
  {
    if (enable_color_guide_) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node.get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, &node, false);
    }

    sub_left_info_ = node.create_subscription<sensor_msgs::msg::CameraInfo>(
      cfg.left_info_topic, qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        on_stereo_info(true, *msg);
      },
      sub_opts);

    sub_right_info_ = node.create_subscription<sensor_msgs::msg::CameraInfo>(
      cfg.right_info_topic, qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        on_stereo_info(false, *msg);
      },
      sub_opts);

    if (enable_color_guide_) {
      sub_color_info_ = node.create_subscription<sensor_msgs::msg::CameraInfo>(
        cfg.color_info_topic, qos,
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
          if (guide_ready_.load(std::memory_order_acquire)) {
            return;
          }
          std::lock_guard<std::mutex> lk(calib_block_.mu);
          if (calib_block_.has_color_cam) {
            return;
          }
          const double fx = msg->k[0];
          const double fy = msg->k[4];
          if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0.0 || fy <= 0.0) {
            return;
          }
          calib_block_.guide.color_cam = camera_params_from_info(*msg, "color");
          calib_block_.color_frame_id = msg->header.frame_id;
          calib_block_.has_color_cam = true;
          try_resolve_guide_tf_locked();
        },
        sub_opts);

      sub_color_ = node.create_subscription<ColorMsgT>(
        cfg.color_topic, qos,
        [this](ColorConstPtr msg) {
          std::lock_guard<std::mutex> lk(color_sync_.mu);
          color_sync_.queue.push_back(std::move(msg));
          while (color_sync_.queue.size() > kMaxColorQueueLen) {
            color_sync_.queue.pop_front();
          }
        },
        sub_opts);
    }

    sub_left_ = node.create_subscription<StereoMsgT>(
      cfg.left_topic, qos,
      [this](StereoConstPtr msg) { on_frame(true, std::move(msg)); },
      sub_opts);

    sub_right_ = node.create_subscription<StereoMsgT>(
      cfg.right_topic, qos,
      [this](StereoConstPtr msg) { on_frame(false, std::move(msg)); },
      sub_opts);
  }

  std::uint64_t dropped_frames() const noexcept override
  {
    return sync_block_.dropped_frames.load(std::memory_order_relaxed);
  }

private:
  static constexpr size_t kMaxQueueLen = 8;
  static constexpr size_t kMaxColorQueueLen = 12;
  static constexpr int64_t kMaxSyncDiffNs = 15000000LL;       // 15 ms
  static constexpr int64_t kMaxColorSyncDiffNs = 40000000LL;  // 40 ms
  static constexpr double kMinBaselineM = 1e-6;
  static constexpr std::int64_t kTfRetryIntervalNs = 200000000LL;  // 200 ms

  static int64_t stamp_ns(const std_msgs::msg::Header & h) noexcept
  {
    return static_cast<int64_t>(h.stamp.sec) * 1000000000LL +
           static_cast<int64_t>(h.stamp.nanosec);
  }

  void try_resolve_guide_tf_locked()
  {
    if (!enable_color_guide_ || !tf_buffer_ || calib_block_.guide.valid ||
      !calib_block_.has_calib || !calib_block_.has_color_cam)
    {
      return;
    }
    if (calib_block_.left_frame_id.empty() || calib_block_.right_frame_id.empty() ||
      calib_block_.color_frame_id.empty())
    {
      return;
    }
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    if (calib_block_.last_tf_try_ns != 0 &&
      (now_ns - calib_block_.last_tf_try_ns) < kTfRetryIntervalNs)
    {
      return;
    }
    calib_block_.last_tf_try_ns = now_ns;

    if (!tf_buffer_->canTransform(
        calib_block_.left_frame_id, calib_block_.color_frame_id, tf2::TimePointZero))
    {
      return;
    }
    try {
      const auto tf_c2l = tf_buffer_->lookupTransform(
        calib_block_.left_frame_id, calib_block_.color_frame_id, tf2::TimePointZero);
      transform_stamped_to_rt(tf_c2l, calib_block_.guide.R_c2l, calib_block_.guide.t_c2l);

      const cv::Mat R_l2r = calib_block_.calib.right.R * calib_block_.calib.left.R.t();
      calib_block_.guide.R_c2r = R_l2r * calib_block_.guide.R_c2l;
      calib_block_.guide.t_c2r =
        R_l2r * (calib_block_.guide.t_c2l - calib_block_.calib.left.t) +
        calib_block_.calib.right.t;

      calib_block_.guide.valid = true;
      guide_ready_.store(true, std::memory_order_release);
      const double tx_l = calib_block_.guide.t_c2l.template at<double>(0, 0);
      const double tx_r = calib_block_.guide.t_c2r.template at<double>(0, 0);
      RCLCPP_INFO(
        logger_,
        "ColorGuideCalibration ready (%s -> left tx=%.4fm, -> right tx=%.4fm)",
        calib_block_.color_frame_id.c_str(), tx_l, tx_r);
    } catch (const tf2::TransformException &) {
      // Static TF may still be propagating; throttled retry handles it.
    }
  }

  void on_stereo_info(bool is_left, const sensor_msgs::msg::CameraInfo & msg)
  {
    if (calib_ready_.load(std::memory_order_acquire)) {
      if (enable_color_guide_ && !guide_ready_.load(std::memory_order_acquire)) {
        std::lock_guard<std::mutex> lk(calib_block_.mu);
        try_resolve_guide_tf_locked();
      }
      return;
    }

    const double fx = msg.k[0];
    const double fy = msg.k[4];
    if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0.0 || fy <= 0.0) {
      return;
    }

    std::lock_guard<std::mutex> lk(calib_block_.mu);
    if (calib_block_.has_calib) {
      try_resolve_guide_tf_locked();
      return;
    }
    if (is_left) {
      calib_block_.cam_l = camera_params_from_info(msg, "left");
      calib_block_.left_frame_id = msg.header.frame_id;
      calib_block_.has_cam_l = true;
    } else {
      calib_block_.cam_r = camera_params_from_info(msg, "right");
      calib_block_.right_frame_id = msg.header.frame_id;
      calib_block_.has_cam_r = true;
    }
    if (!calib_block_.has_cam_l || !calib_block_.has_cam_r) {
      return;
    }

    const StereoCalibration calib = build_stereo_calibration(
      calib_block_.cam_l, calib_block_.cam_r);
    if (!std::isfinite(calib.baseline_m) || calib.baseline_m < kMinBaselineM) {
      RCLCPP_FATAL(
        logger_,
        "Invalid stereo CameraInfo (%s, %s): baseline_m=%.6f (expected > 0; check right CameraInfo P[3]). Shutting down.",
        left_info_topic_.c_str(),
        right_info_topic_.c_str(),
        calib.baseline_m);
      rclcpp::shutdown();
      return;
    }

    calib_block_.calib = calib;
    calib_block_.has_calib = true;
    calib_ready_.store(true, std::memory_order_release);
    RCLCPP_INFO(
      logger_,
      "Stereo calibration ready (baseline=%.4fm, left=%s, right=%s)",
      calib.baseline_m,
      left_info_topic_.c_str(),
      right_info_topic_.c_str());
    try_resolve_guide_tf_locked();
  }

  ColorConstPtr pick_closest_color(int64_t target_ns)
  {
    std::lock_guard<std::mutex> lk(color_sync_.mu);
    if (color_sync_.queue.empty()) {
      return nullptr;
    }
    size_t best_idx = 0;
    int64_t best_dt = std::llabs(stamp_ns(color_sync_.queue[0]->header) - target_ns);
    for (size_t i = 1; i < color_sync_.queue.size(); ++i) {
      const int64_t dt = std::llabs(stamp_ns(color_sync_.queue[i]->header) - target_ns);
      if (dt < best_dt) {
        best_dt = dt;
        best_idx = i;
      }
    }
    if (best_dt > kMaxColorSyncDiffNs) {
      return nullptr;
    }
    return color_sync_.queue[best_idx];
  }

  void on_frame(bool is_left, StereoConstPtr msg)
  {
    if (!calib_ready_.load(std::memory_order_acquire)) {
      return;
    }
    bool has_guide = enable_color_guide_ && guide_ready_.load(std::memory_order_acquire);
    if (enable_color_guide_ && !has_guide) {
      std::lock_guard<std::mutex> lk(calib_block_.mu);
      try_resolve_guide_tf_locked();
      has_guide = guide_ready_.load(std::memory_order_acquire);
    }

    StereoConstPtr pair_l;
    StereoConstPtr pair_r;
    {
      std::lock_guard<std::mutex> lk(sync_block_.mu);
      auto & own_q = is_left ? sync_block_.queue_l : sync_block_.queue_r;
      auto & other_q = is_left ? sync_block_.queue_r : sync_block_.queue_l;

      own_q.push_back(std::move(msg));
      while (own_q.size() > kMaxQueueLen) {
        own_q.pop_front();
        sync_block_.dropped_frames.fetch_add(1, std::memory_order_relaxed);
      }
      if (other_q.empty()) {
        return;
      }

      const auto & target = own_q.back();
      const int64_t t_target = stamp_ns(target->header);
      size_t best_idx = 0;
      int64_t best_dt = std::llabs(stamp_ns(other_q[0]->header) - t_target);
      for (size_t i = 1; i < other_q.size(); ++i) {
        const int64_t dt = std::llabs(stamp_ns(other_q[i]->header) - t_target);
        if (dt < best_dt) {
          best_dt = dt;
          best_idx = i;
        }
      }
      if (best_dt > kMaxSyncDiffNs) {
        return;
      }

      if (is_left) {
        pair_l = own_q.back();
        pair_r = other_q[best_idx];
      } else {
        pair_l = other_q[best_idx];
        pair_r = own_q.back();
      }
      const std::uint64_t evicted =
        static_cast<std::uint64_t>((own_q.size() - 1) + best_idx);
      if (evicted > 0) {
        sync_block_.dropped_frames.fetch_add(evicted, std::memory_order_relaxed);
      }
      own_q.clear();
      for (size_t i = 0; i <= best_idx; ++i) {
        other_q.pop_front();
      }
    }

    if (frame_stride_ > 1) {
      const std::uint64_t seq = matched_pairs_.fetch_add(1, std::memory_order_relaxed);
      if ((seq % static_cast<std::uint64_t>(frame_stride_)) != 0u) {
        return;
      }
    }

    ScopedRgbView view_l;
    ScopedRgbView view_r;
    if (!view_l.bind(*pair_l, lazy_dmabuf_cpu_sync_) ||
      !view_r.bind(*pair_r, lazy_dmabuf_cpu_sync_))
    {
      sync_block_.dropped_frames.fetch_add(1, std::memory_order_relaxed);
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000,
        "Failed to bind stereo frame pair (encoding=%s/%s); dropping frame",
        pair_l->encoding.c_str(), pair_r->encoding.c_str());
      return;
    }

    ScopedRgbView view_c;
    FrameView fv_c;
    const FrameView * fv_c_ptr = nullptr;
    const ColorGuideCalibration * guide_ptr = nullptr;
    if (has_guide) {
      if (auto color_msg = pick_closest_color(stamp_ns(pair_l->header))) {
        if (view_c.bind(*color_msg, lazy_dmabuf_cpu_sync_)) {
          fv_c = view_c.frame_view();
          fv_c_ptr = &fv_c;
          guide_ptr = &calib_block_.guide;
        }
      }
    }

    if (fv_c_ptr != nullptr && !logged_first_dmabuf_.exchange(true, std::memory_order_relaxed)) {
      RCLCPP_INFO(
        logger_,
        "First stereo+color pair bound (dmabuf_fd: L=%d, R=%d, C=%d)",
        view_l.raw_dmabuf_fd(), view_r.raw_dmabuf_fd(), view_c.raw_dmabuf_fd());
    }

    cb_(
      pair_l->header, view_l.frame_view(), view_r.frame_view(),
      calib_block_.calib, fv_c_ptr, guide_ptr);
  }

  struct alignas(kCacheLineBytes) SyncBlock
  {
    std::mutex mu;
    std::deque<StereoConstPtr> queue_l;
    std::deque<StereoConstPtr> queue_r;
    std::atomic<std::uint64_t> dropped_frames{0};
  };

  struct alignas(kCacheLineBytes) ColorSyncBlock
  {
    std::mutex mu;
    std::deque<ColorConstPtr> queue;
  };

  struct alignas(kCacheLineBytes) CalibBlock
  {
    std::mutex mu;
    CameraParams cam_l;
    CameraParams cam_r;
    StereoCalibration calib;
    ColorGuideCalibration guide;
    std::string left_frame_id;
    std::string right_frame_id;
    std::string color_frame_id;
    std::int64_t last_tf_try_ns{0};
    bool has_cam_l{false};
    bool has_cam_r{false};
    bool has_calib{false};
    bool has_color_cam{false};
  };

  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  std::string left_info_topic_;
  std::string right_info_topic_;
  bool enable_color_guide_{true};
  int frame_stride_{1};
  bool lazy_dmabuf_cpu_sync_{false};
  Callback cb_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  SyncBlock sync_block_;
  ColorSyncBlock color_sync_;
  CalibBlock calib_block_;
  std::atomic<bool> calib_ready_{false};
  std::atomic<bool> guide_ready_{false};
  std::atomic<bool> logged_first_dmabuf_{false};
  std::atomic<std::uint64_t> matched_pairs_{0};

  // Subscriptions declared last so they are destroyed first during shutdown.
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_left_info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_right_info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_color_info_;
  typename rclcpp::Subscription<ColorMsgT>::SharedPtr sub_color_;
  typename rclcpp::Subscription<StereoMsgT>::SharedPtr sub_left_;
  typename rclcpp::Subscription<StereoMsgT>::SharedPtr sub_right_;
};

}  // namespace

std::unique_ptr<IFrameInputAdapter> create_frame_input_adapter(
  rclcpp::Node & node,
  const FrameInputAdapterConfig & cfg,
  const rclcpp::QoS & qos,
  const rclcpp::SubscriptionOptions & sub_opts,
  IFrameInputAdapter::Callback cb)
{
#ifdef BUILD_WITH_QIRP
  if (cfg.transport == InputTransport::QirpDma) {
    return std::make_unique<
      StereoColorInputAdapter<realsense_qcom_bolt::DmaImage, qrb_ros::transport::type::Image>>(
      node, cfg, qos, sub_opts, std::move(cb));
  }
#endif
  return std::make_unique<
    StereoColorInputAdapter<sensor_msgs::msg::Image, sensor_msgs::msg::Image>>(
    node, cfg, qos, sub_opts, std::move(cb));
}

}  // namespace teleop_detection
