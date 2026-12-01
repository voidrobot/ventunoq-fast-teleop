#ifndef TELEOP_DETECTION__HAND_POSE_BACKEND_HPP_
#define TELEOP_DETECTION__HAND_POSE_BACKEND_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

#include <opencv2/core.hpp>

namespace teleop_detection
{

constexpr std::size_t kCacheLineBytes = 64;

enum class Handedness : std::uint8_t
{
  Unknown = 0,
  Left = 1,
  Right = 2,
};

/**
 * Cache-line aligned contiguous RAII buffer for NEON SIMD and NPU DMA tensor I/O.
 */
template<typename T, std::size_t Alignment = kCacheLineBytes>
class AlignedBuffer
{
  static_assert(
    std::is_trivially_copyable_v<T> && std::is_trivially_destructible_v<T>,
    "AlignedBuffer requires trivially copyable and destructible element type");
  static_assert(
    Alignment >= sizeof(void *) && (Alignment & (Alignment - 1)) == 0,
    "AlignedBuffer Alignment must be a power of two >= sizeof(void*)");

public:
  AlignedBuffer() = default;

  explicit AlignedBuffer(std::size_t count)
  {
    resize(count);
  }

  ~AlignedBuffer()
  {
    reset();
  }

  AlignedBuffer(const AlignedBuffer &) = delete;
  AlignedBuffer & operator=(const AlignedBuffer &) = delete;

  AlignedBuffer(AlignedBuffer && other) noexcept
  : ptr_(other.ptr_), size_(other.size_), capacity_(other.capacity_)
  {
    other.ptr_ = nullptr;
    other.size_ = 0;
    other.capacity_ = 0;
  }

  AlignedBuffer & operator=(AlignedBuffer && other) noexcept
  {
    if (this != &other) {
      reset();
      ptr_ = other.ptr_;
      size_ = other.size_;
      capacity_ = other.capacity_;
      other.ptr_ = nullptr;
      other.size_ = 0;
      other.capacity_ = 0;
    }
    return *this;
  }

  void resize(std::size_t count)
  {
    if (count <= capacity_) {
      size_ = count;
      return;
    }
    constexpr std::size_t kMaxCount =
      (std::numeric_limits<std::size_t>::max() - (Alignment - 1)) / sizeof(T);
    if (count > kMaxCount) {
      throw std::bad_alloc();
    }
    const std::size_t raw_bytes = count * sizeof(T);
    const std::size_t padded_bytes =
      ((raw_bytes + Alignment - 1) / Alignment) * Alignment;
    void * raw = nullptr;
    if (posix_memalign(&raw, Alignment, padded_bytes) != 0 || !raw) {
      throw std::bad_alloc();
    }
    reset();
    ptr_ = static_cast<T *>(raw);
    size_ = count;
    capacity_ = count;
  }

  void reset() noexcept
  {
    if (ptr_) {
      std::free(ptr_);
      ptr_ = nullptr;
    }
    size_ = 0;
    capacity_ = 0;
  }

  T * data() noexcept { return ptr_; }
  const T * data() const noexcept { return ptr_; }
  std::size_t size() const noexcept { return size_; }
  std::size_t bytes() const noexcept { return size_ * sizeof(T); }
  bool empty() const noexcept { return size_ == 0; }
  T & operator[](std::size_t idx) noexcept { return ptr_[idx]; }
  const T & operator[](std::size_t idx) const noexcept { return ptr_[idx]; }

private:
  T * ptr_{nullptr};
  std::size_t size_{0};
  std::size_t capacity_{0};
};

struct CameraParams
{
  std::string name;
  cv::Mat K;     // 3x3 CV_64F
  cv::Mat dist;  // 1x4 CV_64F [k1, k2, p1, p2]
  cv::Mat R;     // 3x3 CV_64F world -> cam
  cv::Mat t;     // 3x1 CV_64F world -> cam
  cv::Mat rvec;  // 3x1 CV_64F
  cv::Mat P;     // 3x4 CV_64F K @ [R | t]
};

struct StereoCalibration
{
  CameraParams left;
  CameraParams right;
  double baseline_m{0.0};
  cv::Mat F;  // 3x3 CV_64F fundamental matrix (left -> right)
};

struct ColorGuideCalibration
{
  CameraParams color_cam;
  cv::Mat R_c2l;  // 3x3 CV_64F: color_optical -> left_optical
  cv::Mat t_c2l;  // 3x1 CV_64F
  cv::Mat R_c2r;  // 3x3 CV_64F: color_optical -> right_optical
  cv::Mat t_c2r;  // 3x1 CV_64F
  bool valid{false};
};

struct alignas(kCacheLineBytes) HandPoseResult
{
  std::array<cv::Point3f, 21> keypoints_3d{};
  std::array<cv::Point2f, 21> keypoints_2d{};
  float score{0.0f};
  float inference_ms{0.0f};
  float pipeline_ms{0.0f};
  float preprocess_ms{0.0f};
  float h2d_copy_ms{0.0f};
  float postprocess_ms{0.0f};
  Handedness handedness{Handedness::Unknown};
  bool detected{false};
  bool used_vk_pose{false};
  std::string_view backend_name;
};

struct FrameView
{
  cv::Mat rgb;
  int width{0};
  int height{0};
  int dmabuf_fd{-1};
  int stride_bytes{0};
  std::size_t dmabuf_size{0};
  int src_channels{3};
  const cv::Mat & (*ensure_rgb_fn)(void *) {nullptr};
  void * ensure_rgb_ctx{nullptr};

  bool has_frame() const noexcept
  {
    if (width > 0 && height > 0) {
      return !rgb.empty() || (dmabuf_fd >= 0 && dmabuf_size > 0);
    }
    return !rgb.empty();
  }

  int cols() const noexcept { return width > 0 ? width : rgb.cols; }
  int rows() const noexcept { return height > 0 ? height : rgb.rows; }

  const cv::Mat & cpu_rgb() const
  {
    if (!rgb.empty()) {
      return rgb;
    }
    if (ensure_rgb_fn && ensure_rgb_ctx) {
      return ensure_rgb_fn(ensure_rgb_ctx);
    }
    return rgb;
  }
};

class IHandPoseBackend
{
public:
  virtual ~IHandPoseBackend() = default;

  virtual std::string name() const = 0;
  virtual void reset() = 0;

  virtual HandPoseResult predict_stereo(
    const cv::Mat & frame_l_rgb,
    const cv::Mat & frame_r_rgb,
    const StereoCalibration & calib) = 0;

  virtual HandPoseResult predict_stereo_view(
    const FrameView & frame_l,
    const FrameView & frame_r,
    const StereoCalibration & calib)
  {
    return predict_stereo(frame_l.rgb, frame_r.rgb, calib);
  }

  virtual HandPoseResult predict_stereo_with_color_view(
    const FrameView & frame_l,
    const FrameView & frame_r,
    const StereoCalibration & calib,
    const FrameView * color_guide,
    const ColorGuideCalibration * guide_calib)
  {
    (void)color_guide;
    (void)guide_calib;
    return predict_stereo_view(frame_l, frame_r, calib);
  }
};

StereoCalibration build_stereo_calibration(
  const CameraParams & left,
  const CameraParams & right);

}  // namespace teleop_detection

#endif  // TELEOP_DETECTION__HAND_POSE_BACKEND_HPP_
