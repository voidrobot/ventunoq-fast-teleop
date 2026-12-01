#include "teleop_detection/rtmpose_hand_stereo_backend.hpp"
#include "teleop_detection/vk_preprocess_engine.hpp"

#include <dlfcn.h>
#include <onnxruntime_c_api.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <mutex>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace teleop_detection
{

namespace
{
constexpr int kDetSize = 320;
constexpr int kDetStride = 5;
const cv::Scalar kDetMeanBgr(103.53, 116.28, 123.675);
const cv::Scalar kDetInvStdBgr(1.0 / 57.375, 1.0 / 57.12, 1.0 / 58.395);

constexpr int kPoseSize = 256;
constexpr int kNumKeypoints = 21;
const cv::Scalar kPoseMeanRgb(123.675, 116.28, 103.53);
const cv::Scalar kPoseInvStdRgb(1.0 / 58.395, 1.0 / 57.12, 1.0 / 57.375);
constexpr float kSimccSplit = 2.0f;
constexpr int kSimccBins = static_cast<int>(kPoseSize * kSimccSplit);
constexpr double kMinDepthM = 0.05;
constexpr double kMaxDepthM = 3.0;

inline void compute_pose_crop_box(
  const cv::Rect2f & bbox, cv::Point2f & out_center, float & out_side) noexcept
{
  out_center.x = bbox.x + 0.5f * bbox.width;
  out_center.y = bbox.y + 0.5f * bbox.height;
  out_side = std::max(std::max(bbox.width, bbox.height), 32.0f) * 1.25f;
}

void check_ort(const OrtApi * api, OrtStatus * st, const char * ctx)
{
  if (st != nullptr) {
    const std::string msg = api->GetErrorMessage(st);
    api->ReleaseStatus(st);
    throw std::runtime_error(std::string(ctx) + ": " + msg);
  }
}

/**
 * Process-scoped singleton loader for libonnxruntime.so.1.32.0.
 * Prevents repeated dlopen/dlclose issues with ORT thread-local state.
 */
class OrtRuntimeHandle
{
public:
  static const OrtApi * load(const std::string & ort_lib_dir)
  {
    static std::mutex mu;
    static void * dl_handle = nullptr;
    static const OrtApi * api = nullptr;

    std::lock_guard<std::mutex> lk(mu);
    if (api) {
      return api;
    }
    namespace fs = std::filesystem;
    const std::string ort_so = ort_lib_dir.empty()
      ? "libonnxruntime.so.1.32.0"
      : (fs::path(ort_lib_dir) / "libonnxruntime.so.1.32.0").string();

    dl_handle = dlopen(ort_so.c_str(), RTLD_NOW | RTLD_GLOBAL);
    if (!dl_handle) {
      dl_handle = dlopen("libonnxruntime.so.1.32.0", RTLD_NOW | RTLD_GLOBAL);
    }
    if (!dl_handle) {
      const char * err = dlerror();
      throw std::runtime_error(
        std::string("dlopen failed for ") + ort_so + ": " + (err ? err : "unknown error"));
    }
    using GetApiBaseFn = const OrtApiBase * (*)();
    auto get_base = reinterpret_cast<GetApiBaseFn>(dlsym(dl_handle, "OrtGetApiBase"));
    if (!get_base) {
      dlclose(dl_handle);
      dl_handle = nullptr;
      throw std::runtime_error("dlsym(OrtGetApiBase) failed");
    }
    api = get_base()->GetApi(ORT_API_VERSION);
    if (!api) {
      dlclose(dl_handle);
      dl_handle = nullptr;
      throw std::runtime_error("OrtApi(32) unavailable in loaded libonnxruntime");
    }
    return api;
  }
};

template<typename T, void (ORT_API_CALL * OrtApi::* ReleaseFn)(T *)>
struct OrtDeleter
{
  const OrtApi * api{nullptr};
  void operator()(T * ptr) const noexcept
  {
    if (api && ptr) {
      (api->*ReleaseFn)(ptr);
    }
  }
};

using OrtEnvPtr = std::unique_ptr<OrtEnv, OrtDeleter<OrtEnv, &OrtApi::ReleaseEnv>>;
using OrtMemInfoPtr =
  std::unique_ptr<OrtMemoryInfo, OrtDeleter<OrtMemoryInfo, &OrtApi::ReleaseMemoryInfo>>;
using OrtSessionPtr =
  std::unique_ptr<OrtSession, OrtDeleter<OrtSession, &OrtApi::ReleaseSession>>;
using OrtSessionOptsPtr =
  std::unique_ptr<OrtSessionOptions, OrtDeleter<OrtSessionOptions, &OrtApi::ReleaseSessionOptions>>;
using OrtValuePtr = std::unique_ptr<OrtValue, OrtDeleter<OrtValue, &OrtApi::ReleaseValue>>;
using OrtShapeInfoPtr = std::unique_ptr<
  OrtTensorTypeAndShapeInfo,
  OrtDeleter<OrtTensorTypeAndShapeInfo, &OrtApi::ReleaseTensorTypeAndShapeInfo>>;
using OrtIoBindingPtr =
  std::unique_ptr<OrtIoBinding, OrtDeleter<OrtIoBinding, &OrtApi::ReleaseIoBinding>>;

/**
 * Vectorized (OpenCV NEON SIMD) HWC uint8 -> NCHW float32 normalization directly
 * into a 64-byte aligned planar destination buffer (3 planes of H*W floats).
 */
void normalize_hwc_to_chw_simd(
  const cv::Mat & img_u8,
  const cv::Scalar & mean,
  const cv::Scalar & inv_std,
  cv::Mat & scratch_f32,
  float * dst_chw)
{
  const int h = img_u8.rows;
  const int w = img_u8.cols;
  const size_t plane_elems = static_cast<size_t>(h) * static_cast<size_t>(w);

  img_u8.convertTo(scratch_f32, CV_32FC3);
  cv::subtract(scratch_f32, mean, scratch_f32);
  cv::multiply(scratch_f32, inv_std, scratch_f32);

  cv::Mat planes[3] = {
    cv::Mat(h, w, CV_32FC1, dst_chw + 0 * plane_elems),
    cv::Mat(h, w, CV_32FC1, dst_chw + 1 * plane_elems),
    cv::Mat(h, w, CV_32FC1, dst_chw + 2 * plane_elems),
  };
  cv::split(scratch_f32, planes);
}

void prep_rtmdet(
  const cv::Mat & img_rgb,
  cv::Mat & bgr_scratch,
  cv::Mat & canvas_scratch,
  cv::Mat & f32_scratch,
  float * dst_nchw,
  float & out_scale)
{
  const int h = img_rgb.rows;
  const int w = img_rgb.cols;
  out_scale = std::min(static_cast<float>(kDetSize) / h, static_cast<float>(kDetSize) / w);
  const int nw = std::clamp(static_cast<int>(std::round(w * out_scale)), 1, kDetSize);
  const int nh = std::clamp(static_cast<int>(std::round(h * out_scale)), 1, kDetSize);

  if (img_rgb.channels() == 1) {
    cv::cvtColor(img_rgb, bgr_scratch, cv::COLOR_GRAY2BGR);
  } else if (img_rgb.channels() == 3) {
    cv::cvtColor(img_rgb, bgr_scratch, cv::COLOR_RGB2BGR);
  } else {
    throw std::invalid_argument("prep_rtmdet: unsupported image channel count");
  }
  canvas_scratch.setTo(cv::Scalar(114, 114, 114));
  cv::Mat dst_roi = canvas_scratch(cv::Rect(0, 0, nw, nh));
  cv::resize(bgr_scratch, dst_roi, cv::Size(nw, nh), 0, 0, cv::INTER_LINEAR);

  normalize_hwc_to_chw_simd(canvas_scratch, kDetMeanBgr, kDetInvStdBgr, f32_scratch, dst_nchw);
}

void crop_rtmpose(
  const cv::Mat & img_rgb,
  const cv::Rect2f & bbox,
  cv::Mat & patch_scratch,
  cv::Mat & crop_scratch,
  cv::Mat & f32_scratch,
  float * dst_chw,
  cv::Point2f & out_center,
  float & out_side)
{
  compute_pose_crop_box(bbox, out_center, out_side);

  // Copy/convert only the bounding patch into cached 3-channel RAM before warpAffine
  const float half = 0.5f * out_side + 4.0f;
  const int x0 = std::clamp(static_cast<int>(std::floor(out_center.x - half)), 0, img_rgb.cols - 1);
  const int y0 = std::clamp(static_cast<int>(std::floor(out_center.y - half)), 0, img_rgb.rows - 1);
  const int x1 = std::clamp(static_cast<int>(std::ceil(out_center.x + half)), x0 + 1, img_rgb.cols);
  const int y1 = std::clamp(static_cast<int>(std::ceil(out_center.y + half)), y0 + 1, img_rgb.rows);
  const cv::Rect roi(x0, y0, x1 - x0, y1 - y0);
  if (img_rgb.channels() == 1) {
    cv::cvtColor(img_rgb(roi), patch_scratch, cv::COLOR_GRAY2RGB);
  } else if (img_rgb.channels() == 3) {
    img_rgb(roi).copyTo(patch_scratch);
  } else {
    throw std::invalid_argument("crop_rtmpose: unsupported image channel count");
  }

  const float s = static_cast<float>(kPoseSize) / out_side;
  const float tx = kPoseSize * 0.5f - s * (out_center.x - static_cast<float>(x0));
  const float ty = kPoseSize * 0.5f - s * (out_center.y - static_cast<float>(y0));
  const cv::Matx23f M(s, 0.0f, tx, 0.0f, s, ty);
  cv::warpAffine(
    patch_scratch, crop_scratch, M, cv::Size(kPoseSize, kPoseSize),
    cv::INTER_LINEAR, cv::BORDER_CONSTANT);

  normalize_hwc_to_chw_simd(crop_scratch, kPoseMeanRgb, kPoseInvStdRgb, f32_scratch, dst_chw);
}

float decode_simcc(
  const float * sx,
  const float * sy,
  const cv::Point2f & center,
  float side,
  std::array<cv::Point2f, kNumKeypoints> & out_kpts)
{
  const float inv_s = side / static_cast<float>(kPoseSize);
  float score_sum = 0.0f;
  for (int k = 0; k < kNumKeypoints; ++k) {
    const float * rx = sx + k * kSimccBins;
    const float * ry = sy + k * kSimccBins;
    int ix = -1, iy = -1;
    float mx = -std::numeric_limits<float>::infinity();
    float my = -std::numeric_limits<float>::infinity();
    for (int i = 0; i < kSimccBins; ++i) {
      if (std::isfinite(rx[i]) && rx[i] > mx) {
        mx = rx[i];
        ix = i;
      }
      if (std::isfinite(ry[i]) && ry[i] > my) {
        my = ry[i];
        iy = i;
      }
    }
    if (ix < 0 || iy < 0) {
      return 0.0f;
    }
    score_sum += std::min(mx, my);
    const float xc = static_cast<float>(ix) / kSimccSplit;
    const float yc = static_cast<float>(iy) / kSimccSplit;
    out_kpts[k].x = (xc - kPoseSize * 0.5f) * inv_s + center.x;
    out_kpts[k].y = (yc - kPoseSize * 0.5f) * inv_s + center.y;
  }
  const float avg = score_sum / static_cast<float>(kNumKeypoints);
  return std::isfinite(avg) ? std::clamp(avg, 0.0f, 1.0f) : 0.0f;
}

double sampson_epipolar_dist(
  const cv::Point2d & pl, const cv::Point2d & pr, const cv::Mat & F)
{
  const double * f = F.ptr<double>(0);
  const double fx1_0 = f[0] * pl.x + f[1] * pl.y + f[2];
  const double fx1_1 = f[3] * pl.x + f[4] * pl.y + f[5];
  const double fx1_2 = f[6] * pl.x + f[7] * pl.y + f[8];
  const double ftx2_0 = f[0] * pr.x + f[3] * pr.y + f[6];
  const double ftx2_1 = f[1] * pr.x + f[4] * pr.y + f[7];
  const double num = std::abs(pr.x * fx1_0 + pr.y * fx1_1 + fx1_2);
  const double d1 = num / std::max(std::hypot(fx1_0, fx1_1), 1e-8);
  const double d2 = num / std::max(std::hypot(ftx2_0, ftx2_1), 1e-8);
  return 0.5 * (d1 + d2);
}

cv::Rect2f kpts_to_bbox(const std::array<cv::Point2f, kNumKeypoints> & kpts, int w, int h)
{
  // Tight keypoint bbox; single 1.25x expansion is applied in crop_rtmpose().
  float x1 = kpts[0].x, x2 = kpts[0].x, y1 = kpts[0].y, y2 = kpts[0].y;
  for (int i = 1; i < kNumKeypoints; ++i) {
    x1 = std::min(x1, kpts[i].x);
    x2 = std::max(x2, kpts[i].x);
    y1 = std::min(y1, kpts[i].y);
    y2 = std::max(y2, kpts[i].y);
  }
  x1 = std::clamp(x1, 0.0f, static_cast<float>(w - 1));
  y1 = std::clamp(y1, 0.0f, static_cast<float>(h - 1));
  x2 = std::clamp(x2, 0.0f, static_cast<float>(w - 1));
  y2 = std::clamp(y2, 0.0f, static_cast<float>(h - 1));
  return cv::Rect2f(x1, y1, std::max(x2 - x1, 1.0f), std::max(y2 - y1, 1.0f));
}

std::optional<cv::Rect2f> project_color_bbox_to_ir(
  const cv::Rect2f & color_box,
  const CameraParams & color_cam,
  const CameraParams & ir_cam,
  const cv::Mat & R_c2ir,
  const cv::Mat & t_c2ir,
  double depth_m,
  int ir_w,
  int ir_h,
  float extra_margin)
{
  if (ir_w < 16 || ir_h < 16 || !std::isfinite(depth_m) || depth_m <= kMinDepthM ||
    color_cam.K.rows != 3 || color_cam.K.cols != 3 || color_cam.K.type() != CV_64F ||
    ir_cam.K.rows != 3 || ir_cam.K.cols != 3 || ir_cam.K.type() != CV_64F ||
    R_c2ir.rows != 3 || R_c2ir.cols != 3 || R_c2ir.type() != CV_64F ||
    t_c2ir.rows != 3 || t_c2ir.cols != 1 || t_c2ir.type() != CV_64F)
  {
    return std::nullopt;
  }
  const double fx_c = color_cam.K.at<double>(0, 0);
  const double fy_c = color_cam.K.at<double>(1, 1);
  const double cx_c = color_cam.K.at<double>(0, 2);
  const double cy_c = color_cam.K.at<double>(1, 2);
  if (!std::isfinite(fx_c) || !std::isfinite(fy_c) || fx_c <= 0.0 || fy_c <= 0.0) {
    return std::nullopt;
  }

  const double fx_ir = ir_cam.K.at<double>(0, 0);
  const double fy_ir = ir_cam.K.at<double>(1, 1);
  const double cx_ir = ir_cam.K.at<double>(0, 2);
  const double cy_ir = ir_cam.K.at<double>(1, 2);
  if (!std::isfinite(fx_ir) || !std::isfinite(fy_ir) || fx_ir <= 0.0 || fy_ir <= 0.0) {
    return std::nullopt;
  }

  const std::array<cv::Point2f, 4> corners = {{
    {color_box.x, color_box.y},
    {color_box.x + color_box.width, color_box.y},
    {color_box.x, color_box.y + color_box.height},
    {color_box.x + color_box.width, color_box.y + color_box.height},
  }};

  float min_u = std::numeric_limits<float>::infinity();
  float max_u = -std::numeric_limits<float>::infinity();
  float min_v = std::numeric_limits<float>::infinity();
  float max_v = -std::numeric_limits<float>::infinity();
  for (const auto & c : corners) {
    const double xc = (static_cast<double>(c.x) - cx_c) / fx_c * depth_m;
    const double yc = (static_cast<double>(c.y) - cy_c) / fy_c * depth_m;
    const double zc = depth_m;

    const double xi =
      R_c2ir.at<double>(0, 0) * xc + R_c2ir.at<double>(0, 1) * yc +
      R_c2ir.at<double>(0, 2) * zc + t_c2ir.at<double>(0, 0);
    const double yi =
      R_c2ir.at<double>(1, 0) * xc + R_c2ir.at<double>(1, 1) * yc +
      R_c2ir.at<double>(1, 2) * zc + t_c2ir.at<double>(1, 0);
    const double zi =
      R_c2ir.at<double>(2, 0) * xc + R_c2ir.at<double>(2, 1) * yc +
      R_c2ir.at<double>(2, 2) * zc + t_c2ir.at<double>(2, 0);
    if (!std::isfinite(zi) || zi <= kMinDepthM) {
      return std::nullopt;
    }

    const float u = static_cast<float>(fx_ir * (xi / zi) + cx_ir);
    const float v = static_cast<float>(fy_ir * (yi / zi) + cy_ir);
    if (!std::isfinite(u) || !std::isfinite(v)) {
      return std::nullopt;
    }
    min_u = std::min(min_u, u);
    max_u = std::max(max_u, u);
    min_v = std::min(min_v, v);
    max_v = std::max(max_v, v);
  }

  const float max_x = static_cast<float>(ir_w - 1);
  const float max_y = static_cast<float>(ir_h - 1);
  if (max_u < 0.0f || min_u > max_x || max_v < 0.0f || min_v > max_y) {
    return std::nullopt;
  }

  const float cx = 0.5f * (min_u + max_u);
  const float cy = 0.5f * (min_v + max_v);
  const float hw = 0.5f * (max_u - min_u) * extra_margin;
  const float hh = 0.5f * (max_v - min_v) * extra_margin;
  const float x1 = std::clamp(cx - hw, 0.0f, std::max(0.0f, static_cast<float>(ir_w) - 16.0f));
  const float y1 = std::clamp(cy - hh, 0.0f, std::max(0.0f, static_cast<float>(ir_h) - 16.0f));
  const float x2 = std::clamp(cx + hw, x1 + 16.0f, static_cast<float>(ir_w));
  const float y2 = std::clamp(cy + hh, y1 + 16.0f, static_cast<float>(ir_h));
  return cv::Rect2f(x1, y1, x2 - x1, y2 - y1);
}
}  // namespace

struct RTMPoseHandStereoBackend::OrtState
{
  const OrtApi * api{nullptr};
  OrtEnvPtr env;
  OrtMemInfoPtr mem_info;
  OrtSessionPtr det_sess;
  OrtSessionPtr pose_sess;
  const OrtEpDevice * npu_device{nullptr};

  // Pre-allocated 64-byte aligned tensor buffers and OpenCV scratch mats
  AlignedBuffer<float, kCacheLineBytes> det_inp;
  AlignedBuffer<float, kCacheLineBytes> pose_batch_inp;
  AlignedBuffer<float, kCacheLineBytes> pose_simcc_x;
  AlignedBuffer<float, kCacheLineBytes> pose_simcc_y;
  cv::Mat det_bgr;
  cv::Mat det_canvas;
  cv::Mat det_f32;
  cv::Mat pose_patch;
  cv::Mat pose_crop;
  cv::Mat pose_f32;

  // Pre-bound RTMPose(b2) OrtIoBinding state (destroyed before buffers/sessions)
  OrtValuePtr pose_inp_tensor;
  OrtValuePtr pose_simcc_x_tensor;
  OrtValuePtr pose_simcc_y_tensor;
  OrtIoBindingPtr pose_binding;
  const float * bound_pose_inp_ptr{nullptr};

  // Pre-allocated triangulation / reprojection scratch buffers (zero per-frame heap alloc)
  std::vector<cv::Point2d> pts_l;
  std::vector<cv::Point2d> pts_r;
  std::vector<cv::Point2d> und_l;
  std::vector<cv::Point2d> und_r;
  std::vector<cv::Point3d> pts_3d;
  std::vector<cv::Point2d> proj_l;
  std::vector<cv::Point2d> proj_r;
  cv::Mat mat_l;
  cv::Mat mat_r;
  cv::Mat pts_4d;

  OrtState(
    const std::string & model_root,
    bool use_npu,
    const std::string & ort_lib_dir,
    const std::string & qnn_lib_dir,
    const std::string & precision)
  : det_inp(3 * kDetSize * kDetSize),
    pose_batch_inp(2 * 3 * kPoseSize * kPoseSize),
    pose_simcc_x(2 * kNumKeypoints * kSimccBins),
    pose_simcc_y(2 * kNumKeypoints * kSimccBins),
    det_canvas(kDetSize, kDetSize, CV_8UC3),
    pose_crop(kPoseSize, kPoseSize, CV_8UC3),
    pts_l(kNumKeypoints),
    pts_r(kNumKeypoints),
    und_l(kNumKeypoints),
    und_r(kNumKeypoints),
    pts_3d(kNumKeypoints),
    proj_l(kNumKeypoints),
    proj_r(kNumKeypoints),
    mat_l(2, kNumKeypoints, CV_64F),
    mat_r(2, kNumKeypoints, CV_64F),
    pts_4d(4, kNumKeypoints, CV_64F)
  {
    namespace fs = std::filesystem;
    api = OrtRuntimeHandle::load(ort_lib_dir);

    OrtEnv * raw_env = nullptr;
    check_ort(api, api->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "teleop_rtmpose", &raw_env), "CreateEnv");
    env = OrtEnvPtr(raw_env, {api});

    OrtMemoryInfo * raw_mem = nullptr;
    check_ort(
      api,
      api->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &raw_mem),
      "CreateCpuMemoryInfo");
    mem_info = OrtMemInfoPtr(raw_mem, {api});

    std::string htp_path;
    if (use_npu) {
      if (qnn_lib_dir.empty()) {
        throw std::runtime_error("QNN HTP requires non-empty qnn_lib_dir");
      }
      const fs::path qdir(qnn_lib_dir);
      std::error_code qec;
      const fs::path qdir_canon = fs::weakly_canonical(qdir, qec);
      const char * ld_env = std::getenv("LD_LIBRARY_PATH");
      bool qdir_in_ld = false;
      if (ld_env && *ld_env) {
        const std::string ld_str(ld_env);
        std::size_t start = 0;
        while (start <= ld_str.size()) {
          const std::size_t colon = ld_str.find(':', start);
          const std::string tok = (colon == std::string::npos)
            ? ld_str.substr(start)
            : ld_str.substr(start, colon - start);
          if (!tok.empty()) {
            std::error_code tec;
            if (fs::weakly_canonical(fs::path(tok), tec) == qdir_canon && !tec) {
              qdir_in_ld = true;
              break;
            }
          }
          if (colon == std::string::npos) {
            break;
          }
          start = colon + 1;
        }
      }
      if (!qdir_in_ld) {
        throw std::runtime_error(
          "QNN HTP requires LD_LIBRARY_PATH to include qnn_lib_dir (" + qnn_lib_dir +
          ") to prevent silent CPU fallback due to system QAIRT 2.49 stub mismatch.");
      }
      const fs::path cdsp_link = qdir / "libcdsprpc.so";
      const fs::path sys_cdsp("/usr/lib/aarch64-linux-gnu/libcdsprpc.so.1");
      std::error_code lec;
      const auto st = fs::symlink_status(cdsp_link, lec);
      const bool link_present = !lec && fs::exists(st);
      const bool link_valid = !lec && fs::exists(cdsp_link, lec);
      if (link_present && !link_valid) {
        fs::remove(cdsp_link, lec);
      }
      if (!link_valid && fs::exists(sys_cdsp)) {
        fs::create_symlink(sys_cdsp, cdsp_link);
      }
      const std::string ep_lib = (qdir / "libonnxruntime_providers_qnn.so").string();
      htp_path = (qdir / "libQnnHtp.so").string();

      check_ort(
        api,
        api->RegisterExecutionProviderLibrary(env.get(), "QNNExecutionProvider", ep_lib.c_str()),
        "RegisterExecutionProviderLibrary");

      const OrtEpDevice * const * devices = nullptr;
      size_t num_devices = 0;
      check_ort(api, api->GetEpDevices(env.get(), &devices, &num_devices), "GetEpDevices");
      for (size_t i = 0; i < num_devices; ++i) {
        const char * ep_name = api->EpDevice_EpName(devices[i]);
        const OrtHardwareDevice * hw = api->EpDevice_Device(devices[i]);
        if (ep_name && std::strcmp(ep_name, "QNNExecutionProvider") == 0 &&
          api->HardwareDevice_Type(hw) == OrtHardwareDeviceType_NPU)
        {
          npu_device = devices[i];
          break;
        }
      }
      if (!npu_device) {
        throw std::runtime_error("No QNNExecutionProvider NPU device found");
      }
    }

    const fs::path cache_dir = fs::path(model_root) / ".qnn_cache";
    if (use_npu) {
      fs::create_directories(cache_dir);
    }

    auto make_session = [&](
      const fs::path & onnx_path, const std::string & cache_tag, bool enable_fp16) -> OrtSessionPtr
    {
      auto create_with_options = [&](bool allow_cache, bool use_htp_tuning) -> OrtSessionPtr {
        OrtSessionOptions * raw_opts = nullptr;
        check_ort(api, api->CreateSessionOptions(&raw_opts), "CreateSessionOptions");
        OrtSessionOptsPtr opts(raw_opts, {api});

        check_ort(api, api->SetIntraOpNumThreads(opts.get(), 4), "SetIntraOpNumThreads");
        check_ort(api, api->SetInterOpNumThreads(opts.get(), 1), "SetInterOpNumThreads");
        check_ort(api, api->SetSessionGraphOptimizationLevel(opts.get(), ORT_ENABLE_ALL), "SetOptLevel");

        fs::path load_path = onnx_path;
        if (use_npu) {
          const fs::path ctx_file =
            cache_dir / (cache_tag + (enable_fp16 ? "_fp16_ctx.onnx" : "_int8_ctx.onnx"));
          std::error_code ec1, ec2, ec3;
          const bool cache_fresh = allow_cache &&
            fs::exists(ctx_file, ec1) && fs::exists(onnx_path, ec2) &&
            (fs::file_size(ctx_file, ec3) > 0) &&
            (fs::last_write_time(ctx_file, ec1) >= fs::last_write_time(onnx_path, ec2)) &&
            !ec1 && !ec2 && !ec3;
          if (cache_fresh) {
            load_path = ctx_file;
          } else {
            fs::remove(ctx_file, ec1);
            check_ort(api, api->AddSessionConfigEntry(opts.get(), "ep.context_enable", "1"), "ctx_enable");
            check_ort(
              api, api->AddSessionConfigEntry(opts.get(), "ep.context_file_path", ctx_file.c_str()),
              "ctx_path");
            check_ort(api, api->AddSessionConfigEntry(opts.get(), "ep.context_embed_mode", "1"), "ctx_embed");
          }
          if (use_htp_tuning) {
            const char * keys[] = {
              "backend_path",
              "htp_performance_mode",
              "htp_graph_finalization_optimization_mode",
              "enable_htp_fp16_precision",
              "enable_htp_shared_memory_allocator",
              "qnn_context_priority",
            };
            const char * vals[] = {
              htp_path.c_str(), "burst", "3", enable_fp16 ? "1" : "0", "1", "high",
            };
            check_ort(
              api,
              api->SessionOptionsAppendExecutionProvider_V2(opts.get(), env.get(), &npu_device, 1, keys, vals, 6),
              "SessionOptionsAppendExecutionProvider_V2");
          } else {
            const char * keys[] = {
              "backend_path",
              "htp_performance_mode",
              "htp_graph_finalization_optimization_mode",
              "enable_htp_fp16_precision",
            };
            const char * vals[] = {htp_path.c_str(), "burst", "3", enable_fp16 ? "1" : "0"};
            check_ort(
              api,
              api->SessionOptionsAppendExecutionProvider_V2(opts.get(), env.get(), &npu_device, 1, keys, vals, 4),
              "SessionOptionsAppendExecutionProvider_V2");
          }
        }

        OrtSession * raw_sess = nullptr;
        check_ort(api, api->CreateSession(env.get(), load_path.c_str(), opts.get(), &raw_sess), "CreateSession");
        return OrtSessionPtr(raw_sess, {api});
      };

      try {
        return create_with_options(true, true);
      } catch (const std::exception &) {
        if (!use_npu) {
          throw;
        }
        try {
          // Corrupt/truncated QNN context cache fallback: delete and regenerate once from source ONNX.
          return create_with_options(false, true);
        } catch (const std::exception &) {
          // Fallback without optional HTP shared memory / priority tuning keys.
          return create_with_options(false, false);
        }
      }
    };

    det_sess = make_session(
      fs::path(model_root) / "rtmdet_nano_hand" / "end2end.onnx",
      "rtmdet_nano_hand_end2end",
      true);
    fs::path pose_onnx = fs::path(model_root) / "rtmpose_m_hand5" / "end2end_b2.onnx";
    std::string pose_tag = "rtmpose_m_hand5_end2end_b2";
    bool pose_fp16 = true;
    if (precision == "w8a8") {
      pose_onnx = fs::path(model_root) / "rtmpose_m_hand5" / "end2end_b2_w8a8.onnx";
      pose_tag = "rtmpose_m_hand5_end2end_b2_w8a8";
      pose_fp16 = false;
    } else if (precision == "w8a16") {
      pose_onnx = fs::path(model_root) / "rtmpose_m_hand5" / "end2end_b2_w8a16.onnx";
      pose_tag = "rtmpose_m_hand5_end2end_b2_w8a16";
      pose_fp16 = false;
    } else if (precision != "fp16") {
      throw std::invalid_argument(
        "Unsupported precision: '" + precision + "' (expected 'fp16', 'w8a8', or 'w8a16')");
    }
    pose_sess = make_session(pose_onnx, pose_tag, pose_fp16);

    // Stage 0: 1-shot startup warmup to eliminate first-frame cold HTP/cache spike.
    std::memset(det_inp.data(), 0, det_inp.bytes());
    std::memset(pose_batch_inp.data(), 0, pose_batch_inp.bytes());
    {
      const int64_t det_dims[4] = {1, 3, kDetSize, kDetSize};
      OrtValue * raw_in = nullptr;
      check_ort(api, api->CreateTensorWithDataAsOrtValue(
        mem_info.get(), det_inp.data(), det_inp.bytes(),
        det_dims, 4, ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &raw_in), "WarmupCreateTensor(det)");
      OrtValuePtr in_ptr(raw_in, {api});
      const char * in_names[] = {"input"};
      const char * out_names[] = {"dets", "labels"};
      OrtValue * raw_outs[2] = {nullptr, nullptr};
      const OrtValue * cin = in_ptr.get();
      check_ort(api, api->Run(det_sess.get(), nullptr, in_names, &cin, 1, out_names, 2, raw_outs), "WarmupRun(det)");
      OrtValuePtr o0(raw_outs[0], {api}), o1(raw_outs[1], {api});
    }
    {
      const int64_t pose_dims[4] = {2, 3, kPoseSize, kPoseSize};
      OrtValue * raw_in = nullptr;
      check_ort(api, api->CreateTensorWithDataAsOrtValue(
        mem_info.get(), pose_batch_inp.data(), pose_batch_inp.bytes(),
        pose_dims, 4, ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &raw_in), "WarmupCreateTensor(pose)");
      OrtValuePtr in_ptr(raw_in, {api});
      const char * in_names[] = {"input"};
      const char * out_names[] = {"simcc_x", "simcc_y"};
      OrtValue * raw_outs[2] = {nullptr, nullptr};
      const OrtValue * cin = in_ptr.get();
      check_ort(api, api->Run(pose_sess.get(), nullptr, in_names, &cin, 1, out_names, 2, raw_outs), "WarmupRun(pose)");
      OrtValuePtr o0(raw_outs[0], {api}), o1(raw_outs[1], {api});

      // Validate RTMPose output tensor contracts once at startup before pre-binding IoBinding.
      auto validate_simcc_once = [&](const OrtValue * tensor, const char * name) {
          OrtTensorTypeAndShapeInfo * raw_s = nullptr;
          check_ort(api, api->GetTensorTypeAndShape(tensor, &raw_s), name);
          OrtShapeInfoPtr sinfo(raw_s, {api});
          ONNXTensorElementDataType et = ONNX_TENSOR_ELEMENT_DATA_TYPE_UNDEFINED;
          check_ort(api, api->GetTensorElementType(sinfo.get(), &et), name);
          if (et != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
            throw std::runtime_error(std::string("RTMPose output ") + name + " must be FLOAT");
          }
          size_t nd = 0;
          check_ort(api, api->GetDimensionsCount(sinfo.get(), &nd), name);
          if (nd != 3) {
            throw std::runtime_error(std::string("RTMPose output ") + name + " rank must be 3");
          }
          std::array<int64_t, 3> d{};
          check_ort(api, api->GetDimensions(sinfo.get(), d.data(), 3), name);
          if (d[0] != 2 || d[1] != kNumKeypoints || d[2] != kSimccBins) {
            throw std::runtime_error(
              std::string("RTMPose output ") + name + " shape mismatch (expected [2, 21, 512])");
          }
        };
      validate_simcc_once(o0.get(), "simcc_x");
      validate_simcc_once(o1.get(), "simcc_y");

      const int64_t simcc_dims[3] = {2, kNumKeypoints, kSimccBins};
      OrtValue * raw_sx = nullptr;
      OrtValue * raw_sy = nullptr;
      check_ort(api, api->CreateTensorWithDataAsOrtValue(
        mem_info.get(), pose_simcc_x.data(), pose_simcc_x.bytes(),
        simcc_dims, 3, ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &raw_sx), "CreateTensor(simcc_x)");
      pose_simcc_x_tensor = OrtValuePtr(raw_sx, {api});
      check_ort(api, api->CreateTensorWithDataAsOrtValue(
        mem_info.get(), pose_simcc_y.data(), pose_simcc_y.bytes(),
        simcc_dims, 3, ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &raw_sy), "CreateTensor(simcc_y)");
      pose_simcc_y_tensor = OrtValuePtr(raw_sy, {api});

      OrtIoBinding * raw_binding = nullptr;
      check_ort(api, api->CreateIoBinding(pose_sess.get(), &raw_binding), "CreateIoBinding(pose)");
      pose_binding = OrtIoBindingPtr(raw_binding, {api});
      check_ort(
        api, api->BindOutput(pose_binding.get(), "simcc_x", pose_simcc_x_tensor.get()),
        "BindOutput(simcc_x)");
      check_ort(
        api, api->BindOutput(pose_binding.get(), "simcc_y", pose_simcc_y_tensor.get()),
        "BindOutput(simcc_y)");
    }
  }
};

RTMPoseHandStereoBackend::RTMPoseHandStereoBackend(
  const std::string & model_root,
  bool use_npu,
  const std::string & ort_lib_dir,
  const std::string & qnn_lib_dir,
  bool use_vulkan_preprocess,
  const std::string & precision,
  float det_thresh,
  float pose_thresh,
  float max_reproj_err_px)
: backend_name_(use_npu ? "rtmpose_hand_stereo_npu" : "rtmpose_hand_stereo_cpu"),
  det_thresh_(det_thresh),
  pose_thresh_(pose_thresh),
  max_reproj_err_px_(max_reproj_err_px)
{
  ort_ = std::make_unique<OrtState>(model_root, use_npu, ort_lib_dir, qnn_lib_dir, precision);
  if (use_vulkan_preprocess) {
    vk_prep_ = std::make_unique<VkPreprocessEngine>(
      std::max<std::size_t>(2 * 3 * kPoseSize * kPoseSize, 3 * kDetSize * kDetSize));
  }
}

RTMPoseHandStereoBackend::~RTMPoseHandStereoBackend() = default;

void RTMPoseHandStereoBackend::reset()
{
  bbox_l_.reset();
  bbox_r_.reset();
  prev_3d_center_.reset();
}

std::vector<RTMPoseHandStereoBackend::BoxDet> RTMPoseHandStereoBackend::detect_hands(
  const FrameView & frame, float & pre_ms, float & npu_ms, float score_thresh)
{
  const int img_h = frame.rows();
  const int img_w = frame.cols();
  if (!frame.has_frame() || img_h < 2 || img_w < 2) {
    return {};
  }
  const auto t_pre0 = std::chrono::steady_clock::now();
  float scale = std::min(
    static_cast<float>(kDetSize) / static_cast<float>(img_h),
    static_cast<float>(kDetSize) / static_cast<float>(img_w));

  float * det_buf_ptr = nullptr;
  if (vk_prep_ && vk_prep_->is_dmabuf_supported() && frame.dmabuf_fd >= 0) {
    VkWarpJob job{};
    job.dmabuf_fd = frame.dmabuf_fd;
    job.dmabuf_size = frame.dmabuf_size;
    job.src_w = img_w;
    job.src_h = img_h;
    job.src_stride_bytes = frame.stride_bytes;
    job.dst_w = kDetSize;
    job.dst_h = kDetSize;
    job.layout = VkLayoutMode::NchwBgr;
    job.inv_m00 = 1.0f / scale;
    job.inv_m02 = 0.5f / scale - 0.5f;
    job.inv_m11 = 1.0f / scale;
    job.inv_m12 = 0.5f / scale - 0.5f;
    job.mean[0] = static_cast<float>(kDetMeanBgr[0]);
    job.mean[1] = static_cast<float>(kDetMeanBgr[1]);
    job.mean[2] = static_cast<float>(kDetMeanBgr[2]);
    job.scale[0] = static_cast<float>(kDetInvStdBgr[0]);
    job.scale[1] = static_cast<float>(kDetInvStdBgr[1]);
    job.scale[2] = static_cast<float>(kDetInvStdBgr[2]);
    job.src_channels = frame.src_channels;
    job.border_value = 114.0f;
    if (vk_prep_->run_single(job) != nullptr) {
      det_buf_ptr = vk_prep_->output_data();
    }
  }
  if (!det_buf_ptr) {
    const cv::Mat & img_rgb = frame.cpu_rgb();
    if (img_rgb.empty()) {
      return {};
    }
    prep_rtmdet(
      img_rgb, ort_->det_bgr, ort_->det_canvas, ort_->det_f32, ort_->det_inp.data(), scale);
    det_buf_ptr = ort_->det_inp.data();
  }
  const auto t_pre1 = std::chrono::steady_clock::now();
  pre_ms += std::chrono::duration<float, std::milli>(t_pre1 - t_pre0).count();

  const int64_t dims[4] = {1, 3, kDetSize, kDetSize};
  OrtValue * raw_inp = nullptr;
  check_ort(
    ort_->api,
    ort_->api->CreateTensorWithDataAsOrtValue(
      ort_->mem_info.get(), det_buf_ptr, ort_->det_inp.bytes(),
      dims, 4, ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &raw_inp),
    "CreateTensor(det)");
  OrtValuePtr inp_tensor(raw_inp, {ort_->api});

  const char * in_names[] = {"input"};
  const char * out_names[] = {"dets", "labels"};
  OrtValue * raw_outs[2] = {nullptr, nullptr};
  const OrtValue * inp_ptr = inp_tensor.get();

  const auto t0 = std::chrono::steady_clock::now();
  check_ort(
    ort_->api,
    ort_->api->Run(ort_->det_sess.get(), nullptr, in_names, &inp_ptr, 1, out_names, 2, raw_outs),
    "Run(det)");
  const auto t1 = std::chrono::steady_clock::now();
  npu_ms += std::chrono::duration<float, std::milli>(t1 - t0).count();

  OrtValuePtr out0(raw_outs[0], {ort_->api});
  OrtValuePtr out1(raw_outs[1], {ort_->api});

  OrtTensorTypeAndShapeInfo * raw_shape = nullptr;
  check_ort(ort_->api, ort_->api->GetTensorTypeAndShape(out0.get(), &raw_shape), "GetShape(det)");
  OrtShapeInfoPtr shape_info(raw_shape, {ort_->api});

  ONNXTensorElementDataType elem_type = ONNX_TENSOR_ELEMENT_DATA_TYPE_UNDEFINED;
  check_ort(ort_->api, ort_->api->GetTensorElementType(shape_info.get(), &elem_type), "GetType(det)");
  if (elem_type != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
    throw std::runtime_error("RTMDet output 'dets' must have FLOAT element type");
  }

  size_t ndims = 0;
  check_ort(ort_->api, ort_->api->GetDimensionsCount(shape_info.get(), &ndims), "GetDimensionsCount");
  std::vector<int64_t> out_dims(ndims);
  check_ort(ort_->api, ort_->api->GetDimensions(shape_info.get(), out_dims.data(), ndims), "GetDimensions");
  if (ndims != 3 || out_dims[0] < 1 || out_dims[1] < 0 || out_dims[2] != kDetStride) {
    throw std::runtime_error("Unexpected RTMDet 'dets' tensor shape (expected [1, N, 5])");
  }

  void * raw_dets = nullptr;
  check_ort(ort_->api, ort_->api->GetTensorMutableData(out0.get(), &raw_dets), "GetData(det)");
  const float * dets_ptr = static_cast<const float *>(raw_dets);

  const int num_dets = static_cast<int>(out_dims[1]);
  const float w = static_cast<float>(img_w);
  const float h = static_cast<float>(img_h);
  const float thr = (score_thresh >= 0.0f) ? score_thresh : det_thresh_;
  std::vector<BoxDet> res;
  for (int i = 0; i < num_dets; ++i) {
    const float sc = dets_ptr[i * kDetStride + 4];
    if (!std::isfinite(sc) || !(sc >= thr)) {
      continue;
    }
    const float rx1 = dets_ptr[i * kDetStride + 0];
    const float ry1 = dets_ptr[i * kDetStride + 1];
    const float rx2 = dets_ptr[i * kDetStride + 2];
    const float ry2 = dets_ptr[i * kDetStride + 3];
    if (!std::isfinite(rx1) || !std::isfinite(ry1) || !std::isfinite(rx2) || !std::isfinite(ry2)) {
      continue;
    }
    const float x1 = std::clamp(rx1 / scale, 0.0f, w - 1.0f);
    const float y1 = std::clamp(ry1 / scale, 0.0f, h - 1.0f);
    const float x2 = std::clamp(rx2 / scale, 0.0f, w - 1.0f);
    const float y2 = std::clamp(ry2 / scale, 0.0f, h - 1.0f);
    const float bw = x2 - x1;
    const float bh = y2 - y1;
    if (bw >= 12.0f && bh >= 12.0f && !(bw > 0.75f * w && bh > 0.75f * h)) {
      res.push_back({cv::Rect2f(x1, y1, bw, bh), sc});
    }
  }

  std::sort(res.begin(), res.end(), [](const BoxDet & a, const BoxDet & b) {
    return a.score > b.score;
  });
  if (res.size() > 6) {
    res.resize(6);
  }
  return res;
}

std::optional<std::pair<cv::Rect2f, cv::Rect2f>> RTMPoseHandStereoBackend::match_stereo_boxes(
  const std::vector<BoxDet> & dets_l,
  const std::vector<BoxDet> & dets_r,
  const StereoCalibration & calib)
{
  if (dets_l.empty() || dets_r.empty()) {
    return std::nullopt;
  }

  std::optional<cv::Point2d> proj_l_prev;
  std::optional<cv::Point2d> proj_r_prev;
  if (prev_3d_center_.has_value()) {
    std::vector<cv::Point3d> pts = {*prev_3d_center_};
    std::vector<cv::Point2d> pl, pr;
    cv::projectPoints(pts, calib.left.rvec, calib.left.t, calib.left.K, calib.left.dist, pl);
    cv::projectPoints(pts, calib.right.rvec, calib.right.t, calib.right.K, calib.right.dist, pr);
    proj_l_prev = pl[0];
    proj_r_prev = pr[0];
  }

  std::optional<std::pair<cv::Rect2f, cv::Rect2f>> best;
  double best_cost = 1e18;
  for (const auto & dl : dets_l) {
    const cv::Point2d cl(dl.box.x + 0.5 * dl.box.width, dl.box.y + 0.5 * dl.box.height);
    for (const auto & dr : dets_r) {
      const cv::Point2d cr(dr.box.x + 0.5 * dr.box.width, dr.box.y + 0.5 * dr.box.height);
      const double epi = sampson_epipolar_dist(cl, cr, calib.F);
      if (epi > 45.0) {
        continue;
      }
      double cost = epi - 15.0 * (dl.score + dr.score);
      if (proj_l_prev.has_value() && proj_r_prev.has_value()) {
        const double td = 0.5 * (cv::norm(cl - *proj_l_prev) + cv::norm(cr - *proj_r_prev));
        cost = epi + 0.5 * td - 10.0 * (dl.score + dr.score);
      }
      if (cost < best_cost) {
        best_cost = cost;
        best = std::make_pair(dl.box, dr.box);
      }
    }
  }
  return best;
}

HandPoseResult RTMPoseHandStereoBackend::predict_stereo(
  const cv::Mat & frame_l_rgb,
  const cv::Mat & frame_r_rgb,
  const StereoCalibration & calib)
{
  FrameView vl, vr;
  vl.rgb = frame_l_rgb;
  vl.width = frame_l_rgb.cols;
  vl.height = frame_l_rgb.rows;
  vl.stride_bytes = static_cast<int>(frame_l_rgb.step);
  vl.src_channels = frame_l_rgb.channels();
  vr.rgb = frame_r_rgb;
  vr.width = frame_r_rgb.cols;
  vr.height = frame_r_rgb.rows;
  vr.stride_bytes = static_cast<int>(frame_r_rgb.step);
  vr.src_channels = frame_r_rgb.channels();
  return predict_stereo_view(vl, vr, calib);
}

HandPoseResult RTMPoseHandStereoBackend::predict_stereo_view(
  const FrameView & frame_l,
  const FrameView & frame_r,
  const StereoCalibration & calib)
{
  return predict_stereo_with_color_view(frame_l, frame_r, calib, nullptr, nullptr);
}

bool RTMPoseHandStereoBackend::acquire_stereo_bboxes(
  const FrameView & frame_l,
  const FrameView & frame_r,
  const StereoCalibration & calib,
  const FrameView * color_guide,
  const ColorGuideCalibration * guide_calib,
  float & pre_ms,
  float & npu_ms)
{
  if (bbox_l_.has_value() && bbox_r_.has_value()) {
    return true;
  }
  if (color_guide && color_guide->has_frame() && guide_calib && guide_calib->valid) {
    // Hybrid Stage 1: run RTMDet once on RGB color guide (high SNR), then project to IR1/IR2.
    constexpr float kColorDetThresh = 0.25f;
    const auto dets_c = detect_hands(*color_guide, pre_ms, npu_ms, kColorDetThresh);
    if (dets_c.empty()) {
      return false;
    }
    const double z_est = prev_3d_center_.has_value()
      ? std::clamp(prev_3d_center_->z, 0.20, 0.80)
      : 0.40;
    const float margin = prev_3d_center_.has_value() ? 1.05f : 1.20f;
    const auto proj_l = project_color_bbox_to_ir(
      dets_c[0].box, guide_calib->color_cam, calib.left,
      guide_calib->R_c2l, guide_calib->t_c2l, z_est,
      frame_l.cols(), frame_l.rows(), margin);
    const auto proj_r = project_color_bbox_to_ir(
      dets_c[0].box, guide_calib->color_cam, calib.right,
      guide_calib->R_c2r, guide_calib->t_c2r, z_est,
      frame_r.cols(), frame_r.rows(), margin);
    if (!proj_l.has_value() || !proj_r.has_value()) {
      return false;
    }
    bbox_l_ = *proj_l;
    bbox_r_ = *proj_r;
    return true;
  }

  const auto dets_l = detect_hands(frame_l, pre_ms, npu_ms);
  const auto dets_r = detect_hands(frame_r, pre_ms, npu_ms);
  const auto matched = match_stereo_boxes(dets_l, dets_r, calib);
  if (!matched.has_value()) {
    return false;
  }
  bbox_l_ = matched->first;
  bbox_r_ = matched->second;
  return true;
}

float RTMPoseHandStereoBackend::run_pose_batch2(
  const FrameView & frame_l,
  const FrameView & frame_r,
  float & pre_ms,
  float & npu_ms,
  bool & used_vk_pose,
  std::array<cv::Point2f, kNumKeypoints> & kpts_l,
  std::array<cv::Point2f, kNumKeypoints> & kpts_r)
{
  const auto t_pre0 = std::chrono::steady_clock::now();
  const size_t single_elems = static_cast<size_t>(3 * kPoseSize * kPoseSize);
  cv::Point2f cen_l, cen_r;
  float side_l = 0.0f, side_r = 0.0f;
  float * pose_buf_ptr = nullptr;

  if (vk_prep_ && vk_prep_->is_dmabuf_supported() &&
    frame_l.dmabuf_fd >= 0 && frame_r.dmabuf_fd >= 0)
  {
    auto make_pose_job = [&](const FrameView & fv, const cv::Rect2f & bbox, int offset,
        cv::Point2f & out_c, float & out_side) {
        compute_pose_crop_box(bbox, out_c, out_side);
        const float inv_s = out_side / static_cast<float>(kPoseSize);
        VkWarpJob j{};
        j.dmabuf_fd = fv.dmabuf_fd;
        j.dmabuf_size = fv.dmabuf_size;
        j.src_w = fv.cols();
        j.src_h = fv.rows();
        j.src_stride_bytes = fv.stride_bytes;
        j.dst_w = kPoseSize;
        j.dst_h = kPoseSize;
        j.layout = VkLayoutMode::NchwRgb;
        j.dst_float_offset = offset;
        j.inv_m00 = inv_s;
        j.inv_m02 = out_c.x - 0.5f * out_side;
        j.inv_m11 = inv_s;
        j.inv_m12 = out_c.y - 0.5f * out_side;
        j.mean[0] = static_cast<float>(kPoseMeanRgb[0]);
        j.mean[1] = static_cast<float>(kPoseMeanRgb[1]);
        j.mean[2] = static_cast<float>(kPoseMeanRgb[2]);
        j.scale[0] = static_cast<float>(kPoseInvStdRgb[0]);
        j.scale[1] = static_cast<float>(kPoseInvStdRgb[1]);
        j.scale[2] = static_cast<float>(kPoseInvStdRgb[2]);
        j.src_channels = fv.src_channels;
        j.border_value = 0.0f;
        return j;
      };
    const VkWarpJob jl = make_pose_job(frame_l, *bbox_l_, 0, cen_l, side_l);
    const VkWarpJob jr = make_pose_job(
      frame_r, *bbox_r_, static_cast<int>(single_elems), cen_r, side_r);
    if (vk_prep_->run_batch2(jl, jr) != nullptr) {
      pose_buf_ptr = vk_prep_->output_data();
      used_vk_pose = true;
    }
  }
  if (!pose_buf_ptr) {
    const cv::Mat & l_rgb = frame_l.cpu_rgb();
    const cv::Mat & r_rgb = frame_r.cpu_rgb();
    if (l_rgb.empty() || r_rgb.empty()) {
      return 0.0f;
    }
    crop_rtmpose(
      l_rgb, *bbox_l_, ort_->pose_patch, ort_->pose_crop, ort_->pose_f32,
      ort_->pose_batch_inp.data(), cen_l, side_l);
    crop_rtmpose(
      r_rgb, *bbox_r_, ort_->pose_patch, ort_->pose_crop, ort_->pose_f32,
      ort_->pose_batch_inp.data() + single_elems, cen_r, side_r);
    pose_buf_ptr = ort_->pose_batch_inp.data();
  }
  const auto t_pre1 = std::chrono::steady_clock::now();
  pre_ms += std::chrono::duration<float, std::milli>(t_pre1 - t_pre0).count();

  if (ort_->bound_pose_inp_ptr != pose_buf_ptr) {
    const int64_t dims[4] = {2, 3, kPoseSize, kPoseSize};
    OrtValue * raw_inp = nullptr;
    check_ort(
      ort_->api,
      ort_->api->CreateTensorWithDataAsOrtValue(
        ort_->mem_info.get(), pose_buf_ptr, ort_->pose_batch_inp.bytes(),
        dims, 4, ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &raw_inp),
      "CreateTensor(pose)");
    ort_->pose_inp_tensor = OrtValuePtr(raw_inp, {ort_->api});
    check_ort(
      ort_->api,
      ort_->api->BindInput(ort_->pose_binding.get(), "input", ort_->pose_inp_tensor.get()),
      "BindInput(pose)");
    ort_->bound_pose_inp_ptr = pose_buf_ptr;
  }

  const auto t_p0 = std::chrono::steady_clock::now();
  check_ort(
    ort_->api,
    ort_->api->RunWithBinding(ort_->pose_sess.get(), nullptr, ort_->pose_binding.get()),
    "RunWithBinding(pose)");
  const auto t_p1 = std::chrono::steady_clock::now();
  npu_ms += std::chrono::duration<float, std::milli>(t_p1 - t_p0).count();

  const float * sx_ptr = ort_->pose_simcc_x.data();
  const float * sy_ptr = ort_->pose_simcc_y.data();

  const float score_l = decode_simcc(sx_ptr, sy_ptr, cen_l, side_l, kpts_l);
  const float score_r = decode_simcc(
    sx_ptr + kNumKeypoints * kSimccBins, sy_ptr + kNumKeypoints * kSimccBins, cen_r, side_r, kpts_r);

  return (std::isfinite(score_l) && std::isfinite(score_r))
    ? std::min(score_l, score_r) : 0.0f;
}

bool RTMPoseHandStereoBackend::triangulate_and_validate(
  const std::array<cv::Point2f, kNumKeypoints> & kpts_l,
  const std::array<cv::Point2f, kNumKeypoints> & kpts_r,
  const StereoCalibration & calib,
  cv::Point3d & out_mean_3d,
  double & out_reproj_err)
{
  for (int i = 0; i < kNumKeypoints; ++i) {
    ort_->pts_l[i] = cv::Point2d(kpts_l[i].x, kpts_l[i].y);
    ort_->pts_r[i] = cv::Point2d(kpts_r[i].x, kpts_r[i].y);
  }
  cv::undistortPoints(ort_->pts_l, ort_->und_l, calib.left.K, calib.left.dist, cv::noArray(), calib.left.K);
  cv::undistortPoints(ort_->pts_r, ort_->und_r, calib.right.K, calib.right.dist, cv::noArray(), calib.right.K);

  for (int i = 0; i < kNumKeypoints; ++i) {
    ort_->mat_l.at<double>(0, i) = ort_->und_l[i].x;
    ort_->mat_l.at<double>(1, i) = ort_->und_l[i].y;
    ort_->mat_r.at<double>(0, i) = ort_->und_r[i].x;
    ort_->mat_r.at<double>(1, i) = ort_->und_r[i].y;
  }

  cv::triangulatePoints(calib.left.P, calib.right.P, ort_->mat_l, ort_->mat_r, ort_->pts_4d);

  out_mean_3d = cv::Point3d(0.0, 0.0, 0.0);
  out_reproj_err = std::numeric_limits<double>::infinity();
  for (int i = 0; i < kNumKeypoints; ++i) {
    const double w_val = ort_->pts_4d.at<double>(3, i);
    if (!std::isfinite(w_val) || !(std::abs(w_val) >= 1e-8)) {
      return false;
    }
    const double X = ort_->pts_4d.at<double>(0, i) / w_val;
    const double Y = ort_->pts_4d.at<double>(1, i) / w_val;
    const double Z = ort_->pts_4d.at<double>(2, i) / w_val;
    if (!std::isfinite(X) || !std::isfinite(Y) || !std::isfinite(Z)) {
      return false;
    }
    ort_->pts_3d[i] = cv::Point3d(X, Y, Z);
    out_mean_3d += ort_->pts_3d[i];

    const double zl =
      calib.left.R.at<double>(2, 0) * X + calib.left.R.at<double>(2, 1) * Y +
      calib.left.R.at<double>(2, 2) * Z + calib.left.t.at<double>(2, 0);
    const double zr =
      calib.right.R.at<double>(2, 0) * X + calib.right.R.at<double>(2, 1) * Y +
      calib.right.R.at<double>(2, 2) * Z + calib.right.t.at<double>(2, 0);
    if (!std::isfinite(zl) || !std::isfinite(zr) ||
      !(zl > kMinDepthM && zl <= kMaxDepthM) ||
      !(zr > kMinDepthM && zr <= kMaxDepthM))
    {
      return false;
    }
  }

  cv::projectPoints(ort_->pts_3d, calib.left.rvec, calib.left.t, calib.left.K, calib.left.dist, ort_->proj_l);
  cv::projectPoints(ort_->pts_3d, calib.right.rvec, calib.right.t, calib.right.K, calib.right.dist, ort_->proj_r);
  std::array<double, kNumKeypoints> errs{};
  for (int i = 0; i < kNumKeypoints; ++i) {
    const double e =
      0.5 * (cv::norm(ort_->proj_l[i] - ort_->pts_l[i]) + cv::norm(ort_->proj_r[i] - ort_->pts_r[i]));
    errs[static_cast<size_t>(i)] = std::isfinite(e) ? e : std::numeric_limits<double>::infinity();
  }
  constexpr int kMedianIdx = kNumKeypoints / 2;
  std::nth_element(errs.begin(), errs.begin() + kMedianIdx, errs.end());
  out_reproj_err = errs[kMedianIdx];
  return true;
}

HandPoseResult RTMPoseHandStereoBackend::predict_stereo_with_color_view(
  const FrameView & frame_l,
  const FrameView & frame_r,
  const StereoCalibration & calib,
  const FrameView * color_guide,
  const ColorGuideCalibration * guide_calib)
{
  const auto t_pipe0 = std::chrono::steady_clock::now();
  HandPoseResult res;
  res.backend_name = backend_name_;
  if (!frame_l.has_frame() || !frame_r.has_frame() ||
    frame_l.rows() < 2 || frame_l.cols() < 2 ||
    frame_r.rows() < 2 || frame_r.cols() < 2)
  {
    return res;
  }

  float pre_ms = 0.0f;
  float npu_ms = 0.0f;
  auto finish_fail = [&](float score, float post_ms) -> HandPoseResult {
    reset();
    res.score = score;
    res.preprocess_ms = pre_ms;
    res.inference_ms = npu_ms;
    res.postprocess_ms = post_ms;
    res.pipeline_ms = std::chrono::duration<float, std::milli>(
      std::chrono::steady_clock::now() - t_pipe0).count();
    return res;
  };

  if (!acquire_stereo_bboxes(frame_l, frame_r, calib, color_guide, guide_calib, pre_ms, npu_ms)) {
    return finish_fail(0.0f, 0.0f);
  }

  std::array<cv::Point2f, kNumKeypoints> kpts_l{}, kpts_r{};
  const float score = run_pose_batch2(
    frame_l, frame_r, pre_ms, npu_ms, res.used_vk_pose, kpts_l, kpts_r);

  const auto t_post0 = std::chrono::steady_clock::now();
  cv::Point3d mean_3d(0.0, 0.0, 0.0);
  double reproj_err = std::numeric_limits<double>::infinity();
  const bool valid_depth = triangulate_and_validate(kpts_l, kpts_r, calib, mean_3d, reproj_err);
  const float post_ms = std::chrono::duration<float, std::milli>(
    std::chrono::steady_clock::now() - t_post0).count();

  if (!(score >= pose_thresh_) || !valid_depth || !(reproj_err <= max_reproj_err_px_)) {
    return finish_fail(score, post_ms);
  }

  bbox_l_ = kpts_to_bbox(kpts_l, frame_l.cols(), frame_l.rows());
  bbox_r_ = kpts_to_bbox(kpts_r, frame_r.cols(), frame_r.rows());
  prev_3d_center_ = mean_3d * (1.0 / static_cast<double>(kNumKeypoints));

  for (int i = 0; i < kNumKeypoints; ++i) {
    res.keypoints_3d[i] = cv::Point3f(
      static_cast<float>(ort_->pts_3d[i].x),
      static_cast<float>(ort_->pts_3d[i].y),
      static_cast<float>(ort_->pts_3d[i].z));
    res.keypoints_2d[i] = kpts_l[i];
  }
  res.detected = true;
  res.score = score;
  res.handedness = Handedness::Unknown;
  res.preprocess_ms = pre_ms;
  res.inference_ms = npu_ms;
  res.postprocess_ms = post_ms;
  res.pipeline_ms = std::chrono::duration<float, std::milli>(
    std::chrono::steady_clock::now() - t_pipe0).count();
  return res;
}

}  // namespace teleop_detection
