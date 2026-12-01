#ifndef TELEOP_DETECTION__RTMPOSE_HAND_STEREO_BACKEND_HPP_
#define TELEOP_DETECTION__RTMPOSE_HAND_STEREO_BACKEND_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "teleop_detection/hand_pose_backend.hpp"

namespace teleop_detection
{

class VkPreprocessEngine;

class RTMPoseHandStereoBackend final : public IHandPoseBackend
{
public:
  RTMPoseHandStereoBackend(
    const std::string & model_root,
    bool use_npu = true,
    const std::string & ort_lib_dir = "",
    const std::string & qnn_lib_dir = "",
    bool use_vulkan_preprocess = false,
    const std::string & precision = "fp16",
    float det_thresh = 0.15f,
    float pose_thresh = 0.25f,
    float max_reproj_err_px = 25.0f);
  ~RTMPoseHandStereoBackend() override;

  std::string name() const override { return backend_name_; }
  void reset() override;

  HandPoseResult predict_stereo(
    const cv::Mat & frame_l_rgb,
    const cv::Mat & frame_r_rgb,
    const StereoCalibration & calib) override;

  HandPoseResult predict_stereo_view(
    const FrameView & frame_l,
    const FrameView & frame_r,
    const StereoCalibration & calib) override;

  HandPoseResult predict_stereo_with_color_view(
    const FrameView & frame_l,
    const FrameView & frame_r,
    const StereoCalibration & calib,
    const FrameView * color_guide,
    const ColorGuideCalibration * guide_calib) override;

private:
  struct OrtState;
  struct BoxDet
  {
    cv::Rect2f box;
    float score{0.0f};
  };

  std::vector<BoxDet> detect_hands(
    const FrameView & frame, float & pre_ms, float & npu_ms, float score_thresh = -1.0f);
  std::optional<std::pair<cv::Rect2f, cv::Rect2f>> match_stereo_boxes(
    const std::vector<BoxDet> & dets_l,
    const std::vector<BoxDet> & dets_r,
    const StereoCalibration & calib);
  bool acquire_stereo_bboxes(
    const FrameView & frame_l,
    const FrameView & frame_r,
    const StereoCalibration & calib,
    const FrameView * color_guide,
    const ColorGuideCalibration * guide_calib,
    float & pre_ms,
    float & npu_ms);
  float run_pose_batch2(
    const FrameView & frame_l,
    const FrameView & frame_r,
    float & pre_ms,
    float & npu_ms,
    bool & used_vk_pose,
    std::array<cv::Point2f, 21> & kpts_l,
    std::array<cv::Point2f, 21> & kpts_r);
  bool triangulate_and_validate(
    const std::array<cv::Point2f, 21> & kpts_l,
    const std::array<cv::Point2f, 21> & kpts_r,
    const StereoCalibration & calib,
    cv::Point3d & out_mean_3d,
    double & out_reproj_err);

  std::string backend_name_;
  float det_thresh_;
  float pose_thresh_;
  float max_reproj_err_px_;
  // vk_prep_ declared before ort_ so OrtIoBinding tensors referencing vk_prep_->output_data()
  // are always released before VkPreprocessEngine unmaps its output buffer.
  std::unique_ptr<VkPreprocessEngine> vk_prep_;
  std::unique_ptr<OrtState> ort_;

  std::optional<cv::Rect2f> bbox_l_;
  std::optional<cv::Rect2f> bbox_r_;
  std::optional<cv::Point3d> prev_3d_center_;
};

}  // namespace teleop_detection

#endif  // TELEOP_DETECTION__RTMPOSE_HAND_STEREO_BACKEND_HPP_
