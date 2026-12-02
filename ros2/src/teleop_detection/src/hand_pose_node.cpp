#include "teleop_detection/hand_pose_node.hpp"

#include <cmath>
#include <filesystem>
#include <limits>
#include <utility>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "teleop_detection/frame_input_adapter.hpp"
#include "teleop_detection/rtmpose_hand_stereo_backend.hpp"

namespace teleop_detection
{

namespace
{
constexpr double kMaxValidE2eMs = 5000.0;

double compute_e2e_ms(
  const rclcpp::Time & now,
  const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec == 0 && stamp.nanosec == 0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const rclcpp::Time src(stamp, now.get_clock_type());
  const double dt_ms = (now - src).seconds() * 1000.0;
  if (!std::isfinite(dt_ms) || dt_ms < 0.0 || dt_ms > kMaxValidE2eMs) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return dt_ms;
}

std::string default_staged_ort_qnn_dir()
{
  try {
    const std::filesystem::path dir =
      std::filesystem::path(ament_index_cpp::get_package_prefix("teleop_detection")) /
      "lib" / "ort_qnn";
    std::error_code ec;
    if (std::filesystem::is_directory(dir, ec) && !ec) {
      return dir.string();
    }
  } catch (const ament_index_cpp::PackageNotFoundError &) {
  }
  return "";
}
}  // namespace

HandPoseNode::HandPoseNode(const rclcpp::NodeOptions & options)
: Node("hand_pose_node", options)
{
  const bool use_npu = this->declare_parameter<bool>("use_npu", true);
  const auto prep_str = this->declare_parameter<std::string>("preprocess_backend", "vulkan");
  const bool use_vulkan_prep = (prep_str == "vulkan");
  if (prep_str != "cpu" && prep_str != "vulkan") {
    throw std::invalid_argument(
      "Unsupported preprocess_backend: '" + prep_str + "' (expected 'cpu' or 'vulkan')");
  }
  const auto precision_str = this->declare_parameter<std::string>("precision", "w8a16");
  const auto model_dir = this->declare_parameter<std::string>("model_dir", "");
  const auto staged_dir = default_staged_ort_qnn_dir();
  const auto ort_lib_dir = this->declare_parameter<std::string>("ort_lib_dir", staged_dir);
  const auto qnn_lib_dir = this->declare_parameter<std::string>("qnn_lib_dir", staged_dir);
  const auto output_topic = this->declare_parameter<std::string>("output_topic", "hand_pose_3d");
  const auto target_topic =
    this->declare_parameter<std::string>("target_topic", "hand_joint_targets");

  const auto color_topic = this->declare_parameter<std::string>("color_topic", "color/image_raw");
  const auto color_info_topic =
    this->declare_parameter<std::string>("color_info_topic", "color/camera_info");
  const auto left_topic = this->declare_parameter<std::string>("left_topic", "left/image_raw");
  const auto right_topic = this->declare_parameter<std::string>("right_topic", "right/image_raw");
  const auto left_info_topic =
    this->declare_parameter<std::string>("left_info_topic", "left/camera_info");
  const auto right_info_topic =
    this->declare_parameter<std::string>("right_info_topic", "right/camera_info");
  const bool use_color_detector = this->declare_parameter<bool>("use_color_detector", true);
  const auto frame_stride = static_cast<int>(this->declare_parameter<std::int64_t>("frame_stride", 1));
  if (frame_stride < 1) {
    throw std::invalid_argument(
      "frame_stride must be >= 1 (got " + std::to_string(frame_stride) + ")");
  }
  enable_latency_stats_ = this->declare_parameter<bool>("enable_latency_stats", true);

#ifdef BUILD_WITH_QIRP
  const std::string default_transport = "qirp";
#else
  const std::string default_transport = "standard";
#endif
  const auto transport_str =
    this->declare_parameter<std::string>("input_transport", default_transport);
  const InputTransport input_transport = parse_input_transport(transport_str);

  const std::string mdir = model_dir.empty() ? "models/rtmpose_hand" : model_dir;
  backend_ = std::make_unique<RTMPoseHandStereoBackend>(
    mdir, use_npu, ort_lib_dir, qnn_lib_dir, use_vulkan_prep, precision_str);

  infer_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  telemetry_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = infer_cb_group_;

  auto qos = rclcpp::SensorDataQoS().keep_last(4).reliable();
  pub_pose_ = this->create_publisher<teleop_interfaces::msg::HandPose3D>(output_topic, qos);

  rclcpp::SubscriptionOptions telemetry_sub_opts;
  telemetry_sub_opts.callback_group = telemetry_cb_group_;
  sub_targets_ = this->create_subscription<teleop_interfaces::msg::HandJointTargets>(
    target_topic, qos,
    [this](teleop_interfaces::msg::HandJointTargets::ConstSharedPtr msg) {
      on_joint_targets(std::move(msg));
    },
    telemetry_sub_opts);

  DebugOverlayPublisher::Options overlay_opts;
  overlay_opts.topic = this->declare_parameter<std::string>(
    "debug_overlay_topic", "/teleop_debug/overlay/image/compressed");
  overlay_opts.display_width = static_cast<int>(
    this->declare_parameter<std::int64_t>("debug_overlay_width", 640));
  overlay_opts.jpeg_quality = static_cast<int>(
    this->declare_parameter<std::int64_t>("debug_overlay_jpeg_quality", 80));
  overlay_opts.max_fps = this->declare_parameter<double>("debug_overlay_max_fps", 30.0);
  const auto overlay_cpus = this->declare_parameter<std::vector<std::int64_t>>(
    "debug_overlay_cpu_affinity", std::vector<std::int64_t>{});
  overlay_opts.worker_cpu_affinity.reserve(overlay_cpus.size());
  for (std::int64_t c : overlay_cpus) {
    overlay_opts.worker_cpu_affinity.push_back(static_cast<int>(c));
  }
  overlay_opts.worker_nice = static_cast<int>(
    this->declare_parameter<std::int64_t>("debug_overlay_nice", 10));
  debug_overlay_ = std::make_unique<DebugOverlayPublisher>(*this, overlay_opts);

  auto frame_cb = [this, use_color_detector](
    const std_msgs::msg::Header & hdr,
    const FrameView & view_l,
    const FrameView & view_r,
    const StereoCalibration & calib,
    const FrameView * view_c,
    const ColorGuideCalibration * guide_calib) {
      const double xfer_e2e_ms = compute_e2e_ms(this->now(), hdr.stamp);
      const auto res = backend_->predict_stereo_with_color_view(
        view_l, view_r, calib,
        use_color_detector ? view_c : nullptr,
        use_color_detector ? guide_calib : nullptr);
      const double pose_e2e_ms = compute_e2e_ms(this->now(), hdr.stamp);
      if (enable_latency_stats_) {
        if (res.detected) {
          pose_latency_stats_.record(
            xfer_e2e_ms, pose_e2e_ms, static_cast<double>(res.pipeline_ms), prev_detected_);
        }
        prev_detected_ = res.detected;
      }
      publish_result(hdr, res);
      if (debug_overlay_->has_subscribers()) {
        DebugOverlayPublisher::OverlayTelemetry telemetry;
        telemetry.xfer_e2e_ms = xfer_e2e_ms;
        telemetry.pose_e2e_ms = pose_e2e_ms;
        telemetry.retarget_e2e_ms = last_retarget_e2e_ms_.load(std::memory_order_relaxed);
        telemetry.retarget_proc_ms = last_retarget_proc_ms_.load(std::memory_order_relaxed);
        debug_overlay_->submit(hdr, view_l.cpu_rgb(), res, telemetry);
      }
    };

  FrameInputAdapterConfig adapter_cfg;
  adapter_cfg.transport = input_transport;
  adapter_cfg.left_topic = left_topic;
  adapter_cfg.right_topic = right_topic;
  adapter_cfg.left_info_topic = left_info_topic;
  adapter_cfg.right_info_topic = right_info_topic;
  adapter_cfg.color_topic = color_topic;
  adapter_cfg.color_info_topic = color_info_topic;
  adapter_cfg.enable_color_guide = use_color_detector;
  adapter_cfg.frame_stride = frame_stride;
  adapter_cfg.lazy_dmabuf_cpu_sync = use_vulkan_prep && (input_transport == InputTransport::QirpDma);
  input_adapter_ = create_frame_input_adapter(
    *this, adapter_cfg, qos, sub_opts, std::move(frame_cb));

  RCLCPP_INFO(
    this->get_logger(),
    "HandPoseNode initialized (backend=%s, use_npu=%s, preprocess=%s, color_det=%s, transport=%s, stride=%d, input=%s+%s, pub=%s)",
    backend_->name().c_str(),
    use_npu ? "true" : "false",
    prep_str.c_str(),
    use_color_detector ? "true" : "false",
    input_transport_name(input_transport),
    frame_stride,
    left_topic.c_str(),
    right_topic.c_str(),
    output_topic.c_str());
}

HandPoseNode::~HandPoseNode()
{
  // Tear down callbacks before reading lock-free stats buffers.
  input_adapter_.reset();
  sub_targets_.reset();
  if (enable_latency_stats_) {
    log_latency_summary();
  }
}

void HandPoseNode::log_latency_summary() const
{
  const auto all_pose = pose_latency_stats_.summarize(false);
  const auto rtgt = rtgt_latency_stats_.summarize();
  if (all_pose.buffered == 0 && rtgt.buffered == 0) {
    return;
  }

  auto log_pose_block = [this](const char * label, const PoseLatencySummary & s) {
    if (s.xfer_e2e.count > 0) {
      RCLCPP_INFO(
        this->get_logger(),
        "[latency_summary:%s] Xfer : mean=%.2f ms  p50=%.2f ms  p95=%.2f ms  [n=%zu]",
        label, s.xfer_e2e.mean_ms, s.xfer_e2e.p50_ms, s.xfer_e2e.p95_ms, s.xfer_e2e.count);
    }
    if (s.pose_e2e.count > 0 && s.pose_proc.count > 0) {
      RCLCPP_INFO(
        this->get_logger(),
        "[latency_summary:%s] Pose : mean=%.2f ms  p50=%.2f ms  p95=%.2f ms  "
        "(proc: mean=%.2f ms  p50=%.2f ms  p95=%.2f ms)  [n=%zu]",
        label,
        s.pose_e2e.mean_ms, s.pose_e2e.p50_ms, s.pose_e2e.p95_ms,
        s.pose_proc.mean_ms, s.pose_proc.p50_ms, s.pose_proc.p95_ms,
        s.pose_e2e.count);
    } else if (s.pose_proc.count > 0) {
      RCLCPP_INFO(
        this->get_logger(),
        "[latency_summary:%s] Pose : e2e=n/a  (proc: mean=%.2f ms  p50=%.2f ms  p95=%.2f ms)  [n=%zu]",
        label,
        s.pose_proc.mean_ms, s.pose_proc.p50_ms, s.pose_proc.p95_ms,
        s.pose_proc.count);
    }
  };

  RCLCPP_INFO(
    this->get_logger(),
    "[latency_summary:all_detected] total=%zu (buf=%zu/%zu)",
    all_pose.total_recorded, all_pose.buffered, PoseLatencyCollector<4096>::kCapacity);
  log_pose_block("all_detected", all_pose);
  if (rtgt.rtgt_e2e.count > 0 && rtgt.rtgt_proc.count > 0) {
    RCLCPP_INFO(
      this->get_logger(),
      "[latency_summary:all_detected] Rtgt : mean=%.2f ms  p50=%.2f ms  p95=%.2f ms  "
      "(proc: mean=%.2f ms  p50=%.2f ms  p95=%.2f ms)  [n=%zu]",
      rtgt.rtgt_e2e.mean_ms, rtgt.rtgt_e2e.p50_ms, rtgt.rtgt_e2e.p95_ms,
      rtgt.rtgt_proc.mean_ms, rtgt.rtgt_proc.p50_ms, rtgt.rtgt_proc.p95_ms,
      rtgt.rtgt_e2e.count);
  } else if (rtgt.rtgt_proc.count > 0) {
    RCLCPP_INFO(
      this->get_logger(),
      "[latency_summary:all_detected] Rtgt : e2e=n/a  (proc: mean=%.2f ms  p50=%.2f ms  p95=%.2f ms)  [n=%zu]",
      rtgt.rtgt_proc.mean_ms, rtgt.rtgt_proc.p50_ms, rtgt.rtgt_proc.p95_ms,
      rtgt.rtgt_proc.count);
  }

  const auto steady_pose = pose_latency_stats_.summarize(true);
  if (steady_pose.pose_proc.count > 0) {
    RCLCPP_INFO(
      this->get_logger(),
      "[latency_summary:steady_tracking] n=%zu (excludes cold acquisition frames)",
      steady_pose.pose_proc.count);
    log_pose_block("steady_tracking", steady_pose);
  }
}

void HandPoseNode::on_joint_targets(
  teleop_interfaces::msg::HandJointTargets::ConstSharedPtr msg)
{
  const double dt_ms = compute_e2e_ms(this->now(), msg->header.stamp);
  const double proc_ms = std::isfinite(msg->retarget_ms)
    ? static_cast<double>(msg->retarget_ms)
    : std::numeric_limits<double>::quiet_NaN();
  last_retarget_e2e_ms_.store(dt_ms, std::memory_order_relaxed);
  last_retarget_proc_ms_.store(proc_ms, std::memory_order_relaxed);
  if (enable_latency_stats_) {
    rtgt_latency_stats_.record(dt_ms, proc_ms);
  }
}

void HandPoseNode::publish_result(
  const std_msgs::msg::Header & header, const HandPoseResult & res)
{
  auto msg = std::make_unique<teleop_interfaces::msg::HandPose3D>();
  msg->header = header;
  msg->detected = res.detected;
  msg->handedness = static_cast<std::uint8_t>(res.handedness);
  msg->score = res.score;
  msg->backend_name.assign(res.backend_name.data(), res.backend_name.size());
  msg->inference_ms = res.inference_ms;
  msg->pipeline_ms = res.pipeline_ms;
  for (size_t i = 0; i < 21; ++i) {
    msg->keypoints_3d[i].x = res.keypoints_3d[i].x;
    msg->keypoints_3d[i].y = res.keypoints_3d[i].y;
    msg->keypoints_3d[i].z = res.keypoints_3d[i].z;
    msg->keypoints_2d[i].x = res.keypoints_2d[i].x;
    msg->keypoints_2d[i].y = res.keypoints_2d[i].y;
    msg->keypoints_2d[i].z = 0.0;
  }
  pub_pose_->publish(std::move(msg));

  ++prof_count_;
  if (res.used_vk_pose) {
    ++prof_vk_pose_count_;
  }
  prof_pre_ms_ += res.preprocess_ms;
  prof_h2d_ms_ += res.h2d_copy_ms;
  prof_npu_ms_ += res.inference_ms;
  prof_post_ms_ += res.postprocess_ms;
  prof_total_ms_ += res.pipeline_ms;
  if (prof_count_ % 60 == 0) {
    const double n = 60.0;
    const std::uint64_t drops = input_adapter_ ? input_adapter_->dropped_frames() : 0;
    RCLCPP_INFO(
      this->get_logger(),
      "[profile:%.*s] n=%lu pre=%.2fms h2d=%.2fms npu=%.2fms post=%.2fms total=%.2fms vk_pose=%lu/60 drops=%lu",
      static_cast<int>(res.backend_name.size()),
      res.backend_name.data(),
      static_cast<unsigned long>(prof_count_),
      prof_pre_ms_ / n,
      prof_h2d_ms_ / n,
      prof_npu_ms_ / n,
      prof_post_ms_ / n,
      prof_total_ms_ / n,
      static_cast<unsigned long>(prof_vk_pose_count_),
      static_cast<unsigned long>(drops));
    prof_vk_pose_count_ = 0;
    prof_pre_ms_ = prof_h2d_ms_ = prof_npu_ms_ = prof_post_ms_ = prof_total_ms_ = 0.0;
  }
}

}  // namespace teleop_detection

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_detection::HandPoseNode)
