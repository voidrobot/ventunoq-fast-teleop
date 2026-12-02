#ifndef TELEOP_DETECTION__HAND_POSE_NODE_HPP_
#define TELEOP_DETECTION__HAND_POSE_NODE_HPP_

#include <atomic>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "teleop_detection/debug_overlay_publisher.hpp"
#include "teleop_detection/hand_pose_backend.hpp"
#include "teleop_detection/latency_stats_collector.hpp"
#include "teleop_interfaces/msg/hand_joint_targets.hpp"
#include "teleop_interfaces/msg/hand_pose3_d.hpp"

namespace teleop_detection
{

class IFrameInputAdapter;

class HandPoseNode : public rclcpp::Node
{
public:
  explicit HandPoseNode(const rclcpp::NodeOptions & options);
  ~HandPoseNode() override;

private:
  void publish_result(const std_msgs::msg::Header & header, const HandPoseResult & res);
  void on_joint_targets(teleop_interfaces::msg::HandJointTargets::ConstSharedPtr msg);
  void log_latency_summary() const;

  // State, publishers, and processing backends declared BEFORE subscriptions so
  // destruction tears down ROS 2 callbacks first (safe under MultiThreadedExecutor).
  bool enable_latency_stats_{true};
  bool prev_detected_{false};
  PoseLatencyCollector<4096> pose_latency_stats_;
  RtgtLatencyCollector<4096> rtgt_latency_stats_;

  std::atomic<double> last_retarget_e2e_ms_{std::numeric_limits<double>::quiet_NaN()};
  std::atomic<double> last_retarget_proc_ms_{std::numeric_limits<double>::quiet_NaN()};

  std::uint64_t prof_count_{0};
  std::uint64_t prof_vk_pose_count_{0};
  double prof_pre_ms_{0.0};
  double prof_h2d_ms_{0.0};
  double prof_npu_ms_{0.0};
  double prof_post_ms_{0.0};
  double prof_total_ms_{0.0};

  rclcpp::CallbackGroup::SharedPtr infer_cb_group_;
  rclcpp::CallbackGroup::SharedPtr telemetry_cb_group_;
  rclcpp::Publisher<teleop_interfaces::msg::HandPose3D>::SharedPtr pub_pose_;
  std::unique_ptr<DebugOverlayPublisher> debug_overlay_;
  std::unique_ptr<IHandPoseBackend> backend_;

  rclcpp::Subscription<teleop_interfaces::msg::HandJointTargets>::SharedPtr sub_targets_;
  std::unique_ptr<IFrameInputAdapter> input_adapter_;
};

}  // namespace teleop_detection

#endif  // TELEOP_DETECTION__HAND_POSE_NODE_HPP_
