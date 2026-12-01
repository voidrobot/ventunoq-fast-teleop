#include "teleop_action/hand_retargeting_node.hpp"

#include <stdexcept>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"
#include "teleop_action/retargeting_factory.hpp"

namespace teleop_action
{

HandRetargetingNode::HandRetargetingNode(const rclcpp::NodeOptions & options)
: Node("hand_retargeting_node", options),
  last_log_time_(std::chrono::steady_clock::now())
{
  pose_topic_ = this->declare_parameter<std::string>("pose_topic", "hand_pose_3d");
  target_topic_ = this->declare_parameter<std::string>("target_topic", "hand_joint_targets");
  const auto adapter_type =
    this->declare_parameter<std::string>("retargeting_adapter", "dex_retargeting_one_euro");
  hand_config_ = this->declare_parameter<std::string>("hand_config", "schunk_svh_hand_right.yml");
  joint_names_ = this->declare_parameter<std::vector<std::string>>(
    "joint_names",
    std::vector<std::string>{
      "thumb_cmc", "thumb_mcp", "thumb_ip",
      "index_mcp", "index_pip", "index_dip",
      "middle_mcp", "middle_pip", "middle_dip",
      "ring_mcp", "ring_pip", "ring_dip",
      "pinky_mcp", "pinky_pip", "pinky_dip"
    });

  adapter_ = create_retargeting_adapter(adapter_type);
  if (!adapter_->init(*this, adapter_type, joint_names_)) {
    throw std::runtime_error("Failed to initialize retargeting adapter: " + adapter_type);
  }

  action_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = action_cb_group_;

  auto qos = rclcpp::SensorDataQoS().keep_last(4).reliable();
  pub_targets_ = this->create_publisher<teleop_interfaces::msg::HandJointTargets>(
    target_topic_, qos);
  sub_pose_ = this->create_subscription<teleop_interfaces::msg::HandPose3D>(
    pose_topic_, qos,
    std::bind(&HandRetargetingNode::on_hand_pose, this, std::placeholders::_1),
    sub_opts);

  RCLCPP_INFO(
    this->get_logger(),
    "HandRetargetingNode initialized (adapter=%s, hand_config=%s, sub=%s, pub=%s, joints=%zu)",
    adapter_->name().c_str(),
    hand_config_.c_str(),
    pose_topic_.c_str(),
    target_topic_.c_str(),
    joint_names_.size());
}

void HandRetargetingNode::on_hand_pose(teleop_interfaces::msg::HandPose3D::ConstSharedPtr msg)
{
  const auto now = std::chrono::steady_clock::now();
  ++rx_count_;
  ++window_count_;
  window_pipe_ms_sum_ += static_cast<double>(msg->pipeline_ms);

  if (msg->detected) {
    if (has_prev_det_ &&
      std::chrono::duration<double>(now - last_det_time_).count() >= 1.0)
    {
      adapter_->reset();
    }
    std::vector<double> positions;
    double solve_ms = 0.0;
    if (adapter_->compute_target_joints(*msg, positions, &solve_ms)) {
      ++det_count_;
      ++window_det_count_;
      window_retarget_ms_sum_ += solve_ms;
      last_det_time_ = now;
      has_prev_det_ = true;
      auto out = std::make_unique<teleop_interfaces::msg::HandJointTargets>();
      out->header = msg->header;
      out->hand_config = hand_config_;
      out->joint_names = joint_names_;
      out->positions = std::move(positions);
      out->vision_ms = msg->pipeline_ms;
      out->retarget_ms = static_cast<float>(solve_ms);
      pub_targets_->publish(std::move(out));
    }
  }

  const double elapsed_s =
    std::chrono::duration<double>(now - last_log_time_).count();
  if (elapsed_s >= 2.0) {
    const double fps = static_cast<double>(window_count_) / elapsed_s;
    const double avg_pipe_ms =
      window_count_ > 0 ? (window_pipe_ms_sum_ / static_cast<double>(window_count_)) : 0.0;
    const double avg_ret_ms =
      window_det_count_ > 0
      ? (window_retarget_ms_sum_ / static_cast<double>(window_det_count_))
      : 0.0;
    RCLCPP_INFO(
      this->get_logger(),
      "[%s] rx=%lu det=%lu (%.1f FPS, avg_vision=%.2f ms, avg_retarget=%.2f ms, total=%.2f ms)",
      msg->backend_name.c_str(),
      static_cast<unsigned long>(rx_count_),
      static_cast<unsigned long>(det_count_),
      fps, avg_pipe_ms, avg_ret_ms, avg_pipe_ms + avg_ret_ms);
    last_log_time_ = now;
    window_count_ = 0;
    window_det_count_ = 0;
    window_pipe_ms_sum_ = 0.0;
    window_retarget_ms_sum_ = 0.0;
  }
}

}  // namespace teleop_action

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_action::HandRetargetingNode)
