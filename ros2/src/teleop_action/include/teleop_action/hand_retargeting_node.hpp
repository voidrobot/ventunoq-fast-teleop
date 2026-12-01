#ifndef TELEOP_ACTION__HAND_RETARGETING_NODE_HPP_
#define TELEOP_ACTION__HAND_RETARGETING_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "teleop_action/retargeting_adapter.hpp"
#include "teleop_interfaces/msg/hand_joint_targets.hpp"
#include "teleop_interfaces/msg/hand_pose3_d.hpp"

namespace teleop_action
{

class HandRetargetingNode : public rclcpp::Node
{
public:
  explicit HandRetargetingNode(const rclcpp::NodeOptions & options);

private:
  void on_hand_pose(teleop_interfaces::msg::HandPose3D::ConstSharedPtr msg);

  std::string pose_topic_;
  std::string target_topic_;
  std::string hand_config_;
  std::vector<std::string> joint_names_;

  rclcpp::CallbackGroup::SharedPtr action_cb_group_;
  std::unique_ptr<IRetargetingAdapter> adapter_;
  rclcpp::Publisher<teleop_interfaces::msg::HandJointTargets>::SharedPtr pub_targets_;
  rclcpp::Subscription<teleop_interfaces::msg::HandPose3D>::SharedPtr sub_pose_;

  std::uint64_t rx_count_{0};
  std::uint64_t det_count_{0};
  std::uint64_t window_count_{0};
  std::uint64_t window_det_count_{0};
  double window_pipe_ms_sum_{0.0};
  double window_retarget_ms_sum_{0.0};
  std::chrono::steady_clock::time_point last_log_time_;
  std::chrono::steady_clock::time_point last_det_time_;
  bool has_prev_det_{false};
};

}  // namespace teleop_action

#endif  // TELEOP_ACTION__HAND_RETARGETING_NODE_HPP_
