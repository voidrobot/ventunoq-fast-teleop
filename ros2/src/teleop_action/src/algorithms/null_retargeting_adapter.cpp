#include "algorithms/null_retargeting_adapter.hpp"

#include <algorithm>

namespace teleop_action
{

bool NullRetargetingAdapter::init(
  rclcpp::Node & /*node*/,
  const std::string & /*param_ns*/,
  std::vector<std::string> & io_joint_names)
{
  joint_count_ = io_joint_names.size();
  last_positions_.assign(joint_count_, 0.0);
  return true;
}

bool NullRetargetingAdapter::compute_target_joints(
  const teleop_interfaces::msg::HandPose3D & pose,
  std::vector<double> & out_positions,
  double * out_solve_ms)
{
  if (out_solve_ms) {
    *out_solve_ms = 0.0;
  }
  if (!pose.detected) {
    return false;
  }
  out_positions = last_positions_;
  return true;
}

void NullRetargetingAdapter::reset()
{
  std::fill(last_positions_.begin(), last_positions_.end(), 0.0);
}

std::string NullRetargetingAdapter::name() const
{
  return "null_placeholder";
}

}  // namespace teleop_action
