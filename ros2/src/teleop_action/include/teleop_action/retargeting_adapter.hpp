#ifndef TELEOP_ACTION__RETARGETING_ADAPTER_HPP_
#define TELEOP_ACTION__RETARGETING_ADAPTER_HPP_

#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "teleop_interfaces/msg/hand_pose3_d.hpp"

namespace teleop_action
{

class IRetargetingAdapter
{
public:
  virtual ~IRetargetingAdapter() = default;

  virtual bool init(
    rclcpp::Node & node,
    const std::string & param_ns,
    std::vector<std::string> & io_joint_names) = 0;

  virtual bool compute_target_joints(
    const teleop_interfaces::msg::HandPose3D & pose,
    std::vector<double> & out_positions,
    double * out_solve_ms = nullptr) = 0;

  virtual void reset() = 0;
  virtual std::string name() const = 0;
};

}  // namespace teleop_action

#endif  // TELEOP_ACTION__RETARGETING_ADAPTER_HPP_
