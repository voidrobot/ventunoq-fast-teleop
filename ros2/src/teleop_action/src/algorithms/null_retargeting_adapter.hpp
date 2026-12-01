#ifndef TELEOP_ACTION__ALGORITHMS__NULL_RETARGETING_ADAPTER_HPP_
#define TELEOP_ACTION__ALGORITHMS__NULL_RETARGETING_ADAPTER_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "teleop_action/retargeting_adapter.hpp"

namespace teleop_action
{

class NullRetargetingAdapter final : public IRetargetingAdapter
{
public:
  NullRetargetingAdapter() = default;

  bool init(
    rclcpp::Node & node,
    const std::string & param_ns,
    std::vector<std::string> & io_joint_names) override;

  bool compute_target_joints(
    const teleop_interfaces::msg::HandPose3D & pose,
    std::vector<double> & out_positions,
    double * out_solve_ms = nullptr) override;

  void reset() override;
  std::string name() const override;

private:
  std::size_t joint_count_{0};
  std::vector<double> last_positions_;
};

}  // namespace teleop_action

#endif  // TELEOP_ACTION__ALGORITHMS__NULL_RETARGETING_ADAPTER_HPP_
