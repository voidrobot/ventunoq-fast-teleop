#ifndef TELEOP_ACTION__ALGORITHMS__DEX_RETARGETING_ADAPTER_HPP_
#define TELEOP_ACTION__ALGORITHMS__DEX_RETARGETING_ADAPTER_HPP_

#include <string>
#include <vector>

#include "teleop_action/dex_retargeting_solver.hpp"
#include "teleop_action/retargeting_adapter.hpp"

namespace teleop_action
{

class DexRetargetingAdapter final : public IRetargetingAdapter
{
public:
  DexRetargetingAdapter() = default;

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
  bool canonicalize_input_{true};
  DexRetargetingSolver solver_;
  std::string config_stem_;
};

}  // namespace teleop_action

#endif  // TELEOP_ACTION__ALGORITHMS__DEX_RETARGETING_ADAPTER_HPP_
