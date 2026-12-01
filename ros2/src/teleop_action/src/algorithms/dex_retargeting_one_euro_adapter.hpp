#ifndef TELEOP_ACTION__ALGORITHMS__DEX_RETARGETING_ONE_EURO_ADAPTER_HPP_
#define TELEOP_ACTION__ALGORITHMS__DEX_RETARGETING_ONE_EURO_ADAPTER_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "teleop_action/dex_retargeting_solver.hpp"
#include "teleop_action/retargeting_adapter.hpp"

namespace teleop_action
{

class DexRetargetingOneEuroAdapter final : public IRetargetingAdapter
{
public:
  DexRetargetingOneEuroAdapter() = default;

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
  static double smoothing_factor(double dt, double cutoff) noexcept;

  bool canonicalize_input_{true};
  double min_cutoff_{1.0};
  double beta_{1.5};
  double d_cutoff_{2.5};
  double velocity_deadzone_{2.0};
  double deadband_rad_{0.0};

  DexRetargetingSolver solver_;
  std::string config_stem_;

  bool filter_initialized_{false};
  std::int64_t last_stamp_ns_{0};
  double last_valid_dt_{1.0 / 30.0};
  std::vector<double> x_prev_;
  std::vector<double> dx_prev_;
  std::vector<double> out_prev_;
};

}  // namespace teleop_action

#endif  // TELEOP_ACTION__ALGORITHMS__DEX_RETARGETING_ONE_EURO_ADAPTER_HPP_
