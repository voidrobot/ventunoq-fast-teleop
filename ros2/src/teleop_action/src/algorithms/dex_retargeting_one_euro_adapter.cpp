#include "algorithms/dex_retargeting_one_euro_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

#include <Eigen/Core>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace teleop_action
{

namespace
{
namespace fs = std::filesystem;

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kDefaultDtSec = 1.0 / 30.0;
constexpr double kMinDtSec = 1e-4;
constexpr double kMaxGapSec = 0.5;

std::string resolve_config_path(const std::string & hand_config, const fs::path & assets_dir)
{
  fs::path p(hand_config);
  if (p.is_absolute() && fs::exists(p)) {
    return p.string();
  }
  fs::path in_configs = assets_dir / "configs" / hand_config;
  if (fs::exists(in_configs)) {
    return in_configs.string();
  }
  if (fs::exists(p)) {
    return p.string();
  }
  throw std::runtime_error(
    "Hand retargeting config not found: '" + hand_config +
    "' (checked " + in_configs.string() + ")");
}

template<typename T>
T declare_or_get(rclcpp::Node & node, const std::string & name, const T & default_val)
{
  if (!node.has_parameter(name)) {
    return node.declare_parameter<T>(name, default_val);
  }
  return node.get_parameter(name).get_value<T>();
}
}  // namespace

double DexRetargetingOneEuroAdapter::smoothing_factor(double dt, double cutoff) noexcept
{
  const double r = kTwoPi * cutoff * dt;
  return r / (r + 1.0);
}

bool DexRetargetingOneEuroAdapter::init(
  rclcpp::Node & node,
  const std::string & param_ns,
  std::vector<std::string> & io_joint_names)
{
  canonicalize_input_ = declare_or_get<bool>(node, param_ns + ".canonicalize_input", true);
  min_cutoff_ = declare_or_get<double>(node, param_ns + ".min_cutoff", 1.0);
  beta_ = declare_or_get<double>(node, param_ns + ".beta", 1.5);
  d_cutoff_ = declare_or_get<double>(node, param_ns + ".d_cutoff", 2.5);
  velocity_deadzone_ = declare_or_get<double>(node, param_ns + ".velocity_deadzone", 2.0);
  deadband_rad_ = declare_or_get<double>(node, param_ns + ".deadband_rad", 0.0);

  if (!std::isfinite(min_cutoff_) || min_cutoff_ <= 0.0) {
    throw std::invalid_argument(
      param_ns + ".min_cutoff must be > 0.0: " + std::to_string(min_cutoff_));
  }
  if (!std::isfinite(beta_) || beta_ < 0.0) {
    throw std::invalid_argument(
      param_ns + ".beta must be >= 0.0: " + std::to_string(beta_));
  }
  if (!std::isfinite(d_cutoff_) || d_cutoff_ <= 0.0) {
    throw std::invalid_argument(
      param_ns + ".d_cutoff must be > 0.0: " + std::to_string(d_cutoff_));
  }
  if (!std::isfinite(velocity_deadzone_) || velocity_deadzone_ < 0.0) {
    throw std::invalid_argument(
      param_ns + ".velocity_deadzone must be >= 0.0: " + std::to_string(velocity_deadzone_));
  }
  if (!std::isfinite(deadband_rad_) || deadband_rad_ < 0.0) {
    throw std::invalid_argument(
      param_ns + ".deadband_rad must be >= 0.0: " + std::to_string(deadband_rad_));
  }

  const std::string hand_config = node.get_parameter("hand_config").as_string();
  const fs::path assets_dir =
    fs::path(ament_index_cpp::get_package_share_directory("teleop_action")) / "assets";
  const std::string robots_dir = (assets_dir / "robots").string();
  const std::string cfg_path = resolve_config_path(hand_config, assets_dir);

  if (!solver_.init_from_yaml(cfg_path, robots_dir)) {
    return false;
  }
  // Bypass built-in fixed-alpha LPF so One-Euro Filter operates directly on raw IK output.
  solver_.set_low_pass_alpha(1.0);
  io_joint_names = solver_.dof_joint_names();
  config_stem_ = fs::path(cfg_path).stem().string();
  reset();
  return true;
}

bool DexRetargetingOneEuroAdapter::compute_target_joints(
  const teleop_interfaces::msg::HandPose3D & pose,
  std::vector<double> & out_positions,
  double * out_solve_ms)
{
  if (!pose.detected) {
    return false;
  }
  Eigen::Matrix<double, 21, 3> kpts;
  for (int i = 0; i < 21; ++i) {
    kpts(i, 0) = pose.keypoints_3d[static_cast<size_t>(i)].x;
    kpts(i, 1) = pose.keypoints_3d[static_cast<size_t>(i)].y;
    kpts(i, 2) = pose.keypoints_3d[static_cast<size_t>(i)].z;
  }
  if (!kpts.allFinite()) {
    return false;
  }
  if (canonicalize_input_) {
    const bool is_right =
      (pose.handedness != teleop_interfaces::msg::HandPose3D::HANDEDNESS_LEFT);
    kpts = DexRetargetingSolver::canonicalize_hand(kpts, is_right);
  }

  const std::vector<double> raw = solver_.retarget_keypoints(kpts, out_solve_ms);
  if (raw.empty()) {
    return false;
  }

  const std::int64_t stamp_ns =
    static_cast<std::int64_t>(pose.header.stamp.sec) * 1000000000LL +
    static_cast<std::int64_t>(pose.header.stamp.nanosec);

  const std::size_t n = raw.size();
  double dt = last_valid_dt_;
  bool need_init = !filter_initialized_ || x_prev_.size() != n;
  if (!need_init && stamp_ns > 0 && last_stamp_ns_ > 0) {
    const double raw_dt = static_cast<double>(stamp_ns - last_stamp_ns_) * 1e-9;
    if (raw_dt > kMaxGapSec) {
      need_init = true;
    } else if (raw_dt >= kMinDtSec) {
      dt = raw_dt;
      last_valid_dt_ = raw_dt;
    }
  }

  if (need_init) {
    x_prev_ = raw;
    dx_prev_.assign(n, 0.0);
    out_prev_ = raw;
    last_stamp_ns_ = stamp_ns;
    last_valid_dt_ = kDefaultDtSec;
    filter_initialized_ = true;
    out_positions = raw;
    return true;
  }

  if (stamp_ns > last_stamp_ns_) {
    last_stamp_ns_ = stamp_ns;
  }

  out_positions.resize(n);
  const double alpha_d = smoothing_factor(dt, d_cutoff_);
  for (std::size_t i = 0; i < n; ++i) {
    const double dx = (raw[i] - x_prev_[i]) / dt;
    const double edx = alpha_d * dx + (1.0 - alpha_d) * dx_prev_[i];
    const double eff_v = std::max(0.0, std::fabs(edx) - velocity_deadzone_);
    const double cutoff = min_cutoff_ + beta_ * eff_v;
    const double alpha_x = smoothing_factor(dt, cutoff);
    const double x_hat = alpha_x * raw[i] + (1.0 - alpha_x) * x_prev_[i];
    x_prev_[i] = x_hat;
    dx_prev_[i] = edx;
    if (deadband_rad_ > 0.0) {
      if (std::fabs(x_hat - out_prev_[i]) >= deadband_rad_) {
        out_prev_[i] = x_hat;
      }
      out_positions[i] = out_prev_[i];
    } else {
      out_prev_[i] = x_hat;
      out_positions[i] = x_hat;
    }
  }
  return true;
}

void DexRetargetingOneEuroAdapter::reset()
{
  solver_.reset();
  filter_initialized_ = false;
  last_stamp_ns_ = 0;
  last_valid_dt_ = kDefaultDtSec;
  x_prev_.clear();
  dx_prev_.clear();
  out_prev_.clear();
}

std::string DexRetargetingOneEuroAdapter::name() const
{
  return "dex_retargeting_one_euro(" + config_stem_ + ")";
}

}  // namespace teleop_action
