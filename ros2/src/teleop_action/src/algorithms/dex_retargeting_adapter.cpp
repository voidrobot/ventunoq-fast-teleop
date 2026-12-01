#include "algorithms/dex_retargeting_adapter.hpp"

#include <filesystem>
#include <stdexcept>

#include <Eigen/Core>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace teleop_action
{

namespace
{
namespace fs = std::filesystem;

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
}  // namespace

bool DexRetargetingAdapter::init(
  rclcpp::Node & node,
  const std::string & param_ns,
  std::vector<std::string> & io_joint_names)
{
  const std::string canon_param = param_ns + ".canonicalize_input";
  if (!node.has_parameter(canon_param)) {
    canonicalize_input_ = node.declare_parameter<bool>(canon_param, true);
  } else {
    canonicalize_input_ = node.get_parameter(canon_param).as_bool();
  }

  const std::string hand_config = node.get_parameter("hand_config").as_string();
  const fs::path assets_dir =
    fs::path(ament_index_cpp::get_package_share_directory("teleop_action")) / "assets";
  const std::string robots_dir = (assets_dir / "robots").string();
  const std::string cfg_path = resolve_config_path(hand_config, assets_dir);

  if (!solver_.init_from_yaml(cfg_path, robots_dir)) {
    return false;
  }
  io_joint_names = solver_.dof_joint_names();
  config_stem_ = fs::path(cfg_path).stem().string();
  return true;
}

bool DexRetargetingAdapter::compute_target_joints(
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
  out_positions = solver_.retarget_keypoints(kpts, out_solve_ms);
  return !out_positions.empty();
}

void DexRetargetingAdapter::reset()
{
  solver_.reset();
}

std::string DexRetargetingAdapter::name() const
{
  return "dex_retargeting_cpp(" + config_stem_ + ")";
}

}  // namespace teleop_action
