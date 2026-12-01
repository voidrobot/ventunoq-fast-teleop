// SPDX-License-Identifier: MIT
//
// C++17 port of dex-retargeting (https://github.com/dexsuite/dex-retargeting, v0.5.0)
// Original Python implementation: Copyright (c) 2023 Yuzhe Qin (MIT License)
// C++17 port and ROS 2 integration: Copyright (c) 2026 ventunoq-fast-teleop contributors
// See LICENSE.dex-retargeting in this package for the full upstream MIT license text.

#ifndef TELEOP_ACTION__DEX_RETARGETING_SOLVER_HPP_
#define TELEOP_ACTION__DEX_RETARGETING_SOLVER_HPP_

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

namespace teleop_action
{

enum class RetargetingType
{
  Vector,
  DexPilot,
};

struct RetargetingConfig
{
  RetargetingType type{RetargetingType::Vector};
  std::string urdf_path;
  std::vector<std::string> target_joint_names;
  std::vector<std::string> target_origin_link_names;
  std::vector<std::string> target_task_link_names;
  // For DexPilot configs
  std::string wrist_link_name;
  std::vector<std::string> finger_tip_link_names;
  // Pairs of (origin_human_idx, task_human_idx) into 21-keypoint MediaPipe hand
  std::vector<std::pair<int, int>> human_link_pairs;
  double scaling_factor{1.0};
  double low_pass_alpha{1.0};
  double huber_delta{0.02};
  double norm_delta{4e-3};
  double project_dist{0.03};
  double escape_dist{0.05};
  bool ignore_mimic_joint{false};
};

/**
 * Pure C++17 native port of dex-retargeting (v0.5.0) powered by Pinocchio + NLopt (LD_SLSQP).
 * Zero ROS 2 or Python runtime dependencies; supports Vector, DexPilot, Mimic joints, and LPFilter.
 */
class DexRetargetingSolver
{
public:
  DexRetargetingSolver();
  ~DexRetargetingSolver();

  DexRetargetingSolver(const DexRetargetingSolver &) = delete;
  DexRetargetingSolver & operator=(const DexRetargetingSolver &) = delete;

  // Load standard dex-retargeting YAML config and resolve urdf_path relative to robots_dir.
  bool init_from_yaml(const std::string & yaml_path, const std::string & robots_dir);

  // Retarget directly from 21x3 hand keypoints (in meters, MediaPipe 21-joint order).
  // Returns full Pinocchio DOF joint positions (matching dex-retargeting SeqRetargeting.retarget).
  std::vector<double> retarget_keypoints(
    const Eigen::Matrix<double, 21, 3> & keypoints_3d,
    double * out_solve_ms = nullptr);

  // Retarget from pre-computed reference vectors (M x 3) directly.
  std::vector<double> retarget_vectors(
    const Eigen::MatrixXd & ref_vectors,
    double * out_solve_ms = nullptr);

  void reset();
  void set_low_pass_alpha(double alpha);

  const std::vector<std::string> & dof_joint_names() const;
  const std::vector<std::string> & target_joint_names() const;
  const RetargetingConfig & config() const;
  std::size_t dof() const;

  // Align 21x3 hand keypoints into wrist-centered canonical MANO/MediaPipe frame.
  static Eigen::Matrix<double, 21, 3> canonicalize_hand(
    const Eigen::Matrix<double, 21, 3> & keypoints_3d,
    bool is_right_hand = true);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace teleop_action

#endif  // TELEOP_ACTION__DEX_RETARGETING_SOLVER_HPP_
