// SPDX-License-Identifier: MIT
//
// C++17 port of dex-retargeting (https://github.com/dexsuite/dex-retargeting, v0.5.0)
// Original Python implementation: Copyright (c) 2023 Yuzhe Qin (MIT License)
// C++17 port and ROS 2 integration: Copyright (c) 2026 ventunoq-fast-teleop contributors
// See LICENSE.dex-retargeting in this package for the full upstream MIT license text.

#include "teleop_action/dex_retargeting_solver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <nlopt.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <urdf_parser/urdf_parser.h>
#include <yaml-cpp/yaml.h>

namespace teleop_action
{

namespace
{

namespace fs = std::filesystem;

struct MimicSpec
{
  int pin_source_idx{-1};
  int pin_mimic_idx{-1};
  int target_source_idx{-1};
  double multiplier{1.0};
  double offset{0.0};
};

// SmoothL1Loss(beta) for scalar distance d >= 0, returning (loss, d(loss)/d(vec))
inline double smooth_l1_and_grad(
  const Eigen::Vector3d & diff,
  double beta,
  double weight,
  Eigen::Vector3d & out_grad)
{
  const double d = diff.norm();
  if (d < beta) {
    out_grad = (weight / beta) * diff;
    return weight * (0.5 * d * d / beta);
  }
  out_grad = (weight / d) * diff;
  return weight * (d - 0.5 * beta);
}

void generate_dexpilot_indices(
  int num_fingers,
  std::vector<int> & origin_idx,
  std::vector<int> & task_idx)
{
  origin_idx.clear();
  task_idx.clear();
  for (int i = 1; i < num_fingers; ++i) {
    for (int j = i + 1; j <= num_fingers; ++j) {
      origin_idx.push_back(j);
      task_idx.push_back(i);
    }
  }
  for (int i = 1; i <= num_fingers; ++i) {
    origin_idx.push_back(0);
    task_idx.push_back(i);
  }
}

}  // namespace

struct DexRetargetingSolver::Impl
{
  RetargetingConfig cfg;
  pinocchio::Model model;
  pinocchio::Data data;

  std::vector<std::string> dof_joint_names;
  std::vector<int> idx_pin2target;
  std::vector<MimicSpec> mimics;

  Eigen::VectorXd target_lower;
  Eigen::VectorXd target_upper;
  Eigen::VectorXd last_qpos;

  // Unique link frames for FK/Jacobian caching
  std::vector<pinocchio::FrameIndex> computed_frame_ids;
  std::vector<int> vec_origin_local_idx;
  std::vector<int> vec_task_local_idx;

  // DexPilot projection cache
  int num_fingers{0};
  std::vector<bool> projected;
  std::vector<int> s2_origin;
  std::vector<int> s2_task;
  std::vector<double> projected_dist;
  double eta1{1e-4};
  double eta2{3e-2};

  // LPFilter state
  bool lpf_initialized{false};
  Eigen::VectorXd lpf_state;

  // Pre-allocated scratch buffers for zero-allocation NLopt callbacks
  Eigen::VectorXd qpos_scratch;
  Eigen::MatrixXd J6_scratch;
  Eigen::RowVectorXd g_pin_scratch;
  Eigen::VectorXd dists_scratch;
  std::vector<double> x_scratch;
  Eigen::VectorXd robot_qpos_scratch;
  Eigen::MatrixXd ref_vecs_scratch;
  std::vector<Eigen::Vector3d> body_pos_scratch;
  std::vector<Eigen::Vector3d> grad_pos_scratch;
  Eigen::MatrixXd target_vec_cur;
  Eigen::VectorXd weights_cur;
  Eigen::VectorXd last_qpos_cur;
  std::unique_ptr<nlopt::opt> opt;

  static double nlopt_objective(
    const std::vector<double> & x,
    std::vector<double> & grad,
    void * f_data)
  {
    auto * self = static_cast<Impl *>(f_data);
    return self->eval_objective(x, grad);
  }

  double eval_objective(const std::vector<double> & x, std::vector<double> & grad)
  {
    const int n_target = static_cast<int>(idx_pin2target.size());
    qpos_scratch.setZero();
    for (int i = 0; i < n_target; ++i) {
      qpos_scratch[idx_pin2target[i]] = x[static_cast<size_t>(i)];
    }
    for (const auto & m : mimics) {
      qpos_scratch[m.pin_mimic_idx] =
        qpos_scratch[m.pin_source_idx] * m.multiplier + m.offset;
    }

    pinocchio::forwardKinematics(model, data, qpos_scratch);
    const size_t n_links = computed_frame_ids.size();
    for (size_t i = 0; i < n_links; ++i) {
      pinocchio::updateFramePlacement(model, data, computed_frame_ids[i]);
      body_pos_scratch[i] = data.oMf[computed_frame_ids[i]].translation();
      grad_pos_scratch[i].setZero();
    }

    const int n_vecs = static_cast<int>(vec_origin_local_idx.size());
    double total_loss = 0.0;
    for (int i = 0; i < n_vecs; ++i) {
      const int oi = vec_origin_local_idx[i];
      const int ti = vec_task_local_idx[i];
      const Eigen::Vector3d robot_vec = body_pos_scratch[ti] - body_pos_scratch[oi];
      const Eigen::Vector3d diff = robot_vec - target_vec_cur.row(i).transpose();
      Eigen::Vector3d g_vec;
      total_loss += smooth_l1_and_grad(diff, cfg.huber_delta, weights_cur[i], g_vec);
      grad_pos_scratch[ti] += g_vec;
      grad_pos_scratch[oi] -= g_vec;
    }

    for (int j = 0; j < n_target; ++j) {
      const double dq = x[static_cast<size_t>(j)] - last_qpos_cur[j];
      total_loss += cfg.norm_delta * dq * dq;
    }

    if (!grad.empty()) {
      pinocchio::computeJointJacobians(model, data, qpos_scratch);
      std::fill(grad.begin(), grad.end(), 0.0);

      for (size_t i = 0; i < n_links; ++i) {
        if (grad_pos_scratch[i].isZero(0.0)) {
          continue;
        }
        J6_scratch.setZero();
        pinocchio::getFrameJacobian(
          model, data, computed_frame_ids[i], pinocchio::LOCAL_WORLD_ALIGNED, J6_scratch);
        // 1x3 * 3xnv -> 1xnv gradient contribution (zero-allocation)
        g_pin_scratch.noalias() = grad_pos_scratch[i].transpose() * J6_scratch.topRows<3>();

        for (int j = 0; j < n_target; ++j) {
          grad[static_cast<size_t>(j)] += g_pin_scratch[idx_pin2target[j]];
        }
        for (const auto & m : mimics) {
          grad[static_cast<size_t>(m.target_source_idx)] +=
            g_pin_scratch[m.pin_mimic_idx] * m.multiplier;
        }
      }

      for (int j = 0; j < n_target; ++j) {
        grad[static_cast<size_t>(j)] +=
          2.0 * cfg.norm_delta * (x[static_cast<size_t>(j)] - last_qpos_cur[j]);
      }
    }

    return total_loss;
  }

  void init_from_yaml(const std::string & yaml_path, const std::string & robots_dir)
  {
    YAML::Node root = YAML::LoadFile(yaml_path);
    YAML::Node node = root["retargeting"] ? root["retargeting"] : root;

    std::string type_str = node["type"] ? node["type"].as<std::string>() : "vector";
    std::string type_lower = type_str;
    std::transform(
      type_lower.begin(), type_lower.end(), type_lower.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (type_lower == "vector") {
      cfg.type = RetargetingType::Vector;
      cfg.huber_delta = 0.02;
    } else if (type_lower == "dexpilot") {
      cfg.type = RetargetingType::DexPilot;
      cfg.huber_delta = 0.03;
    } else {
      throw std::invalid_argument("Unsupported retargeting type in YAML: " + type_str);
    }

    const std::string rel_urdf = node["urdf_path"].as<std::string>();
    fs::path urdf_p(rel_urdf);
    if (!urdf_p.is_absolute()) {
      urdf_p = fs::path(robots_dir) / urdf_p;
    }
    if (!fs::exists(urdf_p)) {
      throw std::runtime_error("URDF not found: " + urdf_p.string());
    }
    cfg.urdf_path = urdf_p.string();
    cfg.scaling_factor = node["scaling_factor"] ? node["scaling_factor"].as<double>() : 1.0;
    cfg.low_pass_alpha = node["low_pass_alpha"] ? node["low_pass_alpha"].as<double>() : 1.0;
    cfg.norm_delta = node["normal_delta"] ? node["normal_delta"].as<double>() : 4e-3;
    if (node["huber_delta"]) {
      cfg.huber_delta = node["huber_delta"].as<double>();
    }
    cfg.project_dist = node["project_dist"] ? node["project_dist"].as<double>() : 0.03;
    cfg.escape_dist = node["escape_dist"] ? node["escape_dist"].as<double>() : 0.05;
    cfg.ignore_mimic_joint =
      node["ignore_mimic_joint"] ? node["ignore_mimic_joint"].as<bool>() : false;

    if (!std::isfinite(cfg.low_pass_alpha) || cfg.low_pass_alpha <= 0.0 ||
      cfg.low_pass_alpha > 1.0)
    {
      throw std::invalid_argument(
        "low_pass_alpha must be in (0.0, 1.0]: " + std::to_string(cfg.low_pass_alpha));
    }
    if (!std::isfinite(cfg.huber_delta) || cfg.huber_delta <= 0.0) {
      throw std::invalid_argument(
        "huber_delta must be > 0.0: " + std::to_string(cfg.huber_delta));
    }
    if (!std::isfinite(cfg.norm_delta) || cfg.norm_delta < 0.0) {
      throw std::invalid_argument(
        "normal_delta must be >= 0.0: " + std::to_string(cfg.norm_delta));
    }
    if (!std::isfinite(cfg.project_dist) || cfg.project_dist <= 0.0 ||
      !std::isfinite(cfg.escape_dist) || cfg.escape_dist < cfg.project_dist)
    {
      throw std::invalid_argument(
        "Invalid DexPilot distances (require 0 < project_dist <= escape_dist)");
    }

    // Build Pinocchio model from URDF (kinematic tree only; visual meshes not loaded)
    pinocchio::urdf::buildModel(cfg.urdf_path, model);
    data = pinocchio::Data(model);
    if (model.nv != model.nq) {
      throw std::runtime_error("DexRetargetingSolver: unsupported special joints (nv != nq)");
    }

    dof_joint_names.clear();
    for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(model.njoints); ++j) {
      if (model.nqs[j] > 0) {
        if (model.nqs[j] != 1 || model.nvs[j] != 1) {
          throw std::runtime_error(
            "DexRetargetingSolver: multi-DOF joint not supported: " + model.names[j]);
        }
        dof_joint_names.push_back(model.names[j]);
      }
    }
    auto find_joint_idx = [&](const std::string & jname) -> int {
      auto it = std::find(dof_joint_names.begin(), dof_joint_names.end(), jname);
      if (it == dof_joint_names.end()) {
        throw std::invalid_argument("Joint not found in URDF: " + jname);
      }
      return static_cast<int>(std::distance(dof_joint_names.begin(), it));
    };

    // Parse URDF <mimic> tags via urdfdom
    std::vector<std::tuple<std::string, std::string, double, double>> raw_mimics;
    std::unordered_set<std::string> mimic_set;
    if (!cfg.ignore_mimic_joint) {
      auto urdf_model = urdf::parseURDFFile(cfg.urdf_path);
      if (urdf_model) {
        for (const auto & kv : urdf_model->joints_) {
          const auto & jnt = kv.second;
          if (jnt && jnt->mimic) {
            raw_mimics.emplace_back(
              jnt->mimic->joint_name, jnt->name, jnt->mimic->multiplier, jnt->mimic->offset);
            mimic_set.insert(jnt->name);
          }
        }
      }
    }

    cfg.target_joint_names.clear();
    if (node["target_joint_names"] && node["target_joint_names"].IsSequence()) {
      for (const auto & item : node["target_joint_names"]) {
        cfg.target_joint_names.push_back(item.as<std::string>());
      }
    } else {
      for (const auto & jn : dof_joint_names) {
        if (mimic_set.find(jn) == mimic_set.end()) {
          cfg.target_joint_names.push_back(jn);
        }
      }
    }

    idx_pin2target.clear();
    for (const auto & jn : cfg.target_joint_names) {
      idx_pin2target.push_back(find_joint_idx(jn));
    }

    mimics.clear();
    for (const auto & [src_name, mim_name, mult, off] : raw_mimics) {
      auto it_t = std::find(cfg.target_joint_names.begin(), cfg.target_joint_names.end(), src_name);
      if (it_t == cfg.target_joint_names.end()) {
        continue;
      }
      MimicSpec ms;
      ms.pin_source_idx = find_joint_idx(src_name);
      ms.pin_mimic_idx = find_joint_idx(mim_name);
      ms.target_source_idx = static_cast<int>(std::distance(cfg.target_joint_names.begin(), it_t));
      ms.multiplier = mult;
      ms.offset = off;
      mimics.push_back(ms);
    }

    // Parse links & human indices
    cfg.target_origin_link_names.clear();
    cfg.target_task_link_names.clear();
    cfg.human_link_pairs.clear();

    if (cfg.type == RetargetingType::Vector) {
      for (const auto & s : node["target_origin_link_names"]) {
        cfg.target_origin_link_names.push_back(s.as<std::string>());
      }
      for (const auto & s : node["target_task_link_names"]) {
        cfg.target_task_link_names.push_back(s.as<std::string>());
      }
      const auto hidx = node["target_link_human_indices"];
      if (!hidx || hidx.size() != 2) {
        throw std::invalid_argument("Vector YAML requires 2xN target_link_human_indices");
      }
      const size_t n_vecs = hidx[0].size();
      if (n_vecs == 0 || hidx[1].size() != n_vecs ||
        cfg.target_origin_link_names.size() != n_vecs ||
        cfg.target_task_link_names.size() != n_vecs)
      {
        throw std::invalid_argument(
          "Vector YAML link/index sequence length mismatch or empty");
      }
      for (size_t i = 0; i < n_vecs; ++i) {
        const int oi = hidx[0][i].as<int>();
        const int ti = hidx[1][i].as<int>();
        if (oi < 0 || oi >= 21 || ti < 0 || ti >= 21) {
          throw std::invalid_argument("Human keypoint index out of range [0, 20]");
        }
        cfg.human_link_pairs.emplace_back(oi, ti);
      }
    } else {
      cfg.wrist_link_name = node["wrist_link_name"].as<std::string>();
      cfg.finger_tip_link_names.clear();
      for (const auto & s : node["finger_tip_link_names"]) {
        cfg.finger_tip_link_names.push_back(s.as<std::string>());
      }
      num_fingers = static_cast<int>(cfg.finger_tip_link_names.size());
      if (num_fingers < 2 || num_fingers > 5) {
        throw std::invalid_argument(
          "DexPilot requires 2..5 finger_tip_link_names, got " + std::to_string(num_fingers));
      }
      std::vector<int> orig_i, task_i;
      generate_dexpilot_indices(num_fingers, orig_i, task_i);

      std::vector<std::string> all_names;
      all_names.push_back(cfg.wrist_link_name);
      all_names.insert(
        all_names.end(), cfg.finger_tip_link_names.begin(), cfg.finger_tip_link_names.end());
      for (size_t k = 0; k < orig_i.size(); ++k) {
        cfg.target_origin_link_names.push_back(all_names[static_cast<size_t>(orig_i[k])]);
        cfg.target_task_link_names.push_back(all_names[static_cast<size_t>(task_i[k])]);
        cfg.human_link_pairs.emplace_back(orig_i[k] * 4, task_i[k] * 4);
      }

      // DexPilot projection cache
      const int len_proj = num_fingers * (num_fingers - 1) / 2;
      projected.assign(static_cast<size_t>(len_proj), false);
      s2_origin.clear();
      s2_task.clear();
      for (int i = 0; i < num_fingers - 2; ++i) {
        for (int j = i + 1; j < num_fingers - 1; ++j) {
          s2_origin.push_back(j);
          s2_task.push_back(i);
        }
      }
      projected_dist.clear();
      for (int i = 0; i < num_fingers - 1; ++i) {
        projected_dist.push_back(eta1);
      }
      for (int i = 0; i < (num_fingers - 1) * (num_fingers - 2) / 2; ++i) {
        projected_dist.push_back(eta2);
      }
    }

    // Build unique link cache
    std::unordered_map<std::string, int> link_to_local;
    computed_frame_ids.clear();
    auto get_or_add_link = [&](const std::string & lname) -> int {
      auto it = link_to_local.find(lname);
      if (it != link_to_local.end()) {
        return it->second;
      }
      if (!model.existBodyName(lname)) {
        throw std::invalid_argument("Link not found in URDF: " + lname);
      }
      const pinocchio::FrameIndex fid = model.getFrameId(lname, pinocchio::BODY);
      const int idx = static_cast<int>(computed_frame_ids.size());
      computed_frame_ids.push_back(fid);
      link_to_local[lname] = idx;
      return idx;
    };

    vec_origin_local_idx.clear();
    vec_task_local_idx.clear();
    for (size_t i = 0; i < cfg.target_origin_link_names.size(); ++i) {
      vec_origin_local_idx.push_back(get_or_add_link(cfg.target_origin_link_names[i]));
      vec_task_local_idx.push_back(get_or_add_link(cfg.target_task_link_names[i]));
    }

    // Joint limits & NLopt setup
    const Eigen::VectorXd & lower_bounds = model.lowerPositionLimit;
    const Eigen::VectorXd & upper_bounds = model.upperPositionLimit;
    const size_t opt_dof = idx_pin2target.size();
    if (opt_dof == 0) {
      throw std::invalid_argument("DexRetargetingSolver: no target joints configured");
    }
    target_lower.resize(static_cast<Eigen::Index>(opt_dof));
    target_upper.resize(static_cast<Eigen::Index>(opt_dof));
    std::vector<double> lb(opt_dof), ub(opt_dof);
    constexpr double kEps = 1e-3;
    for (size_t i = 0; i < opt_dof; ++i) {
      target_lower[static_cast<Eigen::Index>(i)] = lower_bounds[idx_pin2target[i]];
      target_upper[static_cast<Eigen::Index>(i)] = upper_bounds[idx_pin2target[i]];
      lb[i] = target_lower[static_cast<Eigen::Index>(i)] - kEps;
      ub[i] = target_upper[static_cast<Eigen::Index>(i)] + kEps;
    }

    opt = std::make_unique<nlopt::opt>(nlopt::LD_SLSQP, static_cast<unsigned int>(opt_dof));
    opt->set_lower_bounds(lb);
    opt->set_upper_bounds(ub);
    opt->set_ftol_abs(1e-6);
    opt->set_maxeval(200);
    opt->set_min_objective(&Impl::nlopt_objective, this);

    // Pre-allocate scratch buffers
    const int n_vecs = static_cast<int>(vec_origin_local_idx.size());
    qpos_scratch = Eigen::VectorXd::Zero(model.nq);
    J6_scratch = Eigen::MatrixXd::Zero(6, model.nv);
    g_pin_scratch = Eigen::RowVectorXd::Zero(model.nv);
    dists_scratch = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(projected.size()));
    x_scratch.assign(opt_dof, 0.0);
    robot_qpos_scratch = Eigen::VectorXd::Zero(model.nq);
    ref_vecs_scratch = Eigen::MatrixXd::Zero(n_vecs, 3);
    target_vec_cur = Eigen::MatrixXd::Zero(n_vecs, 3);
    weights_cur = Eigen::VectorXd::Constant(n_vecs, 1.0 / static_cast<double>(n_vecs));
    last_qpos_cur = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(opt_dof));
    body_pos_scratch.resize(computed_frame_ids.size(), Eigen::Vector3d::Zero());
    grad_pos_scratch.resize(computed_frame_ids.size(), Eigen::Vector3d::Zero());
    lpf_state = Eigen::VectorXd::Zero(model.nq);

    reset();
  }

  void reset()
  {
    last_qpos = 0.5 * (target_lower + target_upper);
    lpf_initialized = false;
    lpf_state.setZero();
    std::fill(projected.begin(), projected.end(), false);
  }

  std::vector<double> solve_vectors(const Eigen::MatrixXd & ref_vectors, double * out_solve_ms)
  {
    if (!opt) {
      throw std::logic_error("DexRetargetingSolver: not initialized (call init_from_yaml first)");
    }
    const int n_vecs = static_cast<int>(ref_vectors.rows());
    if (n_vecs <= 0 || ref_vectors.cols() != 3 ||
      n_vecs != static_cast<int>(vec_origin_local_idx.size()))
    {
      throw std::invalid_argument("DexRetargetingSolver: ref_vectors shape mismatch");
    }

    const auto t0 = std::chrono::steady_clock::now();

    if (cfg.type == RetargetingType::Vector) {
      target_vec_cur.noalias() = ref_vectors * cfg.scaling_factor;
    } else {
      const int len_proj = static_cast<int>(projected.size());
      const int len_s2 = static_cast<int>(s2_task.size());
      const int len_s1 = len_proj - len_s2;

      for (int i = 0; i < len_proj; ++i) {
        dists_scratch[i] = ref_vectors.row(i).norm();
      }
      for (int i = 0; i < len_s1; ++i) {
        if (dists_scratch[i] < cfg.project_dist) {
          projected[static_cast<size_t>(i)] = true;
        } else if (dists_scratch[i] > cfg.escape_dist) {
          projected[static_cast<size_t>(i)] = false;
        }
      }
      for (int i = 0; i < len_s2; ++i) {
        const bool both =
          projected[static_cast<size_t>(s2_origin[static_cast<size_t>(i)])] &&
          projected[static_cast<size_t>(s2_task[static_cast<size_t>(i)])];
        projected[static_cast<size_t>(len_s1 + i)] =
          both && (dists_scratch[len_s1 + i] <= cfg.project_dist);
      }

      const double inv_n = 1.0 / static_cast<double>(n_vecs);
      for (int i = 0; i < len_proj; ++i) {
        const double hw = (i < len_s1) ? 200.0 : 400.0;
        weights_cur[i] = (projected[static_cast<size_t>(i)] ? hw : 1.0) * inv_n;
        if (projected[static_cast<size_t>(i)]) {
          const Eigen::RowVector3d dir = ref_vectors.row(i) / (dists_scratch[i] + 1e-6);
          target_vec_cur.row(i) = dir * projected_dist[static_cast<size_t>(i)];
        } else {
          target_vec_cur.row(i) = ref_vectors.row(i) * cfg.scaling_factor;
        }
      }
      const double wrist_w = static_cast<double>(len_proj + num_fingers) * inv_n;
      for (int i = len_proj; i < n_vecs; ++i) {
        weights_cur[i] = wrist_w;
        target_vec_cur.row(i) = ref_vectors.row(i) * cfg.scaling_factor;
      }
    }

    const size_t opt_dof = idx_pin2target.size();
    for (size_t i = 0; i < opt_dof; ++i) {
      const double clamped = std::clamp(
        last_qpos[static_cast<Eigen::Index>(i)],
        target_lower[static_cast<Eigen::Index>(i)],
        target_upper[static_cast<Eigen::Index>(i)]);
      last_qpos_cur[static_cast<Eigen::Index>(i)] = clamped;
      x_scratch[i] = clamped;
    }

    double min_val = 0.0;
    try {
      opt->optimize(x_scratch, min_val);
    } catch (const nlopt::roundoff_limited &) {
      // Retain the converged iterate if finite and within bounds.
      bool ok = true;
      for (size_t i = 0; i < opt_dof; ++i) {
        if (!std::isfinite(x_scratch[i])) {
          ok = false;
          break;
        }
        x_scratch[i] = std::clamp(
          x_scratch[i],
          target_lower[static_cast<Eigen::Index>(i)],
          target_upper[static_cast<Eigen::Index>(i)]);
      }
      if (!ok) {
        for (size_t i = 0; i < opt_dof; ++i) {
          x_scratch[i] = last_qpos_cur[static_cast<Eigen::Index>(i)];
        }
      }
    } catch (const std::exception &) {
      for (size_t i = 0; i < opt_dof; ++i) {
        x_scratch[i] = last_qpos_cur[static_cast<Eigen::Index>(i)];
      }
    }

    for (size_t i = 0; i < opt_dof; ++i) {
      last_qpos[static_cast<Eigen::Index>(i)] = x_scratch[i];
    }

    robot_qpos_scratch.setZero();
    for (size_t i = 0; i < opt_dof; ++i) {
      robot_qpos_scratch[idx_pin2target[i]] = x_scratch[i];
    }
    for (const auto & m : mimics) {
      robot_qpos_scratch[m.pin_mimic_idx] =
        robot_qpos_scratch[m.pin_source_idx] * m.multiplier + m.offset;
    }

    if (cfg.low_pass_alpha < 1.0) {
      if (!lpf_initialized) {
        lpf_state = robot_qpos_scratch;
        lpf_initialized = true;
      } else {
        lpf_state = cfg.low_pass_alpha * robot_qpos_scratch + (1.0 - cfg.low_pass_alpha) * lpf_state;
      }
      robot_qpos_scratch = lpf_state;
    }

    if (out_solve_ms) {
      *out_solve_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    }

    return std::vector<double>(
      robot_qpos_scratch.data(), robot_qpos_scratch.data() + robot_qpos_scratch.size());
  }
};

DexRetargetingSolver::DexRetargetingSolver()
: impl_(std::make_unique<Impl>())
{
}

DexRetargetingSolver::~DexRetargetingSolver() = default;

bool DexRetargetingSolver::init_from_yaml(
  const std::string & yaml_path, const std::string & robots_dir)
{
  impl_->init_from_yaml(yaml_path, robots_dir);
  return true;
}

std::vector<double> DexRetargetingSolver::retarget_keypoints(
  const Eigen::Matrix<double, 21, 3> & keypoints_3d,
  double * out_solve_ms)
{
  const int n_vecs = static_cast<int>(impl_->cfg.human_link_pairs.size());
  for (int i = 0; i < n_vecs; ++i) {
    const auto [oi, ti] = impl_->cfg.human_link_pairs[static_cast<size_t>(i)];
    impl_->ref_vecs_scratch.row(i) = keypoints_3d.row(ti) - keypoints_3d.row(oi);
  }
  return impl_->solve_vectors(impl_->ref_vecs_scratch, out_solve_ms);
}

std::vector<double> DexRetargetingSolver::retarget_vectors(
  const Eigen::MatrixXd & ref_vectors,
  double * out_solve_ms)
{
  return impl_->solve_vectors(ref_vectors, out_solve_ms);
}

void DexRetargetingSolver::reset()
{
  impl_->reset();
}

void DexRetargetingSolver::set_low_pass_alpha(double alpha)
{
  if (!std::isfinite(alpha) || alpha <= 0.0 || alpha > 1.0) {
    throw std::invalid_argument(
      "DexRetargetingSolver: low_pass_alpha must be in (0.0, 1.0]: " + std::to_string(alpha));
  }
  impl_->cfg.low_pass_alpha = alpha;
  impl_->lpf_initialized = false;
  impl_->lpf_state.setZero();
}

const std::vector<std::string> & DexRetargetingSolver::dof_joint_names() const
{
  return impl_->dof_joint_names;
}

const std::vector<std::string> & DexRetargetingSolver::target_joint_names() const
{
  return impl_->cfg.target_joint_names;
}

const RetargetingConfig & DexRetargetingSolver::config() const
{
  return impl_->cfg;
}

std::size_t DexRetargetingSolver::dof() const
{
  return static_cast<std::size_t>(impl_->model.nq);
}

Eigen::Matrix<double, 21, 3> DexRetargetingSolver::canonicalize_hand(
  const Eigen::Matrix<double, 21, 3> & keypoints_3d,
  bool is_right_hand)
{
  // Aligned with upstream dex-retargeting (SingleHandDetector.estimate_frame_from_hand_points
  // followed by OPERATOR2MANO_RIGHT / OPERATOR2MANO_LEFT):
  //   Robot frame: +Z = wrist(0) -> middle_mcp(9),
  //                +Y = middle_mcp(9) -> index_mcp(5) (right hand; -Y for left),
  //                +X = palm forward / finger flexion direction.
  const Eigen::Vector3d wrist = keypoints_3d.row(0).transpose();
  Eigen::Matrix<double, 21, 3> shifted = keypoints_3d.rowwise() - wrist.transpose();

  const Eigen::Vector3d p0 = shifted.row(0).transpose();
  const Eigen::Vector3d p1 = shifted.row(5).transpose();
  const Eigen::Vector3d p2 = shifted.row(9).transpose();

  const Eigen::Vector3d x_vec = p0 - p2;  // middle_mcp -> wrist
  if (x_vec.norm() < 1e-6) {
    return shifted;
  }

  Eigen::Matrix<double, 3, 3> pts;
  pts.row(0) = p0.transpose();
  pts.row(1) = p1.transpose();
  pts.row(2) = p2.transpose();
  const Eigen::RowVector3d mean = pts.colwise().mean();
  pts.rowwise() -= mean;

  Eigen::JacobiSVD<Eigen::Matrix<double, 3, 3>> svd(pts, Eigen::ComputeFullV);
  Eigen::Vector3d normal = svd.matrixV().col(2);

  Eigen::Vector3d x = x_vec - x_vec.dot(normal) * normal;
  if (x.norm() < 1e-6) {
    return shifted;
  }
  x.normalize();
  Eigen::Vector3d z = x.cross(normal);
  if (z.norm() < 1e-6) {
    return shifted;
  }
  z.normalize();

  if (z.dot(p1 - p2) < 0.0) {
    normal = -normal;
    z = -z;
  }

  Eigen::Matrix3d R_op;
  if (is_right_hand) {
    R_op.col(0) = -normal;
    R_op.col(1) = z;
    R_op.col(2) = -x;
  } else {
    R_op.col(0) = normal;
    R_op.col(1) = -z;
    R_op.col(2) = -x;
  }

  return shifted * R_op;
}

}  // namespace teleop_action
