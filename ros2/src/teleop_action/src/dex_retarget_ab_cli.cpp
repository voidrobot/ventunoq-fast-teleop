// Pure C++ standalone A/B benchmark CLI for DexRetargetingSolver (zero ROS 2 dependency).
// Usage: dex_retarget_ab_cli <yaml_path> <robots_dir> <gt_jsonl_path> <out_json_path> [--canonicalize]

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include "teleop_action/dex_retargeting_solver.hpp"

namespace
{

// Parse one JSONL line (YAML 1.2 superset) of 21 keypoints [[x,y,z,...], ...] or {"keypoints": [...]}
bool parse_jsonl_keypoints(const std::string & line, Eigen::Matrix<double, 21, 3> & out)
{
  try {
    YAML::Node root = YAML::Load(line);
    YAML::Node seq = root.IsMap() ? root["keypoints"] : root;
    if (!seq || !seq.IsSequence() || seq.size() != 21) {
      return false;
    }
    for (int i = 0; i < 21; ++i) {
      const YAML::Node pt = seq[static_cast<std::size_t>(i)];
      if (!pt.IsSequence() || pt.size() < 3) {
        return false;
      }
      out(i, 0) = pt[0].as<double>();
      out(i, 1) = pt[1].as<double>();
      out(i, 2) = pt[2].as<double>();
    }
    return out.allFinite();
  } catch (const YAML::Exception &) {
    return false;
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc < 5) {
      std::cerr << "Usage: " << argv[0]
                << " <yaml_path> <robots_dir> <gt_jsonl_path> <out_json_path> [--canonicalize]\n";
      return 1;
    }
    const std::string yaml_path = argv[1];
    const std::string robots_dir = argv[2];
    const std::string gt_path = argv[3];
    const std::string out_path = argv[4];
    const bool canonicalize = (argc >= 6 && std::string(argv[5]) == "--canonicalize");

    teleop_action::DexRetargetingSolver solver;
    solver.init_from_yaml(yaml_path, robots_dir);

    std::ifstream ifs(gt_path);
    if (!ifs.is_open()) {
      std::cerr << "Failed to open GT jsonl: " << gt_path << "\n";
      return 1;
    }

    std::vector<std::vector<double>> all_qpos;
    std::vector<double> solve_ms_list;
    std::size_t skipped_lines = 0;
    std::string line;
    while (std::getline(ifs, line)) {
      if (line.empty()) {
        continue;
      }
      Eigen::Matrix<double, 21, 3> kpts;
      if (!parse_jsonl_keypoints(line, kpts)) {
        ++skipped_lines;
        continue;
      }
      if (canonicalize) {
        kpts = teleop_action::DexRetargetingSolver::canonicalize_hand(kpts, true);
      }
      double ms = 0.0;
      auto qpos = solver.retarget_keypoints(kpts, &ms);
      all_qpos.push_back(std::move(qpos));
      solve_ms_list.push_back(ms);
    }

    if (solve_ms_list.empty()) {
      std::cerr << "No valid frames parsed from " << gt_path
                << " (skipped=" << skipped_lines << ")\n";
      return 1;
    }

    std::vector<double> sorted_ms = solve_ms_list;
    std::sort(sorted_ms.begin(), sorted_ms.end());
    const double mean_ms =
      std::accumulate(solve_ms_list.begin(), solve_ms_list.end(), 0.0) /
      static_cast<double>(solve_ms_list.size());
    const double p50_ms = sorted_ms[sorted_ms.size() / 2];
    const double p95_ms =
      sorted_ms[static_cast<size_t>(0.95 * static_cast<double>(sorted_ms.size() - 1))];

    std::ofstream ofs(out_path);
    if (!ofs.is_open()) {
      std::cerr << "Failed to open output JSON for writing: " << out_path << "\n";
      return 1;
    }
    ofs << std::setprecision(9);
    ofs << "{\n";
    ofs << "  \"frames\": " << all_qpos.size() << ",\n";
    ofs << "  \"dof\": " << solver.dof() << ",\n";
    ofs << "  \"mean_ms\": " << mean_ms << ",\n";
    ofs << "  \"p50_ms\": " << p50_ms << ",\n";
    ofs << "  \"p95_ms\": " << p95_ms << ",\n";
    ofs << "  \"joint_names\": [";
    const auto & jnames = solver.dof_joint_names();
    for (size_t i = 0; i < jnames.size(); ++i) {
      ofs << (i > 0 ? ", " : "") << "\"" << jnames[i] << "\"";
    }
    ofs << "],\n";
    ofs << "  \"qpos\": [\n";
    for (size_t f = 0; f < all_qpos.size(); ++f) {
      ofs << "    [";
      for (size_t j = 0; j < all_qpos[f].size(); ++j) {
        ofs << (j > 0 ? ", " : "") << all_qpos[f][j];
      }
      ofs << "]" << (f + 1 < all_qpos.size() ? "," : "") << "\n";
    }
    ofs << "  ]\n";
    ofs << "}\n";
    ofs.flush();
    if (!ofs) {
      std::cerr << "Failed while writing output JSON: " << out_path << "\n";
      return 1;
    }

    std::cout << "[dex_retarget_ab_cli] frames=" << all_qpos.size()
              << " skipped=" << skipped_lines
              << " dof=" << solver.dof()
              << " mean=" << std::fixed << std::setprecision(3) << mean_ms
              << "ms p50=" << p50_ms << "ms p95=" << p95_ms << "ms\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "[dex_retarget_ab_cli] Error: " << e.what() << "\n";
    return 1;
  }
}
