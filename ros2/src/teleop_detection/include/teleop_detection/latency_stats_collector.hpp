#ifndef TELEOP_DETECTION__LATENCY_STATS_COLLECTOR_HPP_
#define TELEOP_DETECTION__LATENCY_STATS_COLLECTOR_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace teleop_detection
{

struct LatencySummaryStats
{
  std::size_t count{0};
  double mean_ms{0.0};
  double p50_ms{0.0};
  double p95_ms{0.0};
};

namespace detail
{

inline LatencySummaryStats compute_summary(std::vector<double> & vals)
{
  LatencySummaryStats out;
  const std::size_t n = vals.size();
  if (n == 0) {
    return out;
  }
  double sum = 0.0;
  for (double v : vals) {
    sum += v;
  }
  out.count = n;
  out.mean_ms = sum / static_cast<double>(n);

  const std::size_t idx_p50 = (n - 1) / 2;
  std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(idx_p50), vals.end());
  out.p50_ms = vals[idx_p50];

  const std::size_t idx_p95 = ((n - 1) * 95) / 100;
  std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(idx_p95), vals.end());
  out.p95_ms = vals[idx_p95];
  return out;
}

}  // namespace detail

struct PoseLatencySample
{
  double xfer_e2e_ms{0.0};
  double pose_e2e_ms{0.0};
  double pose_proc_ms{0.0};
  bool steady_tracking{false};
};

struct RtgtLatencySample
{
  double rtgt_e2e_ms{0.0};
  double rtgt_proc_ms{0.0};
};

struct PoseLatencySummary
{
  std::size_t total_recorded{0};
  std::size_t buffered{0};
  LatencySummaryStats xfer_e2e;
  LatencySummaryStats pose_e2e;
  LatencySummaryStats pose_proc;
};

struct RtgtLatencySummary
{
  std::size_t total_recorded{0};
  std::size_t buffered{0};
  LatencySummaryStats rtgt_e2e;
  LatencySummaryStats rtgt_proc;
};

/**
 * Zero-allocation, lock-free fixed ring buffer for HandPoseNode frame_cb latency samples.
 * Hot-path record() performs only bounded array writes (no heap alloc, no mutex, no I/O).
 * Call summarize() only after callbacks have been torn down.
 */
template<std::size_t Capacity = 4096>
class PoseLatencyCollector
{
public:
  static constexpr std::size_t kCapacity = Capacity;

  void record(
    double xfer_e2e_ms,
    double pose_e2e_ms,
    double pose_proc_ms,
    bool steady_tracking) noexcept
  {
    const std::size_t slot = total_recorded_ % kCapacity;
    buf_[slot] = PoseLatencySample{xfer_e2e_ms, pose_e2e_ms, pose_proc_ms, steady_tracking};
    ++total_recorded_;
  }

  std::size_t total_recorded() const noexcept { return total_recorded_; }
  std::size_t buffered() const noexcept { return std::min(total_recorded_, kCapacity); }

  PoseLatencySummary summarize(bool steady_only = false) const
  {
    PoseLatencySummary out;
    out.total_recorded = total_recorded_;
    out.buffered = buffered();
    if (out.buffered == 0) {
      return out;
    }

    std::vector<double> xfer_vals;
    std::vector<double> pose_e2e_vals;
    std::vector<double> pose_proc_vals;
    xfer_vals.reserve(out.buffered);
    pose_e2e_vals.reserve(out.buffered);
    pose_proc_vals.reserve(out.buffered);

    for (std::size_t i = 0; i < out.buffered; ++i) {
      const auto & s = buf_[i];
      if (steady_only && !s.steady_tracking) {
        continue;
      }
      if (std::isfinite(s.xfer_e2e_ms)) {
        xfer_vals.push_back(s.xfer_e2e_ms);
      }
      if (std::isfinite(s.pose_e2e_ms)) {
        pose_e2e_vals.push_back(s.pose_e2e_ms);
      }
      if (std::isfinite(s.pose_proc_ms)) {
        pose_proc_vals.push_back(s.pose_proc_ms);
      }
    }

    out.xfer_e2e = detail::compute_summary(xfer_vals);
    out.pose_e2e = detail::compute_summary(pose_e2e_vals);
    out.pose_proc = detail::compute_summary(pose_proc_vals);
    return out;
  }

private:
  std::array<PoseLatencySample, kCapacity> buf_{};
  std::size_t total_recorded_{0};
};

/**
 * Zero-allocation, lock-free fixed ring buffer for HandPoseNode on_joint_targets latency samples.
 * Thread-isolated from PoseLatencyCollector (separate MutuallyExclusive callback group).
 */
template<std::size_t Capacity = 4096>
class RtgtLatencyCollector
{
public:
  static constexpr std::size_t kCapacity = Capacity;

  void record(double rtgt_e2e_ms, double rtgt_proc_ms) noexcept
  {
    const std::size_t slot = total_recorded_ % kCapacity;
    buf_[slot] = RtgtLatencySample{rtgt_e2e_ms, rtgt_proc_ms};
    ++total_recorded_;
  }

  std::size_t total_recorded() const noexcept { return total_recorded_; }
  std::size_t buffered() const noexcept { return std::min(total_recorded_, kCapacity); }

  RtgtLatencySummary summarize() const
  {
    RtgtLatencySummary out;
    out.total_recorded = total_recorded_;
    out.buffered = buffered();
    if (out.buffered == 0) {
      return out;
    }

    std::vector<double> e2e_vals;
    std::vector<double> proc_vals;
    e2e_vals.reserve(out.buffered);
    proc_vals.reserve(out.buffered);

    for (std::size_t i = 0; i < out.buffered; ++i) {
      const auto & s = buf_[i];
      if (std::isfinite(s.rtgt_e2e_ms)) {
        e2e_vals.push_back(s.rtgt_e2e_ms);
      }
      if (std::isfinite(s.rtgt_proc_ms)) {
        proc_vals.push_back(s.rtgt_proc_ms);
      }
    }

    out.rtgt_e2e = detail::compute_summary(e2e_vals);
    out.rtgt_proc = detail::compute_summary(proc_vals);
    return out;
  }

private:
  std::array<RtgtLatencySample, kCapacity> buf_{};
  std::size_t total_recorded_{0};
};

}  // namespace teleop_detection

#endif  // TELEOP_DETECTION__LATENCY_STATS_COLLECTOR_HPP_
