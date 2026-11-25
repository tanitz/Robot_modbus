// robot_mitsu_core/plc/ct_math.hpp
//
// Pure helpers for Continuous-Trajectory blocks. HEADER-ONLY, COMPLETE
// (architect-owned, unit-tested in test/plc/test_ct_math.cpp against values
// computed with the Python reference) - the plc AND the motion implementer
// use the SAME code, so pacing / rounding / downsampling cannot differ
// between them. Implementers do not edit it.
// Ports gui/PLC.py ct_seg_times, ct_seg_times_cart, ct_keep_indices,
// ct_downsample. All angles in DEGREES (model frame), times in seconds.
// Thread-safe, no I/O.
#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/plc/register_map.hpp"

namespace rmc::plc {

/// Largest single-joint distance between two joint vectors (the "bottleneck"
/// axis of a segment), degrees.
inline double maxJointDelta(const Joints6& a, const Joints6& b) {
  double dmax = 0.0;
  for (int j = 0; j < kNumJoints; ++j) dmax = std::max(dmax, std::fabs(a[j] - b[j]));
  return dmax;
}

/// Per-segment durations so that in every segment the BOTTLENECK axis runs at
/// `pct` % (clamped 0.1..100) of `servo_max_dps`; each >= 1e-3 s.
/// points = waypoints excluding the start. Port of ct_seg_times.
inline std::vector<double> ctSegTimes(const std::vector<Joints6>& points_deg, const Joints6& start_deg, double pct,
                                      double servo_max_dps) {
  const double v = std::max(0.1, std::min(100.0, pct)) / 100.0 * servo_max_dps;
  std::vector<double> times;
  times.reserve(points_deg.size());
  Joints6 prev = start_deg;
  for (const auto& p : points_deg) {
    times.push_back(std::max(1e-3, maxJointDelta(p, prev) / v));
    prev = p;
  }
  return times;
}

struct CartSegTimes {
  std::vector<double> times_s;
  double peak_pct{1.0};  ///< fastest joint speed of the block as % of servo max, clamped 1..100
};
/// Cartesian-jog pacing: every segment takes `nominal_s`, stretched when a
/// joint would exceed servo_max_dps (near a singularity the tip slows down
/// instead of a joint over-speeding). Port of ct_seg_times_cart.
inline CartSegTimes ctSegTimesCart(const std::vector<Joints6>& points_deg, const Joints6& start_deg, double nominal_s,
                                   double servo_max_dps) {
  CartSegTimes out;
  out.times_s.reserve(points_deg.size());
  Joints6 prev = start_deg;
  double peak = 0.0;
  for (const auto& p : points_deg) {
    const double dmax = maxJointDelta(p, prev);
    const double t = std::max({1e-3, nominal_s, dmax / servo_max_dps});
    out.times_s.push_back(t);
    peak = std::max(peak, dmax / t);
    prev = p;
  }
  out.peak_pct = std::max(1.0, std::min(100.0, 100.0 * peak / servo_max_dps));
  return out;
}

/// Indices to keep so that at most `cap` of `n` waypoints remain, evenly
/// spread and always ending on n-1. Port of ct_keep_indices.
inline std::vector<int> ctKeepIndices(int n, int cap = reg::kCtMaxPoints) {
  std::vector<int> keep;
  if (n <= 0 || cap <= 0) return keep;
  if (n <= cap) {
    keep.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) keep[static_cast<size_t>(i)] = i;
    return keep;
  }
  keep.reserve(static_cast<size_t>(cap));
  for (int i = 0; i < cap; ++i)
    keep.push_back(static_cast<int>((static_cast<long long>(i + 1) * n + cap - 1) / cap - 1));
  return keep;
}

/// Thin a path to <= cap points; merged segments take the SUM of the
/// durations they replace (total time unchanged, no joint asked to go
/// faster). Port of ct_downsample. seg_times_s must hold at least one time
/// per point; extra entries are ignored.
inline std::pair<std::vector<Joints6>, std::vector<double>> ctDownsample(const std::vector<Joints6>& points_deg,
                                                                         const std::vector<double>& seg_times_s,
                                                                         int cap = reg::kCtMaxPoints) {
  const int n = static_cast<int>(points_deg.size());
  if (n <= cap || static_cast<int>(seg_times_s.size()) < n) return {points_deg, seg_times_s};
  std::vector<Joints6> pts;
  std::vector<double> times;
  int prev = -1;
  for (int i : ctKeepIndices(n, cap)) {
    pts.push_back(points_deg[static_cast<size_t>(i)]);
    double sum = 0.0;
    for (int k = prev + 1; k <= i; ++k) sum += seg_times_s[static_cast<size_t>(k)];
    times.push_back(sum);
    prev = i;
  }
  return {pts, times};
}

}  // namespace rmc::plc
