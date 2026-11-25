// test/support/toy_kinematics.hpp - SHARED TEST HELPER (architect-owned,
// header-only).
//
// A planner and a pose source for tests that must not need move_group
// (docs/BUILD.md): with them the whole path  app -> seq -> motion -> plc ->
// robot_mitsu_plcsim  can run a MOVEL, a Cartesian jog, a bend or a teach.
//
// TOY KINEMATICS - an invertible stand-in for the robot (NOT its real
// geometry): the tool pose is a linear function of the joints,
//     pos_m     = (j1, j2, j3) * kToyMPerRad
//     euler_rad = (j4, j5, j6)            (sxyz, common/geometry.hpp)
// so a straight Cartesian line IS a straight joint line and FK / IK are
// exact. Keep |j5| < 80 deg in tests (Euler pitch away from gimbal lock).
//
//   ToyPlanner     motion::Planner: computeCartesianPath interpolates the
//                  joints linearly, one point every max_step_m (at least one
//                  per waypoint); computeIk / computeFk use the map above.
//                  `fail_next` / `fraction` let a test provoke the failures.
//   ToyPoseSource  motion::PoseSource: FK of the PLC's actual joints - what
//                  TF gives in production, so motion::verifiedTipPose() agrees.
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/planner.hpp"
#include "robot_mitsu_core/plc/plc_interface.hpp"

namespace rmc::test {

inline constexpr double kToyMPerRad = 0.5;  ///< 1 rad of J1..J3 = 0.5 m of x / y / z

inline Pose toyFk(const Joints6& joints_rad) {
  return makePose({joints_rad[0] * kToyMPerRad, joints_rad[1] * kToyMPerRad, joints_rad[2] * kToyMPerRad},
                  {joints_rad[3], joints_rad[4], joints_rad[5]});
}
inline Joints6 toyIk(const Pose& tip) {
  const Vec3 e = quatToEuler(tip.q);
  return {tip.pos_m[0] / kToyMPerRad, tip.pos_m[1] / kToyMPerRad, tip.pos_m[2] / kToyMPerRad, e[0], e[1], e[2]};
}

class ToyPlanner : public motion::Planner {
 public:
  bool is_ready{true};
  int fail_next{0};        ///< the next N computeCartesianPath calls fail with plan_failed
  double fraction{1.0};    ///< < 1: the path stops short at that fraction of the request
  int cartesian_calls{0};

  bool ready() const override { return is_ready; }

  Result<motion::CartesianPath> computeCartesianPath(const Joints6& start_rad, const std::vector<Pose>& waypoints,
                                                     double max_step_m, int = 0) override {
    ++cartesian_calls;
    if (!is_ready) return Status::Error(err::kPlannerUnavailable, "compute_cartesian_path service not available");
    if (fail_next > 0) {
      --fail_next;
      return Status::Error(err::kPlanFailed, "cartesian path failed (code -1)");
    }
    motion::CartesianPath path;
    path.points_rad.push_back(start_rad);
    Joints6 from = start_rad;
    for (const Pose& wp : waypoints) {
      const Joints6 to = toyIk(wp);
      const Pose a = toyFk(from);
      const double dist = std::sqrt(std::pow(wp.pos_m[0] - a.pos_m[0], 2) + std::pow(wp.pos_m[1] - a.pos_m[1], 2) +
                                    std::pow(wp.pos_m[2] - a.pos_m[2], 2));
      const int n = std::max(1, static_cast<int>(std::ceil(dist / std::max(max_step_m, 1e-6))));
      for (int i = 1; i <= n; ++i) {
        Joints6 p{};
        for (int j = 0; j < kNumJoints; ++j) p[j] = from[j] + (to[j] - from[j]) * i / n;
        path.points_rad.push_back(p);
      }
      from = to;
    }
    if (fraction < 1.0) {
      const size_t keep = std::max<size_t>(2, static_cast<size_t>(1 + fraction * (path.points_rad.size() - 1)));
      path.points_rad.resize(std::min(keep, path.points_rad.size()));
    }
    path.fraction = std::min(1.0, std::max(0.0, fraction));
    path.message = "fraction " + std::to_string(static_cast<int>(path.fraction * 100.0 + 0.5)) + "%";
    return path;
  }

  Result<Joints6> computeIk(const Pose& tip, const Joints6&, bool = true, int = 0) override {
    if (!is_ready) return Status::Error(err::kPlannerUnavailable, "compute_ik service not available");
    return toyIk(tip);
  }

  Result<Pose> computeFk(const Joints6& joints_rad, int = 0) override {
    if (!is_ready) return Status::Error(err::kPlannerUnavailable, "compute_fk service not available");
    return toyFk(joints_rad);
  }
};

class ToyPoseSource : public motion::PoseSource {
 public:
  explicit ToyPoseSource(const plc::Plc& plc) : plc_(plc) {}
  std::optional<Pose> tipPose(double = 500.0) const override {
    const plc::StatusSnapshot s = plc_.snapshot();
    if (s.link != plc::LinkState::Online || !s.valid) return std::nullopt;
    return toyFk(degToRad(s.actual_model_deg));
  }

 private:
  const plc::Plc& plc_;
};

}  // namespace rmc::test
