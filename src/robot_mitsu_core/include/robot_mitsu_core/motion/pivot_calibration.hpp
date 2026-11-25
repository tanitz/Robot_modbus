// robot_mitsu_core/motion/pivot_calibration.hpp
//
// Die-centre pivot calibration. Port of gui/points.py solve_pivot,
// _pairwise_max_angle_deg and the rules of DieCalibDialog._compute.
// Pure math + a small sample container; no ROS, no PLC. Eigen is used in the
// .cpp only.
//
// Model: a pointer tip sits at an unknown offset p from link6; the same
// physical point C is touched with several tool orientations; every sample
// (R_i, t_i) satisfies t_i + R_i p = C. Stack [R_i | -I] [p; C] = -t_i and
// solve by least squares (SVD) for p and C.
#pragma once

#include <string>
#include <vector>

#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"

namespace rmc::motion {

/// One touch: the robot state when "Add sample" was pressed.
struct PivotSample {
  Joints6 joints_rad{0, 0, 0, 0, 0, 0};
  Pose tip;  ///< link6 in world
};

struct PivotSolution {
  Vec3 tip_offset_m{0, 0, 0};        ///< p, in the link6 frame
  Vec3 centre_m{0, 0, 0};            ///< C, world frame
  std::vector<double> residuals_m;   ///< |t_i + R_i p - C| per sample
  double rms_m{0.0};
  int rank{0};                       ///< rank of the 3n x 6 system; < 6 = degenerate
  double spread_deg{0.0};            ///< largest relative rotation between two samples
  bool degenerate{false};            ///< rank < 6 or spread < kCalibWarnAngleDeg -> must NOT be saved
  bool low_quality{false};           ///< rms > kCalibWarnRmsM -> save only after confirmation
};

/// Largest pairwise relative rotation in degrees (0 for fewer than 2 samples).
double pairwiseMaxAngleDeg(const std::vector<PivotSample>& samples);

/// Solve. Errors: calibration ("need at least 3 samples").
Result<PivotSolution> solvePivot(const std::vector<PivotSample>& samples);

}  // namespace rmc::motion
