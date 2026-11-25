// robot_mitsu_core/common/limits.hpp
//
// Joint limits and THE target check. HEADER-ONLY, complete.
// Ports gui/PLC.py JOINT_LIMITS, JOINT_LIMITS_DEG, TARGET_TOL_DEG,
// check_target_deg() and gui/Jog_controll.py limit_zone().
//
// Used by: PlcDriver (every point_move / CT point), the plan guard in
// motion/, the program / point validators in store/, and the UI limit
// colouring (through the state frame).
#pragma once

#include <cmath>
#include <cstdio>
#include <string>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/common/units.hpp"

namespace rmc {

struct JointLimit {
  double lo;
  double hi;
};

/// URDF <limit> values in RADIANS (model frame). Must match
/// src/robot_mitsu_description/urdf and gui/PLC.py JOINT_LIMITS.
inline constexpr std::array<JointLimit, kNumJoints> kJointLimitsRad{{
    {-3.2289, 3.2289},
    {-1.3265, 1.0472},
    {-3.8397, 2.6180},  // joint3 upper: 132 deg -> 150 deg (2026-08-01)
    {-6.2832, 6.2832},
    {-2.1817, 2.1817},
    {-6.2832, 6.2832},
}};

/// The same limits in DEGREES (model frame).
inline JointLimit jointLimitDeg(int joint) {
  return {kJointLimitsRad[joint].lo * kRadToDeg, kJointLimitsRad[joint].hi * kRadToDeg};
}

/// Tolerance the target check allows past a limit (float32 / rad->deg rounding
/// of a pose taught exactly on a limit). The ladder checks again in the wire
/// frame with a 1 deg margin, so the core always refuses first.
inline constexpr double kTargetTolDeg = 0.05;

/// Limit zones for the readouts (gui/Jog_controll.py).
inline constexpr double kLimitWarnDeg = 5.0;  ///< closer than this to an end -> zone 1 (orange)
inline constexpr double kLimitHitDeg = 1.0;   ///< closer than this -> zone 2 (red, "on the stop")

/// 0 = safely inside, 1 = within kLimitWarnDeg of an end, 2 = within
/// kLimitHitDeg (treat as parked on the hardware stop). Port of limit_zone().
inline int limitZone(int joint, double model_deg) {
  const JointLimit l = jointLimitDeg(joint);
  const double edge = std::fmin(model_deg - l.lo, l.hi - model_deg);
  if (!(edge > kLimitHitDeg)) return 2;  // also for NaN
  if (edge <= kLimitWarnDeg) return 1;
  return 0;
}

/// THE target check (port of check_target_deg): six finite numbers, each
/// inside its limit +- kTargetTolDeg unless `limits` is false.
/// -> the cleaned target (-0.0 normalised to +0.0) or an error with code
/// "target_limit" whose message names the joint, the value and the limit,
/// e.g. "J3 target 151.00 deg is above its limit 150.00 deg".
inline Result<Joints6> checkTargetDeg(const Joints6& model_deg, bool limits = true) {
  char buf[160];
  Joints6 clean{};
  for (int i = 0; i < kNumJoints; ++i) {
    const double v = model_deg[i];
    if (!std::isfinite(v)) {
      std::snprintf(buf, sizeof(buf), "%s target is not a finite number (%g)", kJointLabels[i], v);
      return Status::Error(err::kTargetLimit, buf);
    }
    if (limits) {
      const JointLimit l = jointLimitDeg(i);
      if (v < l.lo - kTargetTolDeg) {
        std::snprintf(buf, sizeof(buf), "%s target %.2f deg is below its limit %.2f deg",
                      kJointLabels[i], v, l.lo);
        return Status::Error(err::kTargetLimit, buf);
      }
      if (v > l.hi + kTargetTolDeg) {
        std::snprintf(buf, sizeof(buf), "%s target %.2f deg is above its limit %.2f deg",
                      kJointLabels[i], v, l.hi);
        return Status::Error(err::kTargetLimit, buf);
      }
    }
    clean[i] = v + 0.0;  // -0.0 + 0.0 == +0.0
  }
  return clean;
}

}  // namespace rmc
