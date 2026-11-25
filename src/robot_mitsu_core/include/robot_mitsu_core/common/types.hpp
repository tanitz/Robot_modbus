// robot_mitsu_core/common/types.hpp
//
// Basic shared types and robot constants. HEADER-ONLY, complete, owned by the
// architect: implementers use it, they do not edit it (requests go to
// docs/OPEN_ISSUES.md).
//
// UNIT RULE (binding for every module):
//   * every variable / field / parameter that carries a physical quantity has
//     a unit suffix: _deg, _rad, _m, _mm, _s, _ms, _pct, _dps (deg/s), _mms.
//   * plc/     speaks DEGREES in the MODEL (URDF) frame unless a name says
//              "wire".
//   * store/   structs hold FILE units (rad, m) exactly like the Python
//              dataclasses (gui/program_ui.py ProgramStep, gui/points.py
//              GlobalPoint).
//   * motion/, seq/ planning side speaks rad / m (MoveIt units); the PLC side
//     speaks deg. Convert with common/units.hpp, never with a literal.
//   * the network API speaks deg / mm (ARCHITECTURE 2.9); only
//     store/json_api.hpp and app/ convert to and from it.
#pragma once

#include <array>
#include <cstddef>
#include <string>

namespace rmc {

inline constexpr int kNumJoints = 6;

/// Six joint values, index 0 = J1 ... 5 = J6. The unit is in the name of the
/// variable holding it.
using Joints6 = std::array<double, kNumJoints>;

/// URDF joint names in model order (gui/PLC.py JOINT_NAMES).
inline constexpr std::array<const char*, kNumJoints> kJointNames{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
/// Operator labels (gui/PLC.py JN).
inline constexpr std::array<const char*, kNumJoints> kJointLabels{
    "J1", "J2", "J3", "J4", "J5", "J6"};

/// MoveIt planning group / frames (gui/gui_main.py GROUP_NAME, BASE_FRAME,
/// TIP_LINK).
inline constexpr const char* kGroupName = "arm_group";
inline constexpr const char* kBaseFrame = "world";
inline constexpr const char* kTipLink = "link6";

/// 3-vector (x, y, z) and unit quaternion (w, x, y, z - transforms3d order).
using Vec3 = std::array<double, 3>;
struct Quat {
  double w{1.0}, x{0.0}, y{0.0}, z{0.0};
};

/// Tool-tip pose in the base frame `world`: position in METRES, orientation
/// as a unit quaternion. Euler angles (sxyz, the old GUI convention) are
/// derived with common/geometry.hpp.
struct Pose {
  Vec3 pos_m{0.0, 0.0, 0.0};
  Quat q{};
};

}  // namespace rmc
