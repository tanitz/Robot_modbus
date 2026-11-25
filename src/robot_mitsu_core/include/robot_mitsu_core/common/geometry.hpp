// robot_mitsu_core/common/geometry.hpp
//
// Quaternion / Euler math with EXACTLY the conventions of the reference GUI
// (python `transforms3d`): quaternions are (w, x, y, z); Euler angles are
// 'sxyz' = roll about fixed X, then pitch about fixed Y, then yaw about fixed
// Z, i.e. R = Rz(rz) * Ry(ry) * Rx(rx). HEADER-ONLY, complete, unit-tested
// against transforms3d values (test/common/).
//
// Ports: transforms3d.euler.euler2quat / quat2euler / euler2mat,
// transforms3d.quaternions.qmult / rotate_vector / axangle2quat, and the pose
// arithmetic of gui/program_ui.py _resolve_movel_target (offsets) and
// gui/gui_main.py plan_cartesian_pivot (pivot point).
#pragma once

#include <array>
#include <cmath>

#include "robot_mitsu_core/common/types.hpp"

namespace rmc {

using Mat3 = std::array<std::array<double, 3>, 3>;  ///< row-major rotation matrix

/// Hamilton product a * b (transforms3d.quaternions.qmult).
inline Quat quatMul(const Quat& a, const Quat& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
          a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

inline Quat quatConj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }

inline Quat quatNormalized(const Quat& q) {
  const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (!(n > 0.0)) return Quat{};
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}

/// Rotation matrix of a unit quaternion.
inline Mat3 quatToMat(const Quat& qi) {
  const Quat q = quatNormalized(qi);
  const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
  const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
  const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
  return {{{1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)},
           {2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)},
           {2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)}}};
}

/// Rotate vector v by quaternion q (transforms3d.quaternions.rotate_vector).
inline Vec3 rotateVector(const Vec3& v, const Quat& q) {
  const Mat3 m = quatToMat(q);
  return {m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
          m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
          m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]};
}

/// Quaternion for a rotation of `angle_rad` about `axis` (need not be unit).
/// transforms3d.quaternions.axangle2quat.
inline Quat axisAngleToQuat(const Vec3& axis, double angle_rad) {
  const double n = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  if (!(n > 0.0)) return Quat{};
  const double s = std::sin(angle_rad / 2.0) / n;
  return {std::cos(angle_rad / 2.0), axis[0] * s, axis[1] * s, axis[2] * s};
}

/// Euler 'sxyz' (rx, ry, rz in radians) -> quaternion (euler2quat(..., 'sxyz')).
inline Quat eulerToQuat(const Vec3& rpy_rad) {
  const double cr = std::cos(rpy_rad[0] / 2.0), sr = std::sin(rpy_rad[0] / 2.0);
  const double cp = std::cos(rpy_rad[1] / 2.0), sp = std::sin(rpy_rad[1] / 2.0);
  const double cy = std::cos(rpy_rad[2] / 2.0), sy = std::sin(rpy_rad[2] / 2.0);
  return {cr * cp * cy + sr * sp * sy,
          sr * cp * cy - cr * sp * sy,
          cr * sp * cy + sr * cp * sy,
          cr * cp * sy - sr * sp * cy};
}

/// Euler 'sxyz' -> rotation matrix (euler2mat(..., 'sxyz')).
inline Mat3 eulerToMat(const Vec3& rpy_rad) { return quatToMat(eulerToQuat(rpy_rad)); }

/// Rotation matrix -> Euler 'sxyz' (mat2euler(..., 'sxyz'), same gimbal-lock
/// handling: when cos(pitch) ~ 0 the yaw is reported as 0).
inline Vec3 matToEuler(const Mat3& m) {
  const double cy = std::sqrt(m[0][0] * m[0][0] + m[1][0] * m[1][0]);
  const double eps4 = 4.0 * 2.220446049250313e-16;
  if (cy > eps4) {
    return {std::atan2(m[2][1], m[2][2]), std::atan2(-m[2][0], cy), std::atan2(m[1][0], m[0][0])};
  }
  return {std::atan2(-m[1][2], m[1][1]), std::atan2(-m[2][0], cy), 0.0};
}

/// Quaternion -> Euler 'sxyz' in radians (quat2euler(..., 'sxyz')).
inline Vec3 quatToEuler(const Quat& q) { return matToEuler(quatToMat(q)); }

/// Relative rotation angle (rad, 0..pi) between two orientations.
inline double rotationAngleBetween(const Mat3& a, const Mat3& b) {
  double tr = 0.0;  // trace(a^T b)
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) tr += a[j][i] * b[j][i];
  double c = (tr - 1.0) / 2.0;
  if (c > 1.0) c = 1.0;
  if (c < -1.0) c = -1.0;
  return std::acos(c);
}

enum class Frame { World, Tool };

/// Apply a pose offset to a base pose (port of _resolve_movel_target):
///   World: pos += off_pos;            q' = dq * q   (pre-multiply)
///   Tool:  pos += R(q) * off_pos;     q' = q * dq   (post-multiply)
/// with dq = eulerToQuat(off_rot_rad). A zero offset returns `base` unchanged.
inline Pose applyOffset(const Pose& base, const Vec3& off_pos_m, const Vec3& off_rot_rad, Frame frame) {
  const bool zero = off_pos_m[0] == 0.0 && off_pos_m[1] == 0.0 && off_pos_m[2] == 0.0 &&
                    off_rot_rad[0] == 0.0 && off_rot_rad[1] == 0.0 && off_rot_rad[2] == 0.0;
  if (zero) return base;
  const Quat dq = eulerToQuat(off_rot_rad);
  Pose out;
  if (frame == Frame::Tool) {
    const Vec3 dp = rotateVector(off_pos_m, base.q);
    out.pos_m = {base.pos_m[0] + dp[0], base.pos_m[1] + dp[1], base.pos_m[2] + dp[2]};
    out.q = quatMul(base.q, dq);
  } else {
    out.pos_m = {base.pos_m[0] + off_pos_m[0], base.pos_m[1] + off_pos_m[1], base.pos_m[2] + off_pos_m[2]};
    out.q = quatMul(dq, base.q);
  }
  return out;
}

/// Bend pivot from the current tip pose and a TOOL-frame offset:
/// P = tip + R(q) * offset (gui/gui_main.py plan_cartesian_pivot,
/// gui/Jog_controll.py BendPanel._refresh_pivot).
inline Vec3 pivotFromOffset(const Pose& tip, const Vec3& offset_tool_m) {
  const Vec3 ow = rotateVector(offset_tool_m, tip.q);
  return {tip.pos_m[0] + ow[0], tip.pos_m[1] + ow[1], tip.pos_m[2] + ow[2]};
}

/// Swing radius of a bend about World-Y through pivot P (BendPanel readout).
inline double bendRadius(const Pose& tip, const Vec3& pivot_m) {
  return std::hypot(tip.pos_m[0] - pivot_m[0], tip.pos_m[2] - pivot_m[2]);
}

inline Pose makePose(const Vec3& pos_m, const Vec3& rpy_rad) { return Pose{pos_m, eulerToQuat(rpy_rad)}; }

}  // namespace rmc
