// robot_mitsu_core/common/units.hpp - unit conversions. HEADER-ONLY, complete.
#pragma once

#include "robot_mitsu_core/common/types.hpp"

namespace rmc {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kRadToDeg = 180.0 / kPi;   // gui/PLC.py RAD2DEG
inline constexpr double kDegToRad = kPi / 180.0;   // gui/PLC.py DEG2RAD

constexpr double radToDeg(double rad) { return rad * kRadToDeg; }
constexpr double degToRad(double deg) { return deg * kDegToRad; }
constexpr double mToMm(double m) { return m * 1000.0; }
constexpr double mmToM(double mm) { return mm / 1000.0; }

inline Joints6 radToDeg(const Joints6& rad) {
  Joints6 out{};
  for (int i = 0; i < kNumJoints; ++i) out[i] = rad[i] * kRadToDeg;
  return out;
}
inline Joints6 degToRad(const Joints6& deg) {
  Joints6 out{};
  for (int i = 0; i < kNumJoints; ++i) out[i] = deg[i] * kDegToRad;
  return out;
}
inline Vec3 mToMm(const Vec3& m) { return {m[0] * 1000.0, m[1] * 1000.0, m[2] * 1000.0}; }
inline Vec3 mmToM(const Vec3& mm) { return {mm[0] / 1000.0, mm[1] / 1000.0, mm[2] / 1000.0}; }
inline Vec3 radToDeg(const Vec3& rad) { return {rad[0] * kRadToDeg, rad[1] * kRadToDeg, rad[2] * kRadToDeg}; }
inline Vec3 degToRad(const Vec3& deg) { return {deg[0] * kDegToRad, deg[1] * kDegToRad, deg[2] * kDegToRad}; }

}  // namespace rmc
