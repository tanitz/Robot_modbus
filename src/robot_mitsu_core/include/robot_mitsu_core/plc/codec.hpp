// robot_mitsu_core/plc/codec.hpp
//
// Register encode / decode helpers. HEADER-ONLY, COMPLETE (architect-owned,
// unit-tested in test/plc/test_ct_math.cpp against values computed with the
// Python reference) - implementers use it, they do not edit it.
// Ports gui/PLC.py enc_dint, enc_float32, dec_dint, dec_float32 (word order
// "low_first" only - the only one the machine uses), PlcServo._target_regs
// and the speed-register loop of PlcServo.ct_point. Pure functions,
// thread-safe.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/plc/register_map.hpp"

namespace rmc::plc {

/// DINT -> {low word, high word}.
inline std::array<uint16_t, 2> encDint(int32_t value) {
  const uint32_t u = static_cast<uint32_t>(value);
  return {static_cast<uint16_t>(u & 0xFFFFu), static_cast<uint16_t>((u >> 16) & 0xFFFFu)};
}
/// {low, high} -> DINT (two's complement).
inline int32_t decDint(uint16_t low, uint16_t high) {
  const uint32_t u = (static_cast<uint32_t>(high) << 16) | static_cast<uint32_t>(low);
  int32_t v;
  std::memcpy(&v, &u, sizeof(v));
  return v;
}
/// float32 (IEEE-754) -> {low word, high word}.
inline std::array<uint16_t, 2> encFloat32(float value) {
  uint32_t u;
  std::memcpy(&u, &value, sizeof(u));
  return {static_cast<uint16_t>(u & 0xFFFFu), static_cast<uint16_t>((u >> 16) & 0xFFFFu)};
}
inline float decFloat32(uint16_t low, uint16_t high) {
  const uint32_t u = (static_cast<uint32_t>(high) << 16) | static_cast<uint32_t>(low);
  float v;
  std::memcpy(&v, &u, sizeof(v));
  return v;
}

/// Smallest NORMAL float32 magnitude, 2^-126 (gui/PLC.py _F32_MIN_NORMAL).
inline constexpr double kF32MinNormal = 1.1754943508222875e-38;

/// Round a WIRE-frame angle to the float32 that goes on the wire: the value
/// is rounded to float32, and a negative zero, an underflow or any DENORMAL
/// (|v| < 2^-126) is sent as +0.0 - the ladder's raw NaN/INF test would let
/// such a value reach its REAL compares (port of _target_regs). The caller
/// has already refused NaN / INF (checkTargetDeg); they pass through
/// unchanged here.
inline float wireFloat(double wire_deg) {
  const float f = static_cast<float>(wire_deg);
  if (std::fabs(static_cast<double>(f)) < kF32MinNormal) return 0.0f;  // also turns -0.0 into +0.0
  return f;
}

/// D100-D111 words for six WIRE-frame angles (already checked).
inline std::array<uint16_t, 12> targetRegs(const Joints6& wire_deg) {
  std::array<uint16_t, 12> regs{};
  for (int i = 0; i < kNumJoints; ++i) {
    const auto w = encFloat32(wireFloat(wire_deg[i]));
    regs[2 * i] = w[0];
    regs[2 * i + 1] = w[1];
  }
  return regs;
}

/// Ct_Speed register value for a segment speed: max(v, 0.01) deg/s * 60000,
/// rounded half-to-even like Python's round(), clamped to 1..INT32_MAX (port
/// of the sregs loop in ct_point). A NaN speed counts as the floor.
inline int32_t ctSpeedReg(double speed_dps) {
  double v = (speed_dps > reg::kCtMinSpeedDps) ? speed_dps : reg::kCtMinSpeedDps;  // NaN -> floor
  v = std::nearbyint(v * reg::kCtSpeedScale);  // default rounding mode: to nearest, ties to even
  const double hi = static_cast<double>(std::numeric_limits<int32_t>::max());
  if (!(v >= 1.0)) return 1;
  if (v >= hi) return std::numeric_limits<int32_t>::max();
  return static_cast<int32_t>(v);
}

}  // namespace rmc::plc
