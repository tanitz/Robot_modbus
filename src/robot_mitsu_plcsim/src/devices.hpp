// robot_mitsu_plcsim/src/devices.hpp - the CPU's data registers (D devices).
//
// Holding register N of the Modbus server is device D<N>. 32-bit values are
// low word first (D100 = low word of J1_Target_Deg, D101 = high word).
#pragma once

#include <array>
#include <cstdint>
#include <cstring>

namespace plcsim {

/// D0 .. D9199. D0-D8999 behave like PLC devices, D9000-D9199 are the
/// simulator's test registers (README "Test registers").
constexpr int kHoldingCount = 9200;

struct DMem {
  std::array<uint16_t, kHoldingCount> w{};

  int32_t d32(int a) const {
    return static_cast<int32_t>(static_cast<uint32_t>(w[a]) | (static_cast<uint32_t>(w[a + 1]) << 16));
  }
  void setD32(int a, int32_t v) {
    const auto u = static_cast<uint32_t>(v);
    w[a] = static_cast<uint16_t>(u & 0xFFFFu);
    w[a + 1] = static_cast<uint16_t>(u >> 16);
  }
  float real(int a) const {
    const uint32_t u = static_cast<uint32_t>(w[a]) | (static_cast<uint32_t>(w[a + 1]) << 16);
    float f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
  }
  void setReal(int a, float f) {
    uint32_t u;
    std::memcpy(&u, &f, sizeof(u));
    w[a] = static_cast<uint16_t>(u & 0xFFFFu);
    w[a + 1] = static_cast<uint16_t>(u >> 16);
  }
  bool bit(int a, int b) const { return ((w[a] >> b) & 1u) != 0; }
  void setBit(int a, int b, bool v) {
    if (v) {
      w[a] = static_cast<uint16_t>(w[a] | (1u << b));
    } else {
      w[a] = static_cast<uint16_t>(w[a] & ~(1u << b));
    }
  }
};

}  // namespace plcsim
