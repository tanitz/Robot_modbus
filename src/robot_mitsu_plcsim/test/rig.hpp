// Test rig for the in-process tests: a Plc stepped scan by scan (no sockets,
// no clock) plus the PC side of the register protocol, written from
// plc_v3_4.st's register map.
#pragma once

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "plc.hpp"

namespace plcsim_test {

using plcsim::Plc;
using plcsim::PlcConfig;

using Joints = std::array<float, 6>;

struct Rig {
  Plc plc;
  int32_t hb{1000};
  int32_t cmd_seq{10};
  int32_t ct_seq{500};
  bool heartbeat{true};            ///< write a new Heartbeat before every scan
  std::vector<std::string> log;    ///< every EVT line so far

  explicit Rig(const PlcConfig& cfg = PlcConfig{}) : plc(cfg) {}

  // ---- raw register access, through the same checks as a Modbus client ----
  void w(int addr, uint16_t v) { ASSERT_EQ(0, plc.writeHolding(addr, 1, &v)) << "D" << addr; }
  void w32(int addr, int32_t v) {
    const auto u = static_cast<uint32_t>(v);
    const uint16_t regs[2] = {static_cast<uint16_t>(u & 0xFFFF), static_cast<uint16_t>(u >> 16)};
    ASSERT_EQ(0, plc.writeHolding(addr, 2, regs)) << "D" << addr;
  }
  uint16_t r(int addr) const {
    uint16_t v = 0;
    EXPECT_EQ(0, plc.readHolding(addr, 1, &v)) << "D" << addr;
    return v;
  }
  int32_t r32(int addr) const {
    uint16_t v[2] = {0, 0};
    EXPECT_EQ(0, plc.readHolding(addr, 2, v)) << "D" << addr;
    return static_cast<int32_t>(static_cast<uint32_t>(v[0]) | (static_cast<uint32_t>(v[1]) << 16));
  }
  float rreal(int addr) const {
    const auto u = static_cast<uint32_t>(r32(addr));
    float f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
  }

  // ---- named pieces of the protocol ----
  void cmdBit(int bit, bool on) {
    uint16_t v = r(124);
    v = static_cast<uint16_t>(on ? (v | (1u << bit)) : (v & ~(1u << bit)));
    w(124, v);
  }
  bool cmd(int bit) const { return ((r(124) >> bit) & 1u) != 0; }
  bool st(int bit) const { return ((r(212) >> bit) & 1u) != 0; }       ///< Status_Word bit
  bool tb(int bit) const { return ((r(9003) >> bit) & 1u) != 0; }      ///< simulator's internal bit
  int32_t lastReject() const { return r32(184); }
  int32_t cmdAck() const { return r32(216); }
  float actual(int axis) const { return rreal(200 + 2 * axis); }
  uint16_t busy() const { return r(9004); }
  bool atRest() const { return plc.module().allAtRest(); }

  void setTargets(const Joints& t) {  // one write, like one FC16
    uint16_t regs[12];
    for (int n = 0; n < 6; ++n) {
      uint32_t u;
      std::memcpy(&u, &t[static_cast<size_t>(n)], sizeof(u));
      regs[2 * n] = static_cast<uint16_t>(u & 0xFFFF);
      regs[2 * n + 1] = static_cast<uint16_t>(u >> 16);
    }
    ASSERT_EQ(0, plc.writeHolding(100, 12, regs));
  }

  void scan(int n = 1) {
    for (int i = 0; i < n; ++i) {
      if (heartbeat) w32(122, ++hb);
      plc.scan();
      for (std::string& e : plc.takeEvents()) log.push_back(std::move(e));
    }
  }
  template <class Pred>
  bool until(Pred pred, int max_scans = 20000) {
    for (int i = 0; i < max_scans; ++i) {
      if (pred()) return true;
      scan();
    }
    return pred();
  }
  /// Scan until a started motion has ended (BUSY gone, axes at rest), plus
  /// one scan: D200-D211 are the module's values of the PREVIOUS cycle.
  bool motionDone(int max_scans = 20000) {
    scan(2);
    const bool done = until([&] { return busy() == 0 && atRest(); }, max_scans);
    scan();
    return done;
  }

  int eventIndex(const std::string& text, int from = 0) const {
    for (size_t i = static_cast<size_t>(from); i < log.size(); ++i) {
      if (log[i].find(text) != std::string::npos) return static_cast<int>(i);
    }
    return -1;
  }
  bool saw(const std::string& text) const { return eventIndex(text) >= 0; }

  /// Power-up to "ready to move": heartbeat alive, trip acknowledged by STOP,
  /// stop latch released, manual mode, servo ON.
  void bringUp() {
    scan(3);
    cmdBit(2, true);  // STOP = acknowledge the power-up heartbeat trip
    scan();
    ASSERT_TRUE(until([&] { return !st(11); }, 100));
    cmdBit(4, true);  // manual mode
    cmdBit(0, true);  // servo ON request
    scan(3);
    ASSERT_TRUE(st(1)) << "servo did not come on, D212=" << r(212);
    ASSERT_FALSE(tb(2)) << "start inhibit still active";
    ASSERT_EQ(0, r(212) & 0x1C00) << "E-stop / stop latch / heartbeat bit set";
  }

  /// Classic point_move request: target, speed %, a new Cmd_Seq, D124.1.
  void pointMove(const Joints& t, int speed_pct) {
    setTargets(t);
    w32(112, speed_pct);
    w32(120, ++cmd_seq);
    cmdBit(1, true);
  }

  /// One CT command (D150-D179 in ONE write) and the handshake. Returns
  /// false when Ct_Ack did not follow within `max_scans`.
  bool ctCommandEx(int32_t ct_cmd, int32_t slot, const std::array<int32_t, 6>& patterns,
                   const std::array<int32_t, 6>& speeds, int max_scans = 5) {
    uint16_t regs[30];
    auto put = [&regs](int idx, int32_t v) {
      const auto u = static_cast<uint32_t>(v);
      regs[idx] = static_cast<uint16_t>(u & 0xFFFF);
      regs[idx + 1] = static_cast<uint16_t>(u >> 16);
    };
    put(0, ct_cmd);
    put(2, ++ct_seq);
    put(4, slot);
    for (int n = 0; n < 6; ++n) {
      put(6 + 2 * n, patterns[static_cast<size_t>(n)]);
      put(18 + 2 * n, speeds[static_cast<size_t>(n)]);
    }
    EXPECT_EQ(0, plc.writeHolding(150, 30, regs));
    return until([&] { return r32(180) == ct_seq; }, max_scans) && r32(180) == ct_seq;
  }
  bool ctCommand(int32_t ct_cmd, int32_t slot, int32_t pattern, int32_t speed, int max_scans = 5) {
    return ctCommandEx(ct_cmd, slot, {{pattern, pattern, pattern, pattern, pattern, pattern}},
                       {{speed, speed, speed, speed, speed, speed}}, max_scans);
  }
  /// Write one CT point; returns Last_Reject after the acknowledge (-1 = no ack).
  int ctPoint(int32_t slot, const Joints& t, int32_t pattern, int32_t speed) {
    setTargets(t);
    if (!ctCommand(1, slot, pattern, speed)) return -1;
    return lastReject();
  }
  /// Arm; returns Ct_Start_OK after the acknowledge (-1 = no ack).
  int ctArm() {
    if (!ctCommand(2, 0, 0, 1)) return -1;
    return r32(182);
  }

  static Joints j(float a, float b = 0, float c = 0, float d = 0, float e = 0, float f = 0) {
    return Joints{{a, b, c, d, e, f}};
  }
};

}  // namespace plcsim_test
