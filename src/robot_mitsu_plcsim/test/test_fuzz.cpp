// Deterministic random walk over the PC-side registers and the test hooks:
// whatever a client writes, the model must stay inside its invariants.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <random>

#include "rig.hpp"

using plcsim::AxState;
using plcsim_test::Joints;
using plcsim_test::Rig;
namespace bm = plcsim::bm;

class Fuzz : public ::testing::TestWithParam<unsigned> {};

TEST_P(Fuzz, RandomWritesKeepTheInvariants) {
  std::mt19937 rng(GetParam());
  auto chance = [&](double p) { return std::uniform_real_distribution<double>(0.0, 1.0)(rng) < p; };
  auto pick = [&](int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(rng); };
  auto angle = [&](int axis) {
    static const float lo[6] = {-186, -61, -221, -361, -126, -361};
    static const float hi[6] = {186, 77, 151, 361, 126, 361};
    if (chance(0.02)) return std::numeric_limits<float>::quiet_NaN();
    if (chance(0.02)) return std::numeric_limits<float>::infinity();
    if (chance(0.03)) return hi[axis] + 5.0f;
    return std::uniform_real_distribution<float>(lo[axis], hi[axis])(rng);
  };

  Rig rig;
  rig.bringUp();
  const auto& mod = rig.plc.module();
  const auto& cfg = mod.config();
  int moved_scans = 0;
  bool ack_hook_used = false;
  for (int i = 0; i < 60000; ++i) {
    // --- the PC ---
    if (chance(0.002)) rig.heartbeat = !rig.heartbeat;
    if (chance(0.01)) rig.heartbeat = true;
    if (chance(0.05)) rig.w(124, static_cast<uint16_t>(pick(0, 0x1FF) | (chance(0.9) ? 0x11 : 0)));
    if (chance(0.03)) rig.w(126, static_cast<uint16_t>(chance(0.5) ? 0 : (1u << pick(0, 11)) | (chance(0.1) ? 0xFFFu : 0u)));
    if (chance(0.05)) {
      Joints t;
      for (int n = 0; n < 6; ++n) t[static_cast<size_t>(n)] = angle(n);
      rig.setTargets(t);
    }
    if (chance(0.03)) rig.w32(112, pick(-5, 130));
    if (chance(0.03)) {
      rig.w32(120, ++rig.cmd_seq);
      rig.cmdBit(1, true);
    }
    if (chance(0.08)) {
      uint16_t regs[30] = {0};
      auto put = [&regs](int idx, int32_t v) {
        regs[idx] = static_cast<uint16_t>(static_cast<uint32_t>(v) & 0xFFFF);
        regs[idx + 1] = static_cast<uint16_t>(static_cast<uint32_t>(v) >> 16);
      };
      put(0, chance(0.9) ? pick(1, 2) : pick(-2, 5));
      put(2, ++rig.ct_seq);
      put(4, chance(0.95) ? pick(1, 6) : pick(-3, 105));
      for (int n = 0; n < 6; ++n) {
        put(6 + 2 * n, chance(0.95) ? (chance(0.6) ? 3 : 0) : pick(-1, 4));
        put(18 + 2 * n, chance(0.97) ? pick(1, 3000000) : pick(-10, 0));
      }
      ASSERT_EQ(0, rig.plc.writeHolding(150, 30, regs));
    }
    // --- the test hooks ---
    if (chance(0.001)) rig.w(9100, 1);
    if (chance(0.02)) rig.w(9100, 0);
    if (chance(0.001)) rig.w32(9101, pick(1, 30000));
    if (chance(0.01)) rig.w32(9101, 0);
    if (chance(0.001)) rig.w(9103, static_cast<uint16_t>(pick(0, 1)));
    if (chance(0.002)) {
      const int reg = std::array<int, 4>{{9104, 9105, 9108, 9109}}[static_cast<size_t>(pick(0, 3))];
      if (reg == 9105) ack_hook_used = true;
      rig.w(reg, 1);
    }
    if (chance(0.001)) rig.w(9106, 1);
    if (chance(0.05)) rig.w(9106, 0);
    if (chance(0.002)) rig.w(9110, static_cast<uint16_t>(pick(0, 400)));
    if (chance(0.0003)) {  // PLC power cycle
      rig.w(9113, 1);
      ASSERT_EQ(0, rig.r(9113)) << "scan " << i;
      ASSERT_TRUE(rig.plc.takeDisconnectRequest()) << "scan " << i;
      ASSERT_EQ(0, rig.r32(216)) << "scan " << i;
    }
    if (chance(0.003)) {  // teleport through D9114-D9126, one write
      uint16_t regs[13];
      bool finite = true;
      for (int n = 0; n < 6; ++n) {
        float f = angle(n);  // NaN / INF now and then: the teleport must refuse those
        if (!std::isfinite(f)) finite = false;
        // A finite value is kept inside the stroke - "never outside the
        // stroke limits" is one of the invariants checked below.
        if (std::isfinite(f)) f = std::min(f, static_cast<float>(cfg.stroke_max_deg[static_cast<size_t>(n)]));
        uint32_t u;
        std::memcpy(&u, &f, sizeof(u));
        regs[2 * n] = static_cast<uint16_t>(u & 0xFFFF);
        regs[2 * n + 1] = static_cast<uint16_t>(u >> 16);
      }
      regs[12] = 1;
      const bool at_rest = rig.atRest();
      ASSERT_EQ(0, rig.plc.writeHolding(9114, 13, regs));
      ASSERT_EQ((at_rest && finite) ? 0 : 2, rig.r(9126)) << "scan " << i;
    }

    const int32_t alarm_last_scan = rig.r32(214);
    rig.scan();

    // --- invariants ---
    bool any_moving = false;
    for (int n = 0; n < 6; ++n) {
      const plcsim::Axis& ax = mod.axis(n);
      ASSERT_TRUE(std::isfinite(ax.pos_deg)) << "scan " << i << " axis " << n;
      ASSERT_TRUE(std::isfinite(ax.vel_dps)) << "scan " << i << " axis " << n;
      ASSERT_GE(ax.pos_deg, cfg.stroke_min_deg[static_cast<size_t>(n)] - 1e-9) << "scan " << i << " axis " << n;
      ASSERT_LE(ax.pos_deg, cfg.stroke_max_deg[static_cast<size_t>(n)] + 1e-9) << "scan " << i << " axis " << n;
      ASSERT_EQ(ax.vel_dps == 0.0, mod.g32(bm::feedrate(n)) == 0) << "scan " << i << " axis " << n;
      if (ax.vel_dps != 0.0) {
        any_moving = true;
        ASSERT_TRUE(ax.busy) << "moving without BUSY, scan " << i << " axis " << n;
        ASSERT_TRUE(mod.servoOn()) << "moving with the servo off, scan " << i << " axis " << n;
      }
      if (ax.st == AxState::Idle) {
        ASSERT_FALSE(ax.busy) << "scan " << i << " axis " << n;
      }
    }
    if (any_moving) ++moved_scans;
    const bool frozen = rig.r(9106) != 0;
    if (!frozen) {
      ASSERT_TRUE(rig.st(14)) << "scan " << i;
      if (rig.st(11)) {
        // Stop latch: stop level on all axes, no start signal, no JOG signal.
        for (int n = 0; n < 6; ++n) {
          ASSERT_TRUE(mod.gbit(bm::axisStop(n), 0)) << "scan " << i;
          ASSERT_FALSE(mod.gbit(bm::posStart(n), 0)) << "scan " << i;
          ASSERT_FALSE(mod.gbit(bm::jogFwd(n), 0)) << "scan " << i;
          ASSERT_FALSE(mod.gbit(bm::jogRev(n), 0)) << "scan " << i;
        }
        ASSERT_EQ(0, rig.r(126)) << "scan " << i;
        ASSERT_FALSE(rig.st(8)) << "pause latched during a stop latch, scan " << i;
      }
      if (rig.st(9)) {
        ASSERT_TRUE(rig.st(8)) << "ready without latch, scan " << i;
      }
      // Section 6 works on LAST scan's Alarm_Code.
      if (rig.st(10) || alarm_last_scan != 0) {
        ASSERT_FALSE(rig.cmd(0)) << "servo request not cleared, scan " << i;
      }
      if (rig.tb(2)) {
        // Start inhibit: nothing may be pending or start.
        ASSERT_FALSE(rig.cmd(1)) << "scan " << i;
        ASSERT_FALSE(rig.cmd(7)) << "scan " << i;
        ASSERT_FALSE(rig.cmd(8)) << "scan " << i;
        ASSERT_EQ(rig.r32(120), rig.r32(216)) << "scan " << i;
        ASSERT_FALSE(rig.tb(9)) << "scan " << i;
        ASSERT_FALSE(rig.tb(7)) << "scan " << i;
      }
      // Every CT command is acknowledged in the scan it is seen (no ack hook armed).
      if (!ack_hook_used) {
        ASSERT_EQ(rig.r32(152), rig.r32(180)) << "scan " << i;
      }
      const int32_t lr = rig.lastReject();
      ASSERT_TRUE(lr >= 0 && lr <= 8) << "scan " << i;
    }
  }
  EXPECT_GT(moved_scans, 500) << "the walk should actually move the robot";
}

INSTANTIATE_TEST_SUITE_P(Seeds, Fuzz, ::testing::Values(1u, 2u, 3u, 20260719u));
