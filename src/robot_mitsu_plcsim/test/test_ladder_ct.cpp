// In-process tests: CT engine (sections 22-24) - slot writes, validation
// codes 1..6, arm gate, Ct_Start_OK, Ct_Ack, start hold, release clean-up,
// and the CT test hooks.
#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <numeric>

#include "rig.hpp"

using plcsim::PlcConfig;
using plcsim_test::Joints;
using plcsim_test::Rig;
namespace bm = plcsim::bm;

namespace {

constexpr int32_t kV20 = 1200000;  // 20 deg/s in 1e-3 deg/min

/// Sum of the positioning data area of all six axes (to prove "nothing written").
uint64_t tableSum(const Rig& rig) {
  uint64_t sum = 0;
  for (int a = 6000; a < 12000; ++a) sum = sum * 31 + rig.plc.module().g(a);
  return sum;
}

void owner(Rig& rig) {
  rig.cmdBit(6, true);
  rig.scan();
}

}  // namespace

TEST(Ct, SlotWriteStoresIdentifierSpeedTarget) {
  Rig rig;
  rig.bringUp();
  rig.setTargets(Rig::j(1.5f, -2.5f, 3, 4, 5, -6));
  ASSERT_TRUE(rig.ctCommandEx(1, 7, {{3, 0, 3, 0, 3, 0}}, {{11, 22, 33, 44, 55, 66}}));
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(rig.ct_seq, rig.r32(180));
  const auto& m = rig.plc.module();
  EXPECT_EQ(0x0103, m.g(bm::posData(0, 7)));
  EXPECT_EQ(0x0100, m.g(bm::posData(1, 7)));
  EXPECT_EQ(0x0103, m.g(bm::posData(4, 7)));
  EXPECT_EQ(11, m.g32(bm::posData(0, 7) + 4));
  EXPECT_EQ(66, m.g32(bm::posData(5, 7) + 4));
  EXPECT_EQ(150000, m.g32(bm::posData(0, 7) + 6));
  EXPECT_EQ(-250000, m.g32(bm::posData(1, 7) + 6));
  EXPECT_EQ(-600000, m.g32(bm::posData(5, 7) + 6));
  EXPECT_EQ(6060, bm::posData(0, 7)) << "10 words per point from 6000 + 1000 x axis";
  EXPECT_EQ(1, rig.r(9006));
  // Slot 100 is the last one.
  EXPECT_EQ(0, rig.ctPoint(100, Rig::j(1), 0, 5));
  EXPECT_EQ(0x0100, m.g(6990));
  EXPECT_EQ(100000, m.g32(6996));
}

TEST(Ct, LoadSlotsAndGuardArmFlowsThroughAndStopsAtTheFinalTarget) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(6, 3), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(12, 6), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(3, Rig::j(18, 9), 0, kV20));
  ASSERT_EQ(0, rig.ctPoint(4, Rig::j(18, 9), 0, kV20));  // guard behind the last point
  EXPECT_EQ(4, rig.r(9006));
  const double t_arm = rig.plc.timeMs();
  ASSERT_EQ(1, rig.ctArm());
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(1, rig.r(9008));
  EXPECT_EQ(0, rig.r(9006));
  EXPECT_TRUE(rig.tb(9)) << "Ct_Start_Hold on the arm scan";
  EXPECT_TRUE(rig.tb(7)) << "M_Pause_Allow";
  EXPECT_TRUE(rig.saw("ct_arm ok=1 slots=4"));
  EXPECT_EQ(1, rig.plc.module().g(bm::startNo(0)));
  rig.scan();
  EXPECT_FALSE(rig.tb(9)) << "all six axes showed BUSY: hold done after one scan";
  EXPECT_TRUE(rig.tb(12));

  int max_slot = 0;
  int32_t fr_at_2 = -1, fr_at_3 = -1;
  int32_t min_fr_mid = std::numeric_limits<int32_t>::max();
  int last_slot = 0;
  for (int i = 0; i < 2000 && (rig.busy() != 0 || !rig.atRest()); ++i) {
    rig.scan();
    const int slot = rig.r(9005);
    const int32_t fr = rig.plc.module().g32(bm::feedrate(0));
    max_slot = std::max(max_slot, slot);
    if (slot == 2 && last_slot == 1) fr_at_2 = fr;
    if (slot == 3 && last_slot == 2) fr_at_3 = fr;
    if (slot == 2) min_fr_mid = std::min(min_fr_mid, fr);
    last_slot = slot;
  }
  rig.scan();  // D200-D211 show the previous module cycle
  EXPECT_EQ(kV20, fr_at_2) << "no deceleration at the 1 -> 2 switching point";
  EXPECT_EQ(kV20, fr_at_3);
  EXPECT_EQ(kV20, min_fr_mid);
  EXPECT_EQ(3, max_slot) << "the pattern-0 point ends the block; the guard is not entered";
  EXPECT_NEAR(18.0f, rig.actual(0), 1e-4f);
  EXPECT_NEAR(9.0f, rig.actual(1), 1e-4f);
  EXPECT_EQ(0, rig.r(9005));
  EXPECT_FALSE(rig.tb(12));
  // 18 deg at 20 deg/s plus one 50 ms ramp.
  EXPECT_NEAR(950.0, rig.plc.timeMs() - t_arm, 60.0);
  rig.scan(100);
  EXPECT_NEAR(18.0f, rig.actual(0), 1e-4f);
}

TEST(Ct, SpeedChangesBetweenPointsWithoutStopping) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(10), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(20), 0, kV20 / 2));
  ASSERT_EQ(1, rig.ctArm());
  rig.scan(20);
  int32_t fr_switch = -1, min_fr = std::numeric_limits<int32_t>::max();
  int last_slot = 1;
  while (rig.actual(0) < 19.0f) {
    rig.scan();
    const int slot = rig.r(9005);
    const int32_t fr = rig.plc.module().g32(bm::feedrate(0));
    if (slot == 2 && last_slot == 1) fr_switch = fr;
    min_fr = std::min(min_fr, fr);
    last_slot = slot;
    ASSERT_LT(rig.plc.cycles(), 5000u);
  }
  // Slowed towards the next point's speed before the switching point; the
  // discrete profile arrives a little above it and settles within two scans.
  EXPECT_GE(fr_switch, kV20 / 2);
  EXPECT_LE(fr_switch, kV20 / 2 + kV20 / 8);
  EXPECT_EQ(kV20 / 2, min_fr);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(20.0f, rig.actual(0), 1e-4f);
}

struct BadPoint {
  const char* name;
  int32_t slot;
  std::array<int32_t, 6> patterns;
  std::array<int32_t, 6> speeds;
  float j2;
  int32_t code;
};

class CtReject : public ::testing::TestWithParam<BadPoint> {};

TEST_P(CtReject, CodeIsReportedAckFollowsNothingIsStored) {
  const BadPoint bad = GetParam();
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(5, Rig::j(1, 1), 0, 111111));
  const uint64_t before = tableSum(rig);
  rig.setTargets(Rig::j(2, bad.j2));
  ASSERT_TRUE(rig.ctCommandEx(1, bad.slot, bad.patterns, bad.speeds)) << "Ct_Ack must echo Ct_Seq on a reject too";
  EXPECT_EQ(bad.code, rig.lastReject());
  EXPECT_EQ(before, tableSum(rig)) << "nothing may reach the positioning data";
  EXPECT_FALSE(rig.st(11)) << "no block running: no stop";
  EXPECT_TRUE(rig.saw("reject code=" + std::to_string(bad.code)));
  // The next good command clears the code.
  EXPECT_EQ(0, rig.ctPoint(5, Rig::j(2, 2), 0, 111111));
  EXPECT_NE(before, tableSum(rig));
}

INSTANTIATE_TEST_SUITE_P(
    Codes, CtReject,
    ::testing::Values(
        BadPoint{"code1_slot_0", 0, {{0, 0, 0, 0, 0, 0}}, {{9, 9, 9, 9, 9, 9}}, 1.0f, 1},
        BadPoint{"code1_slot_101", 101, {{0, 0, 0, 0, 0, 0}}, {{9, 9, 9, 9, 9, 9}}, 1.0f, 1},
        BadPoint{"code1_slot_negative", -3, {{0, 0, 0, 0, 0, 0}}, {{9, 9, 9, 9, 9, 9}}, 1.0f, 1},
        BadPoint{"code1_wins_over_the_others", 70000, {{1, 1, 1, 1, 1, 1}}, {{0, 0, 0, 0, 0, 0}}, 500.0f, 1},
        BadPoint{"code2_pattern_1", 5, {{1, 1, 1, 1, 1, 1}}, {{9, 9, 9, 9, 9, 9}}, 1.0f, 2},
        BadPoint{"code2_one_axis_pattern_2", 5, {{3, 3, 3, 3, 2, 3}}, {{9, 9, 9, 9, 9, 9}}, 1.0f, 2},
        BadPoint{"code2_pattern_negative", 5, {{0, 0, -1, 0, 0, 0}}, {{9, 9, 9, 9, 9, 9}}, 1.0f, 2},
        BadPoint{"code2_wins_over_speed", 5, {{0, 4, 0, 0, 0, 0}}, {{0, 9, 9, 9, 9, 9}}, 1.0f, 2},
        BadPoint{"code3_speed_0", 5, {{3, 3, 3, 3, 3, 3}}, {{0, 0, 0, 0, 0, 0}}, 1.0f, 3},
        BadPoint{"code3_one_axis_negative", 5, {{3, 3, 3, 3, 3, 3}}, {{9, 9, 9, 9, 9, -9}}, 1.0f, 3},
        BadPoint{"code3_wins_over_target", 5, {{0, 0, 0, 0, 0, 0}}, {{9, 0, 9, 9, 9, 9}}, 500.0f, 3},
        BadPoint{"code4_nan", 5, {{0, 0, 0, 0, 0, 0}}, {{9, 9, 9, 9, 9, 9}}, std::numeric_limits<float>::quiet_NaN(), 4},
        BadPoint{"code4_inf", 5, {{3, 3, 3, 3, 3, 3}}, {{9, 9, 9, 9, 9, 9}}, std::numeric_limits<float>::infinity(), 4},
        BadPoint{"code4_out_of_range", 5, {{3, 3, 3, 3, 3, 3}}, {{9, 9, 9, 9, 9, 9}}, 77.5f, 4}),
    [](const ::testing::TestParamInfo<BadPoint>& info) { return std::string(info.param.name); });

TEST(Ct, UnknownCommandIsCode6) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  const uint64_t before = tableSum(rig);
  for (int32_t cmd : {0, 3, 9, -1}) {
    ASSERT_TRUE(rig.ctCommand(cmd, 1, 0, 9)) << "Ct_Cmd " << cmd;
    EXPECT_EQ(6, rig.lastReject());
  }
  EXPECT_EQ(before, tableSum(rig));
  EXPECT_EQ(0, rig.r(9008));
  EXPECT_FALSE(rig.st(11));
  EXPECT_EQ(0, rig.ctPoint(1, Rig::j(1), 0, 9));
}

TEST(Ct, NoNewSeqNoEvaluation) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(1), 0, 9));
  // Same Ct_Seq, different content: ignored (Ct_Seq = Ct_Ack).
  --rig.ct_seq;
  rig.setTargets(Rig::j(50));
  ASSERT_TRUE(rig.ctCommand(1, 1, 0, 9));
  rig.scan(5);
  EXPECT_EQ(100000, rig.plc.module().g32(bm::posData(0, 1) + 6));
}

TEST(Ct, ArmRefusedByTheGateIsCode5) {
  Rig rig;
  rig.bringUp();
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(5), 0, kV20));

  // (a) without the CT owner bit D124.6
  EXPECT_EQ(0, rig.ctArm());
  EXPECT_EQ(5, rig.lastReject());
  EXPECT_FALSE(rig.tb(9));
  EXPECT_TRUE(rig.saw("ct_arm ok=0"));

  // (b) JOG held
  owner(rig);
  rig.w(126, 0x0400);  // J6+
  rig.scan(3);
  EXPECT_EQ(0, rig.ctArm());
  EXPECT_EQ(5, rig.lastReject());
  rig.w(126, 0);
  ASSERT_TRUE(rig.until([&] { return rig.busy() == 0 && rig.atRest(); }, 300));

  // (c) manual mode off
  rig.cmdBit(4, false);
  EXPECT_EQ(0, rig.ctArm());
  EXPECT_EQ(5, rig.lastReject());
  rig.cmdBit(4, true);

  // (d) servo off
  rig.cmdBit(0, false);
  rig.scan(2);
  EXPECT_EQ(0, rig.ctArm());
  EXPECT_EQ(5, rig.lastReject());
  rig.cmdBit(0, true);
  rig.scan(2);

  // (e) stop latch
  rig.cmdBit(2, true);
  rig.scan(2);
  ASSERT_TRUE(rig.st(11));
  EXPECT_EQ(0, rig.ctArm());
  EXPECT_EQ(5, rig.lastReject());
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));

  // (f) alarm present (this scan's Alarm_Code)
  rig.w32(9101, 0x2222);
  rig.scan();  // the module has the error; Alarm_Code follows in the next scan
  EXPECT_EQ(0, rig.ctArm());
  EXPECT_EQ(5, rig.lastReject());
  rig.w32(9101, 0);
  rig.cmdBit(3, true);
  rig.scan(2);
  ASSERT_EQ(0, rig.r32(214));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 2000));
  rig.cmdBit(0, true);
  rig.scan(3);
  ASSERT_TRUE(rig.st(1));

  EXPECT_EQ(0, rig.r(9008)) << "none of the refused arms started anything";
  EXPECT_NEAR(0.0f, rig.actual(0), 1e-4f);

  // Everything in order again: accepted, code cleared.
  EXPECT_EQ(1, rig.ctArm());
  EXPECT_EQ(0, rig.lastReject());
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(5.0f, rig.actual(0), 1e-4f);
}

TEST(Ct, RejectedPointWhileRunningTriggersTheStopLatch) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(30), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(60), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  rig.scan(100);
  ASSERT_EQ(0x01, rig.busy());
  const uint16_t trigs = rig.r(9009);

  EXPECT_EQ(4, rig.ctPoint(3, Rig::j(std::numeric_limits<float>::quiet_NaN()), 0, kV20));
  EXPECT_FALSE(rig.st(11)) << "M_CtRej_Stop is consumed on the NEXT scan";
  rig.scan();
  EXPECT_TRUE(rig.st(11));
  EXPECT_EQ(trigs + 1, rig.r(9009));
  EXPECT_TRUE(rig.saw("stop_latch on trig=ct_reject"));
  EXPECT_EQ(4, rig.lastReject()) << "the PC sees D212.B plus Last_Reject";
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 500));
  EXPECT_TRUE(rig.atRest());
  EXPECT_LT(rig.actual(0), 20.0f);
  EXPECT_FALSE(rig.tb(7)) << "M_Pause_Allow cleared by the stop";
  rig.scan(200);
  EXPECT_LT(rig.actual(0), 20.0f) << "the block does not go on";
}

TEST(Ct, RejectedPointWithoutOwnerBitOrAtRestDoesNotStop) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  EXPECT_EQ(1, rig.ctPoint(0, Rig::j(1), 0, 9));
  rig.scan(3);
  EXPECT_FALSE(rig.st(11));
  // BUSY (a classic move) but no owner bit: no stop either.
  rig.cmdBit(6, false);
  rig.scan(30);
  rig.pointMove(Rig::j(30), 50);
  rig.scan(20);
  ASSERT_NE(0, rig.busy());
  EXPECT_EQ(3, rig.ctPoint(2, Rig::j(1), 0, 0));
  rig.scan(3);
  EXPECT_FALSE(rig.st(11));
}

TEST(Ct, RejectedPointDuringTheStartHoldStopsAndNothingStartsAfterwards) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(30), 0, kV20));
  rig.w(9109, 1);  // the module misses the start: the hold keeps waiting for BUSY
  ASSERT_EQ(1, rig.ctArm());
  rig.scan(5);
  ASSERT_TRUE(rig.tb(9));
  ASSERT_EQ(0, rig.busy());
  EXPECT_EQ(2, rig.ctPoint(2, Rig::j(31), 7, kV20));
  rig.scan();
  EXPECT_TRUE(rig.st(11)) << "armed counts as running (M212 AND Ct_Start_Hold)";
  EXPECT_FALSE(rig.tb(9)) << "the stop cancels the hold";
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));
  rig.scan(200);
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  EXPECT_EQ(0, rig.busy());
}

TEST(Ct, MidRunSlotWriteIsEffective) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(20), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(40), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(3, Rig::j(60), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  rig.scan(50);
  ASSERT_EQ(1, rig.r(9005));
  EXPECT_EQ(0, rig.ctPoint(3, Rig::j(50), 0, kV20));  // rewrite an upcoming slot
  EXPECT_FALSE(rig.st(11));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(50.0f, rig.actual(0), 1e-4f);
}

TEST(Ct, ConsecutiveBlocksReuseTheSlots) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  for (int block = 1; block <= 3; ++block) {
    const float base = 10.0f * static_cast<float>(block - 1);
    ASSERT_EQ(0, rig.ctPoint(1, Rig::j(base + 5, -(base + 2)), 3, kV20));
    ASSERT_EQ(0, rig.ctPoint(2, Rig::j(base + 10, -(base + 4)), 0, kV20));
    ASSERT_EQ(1, rig.ctArm());
    ASSERT_TRUE(rig.motionDone());
    EXPECT_NEAR(base + 10, rig.actual(0), 1e-4f);
    EXPECT_NEAR(-(base + 4), rig.actual(1), 1e-4f);
  }
  EXPECT_EQ(3, rig.r(9008));
}

TEST(CtHooks, DropCtWriteLeavesAStaleSlot) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(10), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(20), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  ASSERT_TRUE(rig.motionDone());
  ASSERT_NEAR(20.0f, rig.actual(0), 1e-4f);

  // Next block: 20 -> 15 -> 12, but the write of slot 2 is lost.
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(15), 3, kV20));
  rig.w(9104, 1);
  EXPECT_EQ(0, rig.ctPoint(2, Rig::j(12), 0, kV20)) << "acknowledged with Last_Reject = 0";
  EXPECT_EQ(0, rig.r(9104)) << "counts down";
  EXPECT_EQ(2000000, rig.plc.module().g32(bm::posData(0, 2) + 6)) << "slot 2 still holds the OLD point";
  EXPECT_TRUE(rig.saw("hook drop ct_write slot=2"));
  ASSERT_EQ(1, rig.ctArm());
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(20.0f, rig.actual(0), 1e-4f) << "the block ran into the stale point";
}

TEST(CtHooks, DropCtWriteOfANeverWrittenSlotRaisesTheControlMethodError) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(10), 3, kV20));
  rig.w(9104, 1);
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(20), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  ASSERT_TRUE(rig.until([&] { return rig.r32(214) != 0; }, 2000));
  EXPECT_EQ(0x1B24, rig.r32(214)) << "identifier 0 = control method setting error";
  EXPECT_TRUE(rig.saw("axis_error axis=2 code=0x1B24")) << "the zero-travel axes hit the bad slot first";
  rig.scan(3);
  EXPECT_TRUE(rig.st(11)) << "alarm -> stop latch";
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 500));
  EXPECT_LT(rig.actual(0), 10.0f) << "axis 1 was stopped by the alarm sequence";
  EXPECT_FALSE(rig.st(1)) << "... and the servo is off";
}

TEST(CtHooks, DropCtAckSwallowsTheCommand) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  const int32_t reject_before = rig.lastReject();
  rig.w(9105, 1);
  rig.setTargets(Rig::j(9));
  EXPECT_FALSE(rig.ctCommand(1, 1, 0, kV20, 30)) << "no Ct_Ack";
  EXPECT_NE(rig.ct_seq, rig.r32(180));
  EXPECT_EQ(0, rig.r(9105));
  EXPECT_EQ(0, rig.plc.module().g(bm::posData(0, 1))) << "the command was not executed";
  EXPECT_EQ(reject_before, rig.lastReject());
  // The PC's retry - the same Ct_Seq written again - is taken.
  --rig.ct_seq;
  EXPECT_TRUE(rig.ctCommand(1, 1, 0, kV20));
  EXPECT_EQ(900000, rig.plc.module().g32(bm::posData(0, 1) + 6));
  // So is a retry with a new Ct_Seq.
  rig.w(9105, 1);
  EXPECT_FALSE(rig.ctCommand(2, 0, 0, 1, 30));
  EXPECT_EQ(0, rig.r(9008));
  EXPECT_EQ(1, rig.ctArm());
}

TEST(CtHooks, DropCtStartReportsOkButNeverStarts) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(10), 0, kV20));
  rig.w(9109, 1);
  ASSERT_EQ(1, rig.ctArm()) << "Ct_Start_OK = 1";
  EXPECT_EQ(0, rig.r(9109));
  // The hold keeps the six start bits TRUE for Ct_Start_Hold_Cnt = 50 scans.
  int held = 1;  // the arm scan
  while (rig.tb(9) && held < 100) {
    EXPECT_TRUE(rig.plc.module().gbit(bm::posStart(2), 0));
    rig.scan();
    ++held;
  }
  EXPECT_EQ(51, held) << "50 scans with the start bits TRUE, released on the next";
  EXPECT_TRUE(rig.saw("ct_start_hold give_up"));
  rig.scan();
  EXPECT_FALSE(rig.plc.module().gbit(bm::posStart(2), 0));
  rig.scan(100);
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  EXPECT_EQ(0, rig.busy());
  EXPECT_FALSE(rig.st(11)) << "set C4: the give-up is not a stop";
  // A retry of the arm starts the block.
  ASSERT_EQ(1, rig.ctArm());
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(10.0f, rig.actual(0), 1e-4f);
}

TEST(CtRelease, HoldsTheStopBitsFor20ScansAndClearsPauseAllow) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(3), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  ASSERT_TRUE(rig.motionDone());
  EXPECT_TRUE(rig.tb(7));
  rig.cmdBit(6, false);
  int held = 0;
  for (int i = 0; i < 40; ++i) {
    rig.scan();
    if (rig.plc.module().gbit(bm::axisStop(4), 0)) ++held;
  }
  EXPECT_EQ(20, held);
  EXPECT_FALSE(rig.tb(7));
  EXPECT_FALSE(rig.st(11)) << "the release hold is not the stop latch";
  EXPECT_TRUE(rig.saw("ct_release hold=20"));
}

TEST(CtRelease, NewOwnerOrStopCancelsTheHold) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  rig.cmdBit(6, false);
  rig.scan(3);
  ASSERT_TRUE(rig.plc.module().gbit(bm::axisStop(0), 0));
  rig.cmdBit(6, true);
  rig.scan();
  EXPECT_FALSE(rig.plc.module().gbit(bm::axisStop(0), 0));
  EXPECT_EQ(0, rig.plc.ladder().v.Ct_Cleanup_Cnt);
  // Release during a stop latch does not arm the hold.
  rig.cmdBit(2, true);
  rig.scan(2);
  rig.cmdBit(6, false);
  rig.scan();
  EXPECT_EQ(0, rig.plc.ladder().v.Ct_Cleanup_Cnt);
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));
  rig.scan();
  EXPECT_FALSE(rig.plc.module().gbit(bm::axisStop(0), 0)) << "no [Cd.180] left behind after D212.B dropped";
}

// Ladder trait: section 15 does not look at Ct_Cleanup_Cnt. A point_move
// that arrives within the 20 scans after a CT release is acknowledged, its
// one-scan start pulse meets [Cd.180] = ON and the module refuses it.
TEST(CtRelease, TraitPointMoveDuringTheReleaseHoldIsAcknowledgedButLost) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  rig.cmdBit(6, false);
  rig.scan(5);
  rig.pointMove(Rig::j(10), 100);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_TRUE(rig.saw("start_ignored reason=stop_signal axes=0x3f"));
  rig.scan(300);
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
}

// Final round (LAD-1 follow-up): the arm gate has "AND NOT M_Any_Busy". An
// arm while all six axes are still BUSY is refused with code 5 (it used to be
// accepted with Ct_Start_OK = 1, section 24 took "all six BUSY" for "all six
// accepted the start" and the block never ran).
TEST(CtStartHold, ArmWhileAllSixAxesAreBusyIsRefusedWithCode5) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(20, 20, 20, 20, 20, 20), 20);
  rig.scan(10);
  ASSERT_EQ(0x3F, rig.busy());
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(-5, -5, -5, -5, -5, -5), 0, kV20));
  ASSERT_EQ(0, rig.ctArm());
  EXPECT_EQ(5, rig.lastReject());
  EXPECT_FALSE(rig.tb(9)) << "no hold";
  EXPECT_TRUE(rig.saw("ct_arm ok=0"));
  ASSERT_TRUE(rig.motionDone());
  rig.scan(100);
  for (int n = 0; n < 6; ++n) EXPECT_NEAR(20.0f, rig.actual(n), 1e-4f) << "the point_move finished undisturbed";
  EXPECT_EQ(0, rig.r(9008));

  // BUSY has dropped: the same block is armed and runs on all six axes.
  ASSERT_EQ(1, rig.ctArm());
  EXPECT_EQ(0, rig.lastReject());
  ASSERT_TRUE(rig.motionDone());
  for (int n = 0; n < 6; ++n) EXPECT_NEAR(-5.0f, rig.actual(n), 1e-4f);
  EXPECT_EQ(1, rig.r(9008));
}

// Final round (LAD-1 follow-up): an arm while ONE axis is still BUSY from the
// previous block is refused with code 5 and nothing starts. Before, the arm
// was accepted and the BUSY axis never got its start: the new block ran
// without it (the old traits TraitAxisStillBusyFromThePreviousBlockIsLeftOut
// and ArmWhileOneAxisIsBusyStartsItWhenItFinishes). The next arm, sent after
// BUSY dropped, runs all six axes. Both module readings of zero travel.
class CtArmWhileBusy : public ::testing::TestWithParam<bool> {};

TEST_P(CtArmWhileBusy, OneAxisStillBusyIsRefusedNothingStartsAndTheNextArmRunsAllSix) {
  PlcConfig cfg;
  cfg.module.zero_travel_busy = GetParam();
  Rig rig(cfg);
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(10), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  ASSERT_TRUE(rig.until([&] { return rig.actual(0) > 9.5f; }, 1000));
  ASSERT_EQ(0x01, rig.busy());
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(4, 4, 4, 4, 4, 4), 0, kV20));  // next block into the same slot
  ASSERT_EQ(0, rig.ctArm()) << "axis 1 is still BUSY";
  EXPECT_EQ(5, rig.lastReject());
  EXPECT_FALSE(rig.tb(9)) << "no hold";
  for (int n = 0; n < 6; ++n) {
    EXPECT_FALSE(rig.plc.module().gbit(bm::posStart(n), 0)) << "no start bit, axis " << n + 1;
  }
  ASSERT_TRUE(rig.motionDone());
  rig.scan(100);
  EXPECT_NEAR(10.0f, rig.actual(0), 1e-4f) << "the old block finished";
  for (int n = 1; n < 6; ++n) EXPECT_FLOAT_EQ(0.0f, rig.actual(n)) << "no partial-axis block";
  EXPECT_EQ(1, rig.r(9008)) << "one accepted arm so far";

  ASSERT_EQ(1, rig.ctArm()) << "BUSY has dropped";
  ASSERT_TRUE(rig.motionDone());
  rig.scan(100);
  for (int n = 0; n < 6; ++n) EXPECT_NEAR(4.0f, rig.actual(n), 1e-4f) << "all six ran the new block";
}

INSTANTIATE_TEST_SUITE_P(ZeroTravelBusy, CtArmWhileBusy, ::testing::Bool());

// Module assumption M4 switched to "a zero-travel axis never shows BUSY"
// (ladder note C4). The hold then lasts the full 50 scans. Final round
// (LAD-1): an axis whose BUSY has already dropped - it FINISHED the block -
// is remembered in M_CtSeen1..6 and its start bit is NOT raised again while
// the hold is still waiting for the others. (Before: a block shorter than
// the hold was executed a second time from No.1 - the old trait
// TraitNeverBusyAxisKeepsTheHoldAndRestartsAShortBlock.)
TEST(CtStartHold, NeverBusyAxisKeepsTheHoldButAShortBlockRunsOnce) {
  PlcConfig cfg;
  cfg.module.zero_travel_busy = false;
  Rig rig(cfg);
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(1.0f), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(2.0f), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  rig.scan(3);
  EXPECT_EQ(0x01, rig.busy());
  EXPECT_TRUE(rig.tb(9)) << "axes 2..6 never show BUSY";
  EXPECT_TRUE(rig.plc.ladder().v.M_CtSeen[0]);
  EXPECT_FALSE(rig.plc.ladder().v.M_CtSeen[1]);
  int arrivals = 0;
  int axis1_start_scans_after_arrival = 0;
  bool was_busy = true;
  bool held_at_arrival = false;
  float min_after_arrival = 2.0f;
  for (int i = 0; i < 400; ++i) {
    rig.scan();
    const bool b = rig.busy() != 0;
    if (was_busy && !b) {
      ++arrivals;
      if (arrivals == 1) held_at_arrival = rig.tb(9);
    }
    if (arrivals > 0) {
      min_after_arrival = std::min(min_after_arrival, rig.actual(0));
      if (rig.plc.module().gbit(bm::posStart(0), 0)) ++axis1_start_scans_after_arrival;
    }
    was_busy = b;
  }
  EXPECT_TRUE(held_at_arrival) << "the block ended INSIDE the hold - the case that used to restart";
  EXPECT_EQ(1, arrivals) << "the table ran once";
  EXPECT_EQ(0, axis1_start_scans_after_arrival) << "no second [Cd.184] for the finished axis";
  EXPECT_GT(min_after_arrival, 1.99f) << "the axis never went back towards point 1";
  EXPECT_NEAR(2.0f, rig.actual(0), 1e-4f);
  EXPECT_TRUE(rig.saw("ct_start_hold give_up")) << "the hold still runs out for the axes that never show BUSY";
  EXPECT_FALSE(rig.tb(9));

  // The next arm starts from a clean memory: the same block runs again, once.
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(1.0f), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(0.0f), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  EXPECT_FALSE(rig.plc.ladder().v.M_CtSeen[0]) << "cleared by the arm";
  ASSERT_TRUE(rig.motionDone());
  rig.scan(100);
  EXPECT_NEAR(0.0f, rig.actual(0), 1e-4f);
}

// The stragglers keep their start level for the whole hold: an axis that has
// been seen drops out, the others stay TRUE until the count runs out.
TEST(CtStartHold, OnlyAxesNotSeenBusyKeepTheStartBit) {
  PlcConfig cfg;
  cfg.module.zero_travel_busy = false;
  Rig rig(cfg);
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(15, 0, 15), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  rig.scan(5);
  ASSERT_TRUE(rig.tb(9));
  ASSERT_EQ(0x05, rig.busy());
  const auto& mod = rig.plc.module();
  EXPECT_FALSE(mod.gbit(bm::posStart(0), 0));
  EXPECT_TRUE(mod.gbit(bm::posStart(1), 0));
  EXPECT_FALSE(mod.gbit(bm::posStart(2), 0));
  EXPECT_TRUE(mod.gbit(bm::posStart(5), 0));
  // A STOP cancels the hold; the memory does not matter until the next arm.
  rig.cmdBit(2, true);
  rig.scan();
  EXPECT_FALSE(rig.tb(9));
  EXPECT_FALSE(mod.gbit(bm::posStart(1), 0));
}

TEST(CtStartHold, NeverBusyAxisLongBlockRunsOnce) {
  PlcConfig cfg;
  cfg.module.zero_travel_busy = false;
  Rig rig(cfg);
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(15), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  int held = 1;
  while (rig.tb(9) && held < 100) {
    rig.scan();
    ++held;
  }
  EXPECT_EQ(51, held);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(15.0f, rig.actual(0), 1e-4f);
  EXPECT_FALSE(rig.st(11));
}

// Ladder trait: M500 has no term for the CT owner bit. A JOG bit set while a
// CT block runs is accepted; the module refuses it only on the axes that are
// operating, so an axis the block does not move is jogged in the middle of
// the block. (README "What must be emulated" lists a JOG lock-out during CT;
// the ST file has none.)
TEST(Ct, TraitJogIsNotLockedOutWhileABlockRuns) {
  Rig rig;
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(40), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  rig.scan(50);
  ASSERT_EQ(0x01, rig.busy());
  rig.w(126, 0x0004 | 0x0001);  // J2+ (idle axis) and J1+ (running axis)
  rig.scan(50);
  EXPECT_EQ(0x0005, rig.r(126)) << "not cleared";
  EXPECT_GT(rig.actual(1), 0.5f) << "J2 jogs during the block";
  EXPECT_TRUE(rig.saw("start_ignored reason=operating axes=0x01"));
  rig.w(126, 0);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(40.0f, rig.actual(0), 1e-4f) << "the block itself is not disturbed";
}

// Module reading "BUSY stays ON until abort" (PLCSIM_CT_STOP_BUSY=until_abort)
// + the arm gate's "AND NOT M_Any_Busy" (final round): after a STOP inside a
// CT block all six BUSY bits stay ON, so every further arm is REFUSED with
// code 5 until a point_move / JOG has replaced the stopped operation (ST
// header VERIFY item 19). Before the final round the arm was a silent no-op
// with Ct_Start_OK = 1.
TEST(CtStartHold, TraitBusyStuckAfterAStopRefusesEveryArmUntilAPointMoveRan) {
  PlcConfig cfg;
  cfg.module.ct_stop_busy = plcsim::ModuleConfig::CtStopBusy::UntilAbort;
  Rig rig(cfg);
  rig.bringUp();
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(20, 20, 20, 20, 20, 20), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(40, 40, 40, 40, 40, 40), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  rig.scan(100);
  rig.cmdBit(2, true);
  rig.scan();
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 200));
  ASSERT_TRUE(rig.atRest());
  EXPECT_EQ(0x3F, rig.busy()) << "stopped inside the table: BUSY stays ON in this reading";
  const float p = rig.actual(0);

  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(0, 0, 0, 0, 0, 0), 0, kV20));
  ASSERT_EQ(0, rig.ctArm()) << "refused: BUSY is still ON";
  EXPECT_EQ(5, rig.lastReject());
  EXPECT_FALSE(rig.tb(9));
  rig.scan(300);
  EXPECT_FLOAT_EQ(p, rig.actual(0)) << "nothing started";
  ASSERT_EQ(0, rig.ctArm()) << "... and stays refused";

  // A classic point_move is accepted by the stopped axes and clears BUSY.
  rig.cmdBit(6, false);
  rig.scan(25);
  rig.pointMove(Rig::j(0, 0, 0, 0, 0, 0), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(0.0f, rig.actual(0), 1e-4f);
  EXPECT_EQ(0, rig.busy());

  // With BUSY gone a block can be armed again.
  owner(rig);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(3, 3, 3, 3, 3, 3), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(3.0f, rig.actual(0), 1e-4f);
}
