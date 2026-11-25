// In-process tests: classic point_move (section 15) and its refusals
// (section 5 validation, Last_Reject = 7; closed second gate, Last_Reject =
// 8; M_Cmd_Rej), requests the first gate holds back, Common_Speed (section 4).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rig.hpp"

using plcsim::PlcConfig;
using plcsim_test::Joints;
using plcsim_test::Rig;

TEST(PointMove, ReachesTheTargetWithCmdAck) {
  Rig rig;
  rig.bringUp();
  const Joints target = Rig::j(12.5f, -20.0f, 30.0f, -40.0f, 50.0f, -60.0f);
  rig.pointMove(target, 100);
  EXPECT_NE(rig.cmd_seq, rig.cmdAck());
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck()) << "acknowledged on the trigger scan";
  EXPECT_FALSE(rig.cmd(1)) << "D124.1 cleared by the PLC";
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(1, rig.r(9007));
  EXPECT_TRUE(rig.tb(7)) << "M_Pause_Allow after a classic start";
  EXPECT_EQ(0x3F, rig.busy()) << "all six axes BUSY one scan after the start pulse";
  // The start signals are a one-scan pulse.
  EXPECT_TRUE(rig.plc.module().gbit(plcsim::bm::posStart(0), 0));
  rig.scan();
  EXPECT_FALSE(rig.plc.module().gbit(plcsim::bm::posStart(0), 0));
  // Positioning data No.2 was written, identifier H0100.
  EXPECT_EQ(0x0100, rig.plc.module().g(plcsim::bm::posData(3, 2)));
  EXPECT_EQ(2000000, rig.plc.module().g32(plcsim::bm::posData(3, 2) + 4));
  EXPECT_EQ(-4000000, rig.plc.module().g32(plcsim::bm::posData(3, 2) + 6));
  EXPECT_EQ(2, rig.plc.module().g(plcsim::bm::startNo(5)));

  ASSERT_TRUE(rig.motionDone());
  for (int n = 0; n < 6; ++n) EXPECT_NEAR(target[static_cast<size_t>(n)], rig.actual(n), 1e-4f) << "J" << n + 1;
  EXPECT_TRUE(rig.saw("move_start seq="));
  EXPECT_TRUE(rig.saw("motion_done"));
  // 60 deg at 33.3 deg/s + ramps: about 1.9 s = 470 scans.
  EXPECT_NEAR(1900.0, rig.plc.timeMs() - 80.0, 250.0);
}

TEST(PointMove, SpeedIsThePercentageOfTwoMillion) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(20), 30);
  rig.scan(60);
  EXPECT_EQ(600000, rig.plc.module().g32(plcsim::bm::feedrate(0)));
  // Max_Speed_Reg (D132) overrides the 100 % value.
  ASSERT_TRUE(rig.motionDone());
  rig.w32(132, 1000000);
  rig.pointMove(Rig::j(0), 30);
  rig.scan(60);
  EXPECT_EQ(300000, rig.plc.module().g32(plcsim::bm::feedrate(0)));
}

TEST(PointMove, CommonSpeedIsClamped) {
  Rig rig;
  rig.bringUp();
  rig.w32(112, 250);
  rig.scan();
  EXPECT_EQ(100, rig.r32(112));
  rig.w32(112, 0);
  rig.scan();
  EXPECT_EQ(10, rig.r32(112));
  // "< 1", not "= 0": a negative value is the default too (it used to be
  // clamped to 0 and reached the module as speed 0).
  rig.w32(112, -5);
  rig.scan();
  EXPECT_EQ(10, rig.r32(112));
  rig.w32(112, std::numeric_limits<int32_t>::min());
  rig.scan();
  EXPECT_EQ(10, rig.r32(112));
  rig.w32(112, 1);
  rig.scan();
  EXPECT_EQ(1, rig.r32(112)) << "1 % is the smallest speed";
  EXPECT_EQ(20000, rig.plc.ladder().v.Common_Speed_Cmd);
}

TEST(PointMove, SameCmdSeqDoesNotRetrigger) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(3), 100);
  ASSERT_TRUE(rig.motionDone());
  rig.setTargets(Rig::j(9));
  rig.cmdBit(1, true);  // D124.1 again, Cmd_Seq unchanged
  rig.scan(100);
  EXPECT_NEAR(3.0f, rig.actual(0), 1e-4f);
  EXPECT_EQ(1, rig.r(9007));
  EXPECT_TRUE(rig.cmd(1)) << "nothing consumes D124.1 when Cmd_Seq = Cmd_Ack";
  EXPECT_TRUE(rig.st(4)) << "D212.4 start request";
}

struct BadTarget {
  const char* name;
  int axis;
  float value;
};

class PointMoveRefusal : public ::testing::TestWithParam<BadTarget> {};

TEST_P(PointMoveRefusal, InvalidTargetIsCode7AndStaysRefused) {
  const BadTarget bad = GetParam();
  Rig rig;
  rig.bringUp();
  Joints t = Rig::j(5, 5, 5, 5, 5, 5);
  t[static_cast<size_t>(bad.axis)] = bad.value;
  const int32_t ack_before = rig.cmdAck();
  rig.pointMove(t, 100);
  rig.scan();
  EXPECT_EQ(7, rig.lastReject());
  EXPECT_EQ(ack_before, rig.cmdAck()) << "Cmd_Ack is NOT advanced";
  EXPECT_FALSE(rig.cmd(1)) << "D124.1 cleared";
  EXPECT_FALSE(rig.tb(10)) << "M_Target_OK";
  EXPECT_TRUE(rig.tb(11)) << "M_Cmd_Rej";
  EXPECT_TRUE(rig.saw("reject code=7"));
  rig.scan(50);
  EXPECT_EQ(0, rig.busy());
  EXPECT_EQ(0, rig.r(9007));
  for (int n = 0; n < 6; ++n) EXPECT_FLOAT_EQ(0.0f, rig.actual(n));

  // The same Cmd_Seq with a now valid target: refused again.
  rig.setTargets(Rig::j(5, 5, 5, 5, 5, 5));
  rig.scan();
  EXPECT_TRUE(rig.tb(10));
  rig.w32(184, 0);  // test only: zero the code to show that it is written again
  rig.cmdBit(1, true);
  rig.scan();
  EXPECT_EQ(7, rig.lastReject());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(ack_before, rig.cmdAck());
  rig.scan(50);
  EXPECT_EQ(0, rig.r(9007));

  // A new Cmd_Seq is accepted and clears the code.
  rig.pointMove(Rig::j(5, 5, 5, 5, 5, 5), 100);
  rig.scan();
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_FALSE(rig.tb(11));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(5.0f, rig.actual(2), 1e-4f);
}

INSTANTIATE_TEST_SUITE_P(
    Targets, PointMoveRefusal,
    ::testing::Values(BadTarget{"nan_j1", 0, std::numeric_limits<float>::quiet_NaN()},
                      BadTarget{"nan_j6", 5, -std::numeric_limits<float>::quiet_NaN()},
                      BadTarget{"inf_j3", 2, std::numeric_limits<float>::infinity()},
                      BadTarget{"neg_inf_j4", 3, -std::numeric_limits<float>::infinity()},
                      BadTarget{"j1_above", 0, 186.5f}, BadTarget{"j1_below", 0, -186.5f},
                      BadTarget{"j2_above", 1, 77.01f}, BadTarget{"j2_below", 1, -61.5f},
                      BadTarget{"j3_above", 2, 151.5f}, BadTarget{"j3_below", 2, -221.5f},
                      BadTarget{"j4_above", 3, 361.5f}, BadTarget{"j5_below", 4, -126.5f},
                      BadTarget{"j6_huge", 5, 1.0e30f}),
    [](const ::testing::TestParamInfo<BadTarget>& info) { return std::string(info.param.name); });

TEST(PointMove, LimitsAreInclusiveAndMinusZeroIsValid) {
  Rig rig;
  rig.bringUp();
  rig.setTargets(Joints{{186.0f, 77.0f, -221.0f, 361.0f, -126.0f, -361.0f}});
  rig.scan();
  EXPECT_TRUE(rig.tb(10));
  rig.setTargets(Joints{{-0.0f, 0.0f, 1e-39f /* denormal */, 0, 0, 0}});
  rig.scan();
  EXPECT_TRUE(rig.tb(10));
}

TEST(PointMove, InvalidTargetKeepsTheLastConvertedValues) {
  Rig rig;
  rig.bringUp();
  rig.setTargets(Rig::j(7));
  rig.scan();
  EXPECT_EQ(700000, rig.plc.ladder().v.J_Target_Cmd[0]);
  rig.setTargets(Rig::j(std::numeric_limits<float>::quiet_NaN()));
  rig.scan();
  EXPECT_EQ(700000, rig.plc.ladder().v.J_Target_Cmd[0]) << "conversion skipped";
}

// Final round (LAD-3): the reserved bit D124.5 (M211) no longer holds a
// request back - it is refused with code 8 like the second gate, so nothing
// starts by itself when the bit is cleared. (It used to stay pending and
// start on the scan the bit fell.)
TEST(PointMove, ReservedBit5IsCode8NothingIsQueuedAndNothingStartsWhenItClears) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(5, true);  // D124.5 reserved (was Follow)
  const int32_t ack_before = rig.cmdAck();
  rig.pointMove(Rig::j(4), 100);
  rig.scan();
  EXPECT_EQ(8, rig.lastReject());
  EXPECT_EQ(ack_before, rig.cmdAck()) << "Cmd_Ack is NOT advanced";
  EXPECT_FALSE(rig.cmd(1)) << "D124.1 cleared: nothing stays queued";
  EXPECT_TRUE(rig.tb(11)) << "M_Cmd_Rej";
  EXPECT_TRUE(rig.saw("reject code=8 seq=" + std::to_string(rig.cmd_seq)));
  rig.scan(30);
  EXPECT_EQ(0, rig.r(9007));
  rig.cmdBit(5, false);
  rig.scan(200);
  EXPECT_EQ(0, rig.r(9007)) << "nothing starts when the bit is cleared";
  EXPECT_EQ(0, rig.busy());
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));

  // The same Cmd_Seq again with the bit clear: still refused, still code 8.
  rig.cmdBit(1, true);
  rig.scan();
  EXPECT_EQ(8, rig.lastReject());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(0, rig.r(9007));

  // A new Cmd_Seq is accepted.
  rig.pointMove(Rig::j(4), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_NEAR(4.0f, rig.actual(0), 1e-4f);
}

// Section 15, second gate (manual mode, module ready, forced stop released,
// servo ON). A request the gate cannot start NOW is REFUSED with
// Last_Reject = 8 - same bookkeeping as code 7 (D124.1 cleared, Cmd_Ack not
// advanced, the sequence remembered). It used to stay queued and start by
// itself on the scan the gate opened (the old trait P2.5).
TEST(PointMove, GateClosedIsCode8NothingIsQueuedAndNothingStartsOnServoOn) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(0, false);
  rig.scan(2);
  ASSERT_FALSE(rig.st(1));
  const int32_t ack_before = rig.cmdAck();
  rig.pointMove(Rig::j(6), 100);
  rig.scan();
  EXPECT_EQ(8, rig.lastReject());
  EXPECT_EQ(ack_before, rig.cmdAck()) << "Cmd_Ack is NOT advanced";
  EXPECT_FALSE(rig.cmd(1)) << "D124.1 cleared: nothing stays queued";
  EXPECT_TRUE(rig.st(4)) << "D212.4 is M126, the copy decoded in section 1: it shows the request for this one scan";
  EXPECT_TRUE(rig.tb(10)) << "the target itself is valid";
  EXPECT_TRUE(rig.tb(11)) << "M_Cmd_Rej";
  EXPECT_TRUE(rig.saw("reject code=8 seq=" + std::to_string(rig.cmd_seq)));
  EXPECT_EQ(0, rig.r(9007));

  rig.scan();
  EXPECT_FALSE(rig.st(4));

  rig.cmdBit(0, true);  // the servo is switched on ...
  rig.scan(200);
  ASSERT_TRUE(rig.st(1));
  EXPECT_EQ(0, rig.r(9007)) << "... and nothing starts by itself";
  EXPECT_EQ(0, rig.busy());
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  EXPECT_EQ(8, rig.lastReject()) << "the code stays until the next evaluation";
  EXPECT_EQ(ack_before, rig.cmdAck());

  // The same Cmd_Seq again, the gate now open, the target valid: refused
  // again, and the code is still 8 (not 7).
  rig.cmdBit(1, true);
  rig.scan();
  EXPECT_EQ(8, rig.lastReject());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(ack_before, rig.cmdAck());
  EXPECT_EQ(0, rig.r(9007));

  // A new Cmd_Seq is accepted and clears the code.
  rig.pointMove(Rig::j(6), 100);
  rig.scan();
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_FALSE(rig.tb(11));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(6.0f, rig.actual(0), 1e-4f);
}

struct ClosedGate {
  const char* name;
  int which;  // 0 = manual mode off, 1 = module not ready, 2 = forced stop not released
};

class PointMoveGate : public ::testing::TestWithParam<ClosedGate> {};

TEST_P(PointMoveGate, EveryTermOfTheSecondGateRefusesWithCode8) {
  Rig rig;
  rig.bringUp();
  auto& mod = rig.plc.module();
  switch (GetParam().which) {
    case 0:
      rig.cmdBit(4, false);  // D124.4
      break;
    case 1:
      // M320 = U1\G31500.0 as the ladder reads it in the next scan (the
      // module sets it again in its own cycle after the scan).
      mod.setGbit(plcsim::bm::kModuleStatus, 0, false);
      break;
    case 2:
      mod.setG(plcsim::bm::kForcedStopStatus, 0);  // M330 = (U1\G4231 = 1)
      break;
  }
  const int32_t ack_before = rig.cmdAck();
  rig.pointMove(Rig::j(0, 0, 9), 100);
  rig.scan();
  EXPECT_EQ(8, rig.lastReject());
  EXPECT_EQ(ack_before, rig.cmdAck());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_FALSE(mod.gbit(plcsim::bm::posStart(2), 0)) << "no start pulse";
  EXPECT_EQ(0, mod.g(plcsim::bm::posData(2, 2))) << "nothing written to positioning data No.2";
  rig.cmdBit(4, true);
  rig.cmdBit(0, true);
  rig.scan(100);
  EXPECT_EQ(0, rig.r(9007));
  EXPECT_FLOAT_EQ(0.0f, rig.actual(2));
}

INSTANTIATE_TEST_SUITE_P(Terms, PointMoveGate,
                         ::testing::Values(ClosedGate{"manual_mode_off", 0}, ClosedGate{"module_not_ready", 1},
                                           ClosedGate{"forced_stop", 2}),
                         [](const ::testing::TestParamInfo<ClosedGate>& info) { return std::string(info.param.name); });

// The target check comes first: an invalid target behind a closed gate is
// code 7, and a sequence refused with 8 whose target is invalid when it is
// re-submitted reads 7 as well.
TEST(PointMove, InvalidTargetWinsOverTheClosedGate) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(0, false);
  rig.scan(2);
  rig.pointMove(Rig::j(999), 100);
  rig.scan();
  EXPECT_EQ(7, rig.lastReject());

  rig.pointMove(Rig::j(5), 100);
  rig.scan();
  ASSERT_EQ(8, rig.lastReject());
  rig.setTargets(Rig::j(std::numeric_limits<float>::quiet_NaN()));
  rig.cmdBit(1, true);  // same Cmd_Seq, target now invalid
  rig.scan();
  EXPECT_EQ(7, rig.lastReject());
  EXPECT_FALSE(rig.cmd(1));
}

// Ladder trait: the "keeps code 8" rule looks at Last_Reject itself. When a
// CT command was evaluated in between (it writes its own code, 0 when
// accepted), the re-submitted sequence is still refused but reads 7 -
// although its target is valid and the gate may be open.
TEST(PointMove, TraitResubmittedCode8SequenceReads7AfterACtCommandOverwroteTheCode) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(0, false);
  rig.scan(2);
  rig.pointMove(Rig::j(5), 100);
  rig.scan();
  ASSERT_EQ(8, rig.lastReject());
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(5), 0, 1000)) << "an accepted CT slot write: Last_Reject = 0";
  rig.cmdBit(1, true);
  rig.scan();
  EXPECT_EQ(7, rig.lastReject());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(0, rig.r(9007));
}

// Ladder trait, deliberately left by the final round (LAD-3): the CT owner
// bit D124.6 is the one term of the first gate (M501) that still holds a
// request back without refusing it - a JOG bit and D124.5 are code 8 now.
// The old GUI can issue the next MOVEJ while its MOVEL worker is still
// releasing D124.6, so a refusal there would fail a program that runs today.
// A request held by the CT owner bit goes out on the scan D124.6 falls - the
// scan on which section 23 raises the stop bits for its 20-scan release
// hold. It is acknowledged and the module refuses the start: lost (see P2.3).
TEST(PointMove, TraitRequestHeldByTheCtOwnerBitGoesOutOnReleaseAndIsLost) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(6, true);
  rig.scan();
  rig.pointMove(Rig::j(4), 100);
  rig.scan(30);
  EXPECT_EQ(0, rig.r(9007));
  EXPECT_NE(rig.cmd_seq, rig.cmdAck());
  EXPECT_TRUE(rig.cmd(1)) << "pending, not refused";
  EXPECT_EQ(0, rig.lastReject());
  rig.cmdBit(6, false);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck()) << "acknowledged on the release scan";
  EXPECT_EQ(1, rig.r(9007));
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_TRUE(rig.saw("start_ignored reason=stop_signal axes=0x3f"));
  rig.scan(200);
  EXPECT_EQ(0, rig.busy());
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0)) << "the move never ran";
}

// Final round (LAD-3): a point_move requested while a JOG bit is set is
// refused with code 8. It used to stay pending and start by itself on the
// scan the JOG button was released (with the JOG axis still decelerating).
TEST(PointMove, JogHeldIsCode8AndNothingStartsOnJogRelease) {
  Rig rig;
  rig.bringUp();
  rig.w(126, 0x0004);  // J2+
  rig.scan(20);
  const int32_t ack_before = rig.cmdAck();
  rig.pointMove(Rig::j(0, 0, 8), 100);
  rig.scan();
  EXPECT_EQ(8, rig.lastReject()) << "JOG always wins";
  EXPECT_EQ(ack_before, rig.cmdAck()) << "Cmd_Ack is NOT advanced";
  EXPECT_FALSE(rig.cmd(1)) << "D124.1 cleared: nothing stays queued";
  EXPECT_TRUE(rig.tb(11)) << "M_Cmd_Rej";
  EXPECT_EQ(0x0004, rig.r(126)) << "the JOG itself is not disturbed";
  EXPECT_FALSE(rig.plc.module().gbit(plcsim::bm::posStart(2), 0)) << "no start pulse";
  EXPECT_EQ(0, rig.plc.module().g(plcsim::bm::posData(2, 2))) << "nothing written to positioning data No.2";
  rig.scan(20);
  EXPECT_EQ(0, rig.r(9007));
  EXPECT_GT(rig.actual(1), 0.1f) << "J2 keeps jogging";
  rig.w(126, 0);
  ASSERT_TRUE(rig.motionDone());
  rig.scan(200);
  EXPECT_EQ(0, rig.r(9007)) << "nothing starts by itself on JOG release";
  EXPECT_FLOAT_EQ(0.0f, rig.actual(2));
  EXPECT_EQ(8, rig.lastReject());
  EXPECT_EQ(ack_before, rig.cmdAck());

  // The same Cmd_Seq re-submitted after the release stays refused.
  rig.cmdBit(1, true);
  rig.scan();
  EXPECT_EQ(8, rig.lastReject());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(0, rig.r(9007));

  // A new Cmd_Seq is accepted and clears the code.
  rig.pointMove(Rig::j(0, rig.actual(1), 8), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_NEAR(8.0f, rig.actual(2), 1e-4f);
}

// The target check still comes first: an invalid target while a JOG bit is
// set reads 7, not 8. And a request that the stop latch drops (section 13)
// is not turned into a refusal by the new JOG term.
TEST(PointMove, JogHeldInvalidTargetIsCode7AndAnInhibitDropStaysADrop) {
  Rig rig;
  rig.bringUp();
  rig.w(126, 0x0001);  // J1+
  rig.scan(5);
  rig.pointMove(Rig::j(999), 100);
  rig.scan();
  EXPECT_EQ(7, rig.lastReject());
  EXPECT_FALSE(rig.cmd(1));

  // STOP and a point_move in the same scan, JOG bit still written by the PC.
  rig.cmdBit(2, true);
  rig.w(126, 0x0001);
  rig.pointMove(Rig::j(3), 100);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck()) << "dropped WITH acknowledge by the cancel block";
  EXPECT_EQ(0, rig.lastReject()) << "a drop is not a refusal (the stale 7 is cleaned up)";
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(0, rig.r(9007));
}

TEST(PointMove, DropMoveStartHookAcknowledgesButNeverStarts) {
  Rig rig;
  rig.bringUp();
  rig.w(9108, 1);
  rig.pointMove(Rig::j(10), 100);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_EQ(0, rig.r(9108)) << "counts down";
  rig.scan(100);
  EXPECT_EQ(0, rig.busy());
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  // The next one works.
  rig.pointMove(Rig::j(10), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(10.0f, rig.actual(0), 1e-4f);
}

// The six axes are started as six independent 1-axis positionings at the
// same speed (ST section 15): the short axes arrive first.
TEST(PointMove, AxesAreNotInterpolated) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40, 4), 50);
  rig.scan(3);
  ASSERT_EQ(0x03, rig.busy()) << "the four zero-travel axes showed BUSY for one cycle only";
  ASSERT_TRUE(rig.until([&] { return (rig.busy() & 0x02) == 0; }, 2000));
  rig.scan();
  EXPECT_NEAR(4.0f, rig.actual(1), 1e-4f);
  EXPECT_LT(rig.actual(0), 10.0f) << "J1 is still on its way";
  EXPECT_EQ(0x01, rig.busy());
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(40.0f, rig.actual(0), 1e-4f);
}

// Ladder trait: M501 has no "axes not BUSY" condition. A point_move sent
// while the previous one is still running is acknowledged, its start pulse
// reaches axes that are operating, and the module ignores it: the PC holds
// an acknowledge for a move that never happens.
TEST(PointMove, TraitRequestWhileAxesAreBusyIsAcknowledgedAndIgnoredByTheModule) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(30), 50);
  rig.scan(60);
  ASSERT_EQ(0x01, rig.busy());
  rig.pointMove(Rig::j(-10), 50);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(2, rig.r(9007));
  EXPECT_TRUE(rig.saw("start_ignored reason=operating axes=0x01"));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(30.0f, rig.actual(0), 1e-4f) << "the running move kept its target";
  rig.scan(200);
  EXPECT_NEAR(30.0f, rig.actual(0), 1e-4f);
}

// Section 4: a negative Common_Speed is replaced by the default 10 % like a
// 0 (it used to reach the module as speed 0 - the old trait P2.7).
TEST(PointMove, NegativeCommonSpeedMovesAtTheDefaultTenPercent) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(10), -3);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_EQ(10, rig.r32(112));
  EXPECT_EQ(200000, rig.plc.module().g32(plcsim::bm::posData(0, 2) + 4)) << "No.2 command speed = 10 %";
  rig.scan(60);
  EXPECT_EQ(200000, rig.plc.module().g32(plcsim::bm::feedrate(0)));
  EXPECT_EQ(0, rig.r32(214)) << "no axis error";
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(10.0f, rig.actual(0), 1e-4f);
}

// Ladder trait that is left: Speed_Per_Pct := Max_Speed_Reg / 100 is an
// integer division, so a Max_Speed_Reg (D132) of 1..99 gives factor 0 and
// EVERY speed becomes 0 - No.2 command speed and the JOG speed. The module
// model answers a start with speed 0 with an axis error (assumption M10)
// -> alarm stop, servo off.
TEST(PointMove, TraitMaxSpeedRegBelow100MakesEverySpeedZero) {
  Rig rig;
  rig.bringUp();
  rig.w32(132, 99);
  rig.pointMove(Rig::j(10), 100);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_EQ(0, rig.plc.ladder().v.Speed_Per_Pct);
  EXPECT_EQ(0, rig.plc.module().g32(plcsim::bm::posData(0, 2) + 4)) << "No.2 command speed 0";
  EXPECT_EQ(0, rig.plc.module().g32(plcsim::bm::jogSpeed(0))) << "JOG speed 0";
  rig.scan();
  EXPECT_EQ(plcsim::kErrSpeedRange, rig.r32(214));
  rig.scan(20);
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  ASSERT_TRUE(rig.until([&] { return !rig.st(1); }, 100)) << "alarm sequence ends with servo off";
  // 100 is the smallest value that works: 1 unit per percent.
  rig.w32(132, 100);
  rig.scan();
  EXPECT_EQ(1, rig.plc.ladder().v.Speed_Per_Pct);
}

// While the heartbeat is stale (no PC yet / PC gone) the cancel block
// acknowledges every Cmd_Seq at once.
TEST(PointMove, DroppedWithAcknowledgeWhileTheHeartbeatIsStale) {
  Rig rig;
  rig.heartbeat = false;
  rig.scan(30);
  rig.pointMove(Rig::j(10), 100);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(0, rig.r(9007));
}
