// In-process tests: stop latch (section 3.5 / 13), cancel block, E-stop,
// alarm (section 6 delayed servo off, section 14 reset), heartbeat loss.
#include <gtest/gtest.h>

#include "rig.hpp"

using plcsim::PlcConfig;
using plcsim_test::Joints;
using plcsim_test::Rig;
namespace bm = plcsim::bm;

namespace {
int scansWithLatch(Rig& rig, int max = 5000) {
  int n = 0;
  while (rig.st(11) && n < max) {
    rig.scan();
    ++n;
  }
  return n;
}
}  // namespace

TEST(StopLatch, MinimumHoldIsTenScansAtRest) {
  Rig rig;
  rig.bringUp();
  const uint16_t trigs = rig.r(9009);
  rig.cmdBit(2, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(2)) << "D124.2 cleared immediately";
  EXPECT_TRUE(rig.st(11));
  EXPECT_TRUE(rig.st(5));
  for (int n = 0; n < 6; ++n) EXPECT_TRUE(rig.plc.module().gbit(bm::axisStop(n), 0));
  EXPECT_EQ(trigs + 1, rig.r(9009));
  // Trigger scan + 9 more = Stop_MinHold_Scans scans with the stop level.
  EXPECT_EQ(10, scansWithLatch(rig));
  for (int n = 0; n < 6; ++n) EXPECT_FALSE(rig.plc.module().gbit(bm::axisStop(n), 0));
  EXPECT_FALSE(rig.tb(2));
  EXPECT_FALSE(rig.st(5));
  EXPECT_TRUE(rig.st(1)) << "a PC STOP leaves the servo on";
}

TEST(StopLatch, HeldUntilTheAxesAreAtRest) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(60, -30), 100);
  rig.scan(100);
  const float before = rig.actual(0);
  rig.cmdBit(2, true);
  rig.scan();
  ASSERT_TRUE(rig.st(11));
  EXPECT_TRUE(rig.saw("stop_latch on trig=pc_stop"));
  bool moving_seen = false;
  int n = 1;
  while (rig.st(11) && n < 500) {
    if (!rig.atRest()) moving_seen = true;
    rig.scan();
    ++n;
  }
  EXPECT_TRUE(moving_seen);
  // 33.3 deg/s at 400 deg/s^2 = 83 ms = 21 scans of deceleration.
  EXPECT_GE(n, 21);
  EXPECT_LE(n, 26);
  EXPECT_TRUE(rig.atRest()) << "released only at rest";
  EXPECT_EQ(0, rig.busy());
  const float stopped = rig.actual(0);
  EXPECT_GT(stopped, before);
  EXPECT_LT(stopped, 60.0f);
  rig.scan(300);
  EXPECT_FLOAT_EQ(stopped, rig.actual(0)) << "the aborted move does not continue";
  EXPECT_FALSE(rig.tb(7)) << "M_Pause_Allow cleared";
  EXPECT_TRUE(rig.saw("stop_latch off"));
  // A new move is accepted afterwards.
  rig.pointMove(Rig::j(0), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(0.0f, rig.actual(0), 1e-4f);
}

TEST(StopLatch, CancelsPendingCommandsInsteadOfQueueingThem) {
  Rig rig;
  rig.bringUp();
  // STOP and a point_move in the same D124 write.
  rig.setTargets(Rig::j(10));
  rig.w32(120, ++rig.cmd_seq);
  rig.w(124, static_cast<uint16_t>(rig.r(124) | 0x0006));
  rig.scan();
  EXPECT_TRUE(rig.st(11));
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck()) << "dropped: Cmd_Ack := Cmd_Seq";
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_FALSE(rig.st(4));
  EXPECT_TRUE(rig.saw("move_drop seq="));
  // While the latch holds: another point_move, a JOG, pause and resume bits.
  rig.pointMove(Rig::j(20), 100);
  rig.w(126, 0x0005);
  rig.cmdBit(7, true);
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(0, rig.r(126));
  EXPECT_FALSE(rig.cmd(7));
  EXPECT_FALSE(rig.cmd(8));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));
  rig.scan(200);
  EXPECT_EQ(0, rig.r(9007)) << "nothing started when the latch released";
  EXPECT_FLOAT_EQ(0.0f, rig.actual(0));
  EXPECT_EQ(0, rig.busy());
}

TEST(StopLatch, DropClearsAnOldCode7ButNotACtCode) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(999), 100);
  rig.scan();
  ASSERT_EQ(7, rig.lastReject());
  rig.cmdBit(2, true);
  rig.scan();
  EXPECT_EQ(7, rig.lastReject()) << "no dropped request yet: the code stays";
  rig.pointMove(Rig::j(5), 100);  // new sequence, during the latch
  rig.scan();
  EXPECT_EQ(0, rig.lastReject()) << "the drop is not a target refusal";
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));

  // A CT code is left alone by a dropped point_move.
  ASSERT_EQ(3, rig.ctPoint(1, Rig::j(1), 0, 0));
  rig.cmdBit(2, true);
  rig.scan();
  rig.pointMove(Rig::j(6), 100);
  rig.scan();
  EXPECT_EQ(3, rig.lastReject());
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
}

// The same clean-up for code 8 (closed gate), and what a STOP does to a
// refused sequence that nobody re-submits.
TEST(StopLatch, DropClearsAnOldCode8) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(4, false);  // manual mode off: the second gate is closed
  rig.pointMove(Rig::j(5), 100);
  rig.scan();
  ASSERT_EQ(8, rig.lastReject());
  const int32_t refused = rig.cmd_seq;
  ASSERT_NE(refused, rig.cmdAck());
  rig.cmdBit(4, true);

  // Ladder trait: the cancel block writes Cmd_Ack := Cmd_Seq on every scan
  // of a start inhibit, with or without a request. A STOP therefore
  // "acknowledges" the refused sequence while Last_Reject still says 8 - a
  // PC must look at Last_Reject before it takes Cmd_Ack = Cmd_Seq for
  // "started".
  rig.cmdBit(2, true);
  rig.scan();
  EXPECT_EQ(refused, rig.cmdAck());
  EXPECT_EQ(8, rig.lastReject()) << "no dropped request: the code stays";
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));

  rig.cmdBit(4, false);
  rig.pointMove(Rig::j(5), 100);
  rig.scan();
  ASSERT_EQ(8, rig.lastReject());
  rig.cmdBit(4, true);
  rig.cmdBit(2, true);
  rig.scan();
  rig.pointMove(Rig::j(6), 100);  // a new request during the latch: dropped
  rig.scan();
  EXPECT_EQ(0, rig.lastReject()) << "the drop is not a refusal";
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));
  rig.scan(100);
  EXPECT_EQ(0, rig.r(9007));
}

TEST(StopLatch, GiveUpCapReleasesAfter750Scans) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(150), 100);
  rig.scan(100);
  rig.w(9110, 1);  // axis time 100x slower: the deceleration would take minutes
  rig.cmdBit(2, true);
  rig.scan();
  ASSERT_TRUE(rig.st(11));
  EXPECT_EQ(750, scansWithLatch(rig)) << "Stop_GiveUp_Scans = 750 scans with the stop level";
  EXPECT_FALSE(rig.atRest()) << "released with the axis still moving";
  EXPECT_TRUE(rig.saw("stop_latch off reason=give_up"));
}

TEST(StopLatch, RetriggerReloadsTheHold) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(2, true);
  rig.scan(5);
  ASSERT_TRUE(rig.st(11));
  rig.cmdBit(2, true);
  rig.scan();
  EXPECT_TRUE(rig.saw("stop_latch retrig trig=pc_stop"));
  EXPECT_EQ(10, scansWithLatch(rig));
}

TEST(EStop, StopsFirstThenServoOffNothingRestartsOnRelease) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(60), 100);
  rig.scan(100);
  rig.w(9100, 1);  // E-stop pressed: X0 OFF
  rig.scan();
  EXPECT_TRUE(rig.st(10)) << "D212.A";
  EXPECT_TRUE(rig.st(11)) << "D212.B";
  EXPECT_FALSE(rig.cmd(0)) << "Servo ON request cleared";
  EXPECT_TRUE(rig.st(1)) << "servo stays ON while the axes decelerate";
  EXPECT_FALSE(rig.atRest());
  bool x0 = true;
  EXPECT_EQ(0, rig.plc.readInputs(0, 1, &x0));
  EXPECT_FALSE(x0);
  rig.scan();
  EXPECT_FALSE(rig.st(0)) << "module READY follows PLC READY (model assumption M11)";

  bool servo_cut_while_moving = false;
  int n = 2;
  while (rig.st(11) && n < 500) {
    rig.scan();
    ++n;
    if (!rig.st(1) && !rig.atRest()) servo_cut_while_moving = true;
  }
  EXPECT_FALSE(servo_cut_while_moving);
  EXPECT_TRUE(rig.atRest());
  EXPECT_FALSE(rig.st(1)) << "servo OFF on the scan the latch released";
  EXPECT_GE(n, 21);
  EXPECT_LE(n, 26);
  const int i_estop = rig.eventIndex("estop on");
  const int i_latch = rig.eventIndex("stop_latch on trig=estop");
  const int i_off = rig.eventIndex("stop_latch off", i_latch);
  const int i_servo = rig.eventIndex("servo off", i_latch);
  ASSERT_GE(i_estop, 0);
  ASSERT_GE(i_latch, 0);
  ASSERT_GT(i_off, i_latch);
  ASSERT_GT(i_servo, i_off) << "stop first, servo off afterwards";
  const float stopped = rig.actual(0);
  EXPECT_LT(stopped, 60.0f);

  // While pressed: start inhibit, servo ON refused.
  rig.cmdBit(0, true);
  rig.scan(5);
  EXPECT_TRUE(rig.tb(2));
  EXPECT_FALSE(rig.cmd(0));
  EXPECT_FALSE(rig.st(1));

  // Release: nothing restarts by itself.
  rig.w(9100, 0);
  rig.scan(200);
  EXPECT_FALSE(rig.st(10));
  EXPECT_TRUE(rig.st(0));
  EXPECT_FALSE(rig.st(1));
  EXPECT_FALSE(rig.cmd(0));
  EXPECT_FALSE(rig.tb(2));
  EXPECT_EQ(0, rig.busy());
  EXPECT_FLOAT_EQ(stopped, rig.actual(0));
  EXPECT_TRUE(rig.saw("estop off"));

  // The PC asks for the servo again and moves on.
  rig.cmdBit(0, true);
  rig.scan(3);
  EXPECT_TRUE(rig.st(1));
  rig.pointMove(Rig::j(1), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(1.0f, rig.actual(0), 1e-4f);
}

TEST(EStop, AtRestServoOffAfterTheMinimumHold) {
  Rig rig;
  rig.bringUp();
  rig.w(9100, 1);
  rig.scan();
  EXPECT_TRUE(rig.st(1));
  EXPECT_EQ(10, scansWithLatch(rig));
  EXPECT_FALSE(rig.st(1));
  EXPECT_TRUE(rig.st(10));
  EXPECT_TRUE(rig.tb(2)) << "inhibit for as long as the E-stop is pressed";
}

TEST(EStop, PressedAtPowerUp) {
  PlcConfig cfg;
  cfg.estop_pressed = true;
  Rig rig(cfg);
  rig.scan(30);
  EXPECT_TRUE(rig.st(10));
  EXPECT_FALSE(rig.st(0));
  rig.cmdBit(2, true);
  rig.cmdBit(0, true);
  rig.cmdBit(4, true);
  rig.scan(30);
  EXPECT_FALSE(rig.st(1));
  EXPECT_TRUE(rig.tb(2));
  EXPECT_EQ("OK", rig.plc.command("estop off"));
  rig.scan(5);
  EXPECT_FALSE(rig.st(10));
  rig.cmdBit(0, true);
  rig.scan(3);
  EXPECT_TRUE(rig.st(1));
}

TEST(EStop, JogStops) {
  Rig rig;
  rig.bringUp();
  rig.w32(112, 100);
  rig.w(126, 0x0001);
  rig.scan(60);
  ASSERT_FALSE(rig.atRest());
  rig.w(9100, 1);
  rig.scan();
  EXPECT_EQ(0, rig.r(126));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 200));
  EXPECT_TRUE(rig.atRest());
  EXPECT_FALSE(rig.st(1));
}

TEST(Alarm, StopsFirstThenServoOffAndResets) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(60), 100);
  rig.scan(100);
  rig.w32(9101, 1234);
  rig.scan(2);
  EXPECT_EQ(1234, rig.r32(214));
  EXPECT_FALSE(rig.st(11)) << "the edge is taken from LAST scan's Alarm_Code";
  rig.scan();
  EXPECT_TRUE(rig.st(11));
  EXPECT_FALSE(rig.cmd(0));
  EXPECT_TRUE(rig.st(1)) << "servo off is delayed";
  EXPECT_FALSE(rig.atRest());

  bool servo_cut_while_moving = false;
  while (rig.st(11)) {
    rig.scan();
    if (!rig.st(1) && !rig.atRest()) servo_cut_while_moving = true;
    ASSERT_LT(rig.plc.cycles(), 2000u);
  }
  EXPECT_FALSE(servo_cut_while_moving);
  EXPECT_TRUE(rig.atRest());
  EXPECT_FALSE(rig.st(1));
  const int i_latch = rig.eventIndex("stop_latch on trig=alarm");
  ASSERT_GE(i_latch, 0);
  ASSERT_GT(rig.eventIndex("servo off", i_latch), rig.eventIndex("stop_latch off", i_latch));
  const float stopped = rig.actual(0);

  // Servo ON is refused while the alarm is present.
  rig.cmdBit(0, true);
  rig.scan(3);
  EXPECT_FALSE(rig.cmd(0));
  EXPECT_FALSE(rig.st(1));
  EXPECT_FALSE(rig.st(11)) << "a persisting alarm does not re-trigger the latch";

  // Reset Alarm: one-scan [Cd.5] pulse, D124.3 cleared.
  rig.cmdBit(3, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(3));
  EXPECT_TRUE(rig.st(6));
  rig.scan();
  EXPECT_EQ(0, rig.r32(214));
  EXPECT_EQ(0, rig.r32(9101)) << "a non-sticky injected cause is consumed by the reset";
  EXPECT_EQ(0, rig.plc.module().g(bm::errorReset(0))) << "pulse is over";
  rig.scan(200);
  EXPECT_FALSE(rig.st(1)) << "nothing restarts after the reset";
  EXPECT_FLOAT_EQ(stopped, rig.actual(0));
  rig.cmdBit(0, true);
  rig.scan(3);
  EXPECT_TRUE(rig.st(1));
}

TEST(Alarm, StickyAlarmSurvivesTheResetUntilTheCauseIsRemoved) {
  Rig rig;
  rig.bringUp();
  rig.w(9103, 1);
  rig.w32(9101, 55);
  rig.scan(3);
  ASSERT_EQ(55, rig.r32(214));
  rig.cmdBit(3, true);
  rig.scan(3);
  EXPECT_FALSE(rig.cmd(3));
  EXPECT_EQ(55, rig.r32(214)) << "cause still present";
  rig.w32(9101, 0);  // cause removed; the error stays latched
  rig.scan(3);
  EXPECT_EQ(55, rig.r32(214));
  rig.cmdBit(3, true);
  rig.scan(2);
  EXPECT_EQ(0, rig.r32(214));
}

TEST(Alarm, ResetDuringTheStopLatchStillEndsInServoOff) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(60), 100);
  rig.scan(100);
  rig.w32(9101, 9);
  rig.scan(4);
  ASSERT_TRUE(rig.st(11));
  rig.cmdBit(3, true);
  rig.scan(2);
  EXPECT_EQ(0, rig.r32(214));
  rig.cmdBit(0, true);  // too early: the delayed servo off is still pending
  rig.scan();
  EXPECT_FALSE(rig.cmd(0));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 200));
  EXPECT_FALSE(rig.st(1)) << "once armed the delayed servo off always completes";
}

enum class Motion { Jog, PointMove, Ct };

class HeartbeatLoss : public ::testing::TestWithParam<Motion> {};

TEST_P(HeartbeatLoss, StopsTheMotionAndTheTripStaysLatchedUntilAcknowledged) {
  Rig rig;
  rig.bringUp();
  switch (GetParam()) {
    case Motion::Jog:
      rig.w(126, 0x0001);
      break;
    case Motion::PointMove:
      rig.pointMove(Rig::j(100), 10);
      break;
    case Motion::Ct:
      rig.cmdBit(6, true);
      ASSERT_EQ(0, rig.ctPoint(1, Rig::j(50), 3, 200000));
      ASSERT_EQ(0, rig.ctPoint(2, Rig::j(100), 0, 200000));
      ASSERT_EQ(1, rig.ctArm());
      break;
  }
  rig.scan(50);
  ASSERT_FALSE(rig.atRest());

  rig.heartbeat = false;  // the PC goes away
  rig.scan(126);
  EXPECT_FALSE(rig.atRest()) << "still moving until the limit";
  EXPECT_FALSE(rig.st(12));
  rig.scan();
  EXPECT_TRUE(rig.st(12)) << "D212.C";
  EXPECT_TRUE(rig.st(11)) << "D212.B";
  EXPECT_TRUE(rig.saw("stop_latch on trig=hb"));
  EXPECT_EQ(0, rig.r(126));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 300));
  EXPECT_TRUE(rig.atRest());
  EXPECT_TRUE(rig.st(1)) << "servo stays ON, the axes hold position";
  const float stopped = rig.actual(0);
  EXPECT_GT(stopped, 0.1f);
  EXPECT_LT(stopped, 20.0f);
  rig.scan(500);
  EXPECT_FLOAT_EQ(stopped, rig.actual(0));
  EXPECT_TRUE(rig.st(12));

  // The heartbeat comes back: alive, but the trip is latched.
  rig.heartbeat = true;
  rig.scan(20);
  EXPECT_TRUE(rig.tb(3));
  EXPECT_TRUE(rig.st(12));
  EXPECT_TRUE(rig.tb(2));
  rig.w(126, 0x0004);
  rig.scan();
  EXPECT_EQ(0, rig.r(126)) << "starts stay refused";
  rig.pointMove(Rig::j(0), 100);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck()) << "dropped with an acknowledge";
  rig.scan(50);
  EXPECT_FLOAT_EQ(stopped, rig.actual(0));

  // Acknowledge with STOP.
  rig.cmdBit(2, true);
  rig.scan();
  EXPECT_FALSE(rig.st(12));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));
  EXPECT_FALSE(rig.tb(2));
  rig.cmdBit(6, false);
  rig.scan(30);
  rig.pointMove(Rig::j(0), 100);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(0.0f, rig.actual(0), 1e-4f);
}

INSTANTIATE_TEST_SUITE_P(Motions, HeartbeatLoss, ::testing::Values(Motion::Jog, Motion::PointMove, Motion::Ct),
                         [](const ::testing::TestParamInfo<Motion>& info) {
                           switch (info.param) {
                             case Motion::Jog: return std::string("jog");
                             case Motion::PointMove: return std::string("point_move");
                             default: return std::string("ct");
                           }
                         });
