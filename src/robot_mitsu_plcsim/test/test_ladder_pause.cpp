// In-process tests: pause / resume (section 13.5, set D).
#include <gtest/gtest.h>

#include "rig.hpp"

using plcsim::AxState;
using plcsim::PlcConfig;
using plcsim_test::Joints;
using plcsim_test::Rig;
namespace bm = plcsim::bm;

namespace {

constexpr int32_t kV20 = 1200000;  // 20 deg/s

bool stopBit(const Rig& rig, int axis = 0) { return rig.plc.module().gbit(bm::axisStop(axis), 0); }

/// Request a pause and scan until D212.9; returns the number of scans from
/// the request to "ready" (-1 = never).
int pauseUntilReady(Rig& rig, int max_scans = 200) {
  rig.cmdBit(7, true);
  for (int n = 1; n <= max_scans; ++n) {
    rig.scan();
    if (rig.st(9)) return n;
  }
  return -1;
}

void startCtBlock(Rig& rig) {
  rig.cmdBit(6, true);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(10, -10), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(2, Rig::j(20, -20), 3, kV20));
  ASSERT_EQ(0, rig.ctPoint(3, Rig::j(30, -30), 0, kV20));
  ASSERT_EQ(1, rig.ctArm());
}

}  // namespace

TEST(Pause, ClassicMoveLatchesBecomesReadyAndResumeCompletesTheMove) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40, -20), 50);
  rig.scan(150);
  ASSERT_EQ(0x03, rig.busy());

  rig.cmdBit(7, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(7)) << "the PLC consumes the request";
  EXPECT_TRUE(rig.st(8)) << "D212.8 latched";
  EXPECT_FALSE(rig.st(9));
  for (int n = 0; n < 6; ++n) EXPECT_TRUE(stopBit(rig, n));
  EXPECT_FALSE(rig.st(11)) << "a pause is not the stop latch";

  int n = 1;
  while (!rig.st(9) && n < 200) {
    EXPECT_TRUE(rig.st(8));
    rig.scan();
    ++n;
  }
  // 16.7 deg/s -> rest in 11 scans, stop level released, then 10 scans settle.
  EXPECT_GE(n, 21);
  EXPECT_LE(n, 26);
  EXPECT_TRUE(rig.atRest());
  EXPECT_FALSE(stopBit(rig)) << "stop bits released before READY";
  EXPECT_EQ(0, rig.busy()) << "pattern-0 point: BUSY dropped at rest";
  EXPECT_EQ(AxState::Stopped, rig.plc.module().axis(0).st);
  const float p1 = rig.actual(0);
  const float p2 = rig.actual(1);
  EXPECT_GT(p1, 5.0f);
  EXPECT_LT(p1, 20.0f);
  rig.scan(300);
  EXPECT_TRUE(rig.st(8));
  EXPECT_TRUE(rig.st(9));
  EXPECT_FLOAT_EQ(p1, rig.actual(0));
  EXPECT_EQ(0, rig.r(9023));

  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(8)) << "resume consumed";
  EXPECT_FALSE(rig.st(8));
  EXPECT_FALSE(rig.st(9));
  EXPECT_EQ(1, rig.r(9023));
  EXPECT_EQ(0, rig.plc.module().g(bm::restart(0))) << "[Cd.6] cleared by the module";
  EXPECT_EQ(0x03, rig.busy()) << "both interrupted axes restarted";
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(40.0f, rig.actual(0), 1e-4f);
  EXPECT_NEAR(-20.0f, rig.actual(1), 1e-4f);
  EXPECT_LT(p2, 0.0f);
  const int i1 = rig.eventIndex("pause latched");
  const int i2 = rig.eventIndex("pause ready");
  const int i3 = rig.eventIndex("resume");
  ASSERT_GE(i1, 0);
  ASSERT_GT(i2, i1);
  ASSERT_GT(i3, i2);
  EXPECT_EQ(1, rig.r(9007)) << "no second start: the ORIGINAL move was completed";
}

TEST(Pause, CtBlockResumesAndRunsTheRestOfTheTable) {
  Rig rig;
  rig.bringUp();
  startCtBlock(rig);
  ASSERT_TRUE(rig.until([&] { return rig.r(9005) == 2 && rig.actual(0) > 14.0f; }, 1000));
  const int n = pauseUntilReady(rig);
  ASSERT_GT(n, 0);
  EXPECT_LE(n, 30);
  EXPECT_TRUE(rig.st(8));
  EXPECT_TRUE(rig.atRest());
  const float p1 = rig.actual(0);
  EXPECT_GT(p1, 14.0f);
  EXPECT_LT(p1, 20.0f) << "paused inside point 2";
  EXPECT_EQ(2, rig.plc.module().axis(0).slot);
  EXPECT_EQ(AxState::Stopped, rig.plc.module().axis(0).st);
  rig.scan(100);
  EXPECT_FLOAT_EQ(p1, rig.actual(0));

  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_EQ(1, rig.r(9023));
  EXPECT_FALSE(rig.st(8));
  rig.scan(3);
  EXPECT_EQ(2, rig.r(9005)) << "goes on with the interrupted point";
  int max_slot = 0;
  for (int i = 0; i < 2000 && (rig.busy() != 0 || !rig.atRest()); ++i) {
    rig.scan();
    max_slot = std::max<int>(max_slot, rig.r(9005));
  }
  rig.scan();
  EXPECT_EQ(3, max_slot);
  EXPECT_NEAR(30.0f, rig.actual(0), 1e-4f);
  EXPECT_NEAR(-30.0f, rig.actual(1), 1e-4f);
  EXPECT_EQ(1, rig.r(9008));
}

TEST(Pause, CtBlockBusyStaysOnWhileTheStopLevelIsHeld) {
  // Module assumption M5 (v3.2 field note): D212.9 must not depend on BUSY.
  Rig rig;
  rig.bringUp();
  startCtBlock(rig);
  rig.scan(150);
  rig.cmdBit(7, true);
  rig.scan();
  ASSERT_TRUE(rig.st(8));
  ASSERT_TRUE(rig.until([&] { return rig.atRest(); }, 100));
  EXPECT_TRUE(stopBit(rig));
  EXPECT_EQ(0x03, rig.busy()) << "at rest inside a continuous-path table, stop signal ON: still BUSY";
  ASSERT_TRUE(rig.until([&] { return rig.st(9); }, 100));
  EXPECT_EQ(0, rig.busy());
}

TEST(Pause, CtBlockWithBusyStuckOnStillBecomesReadyAndResumes) {
  PlcConfig cfg;
  cfg.module.ct_stop_busy = plcsim::ModuleConfig::CtStopBusy::UntilAbort;
  Rig rig(cfg);
  rig.bringUp();
  startCtBlock(rig);
  rig.scan(150);
  ASSERT_GT(pauseUntilReady(rig), 0);
  EXPECT_EQ(0x03, rig.busy()) << "BUSY never dropped";
  rig.cmdBit(8, true);
  rig.scan();
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(30.0f, rig.actual(0), 1e-4f);
}

TEST(Pause, ResumeWithoutAPauseDoesNothing) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(8)) << "consumed";
  EXPECT_EQ(0, rig.r(9023));
  EXPECT_TRUE(rig.saw("resume ignored"));
  // Also during a running move: no restart command, the move is not disturbed.
  rig.pointMove(Rig::j(10), 100);
  rig.scan(30);
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(8));
  EXPECT_EQ(0, rig.r(9023));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(10.0f, rig.actual(0), 1e-4f);
}

TEST(Pause, ResumeAfterStopDoesNothing) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40), 50);
  rig.scan(100);
  ASSERT_GT(pauseUntilReady(rig), 0);
  rig.cmdBit(2, true);  // STOP cancels the pause
  rig.scan();
  EXPECT_FALSE(rig.st(8));
  EXPECT_FALSE(rig.st(9));
  EXPECT_TRUE(rig.saw("pause cancelled"));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));
  const float p = rig.actual(0);
  // The module still holds the axis in "Stopped": only the ladder keeps the
  // restart away.
  EXPECT_EQ(AxState::Stopped, rig.plc.module().axis(0).st);
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(8));
  EXPECT_EQ(0, rig.r(9023));
  rig.scan(300);
  EXPECT_FLOAT_EQ(p, rig.actual(0));
  EXPECT_EQ(0, rig.busy());
  // A pause now finds nothing to latch on either.
  rig.cmdBit(7, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(7));
  EXPECT_FALSE(rig.st(8));
}

TEST(Pause, StopWhileThePauseIsStillDeceleratingCancelsIt) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40), 100);
  rig.scan(100);
  rig.cmdBit(7, true);
  rig.scan(3);
  ASSERT_TRUE(rig.st(8));
  rig.cmdBit(8, true);  // resume already waiting
  rig.cmdBit(2, true);
  rig.scan();
  EXPECT_FALSE(rig.st(8));
  EXPECT_FALSE(rig.cmd(8));
  EXPECT_TRUE(rig.st(11));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 100));
  rig.scan(200);
  EXPECT_EQ(0, rig.r(9023));
  EXPECT_LT(rig.actual(0), 40.0f);
}

TEST(Pause, DroppedWhenNothingIsBusy) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(7, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(7));
  EXPECT_FALSE(rig.st(8));
  EXPECT_FALSE(rig.tb(8));
  EXPECT_TRUE(rig.saw("pause dropped"));
  EXPECT_FALSE(stopBit(rig));
}

// ST header, VERIFY 14: point_move, STOP mid-move, JOG one axis, Pause,
// Resume -> D212.8 must stay 0 and NO axis may move.
TEST(Pause, AfterAStopAJogCannotBePausedAndResumeMovesNothing) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40, 20), 50);
  rig.scan(100);
  rig.cmdBit(2, true);
  rig.scan();
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 100));
  const float p1 = rig.actual(0);
  ASSERT_LT(p1, 40.0f);
  ASSERT_FALSE(rig.tb(7));

  rig.w(126, 0x0010);  // JOG J3+
  rig.scan(30);
  ASSERT_NE(0, rig.busy());
  rig.cmdBit(7, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(7));
  EXPECT_FALSE(rig.st(8)) << "M_Pause_Allow is FALSE after the stop";
  rig.scan(20);
  EXPECT_EQ(0x0010, rig.r(126)) << "the JOG goes on";
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_EQ(0, rig.r(9023));
  rig.w(126, 0);
  rig.scan(200);
  EXPECT_FLOAT_EQ(p1, rig.actual(0)) << "the aborted move was not restarted";
  EXPECT_GT(rig.actual(2), 0.0f);
}

TEST(Pause, DuringAJogAfterAFinishedMoveStopsTheJogAndResumeMovesNothing) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(5), 100);
  ASSERT_TRUE(rig.motionDone());
  ASSERT_TRUE(rig.tb(7)) << "M_Pause_Allow survives a normal end";
  rig.w(126, 0x0004);  // JOG J2+
  rig.scan(40);
  ASSERT_GT(pauseUntilReady(rig), 0);
  EXPECT_TRUE(rig.st(8));
  EXPECT_EQ(0, rig.r(126)) << "JOG locked out while paused";
  EXPECT_TRUE(rig.atRest());
  const float p2 = rig.actual(1);
  rig.w(126, 0x0004);
  rig.scan(20);
  EXPECT_EQ(0, rig.r(126));
  EXPECT_FLOAT_EQ(p2, rig.actual(1));
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_EQ(1, rig.r(9023)) << "the restart command is written ...";
  rig.scan(200);
  EXPECT_FLOAT_EQ(p2, rig.actual(1)) << "... but no axis holds an interrupted positioning";
  EXPECT_NEAR(5.0f, rig.actual(0), 1e-4f);
  EXPECT_EQ(0, rig.r32(214)) << "[Cd.6] with nothing to restart is not an axis error";
}

TEST(Pause, PointMoveWhilePausedIsDroppedWithAnAcknowledge) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40), 50);
  rig.scan(100);
  ASSERT_GT(pauseUntilReady(rig), 0);
  rig.pointMove(Rig::j(-30), 100);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(1, rig.r(9007));
  EXPECT_TRUE(rig.saw("reason=pause"));
  // Together with the Resume in one scan: dropped as well.
  rig.pointMove(Rig::j(-30), 100);
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_EQ(1, rig.r(9007));
  EXPECT_EQ(1, rig.r(9023));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(40.0f, rig.actual(0), 1e-4f) << "the resumed move kept its own target";
}

// The pause drop clears a stale code 8 like a stale code 7. (A code 8 can
// stand while a move runs: manual mode off closes the second gate for a new
// request but stops nothing.)
TEST(Pause, DropWhilePausedClearsAnOldCode8) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40), 50);
  rig.scan(100);
  rig.cmdBit(4, false);
  rig.pointMove(Rig::j(-30), 100);
  rig.scan();
  ASSERT_EQ(8, rig.lastReject());
  EXPECT_EQ(0x01, rig.busy()) << "the running move is not touched";
  rig.cmdBit(4, true);
  ASSERT_GT(pauseUntilReady(rig), 0);
  EXPECT_EQ(8, rig.lastReject());
  rig.pointMove(Rig::j(-30), 100);
  rig.scan();
  EXPECT_EQ(0, rig.lastReject());
  EXPECT_EQ(rig.cmd_seq, rig.cmdAck());
  EXPECT_FALSE(rig.cmd(1));
  EXPECT_EQ(1, rig.r(9007));
}

TEST(Pause, CtArmAndJogAreRefusedWhilePaused) {
  Rig rig;
  rig.bringUp();
  startCtBlock(rig);
  rig.scan(100);
  ASSERT_GT(pauseUntilReady(rig), 0);
  EXPECT_EQ(0, rig.ctArm());
  EXPECT_EQ(5, rig.lastReject());
  rig.w(126, 0x0100);
  rig.scan();
  EXPECT_EQ(0, rig.r(126));
  EXPECT_TRUE(rig.st(8));
  rig.cmdBit(8, true);
  rig.scan();
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(30.0f, rig.actual(0), 1e-4f);
}

TEST(Pause, ServoOffWhilePausedDropsTheLatch) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40), 50);
  rig.scan(100);
  ASSERT_GT(pauseUntilReady(rig), 0);
  rig.cmdBit(0, false);
  rig.scan();
  EXPECT_FALSE(rig.st(8));
  EXPECT_FALSE(rig.st(9));
  EXPECT_FALSE(rig.st(11)) << "servo off is not a stop trigger";
  const float p = rig.actual(0);
  rig.cmdBit(0, true);
  rig.scan(3);
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(8));
  EXPECT_EQ(0, rig.r(9023));
  rig.scan(200);
  EXPECT_FLOAT_EQ(p, rig.actual(0));
}

TEST(Pause, EStopWhilePausedCancelsAndResumeAfterwardsDoesNothing) {
  Rig rig;
  rig.bringUp();
  startCtBlock(rig);
  rig.scan(150);
  ASSERT_GT(pauseUntilReady(rig), 0);
  const float p = rig.actual(0);
  rig.w(9100, 1);
  rig.scan(30);
  EXPECT_FALSE(rig.st(8));
  EXPECT_FALSE(rig.st(1));
  rig.w(9100, 0);
  rig.scan(5);
  rig.cmdBit(0, true);
  rig.scan(3);
  ASSERT_TRUE(rig.st(1));
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_EQ(0, rig.r(9023));
  rig.scan(300);
  EXPECT_FLOAT_EQ(p, rig.actual(0));
}

TEST(Pause, RequestDuringTheStartHoldWaitsAndThenLatches) {
  Rig rig;
  rig.bringUp();
  startCtBlock(rig);  // the arm scan has just run: Ct_Start_Hold is TRUE
  ASSERT_TRUE(rig.tb(9));
  rig.cmdBit(7, true);
  rig.scan();
  EXPECT_FALSE(rig.cmd(7)) << "consumed at once";
  EXPECT_TRUE(rig.tb(8)) << "M_Pause_Pend: waits for the hold";
  EXPECT_FALSE(rig.st(8));
  rig.scan();
  EXPECT_FALSE(rig.tb(8));
  EXPECT_TRUE(rig.st(8)) << "decided on the first scan after the hold";
  ASSERT_TRUE(rig.until([&] { return rig.st(9); }, 100));
  EXPECT_LT(rig.actual(0), 1.0f);
  rig.cmdBit(8, true);
  rig.scan();
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(30.0f, rig.actual(0), 1e-4f);
  EXPECT_NEAR(-30.0f, rig.actual(1), 1e-4f);
}

TEST(Pause, RequestDuringALongStartHoldAppearsUpToFiftyScansLater) {
  PlcConfig cfg;
  cfg.module.zero_travel_busy = false;  // axes 3..6 never show BUSY: the hold runs its 50 scans
  Rig rig(cfg);
  rig.bringUp();
  startCtBlock(rig);
  rig.scan(3);
  ASSERT_TRUE(rig.tb(9));
  rig.cmdBit(7, true);
  int n = 0;
  while (!rig.st(8) && n < 100) {
    rig.scan();
    ++n;
    if (!rig.st(8)) {
      ASSERT_TRUE(rig.tb(8)) << "scan " << n;
    }
  }
  EXPECT_EQ(48, n) << "arm scan + 3 + 47 = hold gone, decided on the next scan";
  ASSERT_TRUE(rig.until([&] { return rig.st(9); }, 100));
  rig.cmdBit(8, true);
  rig.scan();
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(30.0f, rig.actual(0), 1e-4f);
}

TEST(Pause, RequestPendingInTheStartHoldIsDroppedByAStop) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(6, true);
  ASSERT_EQ(0, rig.ctPoint(1, Rig::j(30), 0, kV20));
  rig.w(9109, 1);  // start missed: the hold lasts
  ASSERT_EQ(1, rig.ctArm());
  rig.cmdBit(7, true);
  rig.scan(3);
  ASSERT_TRUE(rig.tb(8));
  rig.cmdBit(2, true);
  rig.scan();
  EXPECT_FALSE(rig.tb(8));
  EXPECT_FALSE(rig.tb(9));
  ASSERT_TRUE(rig.until([&] { return !rig.st(11); }, 50));
  rig.scan(100);
  EXPECT_FALSE(rig.st(8));
}

TEST(Pause, ResumeSentEarlyStaysPendingUntilReady) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(40), 100);
  rig.scan(100);
  rig.cmdBit(7, true);
  rig.scan();
  ASSERT_TRUE(rig.st(8));
  rig.cmdBit(8, true);
  rig.scan(5);
  EXPECT_TRUE(rig.cmd(8)) << "latched but not ready: the request stays";
  EXPECT_EQ(0, rig.r(9023));
  ASSERT_TRUE(rig.until([&] { return !rig.cmd(8); }, 100));
  EXPECT_EQ(1, rig.r(9023));
  EXPECT_FALSE(rig.st(8));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(40.0f, rig.actual(0), 1e-4f);
}

TEST(Pause, CanBePausedAgainAfterAResume) {
  Rig rig;
  rig.bringUp();
  rig.pointMove(Rig::j(60), 50);
  rig.scan(100);
  for (int round = 1; round <= 3; ++round) {
    ASSERT_GT(pauseUntilReady(rig), 0) << "round " << round;
    rig.cmdBit(8, true);
    rig.scan(60);
    EXPECT_EQ(round, rig.r(9023));
    ASSERT_FALSE(rig.atRest());
  }
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(60.0f, rig.actual(0), 1e-4f);
}

// ST header, VERIFY 15: a CT release (D124.6 falling) during a pause holds
// [Cd.180] for 20 scans; READY drops for that time plus the settle time and
// comes back; the pause stays latched and a Resume still restarts the block.
TEST(Pause, CtReleaseWhilePausedReloadsTheSettleTime) {
  Rig rig;
  rig.bringUp();
  startCtBlock(rig);
  rig.scan(150);
  ASSERT_GT(pauseUntilReady(rig), 0);
  rig.cmdBit(6, false);
  rig.scan();
  EXPECT_TRUE(rig.st(8));
  EXPECT_FALSE(rig.st(9));
  EXPECT_TRUE(stopBit(rig));
  int n = 1;
  while (!rig.st(9) && n < 100) {
    rig.scan();
    ++n;
  }
  // 20 scans of hold + Stop_MinHold_Scans - 1 of settle (ST comment in 13.5).
  EXPECT_EQ(30, n);
  EXPECT_FALSE(stopBit(rig));
  EXPECT_FALSE(rig.tb(7)) << "M_Pause_Allow cleared by the release";
  rig.cmdBit(8, true);
  rig.scan();
  EXPECT_EQ(1, rig.r(9023));
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(30.0f, rig.actual(0), 1e-4f);
}
