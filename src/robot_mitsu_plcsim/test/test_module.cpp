// Tests of the simple-motion module model on its own (no ladder): the
// buffer memory is driven the way the ladder drives it. They pin the model
// assumptions M1..M17 of module.cpp.
#include <gtest/gtest.h>

#include <cmath>

#include "module.hpp"

using plcsim::AxState;
using plcsim::ModuleConfig;
using plcsim::MotionModule;
namespace bm = plcsim::bm;

namespace {

constexpr double kDt = 0.004;

struct Mod {
  MotionModule m;
  explicit Mod(const ModuleConfig& cfg = ModuleConfig{}) : m(cfg) {
    m.setG(bm::kForcedStopValid, 1);
    m.setGbit(bm::kPlcReady, 0, true);
    m.setGbit(bm::kServoOn, 0, true);
    m.step(kDt);
  }
  void slot(int axis, int no, int pattern, int32_t speed, double target_deg, uint16_t method = 0x01) {
    const int base = bm::posData(axis, no);
    m.setG(base, static_cast<uint16_t>((method << 8) | pattern));
    m.setG32(base + 4, speed);
    m.setG32(base + 6, static_cast<int32_t>(std::lround(target_deg * 100000.0)));
  }
  void start(int axis, int no) {
    m.setG(bm::startNo(axis), static_cast<uint16_t>(no));
    m.setGbit(bm::posStart(axis), 0, true);
    m.step(kDt);
    m.setGbit(bm::posStart(axis), 0, false);
  }
  void steps(int n) {
    for (int i = 0; i < n; ++i) m.step(kDt);
  }
  bool runUntilIdle(int axis, int max = 20000) {
    for (int i = 0; i < max; ++i) {
      if (m.axis(axis).st == AxState::Idle) return true;
      m.step(kDt);
    }
    return m.axis(axis).st == AxState::Idle;
  }
  void stop(int axis, bool on) { m.setGbit(bm::axisStop(axis), 0, on); }
  double pos(int axis) const { return m.axis(axis).pos_deg; }
  int32_t feedrate(int axis) const { return m.g32(bm::feedrate(axis)); }
  bool busy(int axis) const { return ((m.g(bm::kBusy) >> axis) & 1u) != 0; }
};

constexpr int32_t kV30 = 1800000;  // 30 deg/s

}  // namespace

TEST(Module, ReadyServoAndForcedStopStatus) {
  MotionModule m;
  m.step(kDt);
  EXPECT_EQ(0, m.g(bm::kForcedStopStatus)) << "forced stop input valid and not wired";
  EXPECT_FALSE(m.gbit(bm::kModuleStatus, 0));
  m.setG(bm::kForcedStopValid, 1);
  m.setGbit(bm::kPlcReady, 0, true);
  m.setGbit(bm::kServoOn, 0, true);
  m.step(kDt);
  EXPECT_EQ(1, m.g(bm::kForcedStopStatus));
  EXPECT_TRUE(m.gbit(bm::kModuleStatus, 0));
  EXPECT_TRUE(m.servoOn());
  m.setGbit(bm::kPlcReady, 0, false);
  m.step(kDt);
  EXPECT_FALSE(m.gbit(bm::kModuleStatus, 0));
  EXPECT_TRUE(m.servoOn()) << "servo does not depend on PLC READY (M12)";
}

TEST(Module, TrapezoidReachesTheTargetExactlyAndFeedrateIsZeroAtRest) {
  Mod x;
  x.slot(0, 2, 0, kV30, 45.0);
  x.start(0, 2);
  EXPECT_TRUE(x.busy(0));
  EXPECT_EQ(0, x.feedrate(0)) << "BUSY first, motion from the next cycle (M3)";
  double vmax = 0.0, amax = 0.0, last_v = 0.0;
  int n = 0;
  while (x.m.axis(0).st != AxState::Idle && n < 5000) {
    x.m.step(kDt);
    const double v = x.m.axis(0).vel_dps;
    vmax = std::max(vmax, v);
    amax = std::max(amax, std::fabs(v - last_v) / kDt);
    last_v = v;
    ++n;
  }
  EXPECT_DOUBLE_EQ(45.0, x.pos(0));
  EXPECT_EQ(4500000, x.m.g32(bm::feedValue(0)));
  EXPECT_EQ(0, x.feedrate(0));
  EXPECT_FALSE(x.busy(0));
  EXPECT_DOUBLE_EQ(30.0, vmax);
  // Ramps at 400 deg/s^2; the arrival cycle reports speed 0 at once, which
  // reads as up to two ramp steps in this difference.
  EXPECT_LE(amax, 400.0 * 2.001);
  // 45 deg at 30 deg/s + 75 ms ramp = 1.575 s.
  EXPECT_NEAR(1.575, n * kDt, 0.02);
}

TEST(Module, ShortMoveIsTriangular) {
  Mod x;
  x.slot(0, 2, 0, kV30, 0.5);
  x.start(0, 2);
  double vmax = 0.0;
  for (int i = 0; i < 200; ++i) {
    x.m.step(kDt);
    vmax = std::max(vmax, x.m.axis(0).vel_dps);
  }
  EXPECT_DOUBLE_EQ(0.5, x.pos(0));
  EXPECT_LT(vmax, 16.0) << "sqrt(400 * 0.5) = 14 deg/s peak";
  EXPECT_GT(vmax, 12.0);
}

TEST(Module, StartIsEdgeTriggeredAndIgnoredWhileOperating) {
  Mod x;
  x.slot(0, 2, 0, kV30, 20.0);
  x.start(0, 2);
  x.steps(50);
  x.slot(0, 2, 0, kV30, -20.0);  // rewrite the running slot ...
  x.start(0, 2);                 // ... and start again while BUSY
  ASSERT_TRUE(x.runUntilIdle(0));
  EXPECT_DOUBLE_EQ(20.0, x.pos(0)) << "the running point keeps its latched data (M14), the start is ignored (M8)";
  // A new edge starts the rewritten point; the level that stays ON
  // afterwards does not start it again.
  x.m.setGbit(bm::posStart(0), 0, true);
  x.steps(3);
  ASSERT_TRUE(x.runUntilIdle(0));
  EXPECT_DOUBLE_EQ(-20.0, x.pos(0));
  x.steps(50);
  EXPECT_DOUBLE_EQ(-20.0, x.pos(0));
  EXPECT_FALSE(x.busy(0));
}

TEST(Module, StartRefusedWhileStopSignalOnServoOffOrNotReady) {
  Mod x;
  x.slot(0, 2, 0, kV30, 10.0);
  x.stop(0, true);
  x.start(0, 2);
  x.steps(20);
  EXPECT_FALSE(x.busy(0));
  EXPECT_EQ(0, x.m.axis(0).error) << "no axis error (M6)";
  x.stop(0, false);
  x.steps(20);
  EXPECT_DOUBLE_EQ(0.0, x.pos(0)) << "no start without a new edge";

  x.m.setGbit(bm::kServoOn, 0, false);
  x.start(0, 2);
  x.steps(20);
  EXPECT_FALSE(x.busy(0));
  x.m.setGbit(bm::kServoOn, 0, true);
  x.m.setGbit(bm::kPlcReady, 0, false);
  x.start(0, 2);
  x.steps(20);
  EXPECT_FALSE(x.busy(0));
  x.m.setGbit(bm::kPlcReady, 0, true);
  x.start(0, 2);
  ASSERT_TRUE(x.runUntilIdle(0));
  EXPECT_DOUBLE_EQ(10.0, x.pos(0));
}

TEST(Module, AxisStopDeceleratesAndRestartResumesTheSamePoint) {
  Mod x;
  x.slot(0, 2, 0, kV30, 60.0);
  x.start(0, 2);
  x.steps(100);
  const double p0 = x.pos(0);
  x.stop(0, true);
  x.steps(1);
  EXPECT_EQ(AxState::StopDecel, x.m.axis(0).st);
  x.stop(0, false);  // released early: the deceleration still runs to rest
  x.steps(30);
  EXPECT_EQ(AxState::Stopped, x.m.axis(0).st);
  EXPECT_EQ(0, x.feedrate(0));
  EXPECT_FALSE(x.busy(0));
  const double p1 = x.pos(0);
  EXPECT_NEAR(p0 + 30.0 * 30.0 / 800.0, p1, 0.2) << "v^2 / 2a of stopping distance";
  x.steps(100);
  EXPECT_DOUBLE_EQ(p1, x.pos(0));

  x.m.setG(bm::restart(0), 1);
  x.steps(1);
  EXPECT_EQ(0, x.m.g(bm::restart(0))) << "the module clears [Cd.6]";
  EXPECT_TRUE(x.busy(0));
  ASSERT_TRUE(x.runUntilIdle(0));
  EXPECT_DOUBLE_EQ(60.0, x.pos(0));
}

TEST(Module, RestartIsIgnoredWhileTheStopSignalIsOnAndStillCleared) {
  Mod x;
  x.slot(0, 2, 0, kV30, 60.0);
  x.start(0, 2);
  x.steps(100);
  x.stop(0, true);
  x.steps(40);
  ASSERT_EQ(AxState::Stopped, x.m.axis(0).st);
  const double p = x.pos(0);
  x.m.setG(bm::restart(0), 1);
  x.steps(1);
  EXPECT_EQ(0, x.m.g(bm::restart(0)));
  x.steps(50);
  EXPECT_DOUBLE_EQ(p, x.pos(0));
  EXPECT_EQ(AxState::Stopped, x.m.axis(0).st) << "still restartable";
  x.stop(0, false);
  x.steps(5);
  x.stop(0, true);  // asserted again on a Stopped axis
  x.steps(5);
  x.stop(0, false);
  x.steps(5);
  EXPECT_EQ(AxState::Stopped, x.m.axis(0).st) << "the restartable state survives (VERIFY 15)";
  x.m.setG(bm::restart(0), 1);
  ASSERT_TRUE((x.steps(2), x.runUntilIdle(0)));
  EXPECT_DOUBLE_EQ(60.0, x.pos(0));
}

TEST(Module, RestartWithNothingToRestartIsNoError) {
  Mod x;
  for (int n = 0; n < 6; ++n) x.m.setG(bm::restart(n), 1);
  x.steps(2);
  for (int n = 0; n < 6; ++n) {
    EXPECT_EQ(0, x.m.g(bm::restart(n)));
    EXPECT_EQ(0, x.m.g(bm::errorNo(n)));
    EXPECT_EQ(AxState::Idle, x.m.axis(n).st);
  }
  EXPECT_EQ(0, x.m.g(bm::kBusy));
}

TEST(Module, RestartWhileStillDeceleratingIsIgnored) {
  Mod x;
  x.slot(0, 2, 0, kV30, 60.0);
  x.start(0, 2);
  x.steps(100);
  x.stop(0, true);
  x.steps(2);
  x.stop(0, false);
  x.m.setG(bm::restart(0), 1);
  x.steps(50);
  EXPECT_EQ(AxState::Stopped, x.m.axis(0).st);
  EXPECT_EQ(0, x.m.g(bm::restart(0)));
}

TEST(Module, ANewStartOrJogDiscardsTheRestartableState) {
  Mod x;
  x.slot(0, 2, 0, kV30, 60.0);
  x.start(0, 2);
  x.steps(100);
  x.stop(0, true);
  x.steps(40);
  x.stop(0, false);
  x.steps(1);
  ASSERT_EQ(AxState::Stopped, x.m.axis(0).st);
  x.m.setG32(bm::jogSpeed(0), kV30);
  x.m.setGbit(bm::jogRev(0), 0, true);
  x.steps(20);
  x.m.setGbit(bm::jogRev(0), 0, false);
  ASSERT_TRUE(x.runUntilIdle(0));
  const double p = x.pos(0);
  x.m.setG(bm::restart(0), 1);
  x.steps(100);
  EXPECT_DOUBLE_EQ(p, x.pos(0));
}

TEST(Module, ContinuousPathFlowsAndStopsAtThePatternZeroPoint) {
  Mod x;
  x.slot(0, 1, 3, kV30, 10.0);
  x.slot(0, 2, 3, kV30, 20.0);
  x.slot(0, 3, 0, kV30, 30.0);
  x.slot(0, 4, 0, kV30, 99.0);  // old data behind the end
  x.start(0, 1);
  int zero_feed_while_busy = 0;
  x.steps(2);
  for (int i = 0; i < 2000 && x.busy(0); ++i) {
    if (x.feedrate(0) == 0) ++zero_feed_while_busy;
    x.m.step(kDt);
  }
  EXPECT_EQ(0, zero_feed_while_busy) << "no stop between the points";
  EXPECT_DOUBLE_EQ(30.0, x.pos(0));
  EXPECT_EQ(3, x.m.axis(0).slot);
}

TEST(Module, ContinuousPathReversalStopsAtThePoint) {
  Mod x;
  x.slot(0, 1, 3, kV30, 10.0);
  x.slot(0, 2, 0, kV30, 4.0);
  x.start(0, 1);
  double pmax = 0.0;
  bool rested_at_10 = false;
  for (int i = 0; i < 2000 && x.m.axis(0).st != AxState::Idle; ++i) {
    x.m.step(kDt);
    pmax = std::max(pmax, x.pos(0));
    if (x.pos(0) == 10.0 && x.feedrate(0) == 0 && x.busy(0)) rested_at_10 = true;
  }
  EXPECT_DOUBLE_EQ(10.0, pmax) << "no overshoot";
  EXPECT_TRUE(rested_at_10);
  EXPECT_DOUBLE_EQ(4.0, x.pos(0));
}

TEST(Module, ContinuousPositioningPattern1StopsAtEveryPointAndStaysBusy) {
  Mod x;
  x.slot(0, 1, 1, kV30, 5.0);
  x.slot(0, 2, 0, kV30, 10.0);
  x.start(0, 1);
  bool rested_at_5 = false;
  for (int i = 0; i < 2000 && x.m.axis(0).st != AxState::Idle; ++i) {
    x.m.step(kDt);
    if (x.pos(0) == 5.0 && x.feedrate(0) == 0 && x.busy(0)) rested_at_5 = true;
  }
  EXPECT_TRUE(rested_at_5);
  EXPECT_DOUBLE_EQ(10.0, x.pos(0));
}

TEST(Module, BadSlotRaisesTheControlMethodError) {
  Mod x;
  // Start on a slot that was never written.
  x.start(0, 9);
  EXPECT_EQ(plcsim::kErrControlMethod, x.m.g(bm::errorNo(0)));
  EXPECT_FALSE(x.busy(0));
  // [Cd.5] clears it.
  x.m.setG(bm::errorReset(0), 1);
  x.steps(1);
  EXPECT_EQ(0, x.m.g(bm::errorNo(0)));
  EXPECT_EQ(0x01, x.m.takeResetCleared());
  // Old identifier layout (HC001): control method byte is C0H.
  x.m.setG(bm::posData(1, 1), 0xC001);
  x.m.setG32(bm::posData(1, 1) + 4, kV30);
  x.start(1, 1);
  EXPECT_EQ(plcsim::kErrControlMethod, x.m.g(bm::errorNo(1)));
  // Flowing into a bad slot: rest on the last good point, then the error.
  x.slot(2, 1, 3, kV30, 8.0);
  x.start(2, 1);
  ASSERT_TRUE(x.runUntilIdle(2));
  EXPECT_DOUBLE_EQ(8.0, x.pos(2));
  EXPECT_EQ(plcsim::kErrControlMethod, x.m.g(bm::errorNo(2)));
  // Speed 0.
  x.slot(3, 2, 0, 0, 8.0);
  x.start(3, 2);
  EXPECT_EQ(plcsim::kErrSpeedRange, x.m.g(bm::errorNo(3)));
}

TEST(Module, HeldErrorSurvivesTheReset) {
  Mod x;
  x.m.injectError(0, 0x0777);
  x.m.setErrorHeld(0, true);
  x.steps(1);
  EXPECT_EQ(0x0777, x.m.g(bm::errorNo(0)));
  x.m.setG(bm::errorReset(0), 1);
  x.steps(1);
  EXPECT_EQ(0x0777, x.m.g(bm::errorNo(0)));
  EXPECT_EQ(0, x.m.takeResetCleared());
  x.m.setErrorHeld(0, false);
  x.stop(0, true);  // reset is accepted while [Cd.180] is ON (VERIFY 4)
  x.m.setG(bm::errorReset(0), 1);
  x.steps(1);
  EXPECT_EQ(0, x.m.g(bm::errorNo(0)));
}

class CtStopBusy : public ::testing::TestWithParam<ModuleConfig::CtStopBusy> {};

TEST_P(CtStopBusy, BusyOfAnAxisStoppedInsideAContinuousPathTable) {
  ModuleConfig cfg;
  cfg.ct_stop_busy = GetParam();
  Mod x(cfg);
  x.slot(0, 1, 3, kV30, 30.0);
  x.slot(0, 2, 0, kV30, 60.0);
  x.slot(1, 2, 0, kV30, 60.0);  // axis 2: a single pattern-0 point
  x.start(0, 1);
  x.start(1, 2);
  x.steps(100);
  x.stop(0, true);
  x.stop(1, true);
  x.steps(40);
  ASSERT_EQ(AxState::Stopped, x.m.axis(0).st);
  ASSERT_EQ(AxState::Stopped, x.m.axis(1).st);
  EXPECT_FALSE(x.busy(1)) << "pattern-0 point: BUSY drops at rest in every reading";
  const bool at_rest_stop_on = x.busy(0);
  x.stop(0, false);
  x.stop(1, false);
  x.steps(5);
  const bool at_rest_stop_off = x.busy(0);
  x.stop(0, true);
  x.steps(5);
  const bool stop_on_again = x.busy(0);
  x.stop(0, false);
  switch (GetParam()) {
    case ModuleConfig::CtStopBusy::WhileStopSignal:
      EXPECT_TRUE(at_rest_stop_on);
      EXPECT_FALSE(at_rest_stop_off);
      EXPECT_FALSE(stop_on_again);
      break;
    case ModuleConfig::CtStopBusy::UntilAbort:
      EXPECT_TRUE(at_rest_stop_on);
      EXPECT_TRUE(at_rest_stop_off);
      EXPECT_TRUE(stop_on_again);
      break;
    case ModuleConfig::CtStopBusy::DropAtRest:
      EXPECT_FALSE(at_rest_stop_on);
      EXPECT_FALSE(at_rest_stop_off);
      EXPECT_FALSE(stop_on_again);
      break;
  }
  // In every reading the restart runs the rest of the table.
  x.steps(2);
  x.m.setG(bm::restart(0), 1);
  x.steps(2);
  EXPECT_TRUE(x.busy(0));
  ASSERT_TRUE(x.runUntilIdle(0));
  EXPECT_DOUBLE_EQ(60.0, x.pos(0));
  EXPECT_FALSE(x.busy(0));
}

INSTANTIATE_TEST_SUITE_P(Readings, CtStopBusy,
                         ::testing::Values(ModuleConfig::CtStopBusy::WhileStopSignal,
                                           ModuleConfig::CtStopBusy::UntilAbort,
                                           ModuleConfig::CtStopBusy::DropAtRest));

TEST(Module, UntilAbortBusyIsClearedByANewStart) {
  ModuleConfig cfg;
  cfg.ct_stop_busy = ModuleConfig::CtStopBusy::UntilAbort;
  Mod x(cfg);
  x.slot(0, 1, 3, kV30, 30.0);
  x.slot(0, 2, 0, kV30, 60.0);
  x.start(0, 1);
  x.steps(100);
  x.stop(0, true);
  x.steps(40);
  x.stop(0, false);
  x.steps(5);
  ASSERT_TRUE(x.busy(0));
  x.slot(0, 2, 0, kV30, 0.0);
  x.start(0, 2);  // accepted although BUSY reads ON: the axis is Stopped
  ASSERT_TRUE(x.runUntilIdle(0));
  EXPECT_DOUBLE_EQ(0.0, x.pos(0));
  EXPECT_FALSE(x.busy(0));
}

TEST(Module, ZeroTravelBusyForOneCycleOrNever) {
  {
    Mod x;
    x.slot(0, 2, 0, kV30, 0.0);
    x.start(0, 2);
    EXPECT_TRUE(x.busy(0));
    x.steps(1);
    EXPECT_FALSE(x.busy(0));
  }
  {
    ModuleConfig cfg;
    cfg.zero_travel_busy = false;
    Mod x(cfg);
    x.slot(0, 1, 3, kV30, 0.0);
    x.slot(0, 2, 0, kV30, 0.0);
    x.start(0, 1);
    EXPECT_FALSE(x.busy(0));
    EXPECT_EQ(AxState::Idle, x.m.axis(0).st);
    EXPECT_EQ(0, x.m.g(bm::errorNo(0)));
  }
}

TEST(Module, JogFollowsTheSpeedWordAndStopsAtTheStrokeLimit) {
  Mod x;
  x.m.setG32(bm::jogSpeed(4), 600000);  // 10 deg/s
  x.m.setGbit(bm::jogFwd(4), 0, true);
  x.steps(50);
  EXPECT_EQ(600000, x.feedrate(4));
  EXPECT_TRUE(x.busy(4));
  x.m.setG32(bm::jogSpeed(4), 3000000);  // 50 deg/s, taken while jogging
  x.steps(50);
  EXPECT_EQ(3000000, x.feedrate(4));
  for (int i = 0; i < 2000 && x.busy(4); ++i) x.m.step(kDt);
  EXPECT_DOUBLE_EQ(126.0, x.pos(4)) << "clamped at the stroke limit (M9)";
  EXPECT_EQ(0, x.feedrate(4));
  EXPECT_EQ(0, x.m.g(bm::errorNo(4)));
  x.steps(50);
  EXPECT_DOUBLE_EQ(126.0, x.pos(4)) << "the held JOG signal does not start again";
  // The other direction works.
  x.m.setGbit(bm::jogFwd(4), 0, false);
  x.m.setGbit(bm::jogRev(4), 0, true);
  x.steps(50);
  EXPECT_LT(x.pos(4), 126.0);
}

TEST(Module, JogWithStopSignalDoesNotRestartWithoutANewEdge) {
  Mod x;
  x.m.setG32(bm::jogSpeed(0), kV30);
  x.m.setGbit(bm::jogFwd(0), 0, true);
  x.steps(50);
  x.stop(0, true);
  x.steps(40);
  EXPECT_FALSE(x.busy(0));
  const double p = x.pos(0);
  x.stop(0, false);
  x.steps(50);
  EXPECT_DOUBLE_EQ(p, x.pos(0));
  x.m.setGbit(bm::jogFwd(0), 0, false);
  x.steps(1);
  x.m.setGbit(bm::jogFwd(0), 0, true);
  x.steps(20);
  EXPECT_GT(x.pos(0), p);
}

TEST(Module, ServoOffStopsDeadAndDiscardsTheOperation) {
  Mod x;
  x.slot(0, 2, 0, kV30, 60.0);
  x.start(0, 2);
  x.steps(100);
  const double p_before = x.pos(0);
  x.m.setGbit(bm::kServoOn, 0, false);
  x.steps(1);
  EXPECT_EQ(0, x.feedrate(0));
  EXPECT_FALSE(x.busy(0));
  EXPECT_NEAR(p_before, x.pos(0), 1e-9);
  x.m.setGbit(bm::kServoOn, 0, true);
  x.m.setG(bm::restart(0), 1);
  x.steps(100);
  EXPECT_NEAR(p_before, x.pos(0), 1e-9) << "nothing to restart after servo off (M12)";
}

TEST(Module, PlcReadyOffDeceleratesLikeAStop) {
  Mod x;
  x.slot(0, 2, 0, kV30, 60.0);
  x.start(0, 2);
  x.steps(100);
  x.m.setGbit(bm::kPlcReady, 0, false);
  x.steps(5);
  EXPECT_GT(x.feedrate(0), 0);
  x.steps(40);
  EXPECT_EQ(0, x.feedrate(0));
  EXPECT_EQ(0, x.m.g(bm::errorNo(0))) << "no axis error (M11)";
  EXPECT_LT(x.pos(0), 60.0);
}

TEST(Module, SpeedScaleIsATimeDilation) {
  auto travelTime = [](double scale) {
    Mod x;
    x.m.setSpeedScale(scale);
    x.slot(0, 2, 0, kV30, 30.0);
    x.start(0, 2);
    int n = 0;
    while (x.m.axis(0).st != AxState::Idle && n < 100000) {
      x.m.step(kDt);
      ++n;
    }
    EXPECT_DOUBLE_EQ(30.0, x.pos(0));
    return n * kDt;
  };
  const double t1 = travelTime(1.0);
  EXPECT_NEAR(t1 / 4.0, travelTime(4.0), 0.02);
  EXPECT_NEAR(t1 * 2.0, travelTime(0.5), 0.02);
}

TEST(Module, DropNextStartIgnoresOnePulse) {
  Mod x;
  x.slot(0, 2, 0, kV30, 10.0);
  x.m.dropNextStart();
  x.start(0, 2);
  x.steps(20);
  EXPECT_DOUBLE_EQ(0.0, x.pos(0));
  x.start(0, 2);
  ASSERT_TRUE(x.runUntilIdle(0));
  EXPECT_DOUBLE_EQ(10.0, x.pos(0));
}
