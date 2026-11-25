// Final round (2026-11-20):
//   SAF-2  the tool-speed cap of a MANUAL straight line (LadderOptions::
//          max_tip_speed_mms -> Pacing::tip_cap_mms);
//   SAF-4  JogController::tick() announces held sessions to the driver
//          (Plc::setHoldJogActive);
//   LAD-2  BusyStuckWatch (the decision) and clearStuckBusy() (the zero-travel
//          move) of motion/busy_recovery.hpp - against the fake here, against
//          robot_mitsu_plcsim in test_busy_recovery_sim.cpp.
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <numeric>
#include <thread>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/busy_recovery.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"

using namespace rmc;
using namespace rmc::motion;
using rmc::test::FakePlanner;
using rmc::test::FakePlc;
using rmc::test::Recorder;
using rmc::test::ToyPoseSource;
using rmc::test::waitFor;

namespace {

const Joints6 kStartDeg{10, -20, 30, 5, 10, 15};

struct Rig {
  FakePlc plc;
  FakePlanner planner;
  ToyPoseSource pose{plc};
  Recorder rec;
  AbortFlag abort;
  Rig() { plc.setActual(kStartDeg); }
  MotionContext ctx() {
    return MotionContext{plc, planner, pose, abort, nullptr, rec.events(), rec.paths(), "move.pose", rec.phases()};
  }
  /// `mm` along +x from the start pose (toy planner: one waypoint per 10 mm).
  Pose target(double mm) const {
    Pose t = test::toyFk(degToRad(kStartDeg));
    t.pos_m[0] += mm / 1000.0;
    return t;
  }
  double tipSpeedReported() const {
    double v = 0.0;
    for (const PhaseInfo& p : rec.phaseList()) v = std::max(v, p.tip_speed_mms);
    return v;
  }
};

}  // namespace

// ============================== SAF-2: tool-speed cap ==============================
TEST(TipSpeedCap, ManualLineIsStretchedToTheCap) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  LadderOptions options;
  options.ct_retries = 0;
  options.plan_retries = 0;
  options.max_tip_speed_mms = 250.0;
  // 100 %: the toy arm would run the tool at servo_max * 0.5 m/rad = ~291 mm/s
  ASSERT_TRUE(moveLinear(ctx, rig.target(200.0), 100, options).ok());
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  const std::vector<double>& times = streams[0].times;
  ASSERT_EQ(times.size(), 20u) << "200 mm at 10 mm per waypoint";
  const double min_s = 0.010 / 0.250;  // one 10 mm segment at 250 mm/s
  const std::vector<double> uncapped =
      plc::ctSegTimes(streams[0].waypoints, streams[0].start, 100.0, rig.plc.servoMaxDps());
  ASSERT_LT(uncapped[0], min_s) << "the test needs a line that 100 % would run faster than the cap";
  for (double t : times) EXPECT_NEAR(t, min_s, 1e-9);
  EXPECT_NEAR(std::accumulate(times.begin(), times.end(), 0.0), 0.200 / 0.250, 1e-6) << "200 mm in 0.8 s, not less";
  EXPECT_NEAR(rig.tipSpeedReported(), 250.0, 0.5);
  bool event = false;
  for (const Event& e : rig.rec.eventList())
    if (e.code == "tip_speed" && e.text.find("limited to 250 mm/s") != std::string::npos) event = true;
  EXPECT_TRUE(event);
  // D112 = the block's real peak joint speed, below the 100 % that was asked for
  EXPECT_EQ(rig.plc.count("jogSpeed(100)"), 0);
}

TEST(TipSpeedCap, SlowLineIsNotChanged) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  LadderOptions options;
  options.ct_retries = 0;
  options.plan_retries = 0;
  options.max_tip_speed_mms = 250.0;
  ASSERT_TRUE(moveLinear(ctx, rig.target(100.0), 20, options).ok());
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  const std::vector<double> expected =
      plc::ctSegTimes(streams[0].waypoints, streams[0].start, 20.0, rig.plc.servoMaxDps());
  ASSERT_EQ(streams[0].times.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) EXPECT_DOUBLE_EQ(streams[0].times[i], expected[i]) << i;
  EXPECT_GT(expected[0], 0.010 / 0.250);
  const double tip = rig.tipSpeedReported();
  EXPECT_GT(tip, 1.0);
  EXPECT_LT(tip, 250.0) << "the speed the line really runs at is reported, not the cap";
  EXPECT_EQ(rig.plc.count("jogSpeed(20)"), 1);
}

TEST(TipSpeedCap, ProgramMovelIsNotCapped) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  ASSERT_TRUE(moveLinear(ctx, rig.target(200.0), 100).ok());  // default options: no cap
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  const std::vector<double> expected =
      plc::ctSegTimes(streams[0].waypoints, streams[0].start, 100.0, rig.plc.servoMaxDps());
  for (size_t i = 0; i < expected.size(); ++i) EXPECT_DOUBLE_EQ(streams[0].times[i], expected[i]) << i;
  EXPECT_DOUBLE_EQ(rig.tipSpeedReported(), 0.0);
  EXPECT_EQ(rig.plc.count("jogSpeed(100)"), 1);
}

// ============================== SAF-4: held sessions ==============================
TEST(HoldJogFlag, TickTellsTheDriverWhileAHeldSessionIsActive) {
  FakePlc plc;
  FakePlanner planner;
  ToyPoseSource pose{plc};
  Recorder rec;
  StopEpoch epoch;
  JobRunner runner;
  plc.setActual(kStartDeg);
  // a Cartesian line that runs until it is stopped
  for (int i = 0; i < 4; ++i)
    plc.stream_scripts.push_back([](FakePlc&, const std::vector<Joints6>&, const std::vector<double>&, const Joints6&,
                                    const plc::CtStreamHooks& hooks, const plc::CtStreamOptions&) {
      plc::CtStreamResult r;
      const double end = steadyNowS() + 5.0;
      while (steadyNowS() < end && !hooks.abort.isSet()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      r.outcome = hooks.abort.isSet() ? plc::CtStreamOutcome::Aborted : plc::CtStreamOutcome::Timeout;
      r.code = hooks.abort.isSet() ? err::kAborted : err::kMotionTimeout;
      return r;
    });
  std::atomic<int> dones{0};
  {
    JogController jog(JogDeps{plc, planner, pose, runner, rec.events(), rec.paths(), epoch, JogOptions{}, {}});
    jog.setDoneCallback([&](uint64_t, bool, const std::string&) { ++dones; });

    jog.tick(plc.snapshot());
    EXPECT_FALSE(plc.holdJog()) << "nothing is held";
    EXPECT_GE(plc.holdJogCalls(), 1) << "tick() refreshes the flag every time";

    // Cartesian HOLD: no D126 bit, but a deadman session
    const Result<uint64_t> hold = jog.startCartHold(CartAxis::X, 1, Frame::World, 50, epoch.now());
    ASSERT_TRUE(hold.ok()) << hold.message();
    jog.tick(plc.snapshot());
    EXPECT_TRUE(plc.holdJog());
    EXPECT_EQ(plc.d126(), 0);
    ASSERT_TRUE(jog.stop("released", hold.value()).ok());
    ASSERT_TRUE(waitFor([&] { return dones.load() == 1 && !jog.active(); }, 5000));
    jog.tick(plc.snapshot());
    EXPECT_FALSE(plc.holdJog());

    // Cartesian STEP: not held (it ends by itself)
    const Result<uint64_t> step = jog.startCartStep(CartAxis::X, 1, Frame::World, 0.010, 50, epoch.now());
    ASSERT_TRUE(step.ok()) << step.message();
    jog.tick(plc.snapshot());
    EXPECT_FALSE(plc.holdJog());
    ASSERT_TRUE(jog.stop("released", step.value()).ok());
    ASSERT_TRUE(waitFor([&] { return dones.load() == 2 && !jog.active(); }, 5000));

    // joint hold
    const Result<uint64_t> joint = jog.startJoint(0, 1, 20, epoch.now());
    ASSERT_TRUE(joint.ok()) << joint.message();
    jog.tick(plc.snapshot());
    EXPECT_TRUE(plc.holdJog());
    ASSERT_TRUE(jog.stop("released", joint.value()).ok());
    jog.tick(plc.snapshot());
    EXPECT_FALSE(plc.holdJog());
  }
}

// ============================== LAD-2: the decision ==============================
namespace {

/// Online, marker, gate open, at rest, BUSY set; one stop 10 s ago.
plc::StatusSnapshot stuckSnap(double now) {
  plc::StatusSnapshot s;
  s.link = plc::LinkState::Online;
  s.valid = true;
  s.flags.proto34 = true;
  s.flags.module_ready = true;
  s.flags.servo_on = true;
  s.flags.manual_mode = true;
  s.flags.any_busy = true;
  s.stop_count = 1;
  s.last_stop_s = now - 10.0;
  s.last_motion_s = now - 10.0;
  s.stamp_s = now;
  return s;
}
using Action = BusyStuckWatch::Action;

}  // namespace

TEST(BusyStuckWatch, StartsOnlyAfterTheQuietTimeBehindTheStop) {
  BusyStuckWatch w;
  double now = 500.0;
  plc::StatusSnapshot s = stuckSnap(now);
  s.last_stop_s = now - 1.0;  // the latch was seen 1.0 s ago
  s.last_motion_s = now - 1.2;
  EXPECT_EQ(w.update(s, now, true), Action::None) << "1.0 s after the stop is too early";
  now += 0.4;  // 1.4 s
  EXPECT_EQ(w.update(s, now, true), Action::None);
  now += 0.2;  // 1.6 s after the stop, 1.8 s after the last motion
  EXPECT_EQ(w.update(s, now, true), Action::Start);

  // positions that moved recently postpone it
  BusyStuckWatch w2;
  s.last_motion_s = now - 0.5;
  EXPECT_EQ(w2.update(s, now, true), Action::None);
  s.last_motion_s = now - 1.5;
  EXPECT_EQ(w2.update(s, now, true), Action::Start);
}

TEST(BusyStuckWatch, NeverWithoutAStopOrWhileSomethingElseIsGoingOn) {
  const double now = 500.0;
  const auto none = [&](const std::function<void(plc::StatusSnapshot&)>& change, bool idle = true) {
    BusyStuckWatch w;
    plc::StatusSnapshot s = stuckSnap(now);
    change(s);
    return w.update(s, now, idle) == Action::None && !w.stuck();
  };
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.stop_count = 0; s.last_stop_s = 0.0; })) << "BUSY without a stop";
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.flags.any_busy = false; }));
  EXPECT_TRUE(none([](plc::StatusSnapshot&) {}, false)) << "a job / jog is active or the core is not IDLE";
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.flags.estop = true; }));
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.alarm_code = 1234; }));
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.flags.hb_trip = true; }));
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.flags.stopping = true; })) << "the stop latch is still set";
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.monitor_only = true; }));
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.flags.proto34 = false; }));
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.link = plc::LinkState::Lost; }));
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.valid = false; }));
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.flags.servo_on = false; })) << "never switches the servo on by itself";
  EXPECT_TRUE(none([](plc::StatusSnapshot& s) { s.flags.manual_mode = false; }));
  // the control: the unchanged picture does start
  BusyStuckWatch w;
  EXPECT_EQ(w.update(stuckSnap(now), now, true), Action::Start);
}

TEST(BusyStuckWatch, ClearedAfterASuccessfulAttempt) {
  BusyStuckWatch w;
  double now = 500.0;
  plc::StatusSnapshot s = stuckSnap(now);
  ASSERT_EQ(w.update(s, now, true), Action::Start);
  w.attemptStarted();
  EXPECT_TRUE(w.running());
  EXPECT_EQ(w.update(s, now + 0.01, false), Action::None) << "while the job runs nothing is decided";
  s.flags.any_busy = false;
  w.attemptEnded(s, now + 0.1, true);
  EXPECT_EQ(w.update(s, now + 0.11, true), Action::Cleared);
  EXPECT_EQ(w.update(s, now + 0.12, true), Action::None) << "reported once";
  EXPECT_FALSE(w.stuck());
}

TEST(BusyStuckWatch, OnceStuckAfterAFailedAttemptUntilTheBitDropsOrReset) {
  BusyStuckWatch w;
  double now = 500.0;
  plc::StatusSnapshot s = stuckSnap(now);
  ASSERT_EQ(w.update(s, now, true), Action::Start);
  w.attemptStarted();
  // the attempt failed and withdrew its request with a STOP of its own
  s.stop_count = 2;
  s.last_stop_s = now + 0.1;
  w.attemptEnded(s, now + 0.1, false);
  EXPECT_EQ(w.update(s, now + 1.0, true), Action::None) << "1.5 s to drop first";
  EXPECT_FALSE(w.stuck());
  EXPECT_EQ(w.update(s, now + 1.7, true), Action::Stuck);
  EXPECT_TRUE(w.stuck());
  // ONCE per stop: neither time nor the attempt's own stop starts another one
  for (double t = 2.0; t < 30.0; t += 1.0) EXPECT_EQ(w.update(s, now + t, true), Action::None) << t;
  EXPECT_TRUE(w.stuck());

  // Reset: acknowledged, and one more attempt
  w.rearm();
  EXPECT_FALSE(w.stuck());
  EXPECT_EQ(w.update(s, now + 40.0, true), Action::Start);
  w.attemptStarted();
  w.attemptEnded(s, now + 40.1, false);
  EXPECT_EQ(w.update(s, now + 42.0, true), Action::Stuck);

  // the bit drops by itself (the operator fixed the module): starts are accepted again
  s.flags.any_busy = false;
  EXPECT_EQ(w.update(s, now + 43.0, true), Action::StuckCleared);
  EXPECT_FALSE(w.stuck());
}

TEST(BusyStuckWatch, ANewStopAllowsTheNextAttemptAndALostLinkEndsStuck) {
  BusyStuckWatch w;
  double now = 500.0;
  plc::StatusSnapshot s = stuckSnap(now);
  ASSERT_EQ(w.update(s, now, true), Action::Start);
  w.attemptStarted();
  w.attemptEnded(s, now + 0.1, false);
  ASSERT_EQ(w.update(s, now + 2.0, true), Action::Stuck);
  // link lost: nothing can be said about BUSY any more
  plc::StatusSnapshot lost = s;
  lost.link = plc::LinkState::Lost;
  lost.valid = false;
  EXPECT_EQ(w.update(lost, now + 3.0, false), Action::StuckCleared);
  EXPECT_FALSE(w.stuck());

  // a later operator STOP with BUSY stuck again -> exactly one more attempt
  BusyStuckWatch w2;
  ASSERT_EQ(w2.update(s, now, true), Action::Start);
  w2.attemptStarted();
  s.flags.any_busy = false;
  w2.attemptEnded(s, now + 0.1, true);
  ASSERT_EQ(w2.update(s, now + 0.2, true), Action::Cleared);
  s.flags.any_busy = true;  // the same stop count: not ours to clear again
  EXPECT_EQ(w2.update(s, now + 60.0, true), Action::None);
  s.stop_count = 2;
  s.last_stop_s = now + 100.0;
  s.last_motion_s = now + 100.0;
  EXPECT_EQ(w2.update(s, now + 101.0, true), Action::None);
  EXPECT_EQ(w2.update(s, now + 101.6, true), Action::Start);
}

// Final integration (end-to-end finding): a zero-travel go-to long after a
// STOP shows BUSY for one module cycle, and that snapshot is still there
// when its job has ended. BUSY had been clear since the stop, so this is not
// the stop's leftover: no recovery move, no events.
TEST(BusyStuckWatch, BusyThatDroppedAfterTheStopIsNotStuck) {
  BusyStuckWatch w;
  double now = 500.0;
  plc::StatusSnapshot s = stuckSnap(now);  // one stop 10 s ago
  s.flags.any_busy = false;
  EXPECT_EQ(w.update(s, now - 8.0, true), Action::None) << "BUSY dropped 2 s after the stop";
  EXPECT_EQ(w.update(s, now - 1.0, true), Action::None);
  // the blip of a later zero-travel move: BUSY in one snapshot, core already IDLE again
  s.flags.any_busy = true;
  EXPECT_EQ(w.update(s, now, true), Action::None) << "not the leftover of the stop 10 s ago";
  EXPECT_FALSE(w.stuck());
  // ... also when it lasts (a start that hangs is not this watch's business)
  for (double t = 0.1; t < 5.0; t += 0.1) EXPECT_EQ(w.update(s, now + t, true), Action::None) << t;

  // a NEW stop with BUSY set ever since it: that one is recovered
  s.stop_count = 2;
  s.last_stop_s = now + 6.0;
  s.last_motion_s = now + 6.0;
  EXPECT_EQ(w.update(s, now + 7.0, true), Action::None) << "1.0 s after the stop is too early";
  EXPECT_EQ(w.update(s, now + 7.6, true), Action::Start);

  // BUSY seen clear only BEFORE the stop does not count as "dropped after it"
  BusyStuckWatch w2;
  plc::StatusSnapshot t = stuckSnap(now);
  t.flags.any_busy = false;
  EXPECT_EQ(w2.update(t, now - 12.0, true), Action::None);  // clear 2 s before the stop of now - 10
  t.flags.any_busy = true;
  EXPECT_EQ(w2.update(t, now, true), Action::Start);

  // a lost link forgets what was seen: the re-connect's own stop is judged afresh
  BusyStuckWatch w3;
  plc::StatusSnapshot u = stuckSnap(now);
  u.flags.any_busy = false;
  EXPECT_EQ(w3.update(u, now - 1.0, true), Action::None);
  plc::StatusSnapshot lost = u;
  lost.link = plc::LinkState::Lost;
  lost.valid = false;
  EXPECT_EQ(w3.update(lost, now - 0.5, false), Action::None);
  u.flags.any_busy = true;
  EXPECT_EQ(w3.update(u, now, true), Action::Start);
}

TEST(BusyStuckWatch, AJobThatCouldNotBeStartedIsRetriedLater) {
  BusyStuckWatch w;
  const double now = 500.0;
  const plc::StatusSnapshot s = stuckSnap(now);
  ASSERT_EQ(w.update(s, now, true), Action::Start);
  w.attemptNotStarted(now);
  EXPECT_EQ(w.update(s, now + 0.5, true), Action::None);
  EXPECT_EQ(w.update(s, now + 1.1, true), Action::Start);
}

// ============================== LAD-2: the zero-travel move ==============================
TEST(ClearStuckBusy, OnePointMoveToWhereTheArmStands) {
  Rig rig;
  rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.any_busy = true; s.flags.proto34 = true; });
  rig.plc.ack_clears_busy = true;
  MotionContext ctx = rig.ctx();
  const MotionResult r = clearStuckBusy(ctx);
  ASSERT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(r.message, kBusyClearedText);
  const auto moves = rig.plc.pointMoves();
  ASSERT_EQ(moves.size(), 1u) << "exactly ONE point_move";
  EXPECT_LT(plc::maxJointDelta(moves[0], kStartDeg), 1e-9) << "zero travel: the target is the actual position";
  EXPECT_EQ(rig.plc.pointMoveSpeeds()[0], kBusyRecoverySpeedPct);
  EXPECT_LT(rig.plc.indexOf("armPosition"), rig.plc.indexOf("pointMove")) << "through the normal gate";
  EXPECT_EQ(rig.plc.count("armPosition(force)"), 0);
  EXPECT_EQ(rig.plc.count("waitCmdAck"), 1);
  EXPECT_EQ(rig.plc.count("stop"), 0);
  EXPECT_EQ(rig.plc.count("ctStream"), 0);
  EXPECT_LT(plc::maxJointDelta(rig.plc.actual(), kStartDeg), 1e-6) << "the arm did not move";
}

TEST(ClearStuckBusy, NothingToDoWithoutBusy) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  const MotionResult r = clearStuckBusy(ctx);
  EXPECT_TRUE(r.ok());
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
  EXPECT_EQ(rig.plc.count("armPosition"), 0);
}

TEST(ClearStuckBusy, RefusedWhileAStartIsBlockedAndNothingIsWritten) {
  for (const char* code : {err::kEstop, err::kAlarm, err::kWatchdog, err::kStopping, err::kPauseLatched}) {
    Rig rig;
    rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.any_busy = true; });
    rig.plc.start_blocked = Status::Error(code, "blocked (test)");
    MotionContext ctx = rig.ctx();
    const MotionResult r = clearStuckBusy(ctx);
    EXPECT_EQ(r.outcome, MotionOutcome::Failed) << code;
    EXPECT_EQ(r.code, code);
    EXPECT_EQ(rig.plc.count("pointMove"), 0) << code;
    EXPECT_EQ(rig.plc.count("armPosition"), 0) << code;
  }
  // a PLC fault in the status: the precedence of abortCause(), still nothing written
  Rig rig;
  rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.any_busy = true; s.flags.estop = true; });
  MotionContext ctx = rig.ctx();
  EXPECT_EQ(clearStuckBusy(ctx).code, err::kEstop);
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
  // monitor only
  Rig mon;
  mon.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.any_busy = true; s.monitor_only = true; });
  MotionContext mctx = mon.ctx();
  EXPECT_EQ(clearStuckBusy(mctx).code, err::kMonitorOnly);
  EXPECT_EQ(mon.plc.count("pointMove"), 0);
}

TEST(ClearStuckBusy, StillBusyIsAFailureAfterABoundedWait) {
  Rig rig;
  rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.any_busy = true; });
  MotionContext ctx = rig.ctx();
  const double t0 = steadyNowS();
  const MotionResult r = clearStuckBusy(ctx);
  const double took = steadyNowS() - t0;
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
  EXPECT_NE(r.message.find("still BUSY"), std::string::npos) << r.message;
  EXPECT_GT(took, kBusyRecoveryWaitS - 0.1);
  EXPECT_LT(took, kBusyRecoveryWaitS + 1.0) << "bounded";
  EXPECT_EQ(rig.plc.count("pointMove"), 1) << "never a second try";
}

TEST(ClearStuckBusy, AnUnacknowledgedRequestIsWithdrawn) {
  Rig rig;
  rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.any_busy = true; });
  plc::AckResult timeout;
  timeout.outcome = plc::AckOutcome::Timeout;
  rig.plc.acks.push_back(timeout);
  MotionContext ctx = rig.ctx();
  const MotionResult r = clearStuckBusy(ctx);
  EXPECT_EQ(r.code, err::kPlcTimeout);
  EXPECT_EQ(rig.plc.count("stop"), 1) << "the queued start request must not stay behind";
}

TEST(ClearStuckBusy, AbortedBeforeTheStartWritesNothing) {
  Rig rig;
  rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.any_busy = true; });
  rig.abort.set();
  MotionContext ctx = rig.ctx();
  const MotionResult r = clearStuckBusy(ctx);
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
}

// ============================== FW2: short lines and the exact end ==============================
namespace {

/// A non-linear arm for the refinement: the toy FK with joints that couple
/// (x also depends on J2, the orientation on J1) - enough to need a Jacobian.
Result<Pose> bentFk(const Joints6& q) {
  Joints6 w = q;
  w[0] = q[0] + 0.3 * std::sin(q[1]);
  w[2] = q[2] + 0.2 * q[0] * q[0];
  w[4] = q[4] + 0.1 * std::sin(q[0]);
  return test::toyFk(w);
}
double tipDist(const Pose& a, const Pose& b) {
  return std::sqrt(std::pow(a.pos_m[0] - b.pos_m[0], 2) + std::pow(a.pos_m[1] - b.pos_m[1], 2) +
                   std::pow(a.pos_m[2] - b.pos_m[2], 2));
}
double rotDist(const Pose& a, const Pose& b) { return rotationAngleBetween(quatToMat(a.q), quatToMat(b.q)); }

/// What move_group answers on this cell (measured, see planner.hpp): points
/// along the line whose tips are off by up to ~1 mm, and NO second point at
/// all for a line shorter than that.
std::vector<Joints6> sloppyPlan(const Joints6& start, double mm) {
  std::vector<Joints6> pts{start};
  if (mm < 1.5) return pts;
  const double per_rad = test::kToyMPerRad * 1000.0;  // mm of x per rad of J1
  for (double at = 4.6; at < mm - 0.3; at += 5.3) {
    Joints6 p = start;
    p[0] += at / per_rad;
    p[1] += 0.4 / per_rad;  // 0.4 mm beside the line
    pts.push_back(p);
  }
  Joints6 end = start;
  end[0] += (mm - 0.45) / per_rad;  // stops short, as measured (5 mm -> 4.58, 10 mm -> 9.55)
  pts.push_back(end);
  return pts;
}

}  // namespace

TEST(ExactEnd, RefineToPoseLandsOnTheGoal) {
  const Joints6 seed = degToRad(Joints6{10, -20, 30, 5, 10, 15});
  for (double mm : {0.1, 1.0, 5.0, 10.0}) {
    Pose goal = bentFk(seed).value();
    goal.pos_m[2] -= mm / 1000.0;
    int fk_calls = 0;
    const Result<Joints6> q = refineToPose([&](const Joints6& j) { ++fk_calls; return bentFk(j); }, seed, goal);
    ASSERT_TRUE(q.ok()) << mm << " mm: " << q.message();
    EXPECT_LT(tipDist(bentFk(q.value()).value(), goal), 1e-5) << mm;
    EXPECT_LT(rotDist(bentFk(q.value()).value(), goal), 2e-5) << "the orientation is kept";
    EXPECT_LE(fk_calls, 30) << "a few Newton steps, 7 FK calls each";
    EXPECT_GT(plc::maxJointDelta(q.value(), seed), 0.0);
  }
  // pure rotations: the tip stays, the tool turns
  for (double deg : {0.1, 1.0, 5.0}) {
    const Pose here = bentFk(seed).value();
    Pose goal = here;
    goal.q = quatMul(axisAngleToQuat({0, 0, 1}, degToRad(deg)), here.q);
    const Result<Joints6> q = refineToPose(bentFk, seed, goal);
    ASSERT_TRUE(q.ok()) << deg << " deg: " << q.message();
    const Pose got = bentFk(q.value()).value();
    EXPECT_LT(tipDist(got, goal), 1e-5);
    EXPECT_LT(rotDist(got, goal), 2e-5);
    EXPECT_NEAR(rotDist(got, here), degToRad(deg), 1e-4);
  }
  // already there: unchanged, one FK
  int calls = 0;
  const Result<Joints6> same =
      refineToPose([&](const Joints6& j) { ++calls; return bentFk(j); }, seed, bentFk(seed).value());
  ASSERT_TRUE(same.ok());
  EXPECT_EQ(calls, 1);
  EXPECT_LT(plc::maxJointDelta(same.value(), seed), 1e-12);
}

TEST(ExactEnd, RefineToPoseRefusesWhatIsNotACorrection) {
  const Joints6 seed = degToRad(Joints6{10, -20, 30, 5, 10, 15});
  Pose far = bentFk(seed).value();
  far.pos_m[0] += 0.5;  // half a metre away: not an IK tolerance
  const Result<Joints6> r = refineToPose(bentFk, seed, far);
  EXPECT_EQ(r.code(), err::kPlanFailed);
  // FK errors pass through
  const Result<Joints6> dead = refineToPose(
      [](const Joints6&) -> Result<Pose> { return Status::Error(err::kPlannerUnavailable, "compute_fk gone"); }, seed, far);
  EXPECT_EQ(dead.code(), err::kPlannerUnavailable);
  Pose nan = far;
  nan.pos_m[1] = std::nan("");
  EXPECT_EQ(refineToPose(bentFk, seed, nan).code(), err::kPlanFailed);
}

// The whole chain of MoveItClient::computeCartesianPath after move_group's
// answer, for every tap size the UI offers and the lengths around one step.
TEST(ExactEnd, EveryLineLengthEndsOnItsTargetAndKeepsEvenSteps) {
  const Joints6 start = degToRad(Joints6{10, -20, 30, 5, 10, 15});
  const auto fk = [](const Joints6& q) -> Result<Pose> { return test::toyFk(q); };
  const Pose tip0 = test::toyFk(start);
  for (double mm : {0.1, 1.0, 5.0, 9.99, 10.0, 10.01, 25.0, 50.0, 600.0}) {
    Pose goal = tip0;
    goal.pos_m[0] += mm / 1000.0;
    std::vector<Joints6> pts = sloppyPlan(start, mm);
    if (mm < 1.5) {
      ASSERT_EQ(pts.size(), 1u) << "the defect: a short line comes back without a second point";
    }
    std::vector<Pose> tips;
    for (const Joints6& q : pts) tips.push_back(test::toyFk(q));
    const Result<Joints6> exact = refineToPose(fk, pts.back(), goal);
    ASSERT_TRUE(exact.ok()) << mm << ": " << exact.message();
    pts = withExactEnd(std::move(pts), tips, exact.value(), goal, 0.25 * kCartStepM, 0.25 * kCartStepRad);
    ASSERT_GE(pts.size(), 2u) << mm << " mm must be a path";
    tips.clear();
    for (const Joints6& q : pts) tips.push_back(test::toyFk(q));
    const std::vector<Joints6> even = resampleByTipProgress(pts, tips, kCartStepM, kCartStepRad);
    ASSERT_GE(even.size(), 2u) << mm;
    // the first point is the start, the last one IS the target
    EXPECT_LT(plc::maxJointDelta(even.front(), start), 1e-12) << mm;
    EXPECT_LT(tipDist(test::toyFk(even.back()), goal), 1e-5) << mm << " mm line must end on its target";
    // one segment per started 10 mm, none longer than a step, never backwards
    const int want = std::max(1, static_cast<int>(std::ceil(mm / 10.0 - 1e-3)));
    // (the sloppy points lie 0.4 mm beside the line: the way is a little longer than the line)
    EXPECT_GE(static_cast<int>(even.size()) - 1, want) << mm;
    EXPECT_LE(static_cast<int>(even.size()) - 1, want + 1) << mm;
    double prev_x = tip0.pos_m[0];
    for (size_t i = 1; i < even.size(); ++i) {
      const Pose p = test::toyFk(even[i]);
      EXPECT_LE(tipDist(p, test::toyFk(even[i - 1])), kCartStepM * 1.02 + 1e-6) << mm << " segment " << i;
      EXPECT_GT(p.pos_m[0], prev_x - 1e-9) << mm << " mm: the tool must not creep back at the end";
      prev_x = p.pos_m[0];
    }
  }
}

TEST(ExactEnd, RotationTapsOfEverySize) {
  const Joints6 start = degToRad(Joints6{10, -20, 30, 0, 0, 0});
  const auto fk = [](const Joints6& q) -> Result<Pose> { return test::toyFk(q); };
  const Pose tip0 = test::toyFk(start);
  for (double deg : {0.1, 1.0, 5.0}) {
    Pose goal = tip0;
    goal.q = quatMul(axisAngleToQuat({0, 0, 1}, degToRad(deg)), tip0.q);
    std::vector<Joints6> pts{start};  // move_group: nothing for a rotation inside its tolerance
    std::vector<Pose> tips{tip0};
    const Result<Joints6> exact = refineToPose(fk, start, goal);
    ASSERT_TRUE(exact.ok()) << deg << ": " << exact.message();
    pts = withExactEnd(std::move(pts), tips, exact.value(), goal, 0.25 * kCartStepM, 0.25 * kCartStepRad);
    tips = {tip0, goal};
    const std::vector<Joints6> even = resampleByTipProgress(pts, tips, kCartStepM, kCartStepRad);
    ASSERT_EQ(even.size(), static_cast<size_t>(1 + std::max(1, static_cast<int>(std::ceil(deg / 2.0 - 1e-6))))) << deg;
    EXPECT_LT(rotDist(test::toyFk(even.back()), goal), 2e-5) << deg << " deg must end on the commanded angle";
    EXPECT_LT(tipDist(test::toyFk(even.back()), goal), 1e-5) << "position pinned";
  }
}

TEST(ExactEnd, WithExactEndKeepsTheStartAndOnlyMergesWhatIsAtTheEnd) {
  const Joints6 start = degToRad(Joints6{10, -20, 30, 5, 10, 15});
  const double per_rad = test::kToyMPerRad * 1000.0;
  const auto at = [&](double mm) {
    Joints6 p = start;
    p[0] += mm / per_rad;
    return p;
  };
  const std::vector<Joints6> pts{start, at(4.95), at(9.46), at(9.55)};  // the measured 10 mm answer
  std::vector<Pose> tips;
  for (const Joints6& q : pts) tips.push_back(test::toyFk(q));
  const std::vector<Joints6> out = withExactEnd(pts, tips, at(10.0), test::toyFk(at(10.0)), 0.0025, 0.01);
  ASSERT_EQ(out.size(), 3u) << "9.46 and 9.55 mm are the end; 4.95 mm is not";
  EXPECT_LT(plc::maxJointDelta(out[0], start), 1e-12);
  EXPECT_LT(plc::maxJointDelta(out[1], at(4.95)), 1e-12);
  EXPECT_LT(plc::maxJointDelta(out[2], at(10.0)), 1e-12);
  // everything inside the merge distance: the start still stays
  const std::vector<Joints6> tiny = withExactEnd({start}, {test::toyFk(start)}, at(0.1), test::toyFk(at(0.1)), 0.0025, 0.01);
  ASSERT_EQ(tiny.size(), 2u);
  EXPECT_LT(plc::maxJointDelta(tiny[0], start), 1e-12);
}
