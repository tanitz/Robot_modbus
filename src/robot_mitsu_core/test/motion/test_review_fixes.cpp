// Regression tests of the independent motion review (2026-11-19). One test
// (or pair) per defect that was found and fixed:
//
//   R1  moveJoints wrote the start bit (D124.1) although a STOP had arrived
//       while the gate was written, and left a request whose acknowledge it
//       stopped waiting for (STOP during waitCmdAck) queued in the ladder.
//   R2  the retry ladder planned the retry of a MOVEL / BEND while the rehome
//       move was still arriving (it counts as done 0.3 deg before its target):
//       the re-plan was not the taught line, a BEND pivot (tool pose + offset)
//       was not the original one.
//   R3  JogController::stop(reason, 0) - "whatever is active": control lost,
//       WebSocket closed, a release sent before the start was answered - was
//       a no-op while a start was still writing on another thread; the start
//       then went on (a Cartesian tap has no deadman).
//   R4  an exception out of a Cartesian jog job (sink, planner, driver) left
//       the session Active for ever: every later jog `busy`.
//   R5  bendManual took any speed (the manual reorient cap was only enforced
//       by the caller).
//   R6  START ONLY FROM REST took an axis that still finishes a slow move
//       (1..3 % speed: less than 0.05 deg per 40 ms) for an arm at rest; the
//       next start went out while that axis was BUSY and was lost on it.
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/job_runner.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"

using namespace rmc;
using namespace rmc::motion;
using rmc::test::FakePlanner;
using rmc::test::FakePlc;
using rmc::test::Recorder;
using rmc::test::ToyPoseSource;
using rmc::test::waitFor;

namespace {

const Joints6 kStartDeg{10, -20, 30, 5, 10, 15};

/// FakePlc with two more places to interfere from: inside pointMove (after
/// the request was written) and inside startBlocked (the one PLC call of a
/// Cartesian jog start).
class HookPlc : public FakePlc {
 public:
  std::function<void()> on_point_move;
  std::function<void()> on_start_blocked;

  Result<int32_t> pointMove(const Joints6& model_deg, int speed_pct = 30, int accel = 80, int decel = 80,
                            int move_type = 0) override {
    Result<int32_t> seq = FakePlc::pointMove(model_deg, speed_pct, accel, decel, move_type);
    if (on_point_move) on_point_move();
    return seq;
  }
  Status startBlocked(bool check_stopping = true) const override {
    if (on_start_blocked) on_start_blocked();
    return FakePlc::startBlocked(check_stopping);
  }
};

struct MoveRig {
  HookPlc plc;
  FakePlanner planner;
  ToyPoseSource pose{plc};
  Recorder rec;
  AbortFlag abort;
  MoveRig() { plc.setActual(kStartDeg); }
  MotionContext ctx(PauseGate* gate = nullptr) {
    return MotionContext{plc, planner, pose, abort, gate, rec.events(), rec.paths(), "3:L003", rec.phases()};
  }
};

struct Done {
  uint64_t id;
  bool ok;
  std::string message;
};

/// The runner is declared BEFORE the controller (the controller's destructor
/// waits for its Cartesian job).
struct JogRig {
  HookPlc plc;
  FakePlanner planner;
  ToyPoseSource pose{plc};
  Recorder rec;
  StopEpoch epoch;
  JobRunner runner;
  std::unique_ptr<JogController> jog;

  mutable std::mutex mu;
  std::vector<Done> dones;

  JogRig() {
    plc.setActual(kStartDeg);
    JogDeps deps{plc, planner, pose, runner, rec.events(), rec.paths(), epoch, JogOptions{}, {}};
    jog = std::make_unique<JogController>(std::move(deps));
    jog->setDoneCallback([this](uint64_t id, bool ok, const std::string& message) {
      std::lock_guard<std::mutex> lock(mu);
      dones.push_back({id, ok, message});
    });
  }
  ~JogRig() { jog.reset(); }

  std::vector<Done> doneList() const {
    std::lock_guard<std::mutex> lock(mu);
    return dones;
  }
  bool waitDone(size_t n = 1, int timeout_ms = 5000) const {
    return waitFor([&] { return doneList().size() >= n; }, timeout_ms);
  }
};

}  // namespace

// ============================== R1 ==========================================

TEST(ReviewMoveJoints, StopDuringTheGateWriteNeverWritesTheStartBit) {
  MoveRig rig;
  rig.plc.on_arm = [&] { rig.abort.set(); };  // STOP lands while armPosition is written
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
  EXPECT_EQ(r.message, "stopped");
  EXPECT_EQ(rig.plc.count("pointMove"), 0) << "after an abort NOTHING new is started";
  EXPECT_EQ(rig.plc.count("waitCmdAck"), 0);
  EXPECT_EQ(rig.plc.callLog().back(), "armPosition");
}

TEST(ReviewMoveJoints, FaultDuringTheGateWriteNeverWritesTheStartBit) {
  MoveRig rig;
  rig.plc.on_arm = [&] { rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.estop = true; }); };
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kEstop);
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
}

TEST(ReviewMoveJoints, StopWhileTheAckIsAwaitedWithdrawsTheWrittenRequest) {
  MoveRig rig;
  // the STOP's pulse may have gone out BEFORE the start bit was written: the
  // request is then still in the ladder when the job gives up on it
  rig.plc.on_point_move = [&] { rig.abort.set(); };
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
  EXPECT_EQ(r.code, err::kAborted);
  EXPECT_EQ(r.message, "stopped");
  ASSERT_EQ(rig.plc.count("pointMove"), 1);
  EXPECT_EQ(rig.plc.count("stop"), 1) << "a request nobody waits for any more is withdrawn";
  EXPECT_GT(rig.plc.indexOf("stop"), rig.plc.indexOf("pointMove"));
  // ... and the arm did not go anywhere
  EXPECT_LT(plc::maxJointDelta(rig.plc.actual(), kStartDeg), 1e-9);
}

TEST(ReviewMoveJoints, NoWithdrawingStopBehindAPlcFault) {
  // abort because the core entered FAULT (watchdog trip): the ladder dropped
  // the request itself, and a STOP pulse would acknowledge the trip
  MoveRig rig;
  rig.plc.on_point_move = [&] {
    rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.hb_trip = true; });
    rig.abort.set();
  };
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveJoints(ctx, {20, -10, 40, 0, 20, 0}, 30);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kWatchdog);
  EXPECT_EQ(rig.plc.count("stop"), 0);
  EXPECT_EQ(rig.plc.count("safeStop"), 0);
}

// ============================== R2 ==========================================

TEST(ReviewRetryLadder, TheRetryIsPlannedFromRestAfterTheRehome) {
  MoveRig rig;
  // an axis ran a stale slot: 6 deg off the line start when the stream gives up
  const Joints6 wandered{16, -20, 30, 5, 10, 15};
  rig.plc.stream_scripts.push_back([wandered](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                              const Joints6&, const plc::CtStreamHooks&,
                                              const plc::CtStreamOptions&) {
    p.setActual(wandered);
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Timeout;
    r.code = err::kMotionTimeout;
    return r;
  });
  // the rehome takes 1.2 s for those 6 deg: it is "done" (0.3 deg) about
  // 60 ms before the arm stands
  rig.plc.move_duration_s = 1.2;
  Pose target = test::toyFk(degToRad(kStartDeg));
  target.pos_m[0] += 0.05;
  LadderOptions options;
  options.plan_backoff_s = 0.05;
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveLinear(ctx, target, 40, options);
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;

  ASSERT_EQ(rig.planner.requestCount(), 2u);
  for (size_t j = 0; j < 6; ++j) {
    EXPECT_NEAR(rig.planner.starts[1][j], degToRad(kStartDeg[j]), 1e-9)
        << "the retry must be the SAME taught line: planned from the step start, not from a pose the rehome "
           "is still leaving (J"
        << j + 1 << ")";
  }
  // ... and so the block opens exactly where the servo is
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 2u);
  EXPECT_LT(plc::maxJointDelta(streams[1].start, kStartDeg), 1e-6);
}

TEST(ReviewRetryLadder, StopDuringTheRestWaitAfterTheRehomePlansNothing) {
  MoveRig rig;
  const Joints6 wandered{16, -20, 30, 5, 10, 15};
  rig.plc.stream_scripts.push_back([wandered](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                              const Joints6&, const plc::CtStreamHooks&,
                                              const plc::CtStreamOptions&) {
    p.setActual(wandered);
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Timeout;
    r.code = err::kMotionTimeout;
    return r;
  });
  rig.plc.move_duration_s = 0.2;
  Pose target = test::toyFk(degToRad(kStartDeg));
  target.pos_m[0] += 0.05;
  MotionContext ctx = rig.ctx();
  std::thread stopper([&] {
    // the rehome arrived; the arm "never settles" from here on, then STOP
    waitFor([&] { return rig.plc.count("waitCmdAck") == 1; });
    waitFor([&] { return plc::maxJointDelta(rig.plc.actual(), kStartDeg) < 0.01; });
    rig.plc.setDrift(3.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    rig.abort.set();
  });
  const double t0 = steadyNowS();
  const MotionResult r = moveLinear(ctx, target, 40);
  stopper.join();
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted) << r.code << " " << r.message;
  EXPECT_LT(steadyNowS() - t0, 3.0) << "the wait is abortable";
  EXPECT_EQ(rig.plc.count("ctStream"), 1) << "no second block behind a STOP";
}

// ============================== R3 ==========================================

TEST(ReviewJog, StopOfWhateverIsActiveCancelsAJointStartInProgress) {
  JogRig r;
  // control is lost / the socket closes while the start writes its gate
  r.plc.on_arm = [&] { EXPECT_TRUE(r.jog->stop("control lost", 0).ok()); };
  const Result<uint64_t> id = r.jog->startJoint(1, +1, 30, r.epoch.now());
  EXPECT_FALSE(id.ok());
  EXPECT_EQ(id.code(), err::kAborted);
  EXPECT_EQ(r.plc.d126(), 0);
  EXPECT_EQ(r.plc.count("jogBit(1,+,on)"), 0) << "the start ends at its next check - the bit is never set";
  EXPECT_FALSE(r.jog->active());
  // the slot is free again
  r.plc.on_arm = nullptr;
  const Result<uint64_t> again = r.jog->startJoint(1, +1, 30, r.epoch.now());
  ASSERT_TRUE(again.ok()) << again.message();
  EXPECT_TRUE(r.jog->stop("released", again.value()).ok());
  EXPECT_EQ(r.plc.d126(), 0);
}

TEST(ReviewJog, StopOfWhateverIsActiveAfterTheBitWasWrittenClearsIt) {
  JogRig r;
  r.plc.on_jog_bit = [&](int, int, bool on) {
    if (on) {
      EXPECT_TRUE(r.jog->stop("control lost", 0).ok());
    }
  };
  const Result<uint64_t> id = r.jog->startJoint(1, -1, 30, r.epoch.now());
  EXPECT_FALSE(id.ok());
  EXPECT_EQ(id.code(), err::kAborted);
  EXPECT_EQ(r.plc.d126(), 0) << "the start undid its own write";
  EXPECT_FALSE(r.jog->active());
}

TEST(ReviewJog, StopOfWhateverIsActiveCancelsACartesianStartInProgress) {
  for (int kind = 0; kind < 2; ++kind) {
    JogRig r;
    bool fired = false;
    r.plc.on_start_blocked = [&] {
      if (fired) return;
      fired = true;
      EXPECT_TRUE(r.jog->stop("control lost", 0).ok());
    };
    const Result<uint64_t> id = kind == 0 ? r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.05, 50, r.epoch.now())
                                          : r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, r.epoch.now());
    EXPECT_FALSE(id.ok()) << "a tap has no deadman: a start that survives the stop runs its whole step";
    EXPECT_EQ(id.code(), err::kAborted);
    EXPECT_FALSE(r.jog->active());
    ASSERT_TRUE(r.runner.waitIdle(2000));
    EXPECT_EQ(r.planner.requestCount(), 0u);
    EXPECT_EQ(r.plc.count("ctStream"), 0);
    EXPECT_TRUE(r.doneList().empty()) << "no session existed";
  }
}

TEST(ReviewJog, AStopNamingASessionDoesNotCancelAnotherStartInProgress) {
  // a late jog.stop of an OLDER button must not end the start of a newer one
  JogRig r;
  r.plc.on_arm = [&] { EXPECT_TRUE(r.jog->stop("released", 12345).ok()); };
  const Result<uint64_t> id = r.jog->startJoint(1, +1, 30, r.epoch.now());
  ASSERT_TRUE(id.ok()) << id.message();
  EXPECT_TRUE(r.jog->active());
  EXPECT_TRUE(r.jog->stop("released", id.value()).ok());
  EXPECT_EQ(r.plc.d126(), 0);
}

// ============================== R4 ==========================================

TEST(ReviewJog, AnExceptionInTheCartesianJobEndsTheSession) {
  JogRig r;
  r.planner.scripts.push_back([](const Joints6&, const std::vector<Pose>&, double) -> Result<CartesianPath> {
    throw std::runtime_error("planner blew up");
  });
  const Result<uint64_t> id = r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, r.epoch.now());
  ASSERT_TRUE(id.ok()) << id.message();
  ASSERT_TRUE(r.waitDone()) << "the session never ended: the slot would stay Active for ever";
  ASSERT_TRUE(r.runner.waitIdle(2000));
  const Done d = r.doneList()[0];
  EXPECT_EQ(d.id, id.value());
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.message.find("internal error"), std::string::npos) << d.message;
  EXPECT_NE(d.message.find("planner blew up"), std::string::npos) << d.message;
  EXPECT_FALSE(r.jog->active());
  // nobody knows how far the block got: STOP, and the CT ownership is released
  EXPECT_GE(r.plc.count("stop"), 1);
  EXPECT_GE(r.plc.count("ctOwner(0)"), 1);
  EXPECT_EQ(r.rec.countCode(err::kInternal), 1);
  // the next jog is accepted
  const Result<uint64_t> again = r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.01, 50, r.epoch.now());
  ASSERT_TRUE(again.ok()) << again.message();
  ASSERT_TRUE(r.waitDone(2));
  EXPECT_TRUE(r.doneList()[1].ok) << r.doneList()[1].message;
}

TEST(ReviewJog, AnExceptionInTheStreamEndsTheSessionToo) {
  JogRig r;
  r.plc.stream_scripts.push_back([](FakePlc&, const std::vector<Joints6>&, const std::vector<double>&,
                                    const Joints6&, const plc::CtStreamHooks&,
                                    const plc::CtStreamOptions&) -> plc::CtStreamResult {
    throw std::runtime_error("driver blew up");
  });
  const Result<uint64_t> id = r.jog->startCartStep(CartAxis::Z, -1, Frame::World, 0.01, 50, r.epoch.now());
  ASSERT_TRUE(id.ok()) << id.message();
  ASSERT_TRUE(r.waitDone());
  ASSERT_TRUE(r.runner.waitIdle(2000));
  EXPECT_FALSE(r.doneList()[0].ok);
  EXPECT_FALSE(r.jog->active());
  const int stream = r.plc.indexOf("ctStream");
  ASSERT_GE(stream, 0);
  EXPECT_GT(r.plc.indexOf("stop", stream), stream) << "a block that may be armed is stopped";
  EXPECT_GT(r.plc.indexOf("ctOwner(0)", stream), stream);
}

// ============================== R5 ==========================================

TEST(ReviewBendManual, SpeedIsCappedAtTheManualReorientSpeed) {
  MoveRig rig;
  MotionContext ctx = rig.ctx();
  BendRequest req;
  req.offset_tool_m = {0.0, 0.0, 0.10};
  req.angle_rad = degToRad(30.0);
  const MotionResult r = bendManual(ctx, req, 5000.0);
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  ASSERT_EQ(streams[0].times.size(), 15u);
  // 2 deg per waypoint at no more than kCartMaxRotDps
  for (double t : streams[0].times) EXPECT_GE(t, 2.0 / kCartMaxRotDps - 1e-9);
}

// ============================== R6 ==========================================

TEST(ReviewRestDetector, TwoQuietReadingsFortyMsApartAreRest) {
  RestDetector rest;
  const Joints6 p{10, -20, 30, 5, 10, 15};
  EXPECT_FALSE(rest.feed(p, 100.000)) << "one reading proves nothing";
  EXPECT_FALSE(rest.feed(p, 100.010)) << "too close together to tell";
  EXPECT_TRUE(rest.feed(p, 100.040));
}

TEST(ReviewRestDetector, AMovingArmRestartsTheReference) {
  RestDetector rest;
  Joints6 p{10, -20, 30, 5, 10, 15};
  EXPECT_FALSE(rest.feed(p, 100.000));
  p[2] += 0.2;  // 5 deg/s
  EXPECT_FALSE(rest.feed(p, 100.040));
  EXPECT_FALSE(rest.feed(p, 100.050)) << "the reference is the reading that showed the movement";
  EXPECT_TRUE(rest.feed(p, 100.080));
}

TEST(ReviewRestDetector, ASlowAxisIsNotAtRest) {
  // 1 % of the servo max = 0.333 deg/s = 0.013 deg per 40 ms: below
  // kSettleTolDeg between two readings, but the axis is BUSY
  RestDetector rest;
  Joints6 p{10, -20, 30, 5, 10, 15};
  double t = 100.0;
  for (int i = 0; i < 100; ++i) {  // 4 s of creeping
    EXPECT_FALSE(rest.feed(p, t)) << "reading " << i;
    p[4] += 0.333 * 0.040;
    t += 0.040;
  }
  // it stops: at rest one quiet pair (40 ms) after the reference was renewed,
  // or the slow window after it - never later
  int reads = 0;
  while (!rest.feed(p, t)) {
    t += 0.040;
    ASSERT_LT(++reads, 8);
  }
}

TEST(ReviewRestDetector, JitterBelowTheToleranceIsRestAfterTheSlowWindow) {
  RestDetector rest;
  const Joints6 p{10, -20, 30, 5, 10, 15};
  double t = 100.0;
  bool at_rest = false;
  int i = 0;
  for (; i < 20 && !at_rest; ++i) {
    Joints6 q = p;
    q[1] += (i % 2 == 0) ? 0.0 : 0.02;  // noisy feedback, not a movement
    at_rest = rest.feed(q, t);
    t += 0.040;
  }
  EXPECT_TRUE(at_rest) << "a wait on a noisy axis must still end";
  EXPECT_LE((i - 1) * 40, kRestSlowWindowMs + 40);
}

TEST(ReviewRestDetector, NanNeverProvesRestAndResetForgets) {
  RestDetector rest;
  Joints6 p{10, -20, 30, 5, 10, 15};
  EXPECT_FALSE(rest.feed(p, 1.0));
  Joints6 bad = p;
  bad[0] = std::nan("");
  EXPECT_FALSE(rest.feed(bad, 1.040));
  EXPECT_FALSE(rest.feed(bad, 1.300));
  EXPECT_FALSE(rest.feed(p, 1.340));
  rest.reset();
  EXPECT_FALSE(rest.feed(p, 2.0));
  EXPECT_TRUE(rest.feed(p, 2.040));
}

TEST(ReviewMoveJoints, TheNextStartWaitsForASlowAxisToFinish) {
  // step 1 runs at 1 deg/s (a program tried out at 3 % speed): it is "done"
  // 0.3 deg - 300 ms - before its axis stands. Step 2 must not be written
  // while that axis is BUSY: the ladder acknowledges such a start and the
  // module ignores it on the operating axis (OPEN_ISSUES P2.4).
  MoveRig rig;
  rig.plc.move_duration_s = 1.0;
  Joints6 first = kStartDeg;
  first[0] += 1.0;
  Joints6 second = kStartDeg;
  second[0] += 2.0;
  std::vector<Joints6> at_start;
  rig.plc.on_point_move = [&] { at_start.push_back(rig.plc.actual()); };
  MotionContext ctx = rig.ctx();
  ASSERT_TRUE(moveJoints(ctx, first, 3).ok());
  EXPECT_GT(plc::maxJointDelta(rig.plc.actual(), first), 0.05) << "the test needs step 1 to return while still moving";
  ASSERT_TRUE(moveJoints(ctx, second, 3).ok());
  ASSERT_EQ(at_start.size(), 2u);
  EXPECT_LT(plc::maxJointDelta(at_start[1], first), 1e-6)
      << "step 2 was started " << plc::maxJointDelta(at_start[1], first) << " deg before step 1 had finished";
}
