// JogController against FakePlc / FakePlanner / ToyPoseSource and the real
// JobRunner: joint hold-to-jog, Cartesian tap and hold (auto-extend), the
// deadman with a fake clock, STOP on release with verification, the limit
// notice, faults seen by tick(), and the REQUIRED TESTS of jog_controller.hpp
// (STOP versus START for joint and Cartesian starts).
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/motion/job_runner.hpp"

using namespace rmc;
using namespace rmc::motion;
using rmc::test::FakePlanner;
using rmc::test::FakePlc;
using rmc::test::Recorder;
using rmc::test::ToyPoseSource;
using rmc::test::waitFor;

namespace {

const Joints6 kStartDeg{10, -20, 30, 5, 10, 15};

struct Done {
  uint64_t id;
  bool ok;
  std::string message;
};

/// Everything a JogController needs. The runner is declared BEFORE the
/// controller: the controller's destructor waits for its Cartesian job, which
/// needs the runner alive.
struct Rig {
  FakePlc plc;
  FakePlanner planner;
  ToyPoseSource pose{plc};
  Recorder rec;
  StopEpoch epoch;
  std::shared_ptr<std::atomic<double>> clock{std::make_shared<std::atomic<double>>(1000.0)};
  JobRunner runner;
  std::unique_ptr<JogController> jog;

  mutable std::mutex mu;
  std::vector<Done> dones;

  Rig() {
    plc.setActual(kStartDeg);
    auto clk = clock;
    JogDeps deps{plc, planner, pose, runner, rec.events(), rec.paths(), epoch, JogOptions{},
                 [clk] { return clk->load(); }};
    jog = std::make_unique<JogController>(std::move(deps));
    jog->setDoneCallback([this](uint64_t id, bool ok, const std::string& message) {
      std::lock_guard<std::mutex> lock(mu);
      dones.push_back({id, ok, message});
    });
  }
  ~Rig() { jog.reset(); }

  double now() const { return clock->load(); }
  void advance(double s) { clock->store(clock->load() + s); }
  std::vector<Done> doneList() const {
    std::lock_guard<std::mutex> lock(mu);
    return dones;
  }
  size_t doneCount() const {
    std::lock_guard<std::mutex> lock(mu);
    return dones.size();
  }
  bool waitDone(size_t n = 1, int timeout_ms = 5000) const {
    return waitFor([&] { return doneCount() >= n; }, timeout_ms);
  }
};

/// A CT stream that "runs" until it is aborted (bounded: 5 s, then Timeout).
FakePlc::StreamFn runUntilAborted() {
  return [](FakePlc&, const std::vector<Joints6>&, const std::vector<double>&, const Joints6&,
            const plc::CtStreamHooks& hooks, const plc::CtStreamOptions&) {
    plc::CtStreamResult r;
    const double end = steadyNowS() + 5.0;
    while (steadyNowS() < end) {
      if (hooks.abort.isSet()) {
        r.outcome = plc::CtStreamOutcome::Aborted;
        r.code = err::kAborted;
        return r;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    r.outcome = plc::CtStreamOutcome::Timeout;
    r.code = err::kMotionTimeout;
    return r;
  };
}

uint16_t bitOf(int joint, int sign) { return static_cast<uint16_t>(1u << (joint * 2 + (sign > 0 ? 0 : 1))); }

}  // namespace

// ============================== joint jog ===================================

TEST(JogJoint, StartWritesGateSpeedBitAndReleaseClearsIt) {
  Rig r;
  const Result<uint64_t> id = r.jog->startJoint(2, +1, 40, r.epoch.now());
  ASSERT_TRUE(id.ok()) << id.message();
  EXPECT_GT(id.value(), 0u);
  EXPECT_EQ(r.plc.callLog(), (std::vector<std::string>{"armPosition", "jogSpeed(40)", "jogBit(2,+,on)"}));
  EXPECT_EQ(r.plc.d126(), bitOf(2, +1));
  EXPECT_TRUE(r.jog->active());
  const JogStatus st = r.jog->status();
  EXPECT_EQ(st.kind, JogKind::Joint);
  EXPECT_EQ(st.joint, 2);
  EXPECT_EQ(st.sign, 1);
  EXPECT_EQ(st.session, id.value());
  EXPECT_EQ(st.phase, "moving");

  // a stop for another (older) session is a no-op
  EXPECT_TRUE(r.jog->stop("released", id.value() + 7).ok());
  EXPECT_TRUE(r.jog->active());
  EXPECT_EQ(r.plc.d126(), bitOf(2, +1));

  EXPECT_TRUE(r.jog->stop("released", id.value()).ok());
  EXPECT_EQ(r.plc.d126(), 0);
  EXPECT_FALSE(r.jog->active());
  ASSERT_EQ(r.doneCount(), 1u);
  EXPECT_EQ(r.doneList()[0].id, id.value());
  EXPECT_TRUE(r.doneList()[0].ok);
  EXPECT_EQ(r.doneList()[0].message, "released");
  EXPECT_EQ(r.jog->status().last_message, "released");

  // idempotent
  EXPECT_TRUE(r.jog->stop().ok());
  EXPECT_EQ(r.doneCount(), 1u);

  // a new session gets a new id
  const Result<uint64_t> id2 = r.jog->startJoint(0, -1, 10, r.epoch.now());
  ASSERT_TRUE(id2.ok());
  EXPECT_GT(id2.value(), id.value());
  EXPECT_EQ(r.plc.d126(), bitOf(0, -1));
  EXPECT_TRUE(r.jog->stop("released", 0).ok());  // 0 = whatever is active
  EXPECT_EQ(r.plc.d126(), 0);
}

TEST(JogJoint, BadArgumentsAndBusy) {
  Rig r;
  EXPECT_EQ(r.jog->startJoint(6, 1, 10, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.jog->startJoint(-1, 1, 10, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.jog->startJoint(0, 0, 10, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.jog->startJoint(0, 1, 0, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.jog->startJoint(0, 1, 101, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_TRUE(r.plc.callLog().empty());

  ASSERT_TRUE(r.jog->startJoint(1, 1, 10, r.epoch.now()).ok());
  EXPECT_EQ(r.jog->startJoint(2, 1, 10, r.epoch.now()).code(), err::kBusy);
  EXPECT_EQ(r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, r.epoch.now()).code(), err::kBusy);
  r.jog->stop();

  // the shared runner is busy with another motion job: busy too
  std::atomic<bool> release{false};
  ASSERT_TRUE(r.runner.start("program", [&](const AbortFlag& a) {
    while (!release && !a.isSet()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }).ok());
  const Result<uint64_t> busy = r.jog->startJoint(1, 1, 10, r.epoch.now());
  EXPECT_EQ(busy.code(), err::kBusy);
  EXPECT_NE(busy.message().find("program"), std::string::npos);
  EXPECT_EQ(r.jog->startCartStep(CartAxis::Z, 1, Frame::World, 0.001, 50, r.epoch.now()).code(), err::kBusy);
  release = true;
  ASSERT_TRUE(r.runner.waitIdle(2000));
}

TEST(JogJoint, GateRefusalIsReportedAndLeavesNothingSet) {
  Rig r;
  r.plc.arm_status = Status::Error(err::kEstop, "E-STOP active");
  const Result<uint64_t> id = r.jog->startJoint(1, 1, 10, r.epoch.now());
  EXPECT_EQ(id.code(), err::kEstop);
  EXPECT_EQ(id.message(), "Jog refused: E-STOP active");
  EXPECT_EQ(r.plc.count("jogBit"), 0);
  EXPECT_FALSE(r.jog->active());

  r.plc.arm_status = Status::Ok();
  r.plc.jog_on_status = Status::Error(err::kStopping, "PLC still stopping");
  const Result<uint64_t> id2 = r.jog->startJoint(1, 1, 10, r.epoch.now());
  EXPECT_EQ(id2.code(), err::kStopping);
  EXPECT_EQ(r.plc.d126(), 0);
  EXPECT_FALSE(r.jog->active());
  // the slot is free again
  r.plc.jog_on_status = Status::Ok();
  EXPECT_TRUE(r.jog->startJoint(1, 1, 10, r.epoch.now()).ok());
}

TEST(JogJoint, UnconfirmedSetWriteIsClearedAgain) {
  Rig r;
  r.plc.jog_on_status = Status::Error(err::kPlcIo, "D126 write failed");
  const Result<uint64_t> id = r.jog->startJoint(3, -1, 10, r.epoch.now());
  EXPECT_EQ(id.code(), err::kPlcIo);
  EXPECT_GE(r.plc.indexOf("jogBit(3,-,off)"), 0) << "the bit may have reached the PLC: clear it";
  EXPECT_EQ(r.plc.d126(), 0);
  EXPECT_FALSE(r.jog->active());
}

TEST(JogJoint, ReleaseWriteIsVerifiedOneRetryThenSafeStop) {
  {
    Rig r;
    ASSERT_TRUE(r.jog->startJoint(1, 1, 10, r.epoch.now()).ok());
    r.plc.jog_off_failures = 1;
    EXPECT_TRUE(r.jog->stop().ok());
    EXPECT_EQ(r.plc.count("jogBit(1,+,off)"), 2);
    EXPECT_EQ(r.plc.count("safeStop"), 0);
    EXPECT_EQ(r.plc.d126(), 0);
    ASSERT_EQ(r.doneCount(), 1u);
    EXPECT_TRUE(r.doneList()[0].ok);
  }
  {
    Rig r;
    ASSERT_TRUE(r.jog->startJoint(1, 1, 10, r.epoch.now()).ok());
    r.plc.jog_off_failures = 2;
    const Status st = r.jog->stop();
    EXPECT_EQ(st.code, err::kPlcIo);
    EXPECT_EQ(st.message, "Jog release write FAILED - STOP sent instead");
    EXPECT_EQ(r.plc.count("jogBit(1,+,off)"), 2);
    EXPECT_EQ(r.plc.count("safeStop"), 1);
    EXPECT_EQ(r.plc.d126(), 0);  // safeStop cleared D126
    EXPECT_FALSE(r.jog->active());
    EXPECT_EQ(r.rec.countCode("jog_release_failed"), 1);
    ASSERT_EQ(r.doneCount(), 1u);
    EXPECT_FALSE(r.doneList()[0].ok);
  }
  {
    Rig r;
    ASSERT_TRUE(r.jog->startJoint(1, 1, 10, r.epoch.now()).ok());
    r.plc.jog_off_failures = 2;
    r.plc.safe_stop_status = Status::Error(err::kPlcIo, "write failed");
    const Status st = r.jog->stop();
    EXPECT_EQ(st.message, "Jog release write FAILED - STOP failed too, PLC watchdog must stop the axis");
    EXPECT_FALSE(r.jog->active());
  }
}

// ---- REQUIRED TESTS (jog_controller.hpp): joint start versus STOP ----------

TEST(JogJoint, RequiredEpochBumpedBeforeTheCall) {
  Rig r;
  const uint64_t e = r.epoch.now();
  r.epoch.bump();
  const Result<uint64_t> id = r.jog->startJoint(2, 1, 30, e);
  EXPECT_EQ(id.code(), err::kAborted);
  EXPECT_EQ(id.message(), "stopped");
  EXPECT_TRUE(r.plc.callLog().empty()) << "nothing may be written";
  EXPECT_EQ(r.plc.d126(), 0);
  EXPECT_FALSE(r.jog->active());
  // a start with the NEW epoch is allowed
  EXPECT_TRUE(r.jog->startJoint(2, 1, 30, r.epoch.now()).ok());
}

TEST(JogJoint, RequiredEpochBumpedBetweenFirstAndLastWrite) {
  // the STOP comes in while the gate is being written (first write)
  {
    Rig r;
    r.plc.on_arm = [&] { r.epoch.bump(); };
    const Result<uint64_t> id = r.jog->startJoint(2, 1, 30, r.epoch.now());
    EXPECT_EQ(id.code(), err::kAborted);
    EXPECT_EQ(r.plc.count("jogBit(2,+,on)"), 0);
    EXPECT_EQ(r.plc.d126(), 0);
    EXPECT_FALSE(r.jog->active());
  }
  // ... and right after the jog bit was written (last write)
  {
    Rig r;
    r.plc.on_jog_bit = [&](int, int, bool on) {
      if (on) r.epoch.bump();
    };
    const Result<uint64_t> id = r.jog->startJoint(2, 1, 30, r.epoch.now());
    EXPECT_EQ(id.code(), err::kAborted);
    EXPECT_EQ(r.plc.d126(), 0) << "the start must undo its own jog bit";
    EXPECT_GE(r.plc.indexOf("jogBit(2,+,off)"), 0);
    EXPECT_FALSE(r.jog->active());
    EXPECT_EQ(r.doneCount(), 0u) << "no session was ever accepted";
  }
  // ... with the undo write failing: retry, then safeStop
  {
    Rig r;
    r.plc.on_jog_bit = [&](int, int, bool on) {
      if (on) r.epoch.bump();
    };
    r.plc.jog_off_failures = 2;
    const Result<uint64_t> id = r.jog->startJoint(2, 1, 30, r.epoch.now());
    EXPECT_EQ(id.code(), err::kAborted);
    EXPECT_EQ(r.plc.count("safeStop"), 1);
    EXPECT_EQ(r.plc.d126(), 0);
    EXPECT_FALSE(r.jog->active());
  }
}

TEST(JogJoint, RequiredAbortAllBetweenFirstAndLastWrite) {
  {
    Rig r;
    r.plc.on_jog_bit = [&](int, int, bool on) {
      if (on) {
        r.epoch.bump();  // the STOP order: bump first, then abortAll
        r.jog->abortAll();
      }
    };
    const Result<uint64_t> id = r.jog->startJoint(4, -1, 30, r.epoch.now());
    EXPECT_EQ(id.code(), err::kAborted);
    EXPECT_EQ(r.plc.d126(), 0);
    EXPECT_FALSE(r.jog->active());
  }
  {
    // abortAll alone (no epoch bump) also cancels a start in progress
    Rig r;
    r.plc.on_jog_bit = [&](int, int, bool on) {
      if (on) r.jog->abortAll();
    };
    const Result<uint64_t> id = r.jog->startJoint(4, -1, 30, r.epoch.now());
    EXPECT_EQ(id.code(), err::kAborted);
    EXPECT_EQ(r.plc.d126(), 0);
    EXPECT_FALSE(r.jog->active());
  }
  {
    Rig r;
    r.plc.on_arm = [&] { r.jog->abortAll(); };
    const Result<uint64_t> id = r.jog->startJoint(4, -1, 30, r.epoch.now());
    EXPECT_EQ(id.code(), err::kAborted);
    EXPECT_EQ(r.plc.count("jogBit(4,-,on)"), 0);
    EXPECT_EQ(r.plc.d126(), 0);
    EXPECT_FALSE(r.jog->active());
  }
}

TEST(JogJoint, AbortAllForgetsTheSessionAndTheNextTickReportsIt) {
  Rig r;
  const Result<uint64_t> id = r.jog->startJoint(0, 1, 30, r.epoch.now());
  ASSERT_TRUE(id.ok());
  r.plc.clearLog();
  r.epoch.bump();
  r.jog->abortAll();
  EXPECT_FALSE(r.jog->active()) << "active() is false at once";
  EXPECT_TRUE(r.plc.callLog().empty()) << "abortAll writes nothing (the caller sends safeStop)";
  EXPECT_EQ(r.doneCount(), 0u) << "abortAll never calls the done callback itself";
  r.plc.safeStop();  // what the caller does
  EXPECT_EQ(r.plc.d126(), 0);
  r.jog->tick(r.plc.snapshot());
  ASSERT_EQ(r.doneCount(), 1u);
  EXPECT_EQ(r.doneList()[0].id, id.value());
  EXPECT_EQ(r.doneList()[0].message, "stopped");
  // a late keepalive / stop of the forgotten session does nothing
  EXPECT_FALSE(r.jog->keepalive(id.value(), r.now()));
  EXPECT_TRUE(r.jog->stop("released", id.value()).ok());
  EXPECT_EQ(r.doneCount(), 1u);
}

// ---- deadman (fake clock) --------------------------------------------------

TEST(JogDeadman, JointStopsWhenTheNewestKeepaliveIsOlderThan300ms) {
  Rig r;
  const Result<uint64_t> id = r.jog->startJoint(1, -1, 20, r.epoch.now());
  ASSERT_TRUE(id.ok());
  const double t0 = r.now();

  // the start counts as the first keepalive
  r.advance(0.250);
  r.jog->tick(r.plc.snapshot());
  EXPECT_TRUE(r.jog->active());
  EXPECT_NEAR(r.jog->status().keepalive_age_ms, 250.0, 1e-6);

  // keepalives every 100 ms keep it alive
  for (int i = 0; i < 20; ++i) {
    r.advance(0.100);
    EXPECT_TRUE(r.jog->keepalive(id.value(), r.now()));
    r.jog->tick(r.plc.snapshot());
    ASSERT_TRUE(r.jog->active()) << "keepalive " << i;
  }
  EXPECT_EQ(r.plc.d126(), bitOf(1, -1));

  // 300 ms exactly is still alive, beyond it the deadman fires
  r.advance(0.300);
  r.jog->tick(r.plc.snapshot());
  EXPECT_TRUE(r.jog->active());
  r.advance(0.002);
  r.jog->tick(r.plc.snapshot());
  EXPECT_FALSE(r.jog->active());
  EXPECT_EQ(r.plc.d126(), 0);
  EXPECT_EQ(r.rec.countCode("jog_deadman"), 1);
  ASSERT_EQ(r.doneCount(), 1u);
  EXPECT_FALSE(r.doneList()[0].ok);
  EXPECT_EQ(r.doneList()[0].message, "keepalive lost (deadman) - jog stopped");
  EXPECT_GT(r.now() - t0, 2.0);
}

TEST(JogDeadman, KeepaliveCountsWithItsReceiveTimeAndOnlyForTheLiveHeldSession) {
  Rig r;
  const Result<uint64_t> id = r.jog->startJoint(1, 1, 20, r.epoch.now());
  ASSERT_TRUE(id.ok());
  r.advance(0.200);
  // another session id: refused, refreshes nothing
  EXPECT_FALSE(r.jog->keepalive(id.value() + 1, r.now()));
  // received 350 ms ago (sat in a queue): too old, refreshes nothing
  EXPECT_FALSE(r.jog->keepalive(id.value(), r.now() - 0.350));
  // received 150 ms ago: counts with ITS time, not the handling time
  EXPECT_TRUE(r.jog->keepalive(id.value(), r.now() - 0.150));
  EXPECT_NEAR(r.jog->status().keepalive_age_ms, 150.0, 1e-6);
  // an older keepalive never moves the deadman back
  EXPECT_TRUE(r.jog->keepalive(id.value(), r.now() - 0.190));
  EXPECT_NEAR(r.jog->status().keepalive_age_ms, 150.0, 1e-6);
  // a time stamp from the future is clamped to now
  EXPECT_TRUE(r.jog->keepalive(id.value(), r.now() + 10.0));
  EXPECT_NEAR(r.jog->status().keepalive_age_ms, 0.0, 1e-6);
  EXPECT_FALSE(r.jog->keepalive(id.value(), std::nan("")));

  r.advance(0.290);
  r.jog->tick(r.plc.snapshot());
  EXPECT_TRUE(r.jog->active());
  r.advance(0.020);
  r.jog->tick(r.plc.snapshot());
  EXPECT_FALSE(r.jog->active());
  EXPECT_FALSE(r.jog->keepalive(id.value(), r.now())) << "ended session";
}

TEST(JogDeadman, ConfiguredTimeoutIsUsed) {
  FakePlc plc;
  plc.setActual(kStartDeg);
  FakePlanner planner;
  ToyPoseSource pose{plc};
  StopEpoch epoch;
  auto clk = std::make_shared<std::atomic<double>>(50.0);
  JobRunner runner;
  JogOptions options;
  options.keepalive_timeout_ms = 1000;
  JogController jog(JogDeps{plc, planner, pose, runner, {}, {}, epoch, options, [clk] { return clk->load(); }});
  const Result<uint64_t> id = jog.startJoint(0, 1, 10, epoch.now());
  ASSERT_TRUE(id.ok());
  clk->store(50.9);
  jog.tick(plc.snapshot());
  EXPECT_TRUE(jog.active());
  EXPECT_TRUE(jog.keepalive(id.value(), 50.2)) << "700 ms old is fresh with a 1 s time-out";
  clk->store(51.25);
  jog.tick(plc.snapshot());
  EXPECT_FALSE(jog.active());
}

TEST(JogDeadman, CartesianHoldIsStoppedStopFirstThenAbort) {
  Rig r;
  r.plc.stream_scripts.push_back(runUntilAborted());
  const Result<uint64_t> id = r.jog->startCartHold(CartAxis::Y, 1, Frame::World, 100, r.epoch.now());  // J2 -20 -> +48.75 deg: inside its limits
  ASSERT_TRUE(id.ok()) << id.message();
  ASSERT_TRUE(waitFor([&] { return r.plc.count("ctStream") == 1; }));
  EXPECT_EQ(r.jog->status().phase, "moving");
  EXPECT_EQ(r.jog->status().kind, JogKind::CartHold);
  EXPECT_EQ(r.jog->status().axis, "y");
  EXPECT_EQ(r.jog->status().frame, "world");

  r.advance(0.2);
  EXPECT_TRUE(r.jog->keepalive(id.value(), r.now()));
  r.jog->tick(r.plc.snapshot());
  EXPECT_TRUE(r.jog->active());
  r.advance(0.31);
  const int stops_before = r.plc.count("stop");
  r.jog->tick(r.plc.snapshot());
  EXPECT_EQ(r.plc.count("stop"), stops_before + 1) << "STOP is sent by the deadman";
  ASSERT_TRUE(r.waitDone());
  EXPECT_FALSE(r.jog->active());
  EXPECT_FALSE(r.doneList()[0].ok);
  EXPECT_EQ(r.doneList()[0].message, "keepalive lost (deadman) - jog stopped");
  EXPECT_EQ(r.rec.countCode("jog_deadman"), 1);
  ASSERT_TRUE(r.runner.waitIdle(2000));
  EXPECT_EQ(r.plc.callLog().back(), "ctOwner(0)") << "CT ownership released at the end";
}

TEST(JogDeadman, StepHasNoDeadman) {
  Rig r;
  r.plc.stream_scripts.push_back(runUntilAborted());
  const Result<uint64_t> id = r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.050, 10, r.epoch.now());
  ASSERT_TRUE(id.ok());
  ASSERT_TRUE(waitFor([&] { return r.plc.count("ctStream") == 1; }));
  EXPECT_FALSE(r.jog->keepalive(id.value(), r.now())) << "a step takes no keepalive";
  r.advance(5.0);
  r.jog->tick(r.plc.snapshot());
  EXPECT_TRUE(r.jog->active()) << "a step completes by itself";
  EXPECT_EQ(r.rec.countCode("jog_deadman"), 0);
  EXPECT_TRUE(r.jog->stop("released", id.value()).ok());  // ended early only by stop
  ASSERT_TRUE(r.waitDone());
  EXPECT_TRUE(r.doneList()[0].ok);
  EXPECT_EQ(r.doneList()[0].message, "released");
}

// ---- limit notice / faults --------------------------------------------------

TEST(JogJoint, LimitNoticeOncePerHoldTowardsTheLimitOnly) {
  Rig r;
  const JointLimit lim = jointLimitDeg(2);
  ASSERT_TRUE(r.jog->startJoint(2, 1, 20, r.epoch.now()).ok());
  Joints6 a = kStartDeg;
  a[2] = lim.hi - 0.5;
  r.plc.setActual(a);
  r.jog->tick(r.plc.snapshot());
  r.jog->tick(r.plc.snapshot());
  EXPECT_EQ(r.rec.countCode("jog_limit"), 1);
  EXPECT_EQ(r.jog->status().limit_joint, 2);
  const std::vector<Event> ev = r.rec.eventList();
  EXPECT_EQ(ev.back().level, Level::Warn);
  EXPECT_EQ(ev.back().text, "J3 at limit +150.0 deg - axis stopped in hardware (only - jog possible)");
  EXPECT_TRUE(r.jog->active()) << "the notice does not stop the jog";
  // off the stop and back: announced again
  a[2] = lim.hi - 3.0;
  r.plc.setActual(a);
  r.jog->tick(r.plc.snapshot());
  EXPECT_EQ(r.jog->status().limit_joint, -1);
  a[2] = lim.hi;
  r.plc.setActual(a);
  r.jog->tick(r.plc.snapshot());
  EXPECT_EQ(r.rec.countCode("jog_limit"), 2);
  r.jog->stop();

  // jogging AWAY from the lower limit: no notice
  a[2] = lim.lo + 0.2;
  r.plc.setActual(a);
  ASSERT_TRUE(r.jog->startJoint(2, 1, 20, r.epoch.now()).ok());
  r.jog->tick(r.plc.snapshot());
  EXPECT_EQ(r.rec.countCode("jog_limit"), 2);
  r.jog->stop();
  ASSERT_TRUE(r.jog->startJoint(2, -1, 20, r.epoch.now()).ok());
  r.jog->tick(r.plc.snapshot());
  EXPECT_EQ(r.rec.countCode("jog_limit"), 3);
}

TEST(JogJoint, FaultInTickEndsTheJogAndClearsTheBit) {
  Rig r;
  ASSERT_TRUE(r.jog->startJoint(5, 1, 20, r.epoch.now()).ok());
  r.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.estop = true; });
  r.jog->tick(r.plc.snapshot());
  EXPECT_FALSE(r.jog->active());
  EXPECT_EQ(r.plc.d126(), 0);
  ASSERT_EQ(r.doneCount(), 1u);
  EXPECT_FALSE(r.doneList()[0].ok);
  EXPECT_EQ(r.doneList()[0].message, "E-STOP active");

  // alarm
  r.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.estop = false; s.alarm_code = 1234; });
  ASSERT_TRUE(r.jog->startJoint(5, 1, 20, r.epoch.now()).ok());
  r.jog->tick(r.plc.snapshot());
  EXPECT_FALSE(r.jog->active());
  EXPECT_EQ(r.doneList().back().message, "PLC alarm 1234");
  EXPECT_EQ(r.plc.d126(), 0);

  // link lost: nothing can be written, nothing is
  r.plc.setFlags([](plc::StatusSnapshot& s) { s.alarm_code = 0; });
  ASSERT_TRUE(r.jog->startJoint(5, 1, 20, r.epoch.now()).ok());
  r.plc.clearLog();
  plc::StatusSnapshot lost = r.plc.snapshot();
  lost.link = plc::LinkState::Lost;
  r.jog->tick(lost);
  EXPECT_FALSE(r.jog->active());
  EXPECT_EQ(r.plc.count("jogBit"), 0);
  EXPECT_EQ(r.doneList().back().message, "PLC lost");
}

// ============================== Cartesian ====================================

TEST(JogCart, TranslationStepPlansOneLineFromTheVerifiedPoseAndPacesIt) {
  Rig r;
  const Result<uint64_t> id = r.jog->startCartStep(CartAxis::Z, 1, Frame::World, 0.009, 100, r.epoch.now());  // 9 mm: ONE toy segment (10 mm would sit on the ceil() edge)
  ASSERT_TRUE(id.ok()) << id.message();
  ASSERT_TRUE(r.waitDone());
  const Done d = r.doneList()[0];
  EXPECT_EQ(d.id, id.value());
  EXPECT_TRUE(d.ok) << d.message;
  EXPECT_EQ(d.message, "line end reached (fraction 100%)");
  EXPECT_FALSE(r.jog->active());

  // one planner call: the step, from where the arm is, max_step 10 mm
  ASSERT_EQ(r.planner.requestCount(), 1u);
  ASSERT_EQ(r.planner.requests[0].size(), 1u);
  const Pose from = rmc::test::toyFk(degToRad(kStartDeg));
  EXPECT_NEAR(r.planner.requests[0][0].pos_m[2], from.pos_m[2] + 0.009, 1e-12);
  EXPECT_NEAR(r.planner.requests[0][0].pos_m[0], from.pos_m[0], 1e-12);
  EXPECT_DOUBLE_EQ(r.planner.max_steps[0], kCartStepM);
  EXPECT_GE(r.planner.fk_calls, 1) << "the start pose was verified against FK";

  // one CT block, Cartesian pacing: (9 mm / 1) / 100 mm/s = 0.09 s
  const auto streams = r.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  ASSERT_EQ(streams[0].waypoints.size(), 1u);
  EXPECT_NEAR(streams[0].times[0], 0.09, 1e-12);
  EXPECT_NEAR(streams[0].waypoints[0][2], kStartDeg[2] + radToDeg(0.009 / rmc::test::kToyMPerRad), 1e-9);
  EXPECT_EQ(streams[0].options.prefill, kCartJogPrefill);
  // the order of the writes: stop latch, gate, block, release
  const int w = r.plc.indexOf("waitStopped");
  const int sp = r.plc.indexOf("jogSpeed");
  const int arm = r.plc.indexOf("armPosition");
  const int ct = r.plc.indexOf("ctStream");
  const int rel = r.plc.indexOf("ctOwner(0)");
  EXPECT_TRUE(w >= 0 && w < sp && sp < arm && arm < ct && ct < rel);
  // the planned path went to the path sink first
  ASSERT_EQ(r.rec.pathList().size(), 1u);
  EXPECT_EQ(r.rec.pathList()[0].label, "step z+");
}

TEST(JogCart, RotationStepLandsExactlyOnItsSizeAtThePairedRotationSpeed) {
  Rig r;
  const double step = degToRad(5.0);
  const Result<uint64_t> id = r.jog->startCartStep(CartAxis::Rz, -1, Frame::Tool, step, 100, r.epoch.now());
  ASSERT_TRUE(id.ok()) << id.message();
  ASSERT_TRUE(r.waitDone());
  EXPECT_TRUE(r.doneList()[0].ok) << r.doneList()[0].message;
  // 5 deg in ceil(5 / 2) = 3 waypoints of 5/3 deg
  ASSERT_EQ(r.planner.requests.size(), 1u);
  const std::vector<Pose>& wps = r.planner.requests[0];
  ASSERT_EQ(wps.size(), 3u);
  const Pose from = rmc::test::toyFk(degToRad(kStartDeg));
  EXPECT_NEAR(rotationAngleBetween(quatToMat(from.q), quatToMat(wps.back().q)), step, 1e-9);
  for (const Pose& p : wps) EXPECT_NEAR(p.pos_m[0], from.pos_m[0], 1e-12) << "position pinned";
  // Tool frame: dq post-multiplied
  const Quat expect = quatMul(from.q, axisAngleToQuat({0, 0, 1}, -step));
  EXPECT_NEAR(rotationAngleBetween(quatToMat(expect), quatToMat(wps.back().q)), 0.0, 1e-9);
  // pacing: rot_dps = 100 / 250 * 15 = 6 deg/s; nominal = (5/3) / 6 s; the
  // toy planner interpolates each 5/3-deg waypoint in one point (dist = 0)
  const auto streams = r.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  for (double t : streams[0].times) EXPECT_NEAR(t, (5.0 / 3.0) / 6.0, 1e-9);
  EXPECT_EQ(r.rec.pathList()[0].label, "step rz-");
}

TEST(JogCart, SpeedIsClampedAndStepSizesAreBounded) {
  Rig r;
  // > 50 mm or > 5 deg: refused (a tap has no deadman, OPEN_ISSUES B4)
  EXPECT_EQ(r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.0501, 50, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.jog->startCartStep(CartAxis::Rx, 1, Frame::World, degToRad(5.01), 50, r.epoch.now()).code(),
            err::kBadArgs);
  EXPECT_EQ(r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.0, 50, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.jog->startCartStep(CartAxis::X, 1, Frame::World, std::nan(""), 50, r.epoch.now()).code(),
            err::kBadArgs);
  EXPECT_EQ(r.jog->startCartStep(CartAxis::X, 2, Frame::World, 0.01, 50, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.jog->startCartHold(CartAxis::X, 1, Frame::World, 0.0, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.jog->startCartHold(CartAxis::X, 1, Frame::World, -5.0, r.epoch.now()).code(), err::kBadArgs);
  EXPECT_EQ(r.planner.requestCount(), 0u);

  // 1000 mm/s is clamped to 250 mm/s: 10 mm in 0.04 s
  ASSERT_TRUE(r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.010, 1000, r.epoch.now()).ok());
  ASSERT_TRUE(r.waitDone());
  ASSERT_EQ(r.plc.streams().size(), 1u);
  EXPECT_NEAR(r.plc.streams()[0].times[0], 0.010 / 0.250, 1e-12);
  // the D112 word = the block's peak joint speed (C6): 1.146 deg / 0.04 s = 28.6 deg/s of 33.3 = 86 %
  const double peak = 100.0 * (radToDeg(0.010 / rmc::test::kToyMPerRad) / 0.04) / r.plc.servoMaxDps();
  EXPECT_GE(r.plc.indexOf("jogSpeed(" + std::to_string(static_cast<int>(std::lround(peak))) + ")"), 0);
}

TEST(JogCart, RefusedWhileThePlcBlocksAStart) {
  Rig r;
  r.plc.start_blocked = Status::Error(err::kAlarm, "PLC alarm 77");
  const Result<uint64_t> id = r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, r.epoch.now());
  EXPECT_EQ(id.code(), err::kAlarm);
  EXPECT_EQ(id.message(), "Cart jog refused: PLC alarm 77");
  EXPECT_FALSE(r.jog->active());
  EXPECT_FALSE(r.runner.busy());
  r.plc.start_blocked = Status::Ok();
  EXPECT_TRUE(r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.001, 50, r.epoch.now()).ok());
  ASSERT_TRUE(r.waitDone());
}

TEST(JogCart, HoldAutoExtendsUntilReleasedReleaseIsStopThenAbort) {
  Rig r;
  const Result<uint64_t> id = r.jog->startCartHold(CartAxis::X, 1, Frame::World, 100, r.epoch.now());
  ASSERT_TRUE(id.ok()) << id.message();
  // the fake runs each 600 mm line in 30 ms: the first ends, the hold is
  // alive (the fake clock stands still), a fresh line follows
  ASSERT_TRUE(waitFor([&] { return r.plc.count("ctStream") >= 2; }));
  EXPECT_EQ(r.doneCount(), 0u) << "the line end of a held jog is not the end of the session";
  // every extension is planned from where the arm IS
  ASSERT_GE(r.planner.starts.size(), 2u);
  EXPECT_GT(r.planner.starts[1][0], r.planner.starts[0][0] + 1.0);
  r.plc.stream_scripts.push_back(runUntilAborted());
  ASSERT_TRUE(waitFor([&] { return r.jog->status().phase == "moving"; }));
  r.plc.clearLog();
  EXPECT_TRUE(r.jog->stop("released", id.value()).ok());
  ASSERT_TRUE(r.waitDone());
  const Done d = r.doneList()[0];
  EXPECT_TRUE(d.ok);
  EXPECT_EQ(d.message, "released");
  EXPECT_EQ(r.plc.callLog().front(), "stop") << "STOP first";
  ASSERT_TRUE(r.runner.waitIdle(2000));
  EXPECT_EQ(r.plc.callLog().back(), "ctOwner(0)");
}

TEST(JogCart, HoldEndsAtTheReachLimit) {
  // J1 from 10 deg in 600 mm lines (68.75 deg each): 78.75, 147.5, then the
  // third line leaves the joint limit (185 deg) - refused before anything is
  // loaded, the hold ends with the reason
  Rig r;
  const Result<uint64_t> id = r.jog->startCartHold(CartAxis::X, 1, Frame::World, 100, r.epoch.now());
  ASSERT_TRUE(id.ok());
  ASSERT_TRUE(r.waitDone());
  EXPECT_EQ(r.plc.count("ctStream"), 2);
  EXPECT_EQ(r.planner.requestCount(), 3u);
  EXPECT_FALSE(r.doneList()[0].ok);
  EXPECT_NE(r.doneList()[0].message.find("J1"), std::string::npos) << r.doneList()[0].message;
  EXPECT_FALSE(r.jog->active());
}

TEST(JogCart, ExtensionThatWouldNotMoveEndsTheHold) {
  Rig r;
  // line 1: the toy line; line 2: a "path" that moves no joint noticeably
  r.planner.scripts.push_back([&](const Joints6& s, const std::vector<Pose>& w, double m) {
    return r.planner.ToyPlanner::computeCartesianPath(s, w, m);
  });
  r.planner.scripts.push_back([](const Joints6& s, const std::vector<Pose>&, double) -> Result<CartesianPath> {
    CartesianPath p;
    Joints6 b = s;
    b[0] += degToRad(0.01);
    p.points_rad = {s, b};
    p.fraction = 0.0;
    p.message = "fraction 0%";
    return p;
  });
  const Result<uint64_t> id = r.jog->startCartHold(CartAxis::X, 1, Frame::World, 100, r.epoch.now());
  ASSERT_TRUE(id.ok());
  ASSERT_TRUE(r.waitDone());
  EXPECT_EQ(r.plc.count("ctStream"), 1);
  EXPECT_TRUE(r.doneList()[0].ok);
  EXPECT_EQ(r.doneList()[0].message, "line end reached (reach limit, fraction 0%)");
}

TEST(JogCart, PlanFailureAndUnverifiedPoseEndTheSession) {
  {
    Rig r;
    r.planner.fail_next = 1;
    ASSERT_TRUE(r.jog->startCartHold(CartAxis::Z, -1, Frame::Tool, 100, r.epoch.now()).ok());
    ASSERT_TRUE(r.waitDone());
    EXPECT_FALSE(r.doneList()[0].ok);
    EXPECT_EQ(r.doneList()[0].message, "cartesian path failed (code -1)");
    EXPECT_EQ(r.plc.count("ctStream"), 0);
  }
  {
    Rig r;
    r.planner.fk_error = Status::Error(err::kPlannerUnavailable, "compute_fk service not available");
    ASSERT_TRUE(r.jog->startCartStep(CartAxis::Z, -1, Frame::Tool, 0.001, 100, r.epoch.now()).ok());
    ASSERT_TRUE(r.waitDone());
    EXPECT_FALSE(r.doneList()[0].ok);
    EXPECT_EQ(r.doneList()[0].message, "compute_fk service not available");
    EXPECT_EQ(r.planner.requestCount(), 0u) << "no plan without a verified start pose";
    EXPECT_EQ(r.plc.count("ctStream"), 0);
  }
}

TEST(JogCart, StopWriteIsVerifiedOneRetry) {
  {
    Rig r;
    r.plc.stream_scripts.push_back(runUntilAborted());
    const Result<uint64_t> id = r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, r.epoch.now());
    ASSERT_TRUE(id.ok());
    ASSERT_TRUE(waitFor([&] { return r.plc.count("ctStream") == 1; }));
    r.plc.stop_failures = 1;
    EXPECT_TRUE(r.jog->stop().ok());
    EXPECT_EQ(r.plc.count("stop"), 2);
    ASSERT_TRUE(r.waitDone());
    EXPECT_TRUE(r.doneList()[0].ok);
    EXPECT_EQ(r.rec.countCode("jog_stop_failed"), 0);
  }
  {
    Rig r;
    r.plc.stream_scripts.push_back(runUntilAborted());
    const Result<uint64_t> id = r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, r.epoch.now());
    ASSERT_TRUE(id.ok());
    ASSERT_TRUE(waitFor([&] { return r.plc.count("ctStream") == 1; }));
    r.plc.stop_failures = 2;
    const Status st = r.jog->stop();
    EXPECT_EQ(st.code, err::kPlcIo);
    EXPECT_EQ(r.plc.count("stop"), 2);
    ASSERT_TRUE(r.waitDone()) << "the worker quits anyway";
    EXPECT_FALSE(r.doneList()[0].ok);
    EXPECT_EQ(r.doneList()[0].message, "Jog STOP write FAILED - PLC watchdog must stop the axes");
    EXPECT_EQ(r.rec.countCode("jog_stop_failed"), 1);
  }
}

TEST(JogCart, FaultSeenByTickEndsTheSessionWithTheFault) {
  Rig r;
  r.plc.stream_scripts.push_back(runUntilAborted());
  ASSERT_TRUE(r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, r.epoch.now()).ok());
  ASSERT_TRUE(waitFor([&] { return r.plc.count("ctStream") == 1; }));
  r.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.hb_trip = true; });
  r.jog->tick(r.plc.snapshot());
  ASSERT_TRUE(r.waitDone());
  EXPECT_FALSE(r.doneList()[0].ok);
  EXPECT_EQ(r.doneList()[0].message, "PLC watchdog tripped (heartbeat lost)");
  EXPECT_FALSE(r.jog->active());
}

// ---- REQUIRED TESTS (jog_controller.hpp): Cartesian start versus STOP -------

TEST(JogCart, RequiredEpochBumpedBeforeTheCall) {
  for (int kind = 0; kind < 2; ++kind) {
    Rig r;
    const uint64_t e = r.epoch.now();
    r.epoch.bump();
    const Result<uint64_t> id = kind == 0 ? r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.01, 50, e)
                                          : r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, e);
    EXPECT_EQ(id.code(), err::kAborted);
    EXPECT_FALSE(r.jog->active());
    EXPECT_FALSE(r.runner.busy()) << "no job was started";
    EXPECT_TRUE(r.plc.callLog().empty());
    EXPECT_EQ(r.planner.requestCount(), 0u);
    EXPECT_EQ(r.plc.d126(), 0);
  }
}

TEST(JogCart, RequiredEpochBumpedWhileThePlanIsComputed) {
  // the STOP comes in after the start returned, while the worker plans: the
  // re-check before the arm catches it - nothing is loaded
  for (int kind = 0; kind < 2; ++kind) {
    Rig r;
    r.planner.on_cartesian = [&] { r.epoch.bump(); };
    const Result<uint64_t> id = kind == 0 ? r.jog->startCartStep(CartAxis::X, 1, Frame::World, 0.01, 50, r.epoch.now())
                                          : r.jog->startCartHold(CartAxis::X, 1, Frame::World, 50, r.epoch.now());
    ASSERT_TRUE(id.ok());
    ASSERT_TRUE(r.waitDone());
    ASSERT_TRUE(r.runner.waitIdle(2000));
    EXPECT_EQ(r.plc.count("ctStream"), 0);
    EXPECT_EQ(r.plc.count("armPosition"), 0);
    EXPECT_EQ(r.plc.count("jogSpeed"), 0);
    EXPECT_EQ(r.doneList()[0].message, "stopped");
    EXPECT_FALSE(r.jog->active());
    EXPECT_EQ(r.plc.d126(), 0);
  }
}

TEST(JogCart, RequiredAbortAllBetweenFirstAndLastWrite) {
  // STOP order (bump, abortAll) from inside the gate write of the block: the
  // stream sees the abort before it loads anything, the session ends
  for (int kind = 0; kind < 2; ++kind) {
    Rig r;
    r.plc.on_arm = [&] {
      r.epoch.bump();
      r.jog->abortAll();
    };
    const Result<uint64_t> id = kind == 0 ? r.jog->startCartStep(CartAxis::Y, 1, Frame::World, 0.01, 50, r.epoch.now())
                                          : r.jog->startCartHold(CartAxis::Y, 1, Frame::World, 50, r.epoch.now());
    ASSERT_TRUE(id.ok());
    ASSERT_TRUE(r.waitDone());
    ASSERT_TRUE(r.runner.waitIdle(2000));
    EXPECT_FALSE(r.jog->active());
    EXPECT_EQ(r.plc.d126(), 0);
    EXPECT_EQ(r.plc.count("ctStream"), 0) << "an aborted context never streams";
    EXPECT_EQ(r.plc.callLog().back(), "armPosition") << "nothing after the gate";
    EXPECT_EQ(r.doneList()[0].message, "stopped");
    EXPECT_EQ(r.planner.requestCount(), 1u) << "no auto-extend, no further line";
  }
}

TEST(JogCart, RequiredEpochBumpedBetweenFirstAndLastWrite) {
  // only the epoch moves (the STOP has not reached abortAll() yet) while the
  // gate is written: the line's epoch guard ends it at the stream's first
  // stall point - the block is never armed, the arm never moves
  for (int kind = 0; kind < 2; ++kind) {
    Rig r;
    r.plc.on_arm = [&] { r.epoch.bump(); };
    const Result<uint64_t> id = kind == 0 ? r.jog->startCartStep(CartAxis::Y, 1, Frame::World, 0.01, 50, r.epoch.now())
                                          : r.jog->startCartHold(CartAxis::Y, 1, Frame::World, 50, r.epoch.now());
    ASSERT_TRUE(id.ok());
    ASSERT_TRUE(r.waitDone());
    ASSERT_TRUE(r.runner.waitIdle(2000));
    EXPECT_FALSE(r.jog->active());
    EXPECT_EQ(r.plc.d126(), 0);
    EXPECT_EQ(plc::maxJointDelta(r.plc.actual(), kStartDeg), 0.0) << "nothing moved";
    EXPECT_EQ(r.doneList()[0].message, "stopped");
    EXPECT_EQ(r.planner.requestCount(), 1u) << "no auto-extend behind a STOP";
  }
  // ... and while the block runs: the stream quits at its next stall point
  Rig r;
  r.plc.stream_scripts.push_back([](FakePlc&, const std::vector<Joints6>&, const std::vector<double>&,
                                    const Joints6&, const plc::CtStreamHooks& hooks, const plc::CtStreamOptions&) {
    plc::CtStreamResult res;
    const double end = steadyNowS() + 5.0;
    while (steadyNowS() < end) {
      if (hooks.pause_stall) hooks.pause_stall(plc::CtPhase::Wait, true);
      if (hooks.abort.isSet()) {
        res.outcome = plc::CtStreamOutcome::Aborted;
        res.code = err::kAborted;
        return res;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    res.outcome = plc::CtStreamOutcome::Timeout;
    res.code = err::kMotionTimeout;
    return res;
  });
  ASSERT_TRUE(r.jog->startCartHold(CartAxis::Z, 1, Frame::World, 50, r.epoch.now()).ok());
  ASSERT_TRUE(waitFor([&] { return r.plc.count("ctStream") == 1; }));
  r.epoch.bump();
  ASSERT_TRUE(r.waitDone(1, 2000));
  EXPECT_EQ(r.doneList()[0].message, "stopped");
  ASSERT_TRUE(r.runner.waitIdle(2000));
  EXPECT_FALSE(r.jog->active());
  EXPECT_EQ(r.plc.count("ctStream"), 1);
}

TEST(JogCart, RequiredAbortAllWhileTheBlockRuns) {
  Rig r;
  r.plc.stream_scripts.push_back(runUntilAborted());
  ASSERT_TRUE(r.jog->startCartHold(CartAxis::Z, 1, Frame::World, 50, r.epoch.now()).ok());
  ASSERT_TRUE(waitFor([&] { return r.plc.count("ctStream") == 1; }));
  r.epoch.bump();
  r.jog->abortAll();
  EXPECT_FALSE(r.jog->active()) << "false at once";
  ASSERT_TRUE(r.waitDone());
  ASSERT_TRUE(r.runner.waitIdle(2000));
  EXPECT_EQ(r.plc.count("ctStream"), 1) << "no auto-extend behind a STOP";
  EXPECT_EQ(r.doneList()[0].message, "stopped");
  EXPECT_EQ(r.plc.d126(), 0);
}

TEST(JogCart, DestructorEndsARunningSession) {
  auto r = std::make_unique<Rig>();
  r->plc.stream_scripts.push_back(runUntilAborted());
  ASSERT_TRUE(r->jog->startCartHold(CartAxis::Z, 1, Frame::World, 50, r->epoch.now()).ok());
  ASSERT_TRUE(waitFor([&] { return r->plc.count("ctStream") == 1; }));
  const double t0 = steadyNowS();
  r->jog.reset();
  EXPECT_LT(steadyNowS() - t0, 2.0);
  EXPECT_GE(r->plc.count("stop"), 1);
  EXPECT_FALSE(r->runner.busy());
}
