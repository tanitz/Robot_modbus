// PauseCoordinator - the ladder v3.4 pause protocol, against FakePlc (which
// latches a pause only while something moves, like the ladder).
// Reference: gui/program_ui.py _toggle_pause, _hw_pause, _late_latch,
// _tick_paused_34, _do_resume.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

#include "fake_plc.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/motion/pause_coordinator.hpp"

using namespace rmc;
using namespace rmc::motion;
using rmc::test::FakePlc;
using rmc::test::Recorder;
using rmc::test::waitFor;

namespace {

/// Put the fake into "a classic move is in flight" for `duration_s`.
void startMove(FakePlc& plc, double duration_s, double to_deg = 30.0) {
  plc.move_duration_s = duration_s;
  AbortFlag none;
  plc.pointMove({to_deg, 0, 0, 0, 0, 0});
  plc.waitCmdAck(1, none);
}

struct Stalled {
  std::thread thread;
  std::atomic<bool> returned{false};
  StallResult result;
  void run(PauseGate& gate, StallKind kind, const AbortFlag& abort) {
    thread = std::thread([this, &gate, kind, abort] {
      result = gate.stall(kind, abort, "test");
      returned = true;
    });
  }
  ~Stalled() {
    if (thread.joinable()) thread.join();
  }
};

}  // namespace

TEST(PauseCoordinator, NotPausedReturnsAtOnce) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  const StallResult r = gate.stall(StallKind::Hardware, abort, "x");
  EXPECT_EQ(r.outcome, StallOutcome::NotPaused);
  EXPECT_DOUBLE_EQ(r.stalled_s, 0.0);
  EXPECT_TRUE(r.proceed());
  EXPECT_EQ(plc.count("pauseRequest"), 0);
  EXPECT_FALSE(gate.pauseRequested());
  EXPECT_EQ(gate.view().phase, PausePhase::None);
  EXPECT_TRUE(gate.lastFailure().ok());
}

TEST(PauseCoordinator, LocalPauseWritesNoPlcBitAndResumes) {
  FakePlc plc;
  Recorder rec;
  PauseCoordinator gate(plc, rec.events());
  AbortFlag abort;
  gate.requestPause("3:L003");
  gate.requestPause("ignored - idempotent");
  EXPECT_TRUE(gate.pauseRequested());
  EXPECT_EQ(gate.view().phase, PausePhase::Pausing);  // the worker has not reached a stall point yet

  Stalled worker;
  worker.run(gate, StallKind::Local, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().phase == PausePhase::Paused; }));
  EXPECT_FALSE(gate.view().hardware);
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_FALSE(worker.returned.load());
  EXPECT_GT(gate.view().paused_s, 0.05);

  gate.requestResume();
  gate.requestResume();  // no-op while resuming
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
  EXPECT_GE(worker.result.stalled_s, 0.08);
  EXPECT_LT(worker.result.stalled_s, 1.0);
  EXPECT_TRUE(worker.result.proceed());
  EXPECT_FALSE(gate.pauseRequested());
  EXPECT_EQ(gate.view().phase, PausePhase::None);
  // no PLC bit for a local pause (a pause latched while idle would refuse the next start)
  EXPECT_EQ(plc.count("pauseRequest"), 0);
  EXPECT_EQ(plc.count("resumeRequest"), 0);
  // the gate is the only emitter of pause / resume, with the label of requestPause
  const auto lines = rec.eventLines();
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "pause: 3:L003");
  EXPECT_EQ(lines[1], "resume: 3:L003");
}

TEST(PauseCoordinator, HardwarePauseLatchReadyResume) {
  FakePlc plc;
  plc.pause_ready_delay_s = 0.15;
  Recorder rec;
  PauseCoordinator gate(plc, rec.events());
  AbortFlag abort;
  startMove(plc, 0.5);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  gate.requestPause("2:P1");
  Stalled worker;
  worker.run(gate, StallKind::Hardware, abort);
  // latched (D212.8) but still decelerating -> Pausing; at rest (D212.9) -> Paused
  ASSERT_TRUE(waitFor([&] { return gate.view().hardware; }));
  EXPECT_EQ(gate.view().phase, PausePhase::Pausing);
  ASSERT_TRUE(waitFor([&] { return gate.view().phase == PausePhase::Paused; }));
  EXPECT_EQ(plc.count("pauseRequest"), 1) << "ONE pause request once the ladder latched";
  const Joints6 frozen = plc.actual();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_DOUBLE_EQ(plc.actual()[0], frozen[0]);  // the axes are held
  EXPECT_FALSE(worker.returned.load());
  EXPECT_EQ(plc.count("resumeRequest"), 0);

  gate.requestResume();
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
  EXPECT_GE(worker.result.stalled_s, 0.2);
  EXPECT_EQ(plc.count("resumeRequest"), 1) << "ONE resume request";
  EXPECT_FALSE(gate.pauseRequested());
  EXPECT_FALSE(gate.view().hardware);
  EXPECT_TRUE(gate.lastFailure().ok());
  // the interrupted move continues to its target
  ASSERT_TRUE(waitFor([&] { return std::fabs(plc.actual()[0] - 30.0) < 1e-9; }));
}

TEST(PauseCoordinator, ResumeWaitsForRestartReady) {
  FakePlc plc;
  plc.pause_ready_delay_s = 0.3;  // D212.9 comes late
  PauseCoordinator gate(plc);
  AbortFlag abort;
  startMove(plc, 1.0);
  gate.requestPause("p");
  Stalled worker;
  worker.run(gate, StallKind::Hardware, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().hardware; }));
  gate.requestResume();  // pressed while the axes are still decelerating
  EXPECT_EQ(gate.view().phase, PausePhase::Resuming);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(plc.count("resumeRequest"), 0) << "resume only when D212.9 is set";
  EXPECT_FALSE(worker.returned.load());
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
  EXPECT_EQ(plc.count("resumeRequest"), 1);
}

TEST(PauseCoordinator, NeverLatchedFallsBackToLocalAfterTheLatchWindow) {
  FakePlc plc;  // nothing moves: the ladder ignores - and consumes - every request
  Recorder rec;
  PauseCoordinator gate(plc, rec.events());
  AbortFlag abort;
  gate.requestPause("4:L010");
  const double t0 = steadyNowS();
  const StallResult r = gate.stall(StallKind::Hardware, abort, "ct drip");
  const double took = steadyNowS() - t0;
  EXPECT_EQ(r.outcome, StallOutcome::FellBack);
  EXPECT_TRUE(r.proceed());
  EXPECT_GE(took, kPauseLatchS - 0.05);
  EXPECT_LT(took, kPauseLatchS + 0.5);
  EXPECT_NEAR(r.stalled_s, took, 0.05);
  // repeated every kPauseRepeatS for kPauseLatchS
  EXPECT_GE(plc.count("pauseRequest"), 6);
  EXPECT_LE(plc.count("pauseRequest"), 11);
  // the pause stays requested, as a local one
  EXPECT_TRUE(gate.pauseRequested());
  EXPECT_EQ(gate.view().phase, PausePhase::Paused);
  EXPECT_FALSE(gate.view().hardware);
  EXPECT_EQ(rec.eventLines().back(), "pause_local: 4:L010 no latch (nothing was moving)");

  // while fallen back a hardware stall returns at once: the block may still flow
  const int requests = plc.count("pauseRequest");
  const StallResult again = gate.stall(StallKind::Hardware, abort, "ct drip");
  EXPECT_EQ(again.outcome, StallOutcome::FellBack);
  EXPECT_LT(again.stalled_s, 0.05);
  EXPECT_EQ(plc.count("pauseRequest"), requests);

  // ... and the job holds at its next Local stall point until Resume
  Stalled worker;
  worker.run(gate, StallKind::Local, abort);
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  EXPECT_FALSE(worker.returned.load());
  gate.requestResume();
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
  EXPECT_EQ(plc.count("resumeRequest"), 0) << "nothing was latched: no resume request";
  EXPECT_FALSE(gate.pauseRequested());
}

TEST(PauseCoordinator, ResumeAfterFallBackEndsThePauseAtTheNextHardwareStall) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  gate.requestPause("p");
  ASSERT_EQ(gate.stall(StallKind::Hardware, abort, "w").outcome, StallOutcome::FellBack);
  gate.requestResume();
  EXPECT_EQ(gate.view().phase, PausePhase::Resuming);
  const StallResult r = gate.stall(StallKind::Hardware, abort, "w");
  EXPECT_EQ(r.outcome, StallOutcome::Resumed);
  EXPECT_FALSE(gate.pauseRequested());
  EXPECT_EQ(gate.stall(StallKind::Hardware, abort, "w").outcome, StallOutcome::NotPaused);
  EXPECT_EQ(plc.count("resumeRequest"), 0);
}

TEST(PauseCoordinator, LateLatchTurnsTheLocalPauseIntoAHardwarePauseAgain) {
  FakePlc plc;
  Recorder rec;
  PauseCoordinator gate(plc, rec.events());
  AbortFlag abort;
  gate.requestPause("5:L020");
  ASSERT_EQ(gate.stall(StallKind::Hardware, abort, "ct drip").outcome, StallOutcome::FellBack);

  // the worker holds at a Local stall point; the ladder latches after all
  // (it kept the request pending during its CT start hold)
  Stalled worker;
  worker.run(gate, StallKind::Local, abort);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  startMove(plc, 1.0);
  plc.latchPauseNow();
  ASSERT_TRUE(waitFor([&] { return gate.view().hardware; }));
  ASSERT_TRUE(waitFor([&] { return rec.countCode("pause_late") == 1; }));
  EXPECT_EQ(rec.eventLines().back(), "pause_late: 5:L020 latch seen after the local fall-back");
  EXPECT_FALSE(worker.returned.load());

  // Resume must now go through the ladder - or the PLC would stay paused
  gate.requestResume();
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
  EXPECT_EQ(plc.count("resumeRequest"), 1);
  EXPECT_FALSE(plc.snapshot().flags.pause_latched);
}

TEST(PauseCoordinator, LateLatchIsAlsoSeenByAHardwareStall) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  gate.requestPause("p");
  ASSERT_EQ(gate.stall(StallKind::Hardware, abort, "ct wait").outcome, StallOutcome::FellBack);
  const int requests = plc.count("pauseRequest");
  startMove(plc, 1.0);
  plc.latchPauseNow();
  Stalled worker;
  worker.run(gate, StallKind::Hardware, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().hardware; }));
  EXPECT_EQ(plc.count("pauseRequest"), requests) << "no new request for a late latch";
  gate.requestResume();
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
  EXPECT_EQ(plc.count("resumeRequest"), 1);
}

TEST(PauseCoordinator, LatchThatDisappearsIsACancelledPause) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  startMove(plc, 1.0);
  gate.requestPause("p");
  Stalled worker;
  worker.run(gate, StallKind::Hardware, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().hardware; }));
  plc.stop();  // a stop trigger cancels the pause in the ladder
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Cancelled);
  EXPECT_FALSE(worker.result.proceed());
  EXPECT_EQ(worker.result.message, "pause cancelled by the PLC (stop) - program stopped");
  const Status f = gate.lastFailure();
  EXPECT_EQ(f.code, err::kMotionFailed);
  EXPECT_EQ(f.message, "pause cancelled by the PLC (stop) - program stopped");
  EXPECT_EQ(plc.count("resumeRequest"), 0) << "the interrupted move is dead - never restart it";
  // reset() (job end) forgets the failure
  gate.reset();
  EXPECT_TRUE(gate.lastFailure().ok());
  EXPECT_FALSE(gate.pauseRequested());
}

TEST(PauseCoordinator, NoStatusWhilePausedEndsAsPlcLost) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  startMove(plc, 5.0);
  gate.requestPause("p");
  Stalled worker;
  worker.run(gate, StallKind::Hardware, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().hardware; }));
  plc.setFlags([&](plc::StatusSnapshot&) { plc.read_status_dead = true; });
  const double t0 = steadyNowS();
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }, 6000));
  const double took = steadyNowS() - t0;
  EXPECT_EQ(worker.result.outcome, StallOutcome::PlcLost);
  EXPECT_EQ(worker.result.message, "PLC lost (no status while paused) - program stopped");
  EXPECT_GE(took, kPauseNoStatusS - 0.1);
  EXPECT_LT(took, kPauseNoStatusS + 1.0);
  EXPECT_EQ(gate.lastFailure().code, err::kPlcLost);
  EXPECT_EQ(gate.lastFailure().message, "PLC lost (no status while paused) - program stopped");
}

TEST(PauseCoordinator, AFewFailedReadsDecideNothing) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  startMove(plc, 1.0);
  gate.requestPause("p");
  Stalled worker;
  worker.run(gate, StallKind::Hardware, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().phase == PausePhase::Paused; }));
  plc.setFlags([&](plc::StatusSnapshot&) { plc.read_status_failures = 10; });
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_FALSE(worker.returned.load()) << "a failed read must not look like a cancelled pause";
  gate.requestResume();
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
}

TEST(PauseCoordinator, RestartNotReadyDropsTheResumeRequest) {
  FakePlc plc;
  plc.ready_never = true;  // D212.9 never comes (an axis stuck BUSY)
  Recorder rec;
  PauseCoordinator gate(plc, rec.events());
  AbortFlag abort;
  startMove(plc, 30.0);
  gate.requestPause("7:P9");
  Stalled worker;
  worker.run(gate, StallKind::Hardware, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().hardware; }));
  EXPECT_EQ(gate.view().phase, PausePhase::Pausing);
  gate.requestResume();
  const double t0 = steadyNowS();
  ASSERT_TRUE(waitFor([&] { return rec.countCode("resume_not_ready") == 1; }, 8000));
  const double took = steadyNowS() - t0;
  EXPECT_GE(took, kResumeReadyS - 0.1);
  EXPECT_LT(took, kResumeReadyS + 1.0);
  EXPECT_EQ(rec.eventLines().back(), "resume_not_ready: 7:P9 latched=1 ready=0 waited_s=5");
  // back to Paused with a note; the operator presses Resume again
  PauseView v = gate.view();
  EXPECT_EQ(v.phase, PausePhase::Paused);
  EXPECT_TRUE(v.requested);
  EXPECT_EQ(v.note, "restart not ready - press Resume again");
  EXPECT_FALSE(worker.returned.load());
  EXPECT_EQ(plc.count("resumeRequest"), 0);

  plc.setFlags([&](plc::StatusSnapshot&) { plc.ready_never = false; });
  gate.requestResume();
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
  EXPECT_EQ(plc.count("resumeRequest"), 1);
  EXPECT_EQ(gate.view().note, "");
}

TEST(PauseCoordinator, FailedResumeWriteIsRepeated) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  startMove(plc, 2.0);
  gate.requestPause("p");
  Stalled worker;
  worker.run(gate, StallKind::Hardware, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().phase == PausePhase::Paused; }));
  plc.setFlags([&](plc::StatusSnapshot&) { plc.resume_status = Status::Error(err::kPlcIo, "write failed"); });
  gate.requestResume();
  ASSERT_TRUE(waitFor([&] { return plc.count("resumeRequest") >= 2; }));
  EXPECT_FALSE(worker.returned.load());
  plc.setFlags([&](plc::StatusSnapshot&) { plc.resume_status = Status::Ok(); });
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
}

TEST(PauseCoordinator, AbortEndsEveryWait) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  // set before the call: checked before anything else
  {
    AbortFlag abort;
    gate.requestPause("p");
    abort.set();
    const StallResult r = gate.stall(StallKind::Local, abort, "x");
    EXPECT_EQ(r.outcome, StallOutcome::Aborted);
    EXPECT_FALSE(r.proceed());
    gate.reset();
  }
  // a local stall
  {
    AbortFlag abort;
    gate.requestPause("p");
    Stalled worker;
    worker.run(gate, StallKind::Local, abort);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    abort.set();
    ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
    EXPECT_EQ(worker.result.outcome, StallOutcome::Aborted);
    EXPECT_TRUE(gate.lastFailure().ok()) << "an aborted stall is NOT a failure";
    gate.reset();
  }
  // a hardware stall
  {
    AbortFlag abort;
    startMove(plc, 1.0);
    gate.requestPause("p");
    Stalled worker;
    worker.run(gate, StallKind::Hardware, abort);
    ASSERT_TRUE(waitFor([&] { return gate.view().hardware; }));
    abort.set();
    ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
    EXPECT_EQ(worker.result.outcome, StallOutcome::Aborted);
    EXPECT_TRUE(gate.lastFailure().ok());
  }
}

TEST(PauseCoordinator, ResetReleasesABlockedWorkerAndNeverTouchesThePlc) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  gate.requestPause("p");
  Stalled worker;
  worker.run(gate, StallKind::Local, abort);
  ASSERT_TRUE(waitFor([&] { return gate.view().phase == PausePhase::Paused; }));
  plc.clearLog();
  gate.reset();
  ASSERT_TRUE(waitFor([&] { return worker.returned.load(); }));
  EXPECT_EQ(worker.result.outcome, StallOutcome::Resumed);
  EXPECT_TRUE(plc.callLog().empty());
  EXPECT_FALSE(gate.pauseRequested());
  EXPECT_EQ(gate.view().phase, PausePhase::None);
  // a resume without a pause is a no-op
  gate.requestResume();
  EXPECT_EQ(gate.view().phase, PausePhase::None);
}

TEST(PauseCoordinator, PauseAndResumeBeforeTheWorkerReachesAStallSendNothing) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  startMove(plc, 1.0);
  gate.requestPause("p");
  gate.requestResume();
  const StallResult r = gate.stall(StallKind::Hardware, abort, "move");
  EXPECT_EQ(r.outcome, StallOutcome::Resumed);
  EXPECT_EQ(plc.count("pauseRequest"), 0);
  EXPECT_EQ(plc.count("resumeRequest"), 0);
  EXPECT_FALSE(gate.pauseRequested());
}

TEST(PauseCoordinator, CtStreamHookLocalBeforeTheArmHardwareAfterIt) {
  FakePlc plc;
  PauseCoordinator gate(plc);
  AbortFlag abort;
  auto hook = gate.ctStreamHook(abort);
  EXPECT_DOUBLE_EQ(hook(plc::CtPhase::Prefill, false), 0.0);

  // paused during the prefill: purely local
  gate.requestPause("p");
  std::thread resumer([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    gate.requestResume();
  });
  const double stalled = hook(plc::CtPhase::PreArm, false);
  resumer.join();
  EXPECT_GE(stalled, 0.05);
  EXPECT_EQ(plc.count("pauseRequest"), 0);
  EXPECT_FALSE(abort.isSet());

  // paused after the arm, then cancelled by a stop: the hook sets the abort flag
  startMove(plc, 1.0);
  gate.requestPause("p");
  std::thread stopper([&] {
    waitFor([&] { return gate.view().hardware; });
    plc.stop();
  });
  hook(plc::CtPhase::Drip, true);
  stopper.join();
  EXPECT_TRUE(abort.isSet());
  EXPECT_EQ(gate.lastFailure().message, "pause cancelled by the PLC (stop) - program stopped");
}
