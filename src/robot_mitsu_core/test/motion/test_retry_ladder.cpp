// runWithRetryLadder / moveLinear / bendProgram / bendManual / goToPose.
//
// The retry-ladder sequences are compared STEP BY STEP with the reference
// sequencer (gui/program_ui.py, states 'movel_run' -> 'movel_backoff' /
// 'movel_settle' -> 'movel_rehome', and _dispatch MOVEL / BEND):
//   plan failure   log 'movel_plan_fail' "<name> <msg>"; retries left ->
//                  _plan_retry += 1, backoff = PROG_PLAN_BACKOFF_S * 2**(n-1),
//                  log 'movel_retry' "<name> plan n/4 backoff Ns", wait, plan
//                  again with max_step = CARTJOG_STEP_M * 0.75**_plan_retry;
//                  no retries left -> "MOVEL failed: <msg>"
//   CT 'timeout'   _movel_retry < 2 -> += 1, log 'movel_retry'
//                  "<name> n/2 after timeout", settle (two ticks that agree
//                  within PROG_SETTLE_TOL_DEG, at most PROG_SETTLE_TIMEOUT_S),
//                  log 'movel_rehome' "<name> back to step start",
//                  arm_position(force=True) + point_move(home), on arrival
//                  dispatch again (arm_position(force=_movel_retry > 0));
//                  retries spent -> "MOVEL failed: servo never reached the
//                  target (CT timeout)"
//   anything else  "MOVEL failed: <msg>" - never retried
// The two counters are independent and are NOT reset between attempts of one
// step. "<name>" is the step label (ctx.label).
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"

using namespace rmc;
using namespace rmc::motion;
using rmc::test::FakePlanner;
using rmc::test::FakePlc;
using rmc::test::FixedPose;
using rmc::test::Recorder;
using rmc::test::ScriptGate;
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
  MotionContext ctx(PauseGate* gate = nullptr) {
    return MotionContext{plc, planner, pose, abort, gate, rec.events(), rec.paths(), "3:L003", rec.phases()};
  }
  /// 50 mm along +x from the start pose (5 toy waypoints at 10 mm).
  Pose target() const {
    Pose t = test::toyFk(degToRad(kStartDeg));
    t.pos_m[0] += 0.05;
    return t;
  }
  /// The PLC calls that matter for the sequence (the stop-latch waits left out).
  std::vector<std::string> sequence() const {
    std::vector<std::string> out;
    for (const std::string& c : plc.callLog())
      if (c != "waitStopped") out.push_back(c);
    return out;
  }
};

LadderOptions quick(double backoff_s = 0.05) {
  LadderOptions o;
  o.plan_backoff_s = backoff_s;
  return o;
}

/// A CT stream that "times out": all points sent, target never reached.
FakePlc::StreamFn timeoutStream(std::optional<Joints6> leave_arm_at = std::nullopt) {
  return [=](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&, const Joints6&,
             const plc::CtStreamHooks&, const plc::CtStreamOptions&) {
    if (leave_arm_at.has_value()) p.setActual(*leave_arm_at);
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Timeout;
    r.code = err::kMotionTimeout;
    r.gap_deg = 3.2;
    return r;
  };
}

std::vector<MotionPhase> phasesOf(const Recorder& rec) {
  std::vector<MotionPhase> out;
  for (const PhaseInfo& p : rec.phaseList()) out.push_back(p.phase);
  return out;
}

bool contains(const std::vector<MotionPhase>& v, MotionPhase p) {
  for (MotionPhase x : v)
    if (x == p) return true;
  return false;
}

}  // namespace

// ============================== the ladder ==============================
TEST(RetryLadder, StraightThroughPlansOnceAndRunsOneBlock) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveLinear(ctx, rig.target(), 30);
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  ASSERT_EQ(rig.planner.requestCount(), 1u);
  EXPECT_DOUBLE_EQ(rig.planner.max_steps[0], kCartStepM);
  for (size_t j = 0; j < 6; ++j) EXPECT_NEAR(rig.planner.starts[0][j], degToRad(kStartDeg[j]), 1e-12);
  ASSERT_EQ(rig.planner.requests[0].size(), 1u) << "MOVEL = compute_cartesian_path with ONE waypoint";
  EXPECT_DOUBLE_EQ(rig.planner.requests[0][0].pos_m[0], rig.target().pos_m[0]);
  EXPECT_EQ(rig.sequence(), (std::vector<std::string>{"jogSpeed(30)", "armPosition", "ctStream", "ctOwner(0)"}));
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  EXPECT_EQ(streams[0].options.prefill, kMoveLPrefill);
  EXPECT_EQ(streams[0].waypoints.size(), 5u);
  EXPECT_TRUE(rig.rec.eventList().empty());
  EXPECT_EQ(phasesOf(rig.rec), (std::vector<MotionPhase>{MotionPhase::Planning, MotionPhase::Moving}));
  // the arm ended on the target
  const Joints6 end = radToDeg(test::toyIk(rig.target()));
  EXPECT_LT(plc::maxJointDelta(rig.plc.actual(), end), 0.1);
}

TEST(RetryLadder, SpeedIsAtLeastOnePercent) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  ASSERT_TRUE(moveLinear(ctx, rig.target(), 0).ok());  // reference: pct = max(1, s.speed)
  EXPECT_EQ(rig.plc.count("jogSpeed(1)"), 1);
}

// Reference texts and the REAL first rung of the back-off (2 s).
TEST(RetryLadder, PlanFailureFirstRungWithTheReferenceTextsAndTwoSeconds) {
  Rig rig;
  rig.planner.fail_next = 1;
  MotionContext ctx = rig.ctx();
  std::vector<double> plan_times;
  rig.planner.on_cartesian = [&] { plan_times.push_back(steadyNowS()); };
  const MotionResult r = moveLinear(ctx, rig.target(), 30);  // default options
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(rig.rec.eventLines(),
            (std::vector<std::string>{"movel_plan_fail: 3:L003 cartesian path failed (code -1)",
                                      "movel_retry: 3:L003 plan 1/4 backoff 2s"}));
  ASSERT_EQ(plan_times.size(), 2u);
  EXPECT_GE(plan_times[1] - plan_times[0], kPlanBackoffS);
  EXPECT_LT(plan_times[1] - plan_times[0], kPlanBackoffS + 0.5);
  // the re-plan asks a different question: max_step shrinks by 0.75
  EXPECT_DOUBLE_EQ(rig.planner.max_steps[0], 0.010);
  EXPECT_DOUBLE_EQ(rig.planner.max_steps[1], 0.0075);
  // progress for the UI
  bool backoff_seen = false;
  for (const PhaseInfo& p : rig.rec.phaseList()) {
    if (p.phase == MotionPhase::Backoff) {
      backoff_seen = true;
      EXPECT_EQ(p.plan_retry, 1);
      EXPECT_EQ(p.ct_retry, 0);
      EXPECT_EQ(p.text, "plan failed - waiting 2s then retrying 1/4");
    }
  }
  EXPECT_TRUE(backoff_seen);
  // nothing moved for the failed plan: one block only
  EXPECT_EQ(rig.plc.count("ctStream"), 1);
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
}

// The whole plan ladder (back-off base shortened to 50 ms; it doubles per rung).
TEST(RetryLadder, PlanFailsFiveTimesFourRetriesThenTheStepFails) {
  Rig rig;
  rig.planner.fail_next = 5;
  MotionContext ctx = rig.ctx();
  std::vector<double> plan_times;
  rig.planner.on_cartesian = [&] { plan_times.push_back(steadyNowS()); };
  const MotionResult r = moveLinear(ctx, rig.target(), 30, quick(0.05));
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kPlanFailed);
  EXPECT_EQ(r.message, "MOVEL failed: cartesian path failed (code -1)");
  EXPECT_EQ(rig.rec.eventLines(), (std::vector<std::string>{
                                      "movel_plan_fail: 3:L003 cartesian path failed (code -1)",
                                      "movel_retry: 3:L003 plan 1/4 backoff 0s",
                                      "movel_plan_fail: 3:L003 cartesian path failed (code -1)",
                                      "movel_retry: 3:L003 plan 2/4 backoff 0s",
                                      "movel_plan_fail: 3:L003 cartesian path failed (code -1)",
                                      "movel_retry: 3:L003 plan 3/4 backoff 0s",
                                      "movel_plan_fail: 3:L003 cartesian path failed (code -1)",
                                      "movel_retry: 3:L003 plan 4/4 backoff 0s",
                                      "movel_plan_fail: 3:L003 cartesian path failed (code -1)",
                                  }));
  // CARTJOG_STEP_M * 0.75 ** n, n = 0..4 (Python: 0.01, 0.0075, 0.005625, 0.00421875, 0.0031640625)
  ASSERT_EQ(rig.planner.max_steps.size(), 5u);
  const double steps[] = {0.01, 0.0075, 0.005625, 0.00421875, 0.0031640625};
  for (size_t i = 0; i < 5; ++i) EXPECT_NEAR(rig.planner.max_steps[i], steps[i], 1e-15) << i;
  // base * 2 ** (n - 1): 0.05, 0.1, 0.2, 0.4 s
  ASSERT_EQ(plan_times.size(), 5u);
  double expect = 0.05;
  for (size_t i = 1; i < 5; ++i) {
    const double gap = plan_times[i] - plan_times[i - 1];
    EXPECT_GE(gap, expect) << "rung " << i;
    EXPECT_LT(gap, expect + 0.15) << "rung " << i;
    expect *= 2.0;
  }
  // a failed plan never moves the arm: no gate, no block, no rehome
  EXPECT_TRUE(rig.sequence().empty());
  EXPECT_EQ(plc::maxJointDelta(rig.plc.actual(), kStartDeg), 0.0);
  // the UI text of the last rung
  PhaseInfo last_backoff;
  for (const PhaseInfo& p : rig.rec.phaseList())
    if (p.phase == MotionPhase::Backoff) last_backoff = p;
  EXPECT_EQ(last_backoff.plan_retry, 4);
  EXPECT_EQ(last_backoff.text, "plan failed - waiting 0s then retrying 4/4");
}

TEST(RetryLadder, ShortFractionIsAPlanFailureWithTheReferenceText) {
  Rig rig;
  rig.planner.fraction = 0.62;
  MotionContext ctx = rig.ctx();
  LadderOptions o = quick();
  o.plan_retries = 0;
  const MotionResult r = moveLinear(ctx, rig.target(), 30, o);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kPlanFailed);
  EXPECT_EQ(r.message, "MOVEL failed: straight line falls short of the target (fraction 62%)");
  EXPECT_EQ(rig.rec.eventLines(),
            (std::vector<std::string>{
                "movel_plan_fail: 3:L003 straight line falls short of the target (fraction 62%)"}));
  EXPECT_TRUE(rig.sequence().empty()) << "a programmed MOVEL must reach 100 %: nothing is run";

  // 99.9 % counts as complete (frac < 0.999 is the reference's test)
  Rig full;
  full.planner.scripts.push_back([&](const Joints6& s, const std::vector<Pose>& w, double step) {
    auto p = full.planner.ToyPlanner::computeCartesianPath(s, w, step);
    p.value().fraction = 0.9991;
    return p;
  });
  MotionContext fctx = full.ctx();
  EXPECT_TRUE(moveLinear(fctx, full.target(), 30, o).ok());

  // without require_full_path a partial line is run as far as it goes
  Rig part;
  part.planner.fraction = 0.62;
  MotionContext pctx = part.ctx();
  LadderOptions partial = o;
  partial.require_full_path = false;
  EXPECT_TRUE(runWithRetryLadder(
                  pctx,
                  [&](const Joints6& s, double step) {
                    return part.planner.computeCartesianPath(s, {part.target()}, step);
                  },
                  30, "MOVEL", partial)
                  .ok());
  EXPECT_EQ(part.plc.count("ctStream"), 1);
}

TEST(RetryLadder, PlannerErrorsKeepTheirCodeAndNoPathHasAText) {
  Rig rig;
  rig.planner.is_ready = false;
  MotionContext ctx = rig.ctx();
  LadderOptions o = quick();
  o.plan_retries = 1;
  const MotionResult r = moveLinear(ctx, rig.target(), 30, o);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kPlannerUnavailable);
  EXPECT_EQ(r.message, "MOVEL failed: compute_cartesian_path service not available");
  EXPECT_EQ(rig.planner.requestCount(), 2u) << "retried like every plan failure (reference: 'not ok')";

  Rig empty;
  empty.planner.scripts.push_back(
      [](const Joints6&, const std::vector<Pose>&, double) { return Status::Error(err::kPlanFailed, ""); });
  MotionContext ectx = empty.ctx();
  LadderOptions none = quick();
  none.plan_retries = 0;
  EXPECT_EQ(moveLinear(ectx, empty.target(), 30, none).message, "MOVEL failed: no path");
}

// CT timeout -> settle -> rehome -> re-plan, call by call.
TEST(RetryLadder, CtTimeoutSettlesRehomesAndReplansWithForcedGate) {
  Rig rig;
  const Joints6 wandered{13, -20, 30, 5, 10, 15};  // an axis ran a stale slot: 3 deg off the line start
  rig.plc.stream_scripts.push_back(timeoutStream(wandered));
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveLinear(ctx, rig.target(), 40, quick());
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;

  EXPECT_EQ(rig.rec.eventLines(), (std::vector<std::string>{"movel_retry: 3:L003 1/2 after timeout",
                                                            "movel_rehome: 3:L003 back to step start"}));
  EXPECT_EQ(rig.sequence(),
            (std::vector<std::string>{
                "jogSpeed(40)", "armPosition", "ctStream", "ctOwner(0)",   // first attempt: timeout
                "armPosition(force)", "pointMove", "waitCmdAck",           // rehome: the whole gate again
                "jogSpeed(40)", "armPosition(force)", "ctStream", "ctOwner(0)",  // re-plan, force_arm
            }));
  // the rehome goes back to where THIS step began, at the step's speed
  ASSERT_EQ(rig.plc.pointMoves().size(), 1u);
  EXPECT_EQ(rig.plc.pointMoves()[0], kStartDeg);
  EXPECT_EQ(rig.plc.pointMoveSpeeds()[0], 40);
  // ... and the re-plan is the SAME taught line: same start, same max_step
  ASSERT_EQ(rig.planner.requestCount(), 2u);
  for (size_t j = 0; j < 6; ++j) EXPECT_NEAR(rig.planner.starts[1][j], degToRad(kStartDeg[j]), 1e-9);
  EXPECT_DOUBLE_EQ(rig.planner.max_steps[1], kCartStepM);
  const auto phases = phasesOf(rig.rec);
  EXPECT_TRUE(contains(phases, MotionPhase::Settle));
  EXPECT_TRUE(contains(phases, MotionPhase::Rehome));
  for (const PhaseInfo& p : rig.rec.phaseList()) {
    if (p.phase == MotionPhase::Settle) {
      EXPECT_EQ(p.ct_retry, 1);
      EXPECT_EQ(p.text, "timeout - retry 1/2");
    }
  }
  // paths for the 3D view / motion log: block, rehome move, block
  const auto paths = rig.rec.pathList();
  ASSERT_EQ(paths.size(), 3u);
  EXPECT_EQ(paths[1].points_deg.size(), 2u);
  EXPECT_EQ(paths[1].points_deg[0], wandered);
  EXPECT_EQ(paths[1].points_deg[1], kStartDeg);
}

// Field test 2026-11-23: a MOVEL paused mid-line whose block then ends short
// of the target continues from where the arm stopped - no rehome, no retry
// counted - and the re-plan starts at the stop point.
TEST(RetryLadder, PausedMidLineContinuesFromTheStopPointWithoutRehome) {
  Rig rig;
  ScriptGate gate;
  const Joints6 stopped{12, -20, 30, 5, 10, 15};   // the arm stood still part-way along the line
  gate.hardware_stalled_s = 1.5;   // the operator paused (and resumed) the armed block
  rig.plc.stream_scripts.push_back([&, stopped](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                                 const Joints6&, const plc::CtStreamHooks& h, const plc::CtStreamOptions&) {
    EXPECT_GT(h.pause_stall(plc::CtPhase::Wait, true), 0.0);
    gate.hardware_stalled_s = 0.0;
    p.setActual(stopped);
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Timeout;
    r.code = err::kMotionTimeout;
    r.gap_deg = 5.0;
    return r;
  });
  MotionContext ctx = rig.ctx(&gate);
  const MotionResult r = moveLinear(ctx, rig.target(), 40, quick());
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(rig.rec.eventLines(),
            (std::vector<std::string>{"movel_continue: 3:L003 paused mid-line - re-plan from the stop point"}));
  EXPECT_EQ(rig.plc.pointMoves().size(), 0u) << "no rehome back to the step start";
  ASSERT_EQ(rig.planner.requestCount(), 2u);
  for (size_t j = 0; j < 6; ++j) EXPECT_NEAR(rig.planner.starts[1][j], degToRad(stopped[j]), 1e-9);
  EXPECT_EQ(rig.plc.count("ctStream"), 2);
}

TEST(RetryLadder, ATimeoutWithoutAPauseStillRehomes) {
  Rig rig;
  ScriptGate gate;   // never paused
  rig.plc.stream_scripts.push_back(timeoutStream(Joints6{12, -20, 30, 5, 10, 15}));
  MotionContext ctx = rig.ctx(&gate);
  const MotionResult r = moveLinear(ctx, rig.target(), 40, quick());
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(rig.rec.eventLines(), (std::vector<std::string>{"movel_retry: 3:L003 1/2 after timeout",
                                                            "movel_rehome: 3:L003 back to step start"}));
  EXPECT_EQ(rig.plc.pointMoves().size(), 1u);
}

// A pause that never froze the armed block (pressed during prefill, or
// Pause+Resume before the worker reached a stall point: ~0 s stalled) is no
// reason to skip the rehome of a genuine CT timeout.
TEST(RetryLadder, APauseThatNeverHeldTheArmedBlockStillRehomes) {
  Rig rig;
  ScriptGate gate;
  rig.plc.stream_scripts.push_back([&](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                       const Joints6&, const plc::CtStreamHooks& h, const plc::CtStreamOptions&) {
    gate.hardware_stalled_s = 0.0;
    EXPECT_EQ(h.pause_stall(plc::CtPhase::Prefill, false), 0.0);
    gate.hardware_stalled_s = 0.000002;   // a fall-back / an instant resume
    EXPECT_EQ(h.pause_stall(plc::CtPhase::Wait, true), 0.0) << "microseconds are no pause";
    gate.hardware_stalled_s = 0.0;
    p.setActual(Joints6{12, -20, 30, 5, 10, 15});
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Timeout;
    r.code = err::kMotionTimeout;
    return r;
  });
  MotionContext ctx = rig.ctx(&gate);
  const MotionResult r = moveLinear(ctx, rig.target(), 40, quick());
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(rig.rec.eventLines(), (std::vector<std::string>{"movel_retry: 3:L003 1/2 after timeout",
                                                            "movel_rehome: 3:L003 back to step start"}));
  EXPECT_EQ(rig.plc.pointMoves().size(), 1u);
}

// A PLC stop latch (STOP from another station, a rejected point) ends the
// MOVEL even when the operator had paused the block: never "continued".
TEST(RetryLadder, AStopLatchAfterAPauseEndsTheMoveNoContinue) {
  Rig rig;
  ScriptGate gate;
  gate.hardware_stalled_s = 1.5;
  rig.plc.stream_scripts.push_back([&](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                       const Joints6&, const plc::CtStreamHooks& h, const plc::CtStreamOptions&) {
    h.pause_stall(plc::CtPhase::Wait, true);
    gate.hardware_stalled_s = 0.0;
    p.setActual(Joints6{12, -20, 30, 5, 10, 15});
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Stopped;
    r.code = err::kStopping;
    r.message = "the PLC stop latch came on while the CT block was running";
    return r;
  });
  MotionContext ctx = rig.ctx(&gate);
  const MotionResult r = moveLinear(ctx, rig.target(), 40, quick());
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
  for (const std::string& line : rig.rec.eventLines()) EXPECT_EQ(line.find("movel_continue"), std::string::npos) << line;
  EXPECT_EQ(rig.plc.count("ctStream"), 1);
  EXPECT_EQ(rig.plc.pointMoves().size(), 0u);
}

TEST(RetryLadder, ThreeCtTimeoutsTwoRetriesThenTheStepFails) {
  Rig rig;
  for (int i = 0; i < 3; ++i) rig.plc.stream_scripts.push_back(timeoutStream());
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionTimeout);
  EXPECT_EQ(r.message, "MOVEL failed: servo never reached the target (CT timeout)");
  EXPECT_EQ(rig.rec.eventLines(), (std::vector<std::string>{
                                      "movel_retry: 3:L003 1/2 after timeout",
                                      "movel_rehome: 3:L003 back to step start",
                                      "movel_retry: 3:L003 2/2 after timeout",
                                      "movel_rehome: 3:L003 back to step start",
                                  }));
  EXPECT_EQ(rig.plc.count("ctStream"), 3);
  EXPECT_EQ(rig.plc.count("pointMove"), 2);
  EXPECT_EQ(rig.plc.count("ctOwner(0)"), 3);
  // forced gate: both rehomes and CT attempts 2 and 3; the first attempt is a plain arm
  EXPECT_EQ(rig.plc.count("armPosition(force)"), 4);
  EXPECT_EQ(rig.plc.count("armPosition"), 5);
}

// The two budgets are independent and are not reset between the attempts.
TEST(RetryLadder, PlanRetryAndCtRetryCountSeparately) {
  Rig rig;
  rig.planner.fail_next = 1;
  rig.plc.stream_scripts.push_back(timeoutStream());
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(rig.rec.eventLines(), (std::vector<std::string>{
                                      "movel_plan_fail: 3:L003 cartesian path failed (code -1)",
                                      "movel_retry: 3:L003 plan 1/4 backoff 0s",
                                      "movel_retry: 3:L003 1/2 after timeout",
                                      "movel_rehome: 3:L003 back to step start",
                                  }));
  // _plan_retry stays 1 for the re-plan after the rehome: 0.75 ** 1
  ASSERT_EQ(rig.planner.max_steps.size(), 3u);
  EXPECT_DOUBLE_EQ(rig.planner.max_steps[0], 0.010);
  EXPECT_DOUBLE_EQ(rig.planner.max_steps[1], 0.0075);
  EXPECT_DOUBLE_EQ(rig.planner.max_steps[2], 0.0075);
}

TEST(RetryLadder, NoRetriesWhenTheBudgetsAreZero) {
  Rig rig;
  rig.plc.stream_scripts.push_back(timeoutStream());
  MotionContext ctx = rig.ctx();
  LadderOptions o = quick();
  o.ct_retries = 0;
  const MotionResult r = moveLinear(ctx, rig.target(), 30, o);
  EXPECT_EQ(r.code, err::kMotionTimeout);
  EXPECT_EQ(r.message, "MOVEL failed: servo never reached the target (CT timeout)");
  EXPECT_TRUE(rig.rec.eventList().empty());
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
}

TEST(RetryLadder, SettleWaitsUntilTheArmStopsBeforeItRehomes) {
  Rig rig;
  rig.plc.stream_scripts.push_back([](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                      const Joints6&, const plc::CtStreamHooks&, const plc::CtStreamOptions&) {
    p.setDrift(2.0);  // a stale-slot axis is still creeping when the stream gives up
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Timeout;
    return r;
  });
  std::thread creep([&] {
    waitFor([&] { return rig.rec.countCode("movel_retry") == 1; });
    std::this_thread::sleep_for(std::chrono::milliseconds(450));
    rig.plc.setDrift(0.0);
  });
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
  creep.join();
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  const double waited = rig.rec.timeOf("movel_rehome") - rig.rec.timeOf("movel_retry");
  EXPECT_GE(waited, 0.45) << "planning from a moving pose is what the settle phase prevents";
  EXPECT_LT(waited, 1.0);
  EXPECT_EQ(rig.plc.pointMoves()[0], kStartDeg);
}

TEST(RetryLadder, SettleIsBoundedThenRehomesAnyway) {
  Rig rig;
  rig.plc.stream_scripts.push_back([](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                      const Joints6&, const plc::CtStreamHooks&, const plc::CtStreamOptions&) {
    p.setDrift(0.8);
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Timeout;
    return r;
  });
  std::thread creep([&] {
    waitFor([&] { return rig.rec.countCode("movel_rehome") == 1; }, 8000);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    rig.plc.setDrift(0.0);
  });
  MotionContext ctx = rig.ctx();
  const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
  creep.join();
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  const double waited = rig.rec.timeOf("movel_rehome") - rig.rec.timeOf("movel_retry");
  EXPECT_GE(waited, kSettleTimeoutS - 0.05);
  EXPECT_LT(waited, kSettleTimeoutS + 0.5);
}

TEST(RetryLadder, RehomeFailuresEndTheStepWithTheRehomeTexts) {
  {
    Rig rig;
    rig.plc.stream_scripts.push_back(timeoutStream());
    plc::AckResult a;
    a.outcome = plc::AckOutcome::Timeout;
    rig.plc.acks.push_back(a);  // the first waitCmdAck IS the rehome
    MotionContext ctx = rig.ctx();
    const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
    EXPECT_EQ(r.outcome, MotionOutcome::Failed);
    EXPECT_EQ(r.code, err::kPlcTimeout);
    EXPECT_EQ(r.message, "MOVEL rehome refused by PLC (check servo/mode)");
    EXPECT_EQ(rig.plc.count("stop"), 1);
    EXPECT_EQ(rig.plc.count("ctStream"), 1);
  }
  {
    Rig rig;
    rig.plc.stream_scripts.push_back(timeoutStream());
    int arms = 0;
    rig.plc.on_arm = [&] {
      if (++arms == 1) rig.plc.arm_status = Status::Error(err::kPlcIo, "D124 write failed");
    };
    MotionContext ctx = rig.ctx();
    const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
    EXPECT_EQ(r.code, err::kPlcIo);
    EXPECT_EQ(r.message, "MOVEL rehome refused: D124 write failed");
    EXPECT_EQ(rig.plc.count("pointMove"), 0);
  }
  {
    Rig rig;
    rig.plc.stream_scripts.push_back(timeoutStream());
    plc::AckResult a;
    a.outcome = plc::AckOutcome::Rejected;
    a.code = err::kPlcRejected;
    a.message = "PLC refused the move: gate closed (Last_Reject 8)";
    rig.plc.acks.push_back(a);
    MotionContext ctx = rig.ctx();
    const MotionResult r = bendProgram(ctx, BendRequest{std::nullopt, {0, 0, 0.1}, degToRad(10.0)}, 30, quick());
    EXPECT_EQ(r.message, "BEND rehome refused: PLC refused the move: gate closed (Last_Reject 8)");
  }
}

TEST(RetryLadder, RefusedOrStoppedBlocksAreNotRetried) {
  struct Case {
    plc::CtStreamOutcome outcome;
    const char* code;
    const char* why;
    const char* expect_code;
    const char* expect;
  };
  const Case cases[] = {
      {plc::CtStreamOutcome::Refused, err::kPlcRejected, "Ct_Start_OK = 0", err::kPlcRejected,
       "MOVEL failed: CT start refused (Ct_Start_OK = 0)"},
      {plc::CtStreamOutcome::Stopped, err::kPlcTimeout, "CT point 20/40: no Ct_Ack", err::kMotionFailed,
       "MOVEL failed: CT block stopped (CT point 20/40: no Ct_Ack)"},
  };
  for (const Case& c : cases) {
    Rig rig;
    const Case cc = c;
    rig.plc.stream_scripts.push_back([cc](FakePlc&, const std::vector<Joints6>&, const std::vector<double>&,
                                          const Joints6&, const plc::CtStreamHooks&, const plc::CtStreamOptions&) {
      plc::CtStreamResult r;
      r.outcome = cc.outcome;
      r.code = cc.code;
      r.message = cc.why;
      return r;
    });
    MotionContext ctx = rig.ctx();
    const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
    EXPECT_EQ(r.outcome, MotionOutcome::Failed);
    EXPECT_EQ(r.code, c.expect_code);
    EXPECT_EQ(r.message, c.expect);
    EXPECT_EQ(rig.plc.count("ctStream"), 1);
    EXPECT_EQ(rig.plc.count("pointMove"), 0);
    EXPECT_TRUE(rig.rec.eventList().empty());
  }
}

// alarm / E-stop / watchdog / link loss during the block: Failed with that
// code, NEVER the settle -> rehome retry (it would request Servo ON by itself).
TEST(RetryLadder, AFaultDuringTheBlockIsNeverRetried) {
  struct Case {
    std::function<void(plc::StatusSnapshot&)> set;
    const char* code;
    const char* text;
  };
  const Case cases[] = {
      {[](plc::StatusSnapshot& s) { s.flags.estop = true; }, err::kEstop, "E-STOP active"},
      {[](plc::StatusSnapshot& s) { s.alarm_code = 1234; }, err::kAlarm, "PLC alarm 1234"},
      {[](plc::StatusSnapshot& s) { s.flags.hb_trip = true; }, err::kWatchdog,
       "PLC watchdog tripped (heartbeat lost)"},
      {[](plc::StatusSnapshot& s) { s.link = plc::LinkState::Lost; }, err::kPlcLost, "PLC lost"},
  };
  for (const Case& c : cases) {
    Rig rig;
    const auto set = c.set;
    rig.plc.stream_scripts.push_back([set](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                           const Joints6&, const plc::CtStreamHooks&,
                                           const plc::CtStreamOptions&) {
      p.setFlags(set);
      plc::CtStreamResult r;
      r.outcome = plc::CtStreamOutcome::Timeout;  // the worst case: it LOOKS like a retryable timeout
      return r;
    });
    MotionContext ctx = rig.ctx();
    const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
    EXPECT_EQ(r.outcome, MotionOutcome::Failed) << c.code;
    EXPECT_EQ(r.code, c.code);
    EXPECT_EQ(r.message, c.text) << "returned unchanged - no 'MOVEL failed:' prefix";
    EXPECT_EQ(rig.plc.count("ctStream"), 1);
    EXPECT_EQ(rig.plc.count("pointMove"), 0) << "no rehome";
    EXPECT_EQ(rig.plc.count("armPosition(force)"), 0);
    EXPECT_TRUE(rig.rec.eventList().empty());
  }
}

TEST(RetryLadder, StopDuringTheBlockEndsAsStopped) {
  Rig rig;
  rig.plc.stream_duration_s = 2.0;
  MotionContext ctx = rig.ctx();
  std::thread stopper([&] {
    waitFor([&] { return rig.plc.snapshot().ct_active; });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    rig.plc.safeStop();  // the STOP path: PLC first ...
    rig.abort.set();     // ... then the abort flag
  });
  const double t0 = steadyNowS();
  const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
  stopper.join();
  EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
  EXPECT_EQ(r.code, err::kAborted);
  EXPECT_EQ(r.message, "stopped");
  EXPECT_LT(steadyNowS() - t0, 1.0);
  EXPECT_EQ(rig.plc.count("ctOwner(0)"), 1);
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
  EXPECT_TRUE(rig.rec.eventList().empty());
}

TEST(RetryLadder, FailedPauseDuringTheBlockIsReturnedUnchanged) {
  Rig rig;
  ScriptGate gate;
  rig.plc.stream_scripts.push_back([&](FakePlc&, const std::vector<Joints6>&, const std::vector<double>&,
                                       const Joints6&, const plc::CtStreamHooks& hooks,
                                       const plc::CtStreamOptions&) {
    gate.failure = Status::Error(err::kMotionFailed, "pause cancelled by the PLC (stop) - program stopped");
    hooks.abort.set();  // what PauseGate::ctStreamHook does on a non-proceed stall
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Aborted;
    return r;
  });
  MotionContext ctx = rig.ctx(&gate);
  const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kMotionFailed);
  EXPECT_EQ(r.message, "pause cancelled by the PLC (stop) - program stopped");
  EXPECT_EQ(rig.plc.count("ctStream"), 1);
}

TEST(RetryLadder, StopDuringPlanningOrBackoffStartsNothing) {
  {
    Rig rig;
    rig.planner.on_cartesian = [&] { rig.abort.set(); };  // STOP while compute_cartesian_path runs
    MotionContext ctx = rig.ctx();
    const MotionResult r = moveLinear(ctx, rig.target(), 30, quick());
    EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
    EXPECT_EQ(r.message, "stopped");
    EXPECT_TRUE(rig.sequence().empty());
  }
  {
    Rig rig;
    rig.planner.fail_next = 1;
    MotionContext ctx = rig.ctx();
    std::thread stopper([&] {
      waitFor([&] { return rig.rec.countCode("movel_retry") == 1; });
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      rig.abort.set();
    });
    const double t0 = steadyNowS();
    const MotionResult r = moveLinear(ctx, rig.target(), 30);  // real 2 s back-off
    stopper.join();
    EXPECT_EQ(r.outcome, MotionOutcome::Aborted);
    EXPECT_LT(steadyNowS() - t0, 1.0) << "the back-off is abortable";
    EXPECT_EQ(rig.planner.requestCount(), 1u);
  }
  {
    Rig rig;
    rig.planner.fail_next = 1;
    MotionContext ctx = rig.ctx();
    std::thread fault([&] {
      waitFor([&] { return rig.rec.countCode("movel_retry") == 1; });
      rig.plc.setFlags([](plc::StatusSnapshot& s) { s.flags.estop = true; });
    });
    const MotionResult r = moveLinear(ctx, rig.target(), 30);
    fault.join();
    EXPECT_EQ(r.code, err::kEstop) << "an E-stop during the back-off ends the step as the fault";
    EXPECT_EQ(rig.planner.requestCount(), 1u);
  }
}

TEST(RetryLadder, PauseDuringTheBackoffExtendsIt) {
  struct BackoffGate : ScriptGate {
    bool used{false};
    StallResult stall(StallKind kind, const AbortFlag& abort, const char* where) override {
      ScriptGate::stall(kind, abort, where);
      StallResult r;
      if (!used && std::string(where) == "plan back-off") {
        used = true;
        EXPECT_EQ(kind, StallKind::Local) << "nothing moves during a back-off: no PLC bit";
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        r.outcome = StallOutcome::Resumed;
        r.stalled_s = 0.3;
      }
      return r;
    }
  } gate;
  Rig rig;
  rig.planner.fail_next = 1;
  std::vector<double> plan_times;
  rig.planner.on_cartesian = [&] { plan_times.push_back(steadyNowS()); };
  MotionContext ctx = rig.ctx(&gate);
  ASSERT_TRUE(moveLinear(ctx, rig.target(), 30, quick(0.2)).ok());
  ASSERT_EQ(plan_times.size(), 2u);
  EXPECT_GE(plan_times[1] - plan_times[0], 0.5) << "0.2 s back-off + 0.3 s paused";
  EXPECT_TRUE(gate.used);
}

TEST(RetryLadder, MoveLinearRefusesANonFiniteTarget) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  Pose bad = rig.target();
  bad.pos_m[2] = std::nan("");
  const MotionResult r = moveLinear(ctx, bad, 30);
  EXPECT_EQ(r.code, err::kBadArgs);
  EXPECT_EQ(rig.planner.requestCount(), 0u);
}

// ============================== bend ==============================
TEST(BendProgram, OrbitsThePivotFromTheVerifiedPoseThroughTheLadder) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  BendRequest req;
  req.offset_tool_m = {0.0, 0.0, 0.10};
  req.angle_rad = degToRad(30.0);
  const MotionResult r = bendProgram(ctx, req, 25, quick());
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  // waypoints = pivotWaypoints(tip, tip + R(q) offset, angle, 2 deg): 15 of them
  const Pose tip = test::toyFk(degToRad(kStartDeg));
  const auto expect = pivotWaypoints(tip, pivotFromOffset(tip, req.offset_tool_m), req.angle_rad, kCartStepRad);
  ASSERT_EQ(expect.size(), 15u);
  ASSERT_EQ(rig.planner.requestCount(), 1u);
  ASSERT_EQ(rig.planner.requests[0].size(), expect.size());
  for (size_t k = 0; k < expect.size(); ++k) {
    for (size_t i = 0; i < 3; ++i) EXPECT_NEAR(rig.planner.requests[0][k].pos_m[i], expect[k].pos_m[i], 1e-9);
    EXPECT_NEAR(rig.planner.requests[0][k].q.w, expect[k].q.w, 1e-9);
  }
  EXPECT_DOUBLE_EQ(rig.planner.max_steps[0], kCartStepM);
  EXPECT_EQ(rig.sequence(), (std::vector<std::string>{"jogSpeed(25)", "armPosition", "ctStream", "ctOwner(0)"}));
  EXPECT_EQ(rig.plc.streams()[0].options.prefill, kMoveLPrefill);
  const Joints6 end = radToDeg(test::toyIk(expect.back()));
  EXPECT_LT(plc::maxJointDelta(rig.plc.actual(), end), 0.1);
}

TEST(BendProgram, AbsolutePivotAndNegativeAngle) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  BendRequest req;
  req.pivot_world_m = Vec3{0.20, 0.0, 0.20};
  req.offset_tool_m = {9.0, 9.0, 9.0};  // ignored when the pivot is absolute
  req.angle_rad = degToRad(-12.0);
  ASSERT_TRUE(bendProgram(ctx, req, 25, quick()).ok());
  const Pose tip = test::toyFk(degToRad(kStartDeg));
  const auto expect = pivotWaypoints(tip, *req.pivot_world_m, req.angle_rad, kCartStepRad);
  ASSERT_EQ(rig.planner.requests[0].size(), 6u);
  for (size_t i = 0; i < 3; ++i)
    EXPECT_NEAR(rig.planner.requests[0].back().pos_m[i], expect.back().pos_m[i], 1e-9);
}

TEST(BendProgram, IncompleteArcHasTheBendTextAndAngleZeroIsRefused) {
  Rig rig;
  rig.planner.fraction = 0.5;
  MotionContext ctx = rig.ctx();
  BendRequest req;
  req.offset_tool_m = {0.0, 0.0, 0.10};
  req.angle_rad = degToRad(30.0);
  LadderOptions o = quick();
  o.plan_retries = 0;
  const MotionResult r = bendProgram(ctx, req, 25, o);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kPlanFailed);
  EXPECT_EQ(r.message, "BEND failed: bend arc incomplete - reach/collision limit (fraction 50%)");
  EXPECT_TRUE(rig.sequence().empty()) << "a bend must complete the full arc";

  req.angle_rad = 0.0;
  const MotionResult zero = bendProgram(ctx, req, 25, o);
  EXPECT_EQ(zero.code, err::kBadArgs);
  EXPECT_EQ(zero.message, "bend angle = 0");
  req.angle_rad = std::nan("");
  EXPECT_EQ(bendProgram(ctx, req, 25, o).code, err::kBadArgs);
}

TEST(BendProgram, ThePivotIsRecomputedByEveryPlanAttempt) {
  Rig rig;
  rig.planner.fail_next = 1;
  MotionContext ctx = rig.ctx();
  BendRequest req;
  req.offset_tool_m = {0.0, 0.02, 0.10};
  req.angle_rad = degToRad(20.0);
  ASSERT_TRUE(bendProgram(ctx, req, 25, quick()).ok());
  ASSERT_EQ(rig.planner.requestCount(), 2u);
  // the arm did not move in between: the identical pivot, the identical arc
  ASSERT_EQ(rig.planner.requests[0].size(), rig.planner.requests[1].size());
  for (size_t i = 0; i < 3; ++i)
    EXPECT_DOUBLE_EQ(rig.planner.requests[0].back().pos_m[i], rig.planner.requests[1].back().pos_m[i]);
  EXPECT_EQ(rig.rec.eventLines()[0], "movel_plan_fail: 3:L003 cartesian path failed (code -1)");
}

TEST(BendProgram, APausedBendStillRehomesItsArcIsRelativeToTheStart) {
  Rig rig;
  ScriptGate gate;
  gate.hardware_stalled_s = 1.5;
  rig.plc.stream_scripts.push_back([&](FakePlc& p, const std::vector<Joints6>&, const std::vector<double>&,
                                       const Joints6&, const plc::CtStreamHooks& h, const plc::CtStreamOptions&) {
    h.pause_stall(plc::CtPhase::Wait, true);
    gate.hardware_stalled_s = 0.0;
    p.setActual(Joints6{12, -20, 30, 5, 10, 15});
    plc::CtStreamResult r;
    r.outcome = plc::CtStreamOutcome::Timeout;
    r.code = err::kMotionTimeout;
    return r;
  });
  MotionContext ctx = rig.ctx(&gate);
  BendRequest req;
  req.offset_tool_m = {0.0, 0.02, 0.10};
  req.angle_rad = degToRad(20.0);
  ASSERT_TRUE(bendProgram(ctx, req, 25, quick()).ok());
  EXPECT_EQ(rig.plc.pointMoves().size(), 1u) << "BEND goes back to its start, never continues mid-arc";
  for (const std::string& line : rig.rec.eventLines()) EXPECT_EQ(line.find("movel_continue"), std::string::npos) << line;
}

TEST(BendProgram, AToolPoseThatCannotBeVerifiedIsAPlanFailure) {
  FakePlc plc;
  plc.setActual(kStartDeg);
  FakePlanner planner;
  FixedPose tf;
  Pose lie = test::toyFk(degToRad(kStartDeg));
  lie.pos_m[0] += 0.05;  // TF says the tool is 50 mm away from where the PLC joints put it
  tf.set(lie);
  Recorder rec;
  AbortFlag abort;
  MotionContext ctx{plc, planner, tf, abort, nullptr, rec.events(), rec.paths(), "7:B1", {}};
  BendRequest req;
  req.offset_tool_m = {0.0, 0.0, 0.10};
  req.angle_rad = degToRad(30.0);
  LadderOptions o = quick();
  o.plan_retries = 0;
  const MotionResult r = bendProgram(ctx, req, 25, o);
  EXPECT_EQ(r.outcome, MotionOutcome::Failed);
  EXPECT_EQ(r.code, err::kNoPose);
  EXPECT_NE(r.message.find("BEND failed: tool pose (TF) disagrees with the PLC joints by 50.0 mm"),
            std::string::npos)
      << r.message;
  EXPECT_EQ(planner.requestCount(), 0u) << "the pivot must never be built on an unverified pose";
  EXPECT_EQ(plc.count("ctStream"), 0);
}

TEST(BendManual, SingleShotCartesianPacedNoRetries) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  BendRequest req;
  req.offset_tool_m = {0.0, 0.0, 0.10};
  req.angle_rad = degToRad(30.0);
  const MotionResult r = bendManual(ctx, req, 5.0);
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(r.message, "bend done (fraction 100%)");
  const auto streams = rig.plc.streams();
  ASSERT_EQ(streams.size(), 1u);
  EXPECT_EQ(streams[0].options.prefill, kCartJogPrefill);
  // nominal_s = step_deg / speed_dps = 2 / 5 per waypoint (no joint is over-speeding)
  ASSERT_EQ(streams[0].times.size(), 15u);
  for (double t : streams[0].times) EXPECT_NEAR(t, 0.4, 1e-9);
  EXPECT_EQ(rig.plc.count("jogSpeed"), 1);
  EXPECT_EQ(rig.plc.count("ctOwner(0)"), 1);
  EXPECT_TRUE(rig.rec.eventList().empty());
}

TEST(BendManual, PartialArcIsExecutedAsFarAsPlannedAndSaysSo) {
  Rig rig;
  rig.planner.fraction = 0.5;
  MotionContext ctx = rig.ctx();
  BendRequest req;
  req.offset_tool_m = {0.0, 0.0, 0.10};
  req.angle_rad = degToRad(30.0);
  const MotionResult r = bendManual(ctx, req, 5.0);
  EXPECT_TRUE(r.ok());
  EXPECT_EQ(r.message, "partial bend arc executed (fraction 50%)");
  EXPECT_LT(rig.plc.streams()[0].waypoints.size(), 15u);
}

TEST(BendManual, FailuresAreNotRetried) {
  Rig rig;
  rig.planner.fail_next = 1;
  MotionContext ctx = rig.ctx();
  BendRequest req;
  req.offset_tool_m = {0.0, 0.0, 0.10};
  req.angle_rad = degToRad(30.0);
  const MotionResult r = bendManual(ctx, req, 5.0);
  EXPECT_EQ(r.code, err::kPlanFailed);
  EXPECT_EQ(r.message, "Bend failed: cartesian path failed (code -1)");
  EXPECT_EQ(rig.planner.requestCount(), 1u);
  EXPECT_TRUE(rig.sequence().empty());

  EXPECT_EQ(bendManual(ctx, req, 0.0).code, err::kBadArgs);
  req.angle_rad = 0.0;
  EXPECT_EQ(bendManual(ctx, req, 5.0).message, "bend angle = 0");

  Rig timeout;
  timeout.plc.stream_scripts.push_back(timeoutStream());
  MotionContext tctx = timeout.ctx();
  req.angle_rad = degToRad(30.0);
  const MotionResult t = bendManual(tctx, req, 5.0);
  EXPECT_EQ(t.code, err::kMotionTimeout);
  EXPECT_EQ(t.message, "servo never reached the target (CT timeout)");
  EXPECT_EQ(timeout.plc.count("ctStream"), 1);
  EXPECT_EQ(timeout.plc.count("pointMove"), 0);
}

// ============================== go-to-pose ==============================
TEST(GoToPose, IkThenAClassicJointMove) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  const Joints6 goal_deg{20, -10, 40, 0, 20, 0};
  const MotionResult r = goToPose(ctx, test::toyFk(degToRad(goal_deg)), 35);
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_EQ(rig.planner.ik_calls, 1);
  EXPECT_EQ(rig.planner.requestCount(), 0u) << "no Cartesian planning: the servo interpolates in joint space";
  ASSERT_EQ(rig.plc.pointMoves().size(), 1u);
  for (size_t j = 0; j < 6; ++j) EXPECT_NEAR(rig.plc.pointMoves()[0][j], goal_deg[j], 1e-6);
  EXPECT_EQ(rig.plc.pointMoveSpeeds()[0], 35);
  EXPECT_EQ(rig.plc.count("ctStream"), 0);
}

TEST(GoToPose, IkFailureAndIkBeyondTheLimitsMoveNothing) {
  {
    Rig rig;
    rig.planner.ik_error = Status::Error(err::kPlanFailed, "IK failed (code -31) - target unreachable");
    MotionContext ctx = rig.ctx();
    const MotionResult r = goToPose(ctx, rig.target(), 30);
    EXPECT_EQ(r.code, err::kPlanFailed);
    EXPECT_EQ(r.message, "Go to pose failed: IK failed (code -31) - target unreachable");
    EXPECT_TRUE(rig.sequence().empty());
  }
  {
    Rig rig;
    rig.planner.ik_answer = degToRad(Joints6{0, 0, 200, 0, 0, 0});
    MotionContext ctx = rig.ctx();
    const MotionResult r = goToPose(ctx, rig.target(), 30);
    EXPECT_EQ(r.code, err::kTargetLimit);
    EXPECT_EQ(r.message, "Go to pose refused: J3 target 200.00 deg is above its limit 150.00 deg");
    EXPECT_TRUE(rig.sequence().empty());
  }
  {
    Rig rig;
    rig.planner.is_ready = false;
    MotionContext ctx = rig.ctx();
    EXPECT_EQ(goToPose(ctx, rig.target(), 30).code, err::kPlannerUnavailable);
  }
  {
    Rig rig;
    MotionContext ctx = rig.ctx();
    Pose bad = rig.target();
    bad.q.x = std::nan("");
    EXPECT_EQ(goToPose(ctx, bad, 30).code, err::kBadArgs);
  }
}

TEST(GoToPose, MoveFailuresCarryTheGoToPoseText) {
  Rig rig;
  plc::AckResult a;
  a.outcome = plc::AckOutcome::Timeout;
  rig.plc.acks.push_back(a);
  MotionContext ctx = rig.ctx();
  const MotionResult r = goToPose(ctx, rig.target(), 30);
  EXPECT_EQ(r.message, "Go to pose refused by PLC (check servo/mode)");
}

TEST(GoToPose, LinearIsAMovelWithoutRetries) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  ASSERT_TRUE(goToPose(ctx, rig.target(), 30, /*linear=*/true).ok());
  EXPECT_EQ(rig.plc.count("ctStream"), 1);
  EXPECT_EQ(rig.plc.count("pointMove"), 0);
  EXPECT_EQ(rig.planner.ik_calls, 0);

  Rig fail;
  fail.planner.fail_next = 1;
  MotionContext fctx = fail.ctx();
  const MotionResult r = goToPose(fctx, fail.target(), 30, true);
  EXPECT_EQ(r.code, err::kPlanFailed);
  EXPECT_EQ(r.message, "MOVEL failed: cartesian path failed (code -1)");
  EXPECT_EQ(fail.planner.requestCount(), 1u);
  EXPECT_EQ(fail.rec.codes(), (std::vector<std::string>{"movel_plan_fail"}));

  Rig timeout;
  timeout.plc.stream_scripts.push_back(timeoutStream());
  MotionContext tctx = timeout.ctx();
  EXPECT_EQ(goToPose(tctx, timeout.target(), 30, true).message,
            "MOVEL failed: servo never reached the target (CT timeout)");
  EXPECT_EQ(timeout.plc.count("ctStream"), 1) << "no CT retry for a manual go-to";
}

// Integration round: a MOVEL to the pose the tool already stands on is done
// without planning or moving (move_group answers such a line with ONE point,
// which the ladder retried for 30 s as "path too short").
TEST(RetryLadder, IntegrationMoveLToTheCurrentPoseIsDoneWithoutMoving) {
  Rig rig;
  MotionContext ctx = rig.ctx();
  Pose here = test::toyFk(degToRad(kStartDeg));
  here.pos_m[2] += 0.0003;  // 0.3 mm: inside kMoveLAlreadyThereM
  const MotionResult r = moveLinear(ctx, here, 30);
  EXPECT_TRUE(r.ok()) << r.code << " " << r.message;
  EXPECT_NE(r.message.find("already at the target"), std::string::npos) << r.message;
  EXPECT_EQ(rig.planner.requestCount(), 0u) << "nothing planned";
  EXPECT_TRUE(rig.plc.streams().empty()) << "nothing moved";

  // 2 mm away: a real line again
  Rig rig2;
  MotionContext ctx2 = rig2.ctx();
  Pose near = test::toyFk(degToRad(kStartDeg));
  near.pos_m[2] += 0.002;
  EXPECT_TRUE(moveLinear(ctx2, near, 30).ok());
  EXPECT_EQ(rig2.planner.requestCount(), 1u);
}
