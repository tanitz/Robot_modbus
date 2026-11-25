// The 13 step types of the sequencer, each against fakes of every dependency
// (seq_fixture.hpp) and a fake clock. Reference: gui/program_ui.py _dispatch.
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/geometry.hpp"
#include "seq_fixture.hpp"

using namespace seqtest;
using seq::RunOutcome;
using seq::SeqState;

namespace {

const double kTol = 1e-9;

void expectDone(const seq::RunResult& r) {
  EXPECT_EQ(r.outcome, RunOutcome::Done) << r.code << ": " << r.message;
  EXPECT_EQ(r.code, "");
  EXPECT_EQ(r.message, "done");
}
void expectError(const seq::RunResult& r, const std::string& code, const std::string& message) {
  EXPECT_EQ(r.outcome, RunOutcome::Error);
  EXPECT_EQ(r.code, code);
  EXPECT_EQ(r.message, message);
}
void expectVec(const Vec3& a, const Vec3& b, double tol = kTol) {
  for (int i = 0; i < 3; ++i) EXPECT_NEAR(a[i], b[i], tol) << "component " << i;
}
/// Put the fake robot at a toy pose: position (m) and sxyz Euler angles (rad).
void placeRobot(Fixture& f, const Vec3& pos_m, const Vec3& euler_rad) {
  f.plc.snap.actual_model_deg = radToDeg(test::toyIk(makePose(pos_m, euler_rad)));
}
/// The status line as it was when each row was dispatched (= the text the
/// previous row left), plus re-entrancy: the sink calls progress().
std::vector<std::string>& recordTexts(Fixture& f, std::vector<std::string>& texts) {
  f.on_event = [&f, &texts](const Event& e) {
    if (e.code == "step_dispatch") texts.push_back(f.seq().progress().text);
  };
  return texts;
}

}  // namespace

// ---- MOVEJ / HOME -------------------------------------------------------------
TEST(SeqSteps, MoveJWithItsOwnJoints) {
  Fixture f;
  seq::Progress during;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    during = f.seq().progress();
    return std::nullopt;
  };
  expectDone(f.run(prog("main", {movej("P001", {10, -20, 30, 40, -50, 60}, 35)})));
  ASSERT_EQ(f.calls.size(), 1u);
  EXPECT_EQ(traceOf(f.calls[0]), "MOVEJ 1:P001 @35");
  const Joints6 want{10, -20, 30, 40, -50, 60};
  for (int i = 0; i < 6; ++i) EXPECT_NEAR(f.calls[0].joints_deg[i], want[i], kTol);
  EXPECT_EQ(f.dispatched(), strs({"MOVEJ P001"}));

  EXPECT_TRUE(during.running);
  EXPECT_FALSE(during.single);
  EXPECT_EQ(during.state, SeqState::MoveJ);
  EXPECT_EQ(during.index, 0);
  EXPECT_EQ(during.label, "1:P001");
  EXPECT_EQ(during.step_type, "MOVEJ");
  EXPECT_EQ(during.step_name, "P001");
  EXPECT_EQ(during.text, "1: MOVEJ P001");
  EXPECT_EQ(during.depth, 0);
  EXPECT_EQ(during.frame_name, "main");
  ASSERT_EQ(during.stack.size(), 1u);
  EXPECT_EQ(during.stack[0].program, "main");
  EXPECT_EQ(during.stack[0].index, 0);
  EXPECT_EQ(during.stack[0].pass, 0);
  EXPECT_EQ(during.stack[0].repeat, 0);

  const seq::Progress after = f.seq().progress();
  EXPECT_FALSE(after.running);
  EXPECT_EQ(after.state, SeqState::Idle);
  EXPECT_EQ(after.index, -1);
  EXPECT_EQ(after.label, "");
  EXPECT_TRUE(after.stack.empty());
  EXPECT_EQ(after.text, "done");
  EXPECT_EQ(after.last_result, "done");
  EXPECT_TRUE(after.last_ok);
  EXPECT_EQ(f.seq().currentStepLabel(), "");
}

TEST(SeqSteps, HomeIsAMoveJCalledHome) {
  Fixture f;
  store::Step home = movej("H001", {0, 0, 90, 0, 90, 0}, 20);
  home.type = store::StepType::Home;
  std::string text;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    text = f.seq().progress().text;
    EXPECT_EQ(f.seq().progress().state, SeqState::MoveJ);
    return std::nullopt;
  };
  expectDone(f.run(prog("", {home})));
  ASSERT_EQ(f.calls.size(), 1u);
  EXPECT_EQ(traceOf(f.calls[0]), "HOME 1:H001 @20");
  EXPECT_EQ(text, "1: HOME H001");
  EXPECT_EQ(f.dispatched(), strs({"HOME H001"}));
}

TEST(SeqSteps, MoveJBoundToAGlobalPointTakesTheRegistryJoints) {
  Fixture f;
  store::Point p;
  p.name = "homeBend";
  p.joints_rad = degToRad(Joints6{1, 2, 3, 4, 5, 6});
  f.points["homeBend"] = p;
  store::Step s = movejRef("P005", "homeBend", 70);
  s.joints_rad = degToRad(Joints6{90, 90, 90, 90, 90, 90});  // the step's own copy is NOT used
  expectDone(f.run(prog("main", {s})));
  ASSERT_EQ(f.calls.size(), 1u);
  for (int i = 0; i < 6; ++i) EXPECT_NEAR(f.calls[0].joints_deg[i], i + 1.0, kTol);
  EXPECT_EQ(f.calls[0].speed, 70);
}

TEST(SeqSteps, MoveJAndHomeWithAMissingPoint) {
  for (const store::StepType type : {store::StepType::MoveJ, store::StepType::Home}) {
    Fixture f;
    store::Step s = movejRef("P1", "nowhere");
    s.type = type;
    // the reference says "MOVEJ:" for a HOME row too
    expectError(f.run(prog("main", {delay("D0", 10), s, setOut("O", 1, true)})), err::kProgramError,
                "MOVEJ: global point 'nowhere' not in the registry");
    EXPECT_TRUE(f.calls.empty());
    EXPECT_TRUE(f.plc.outputs.empty());  // nothing after the error
    EXPECT_FALSE(f.seq().progress().last_ok);
    EXPECT_EQ(f.seq().progress().last_result, "MOVEJ: global point 'nowhere' not in the registry");
  }
}

TEST(SeqSteps, MoveJToTheLastPointMarkerIsAMissingPoint) {
  Fixture f;  // "<last point>" has a meaning for MOVEL only
  expectError(f.run(prog("main", {movejRef("P1", store::kLastRef)})), err::kProgramError,
              "MOVEJ: global point '<last point>' not in the registry");
}

TEST(SeqSteps, SpeedIsKeptInsideOneToHundred) {
  Fixture f;
  expectDone(f.run(prog("main", {movej("A", {0, 0, 0, 0, 0, 0}, 0), movej("B", {0, 0, 0, 0, 0, 0}, 250),
                                 movel("C", {0.1, 0, 0}, {0, 0, 0}, -5), bend("D", 0.5)})));
  ASSERT_EQ(f.calls.size(), 4u);
  EXPECT_EQ(f.calls[0].speed, 1);
  EXPECT_EQ(f.calls[1].speed, 100);
  EXPECT_EQ(f.calls[2].speed, 1);
  EXPECT_EQ(f.calls[3].speed, 50);
}

TEST(SeqSteps, AFailedMoveJEndsTheRunWithItsText) {
  struct Case {
    const char* code;
    const char* message;
  };
  for (const Case& c : {Case{err::kPlcTimeout, "MOVEJ refused by PLC (check servo/mode)"},
                        Case{err::kMotionTimeout, "MOVEJ timeout"},
                        Case{err::kPlcRejected, "MOVEJ refused: PLC refused the move (Last_Reject 8: gate closed)"},
                        Case{err::kStopping, "PLC still stopping (stop latch never cleared)"},
                        Case{err::kTargetLimit, "MOVEJ refused: J2 target 190.0 deg is outside -90..150"}}) {
    Fixture f;
    f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
      return motion::MotionResult{motion::MotionOutcome::Failed, c.code, c.message};
    };
    expectError(f.run(prog("main", {movej("P1", {0, 0, 0, 0, 0, 0}), movej("P2", {1, 1, 1, 1, 1, 1})})), c.code,
                c.message);
    EXPECT_EQ(f.calls.size(), 1u) << "nothing is started after a failure";
    EXPECT_EQ(f.seq().progress().text, c.message);
  }
}

// ---- MOVEL ---------------------------------------------------------------------
TEST(SeqSteps, MoveLWithItsOwnPose) {
  Fixture f;
  f.ladder.prefill = 9;
  seq::Progress during;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    during = f.seq().progress();
    return std::nullopt;
  };
  expectDone(f.run(prog("main", {comment("c"), movel("L002", {0.9, -0.1, 1.2}, {0.1, 0.2, 0.3}, 40)})));
  ASSERT_EQ(f.calls.size(), 1u);
  EXPECT_EQ(traceOf(f.calls[0]), "MOVEL 2:L002 @40");
  expectVec(f.calls[0].pose.pos_m, {0.9, -0.1, 1.2});
  expectVec(quatToEuler(f.calls[0].pose.q), {0.1, 0.2, 0.3});
  EXPECT_EQ(f.calls[0].ladder.prefill, 9) << "deps.ladder is what the motion gets";
  EXPECT_EQ(f.tip_calls, 0);
  EXPECT_EQ(during.state, SeqState::MoveL);
  EXPECT_EQ(during.text, "2: MOVEL L002");
  EXPECT_EQ(during.label, "2:L002");
  EXPECT_EQ(during.index, 1);
}

TEST(SeqSteps, MoveLToAGlobalPointWithAnOffset) {
  Fixture f;
  store::Point p;
  p.name = "P1";
  p.pos_m = {1.0, 0.2, 0.5};
  p.euler_rad = {0, 0, kPi / 2};  // tool X points along world +Y
  f.points["P1"] = p;
  expectDone(f.run(prog("main", {movelRef("plain", "P1"), movelRef("world", "P1", {0.03, 0, 0}, {0, 0, 0}, "world"),
                                 movelRef("tool", "P1", {0.03, 0, 0}, {0, 0, 0}, "tool")})));
  ASSERT_EQ(f.calls.size(), 3u);
  expectVec(f.calls[0].pose.pos_m, {1.0, 0.2, 0.5});
  expectVec(quatToEuler(f.calls[0].pose.q), {0, 0, kPi / 2});
  expectVec(f.calls[1].pose.pos_m, {1.03, 0.2, 0.5});
  expectVec(f.calls[2].pose.pos_m, {1.0, 0.23, 0.5});
  expectVec(quatToEuler(f.calls[2].pose.q), {0, 0, kPi / 2});
  EXPECT_EQ(f.tip_calls, 0);
}

TEST(SeqSteps, MoveLRotationOffsetInWorldAndToolFrame) {
  Fixture f;
  store::Point p;
  p.pos_m = {1.0, 0.0, 0.5};
  p.euler_rad = {0, 0, kPi / 2};
  f.points["P1"] = p;
  const double a = 0.2;
  expectDone(f.run(prog("main", {movelRef("w", "P1", {0, 0, 0}, {a, 0, 0}, "world"),
                                 movelRef("t", "P1", {0, 0, 0}, {a, 0, 0}, "tool")})));
  ASSERT_EQ(f.calls.size(), 2u);
  // world: R = Rx(a) * Rz(90): the tool X axis (world +Y) is tilted about world X
  expectVec(rotateVector({1, 0, 0}, f.calls[0].pose.q), {0, std::cos(a), std::sin(a)});
  // tool: R = Rz(90) * Rx(a): the tool X axis stays, the tool Y axis tilts
  expectVec(rotateVector({1, 0, 0}, f.calls[1].pose.q), {0, 1, 0});
  expectVec(rotateVector({0, 1, 0}, f.calls[1].pose.q), {-std::cos(a), 0, std::sin(a)});
  expectVec(f.calls[0].pose.pos_m, {1.0, 0.0, 0.5});
  expectVec(f.calls[1].pose.pos_m, {1.0, 0.0, 0.5});
}

TEST(SeqSteps, MoveLLastPointIsRelativeToWhereTheRobotIs) {
  Fixture f;
  placeRobot(f, {0.2, 0.1, 0.3}, {0, 0, kPi / 2});
  // Z-30 then Z+30 from <last point> lands back where it started ...
  expectDone(f.run(prog("main", {movelRef("down", store::kLastRef, {0, 0, -0.03}),
                                 movelRef("up", store::kLastRef, {0, 0, 0.03}),
                                 movelRef("toolx", store::kLastRef, {0.05, 0, 0}, {0, 0, 0}, "tool")})));
  ASSERT_EQ(f.calls.size(), 3u);
  EXPECT_EQ(f.tip_calls, 3);
  expectVec(f.calls[0].pose.pos_m, {0.2, 0.1, 0.27});
  expectVec(f.calls[1].pose.pos_m, {0.2, 0.1, 0.30});
  expectVec(f.calls[2].pose.pos_m, {0.2, 0.15, 0.30});  // tool X = world +Y
  expectVec(quatToEuler(f.calls[2].pose.q), {0, 0, kPi / 2});
}

TEST(SeqSteps, MoveLOffsetFromAFixedPointDoesNotAccumulate) {
  Fixture f;
  store::Point p;
  p.pos_m = {0.2, 0.1, 0.3};
  f.points["P"] = p;
  // ... while from a fixed point Z-30 then Z+30 ends 30 mm ABOVE it
  expectDone(f.run(prog("main", {movelRef("down", "P", {0, 0, -0.03}), movelRef("up", "P", {0, 0, 0.03})})));
  ASSERT_EQ(f.calls.size(), 2u);
  expectVec(f.calls[0].pose.pos_m, {0.2, 0.1, 0.27});
  expectVec(f.calls[1].pose.pos_m, {0.2, 0.1, 0.33});
}

TEST(SeqSteps, MoveLLastPointWithoutAPose) {
  Fixture f;
  f.tip_error = Status::Error(err::kNoPose, "no tool pose (TF) yet");
  expectError(f.run(prog("main", {movelRef("L1", store::kLastRef, {0, 0, 0.01})})), err::kNoPose,
              "MOVEL: no current pose (TF) yet for <last point> (no tool pose (TF) yet)");
  EXPECT_TRUE(f.calls.empty());

  Fixture g;  // the cross-check of TF against the PLC joints failed
  g.tip_error = Status::Error(err::kPlannerUnavailable, "compute_fk service not available");
  expectError(g.run(prog("main", {movelRef("L1", store::kLastRef)})), err::kPlannerUnavailable,
              "MOVEL: no current pose (TF) yet for <last point> (compute_fk service not available)");
}

TEST(SeqSteps, MoveLWithAMissingPoint) {
  Fixture f;
  expectError(f.run(prog("main", {movelRef("L1", "P404")})), err::kProgramError,
              "MOVEL: global point 'P404' not in the registry");
  EXPECT_TRUE(f.calls.empty());
}

TEST(SeqSteps, MoveLFailureTextOfTheLadderIsPassedOn) {
  Fixture f;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    return motion::MotionResult{motion::MotionOutcome::Failed, err::kPlanFailed,
                                "MOVEL failed: straight line falls short of the target (fraction 62%)"};
  };
  expectError(f.run(prog("main", {movel("L1", {0.5, 0, 0.5})})), err::kPlanFailed,
              "MOVEL failed: straight line falls short of the target (fraction 62%)");
}

TEST(SeqSteps, RetryPhasesOfAMotionShowInTheProgress) {
  Fixture f;
  std::vector<seq::Progress> seen;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext& ctx) -> std::optional<motion::MotionResult> {
    EXPECT_TRUE(static_cast<bool>(ctx.on_phase));
    ctx.on_phase({motion::MotionPhase::Planning, 0, 0, ""});
    seen.push_back(f.seq().progress());
    ctx.on_phase({motion::MotionPhase::Backoff, 0, 2, "plan failed - waiting 4s then retrying 2/4"});
    seen.push_back(f.seq().progress());
    ctx.on_phase({motion::MotionPhase::Settle, 1, 2, "timeout - retry 1/2"});
    seen.push_back(f.seq().progress());
    ctx.on_phase({motion::MotionPhase::Rehome, 1, 2, ""});
    seen.push_back(f.seq().progress());
    ctx.on_phase({motion::MotionPhase::Moving, 1, 2, ""});
    seen.push_back(f.seq().progress());
    return std::nullopt;
  };
  seq::Progress next_step;
  f.on_event = [&](const Event& e) {
    if (e.code == "step_dispatch" && e.text == "COMMENT after") next_step = f.seq().progress();
  };
  expectDone(f.run(prog("main", {movel("L1", {0.5, 0, 0.5}), comment("after")})));
  ASSERT_EQ(seen.size(), 5u);
  EXPECT_EQ(seen[0].state, SeqState::MoveL);
  EXPECT_EQ(seen[0].text, "1: MOVEL L1");
  EXPECT_EQ(seen[1].state, SeqState::Backoff);
  EXPECT_EQ(seen[1].plan_retry, 2);
  EXPECT_EQ(seen[1].text, "1: MOVEL L1: plan failed - waiting 4s then retrying 2/4");
  EXPECT_EQ(seen[2].state, SeqState::Settle);
  EXPECT_EQ(seen[2].ct_retry, 1);
  EXPECT_EQ(seen[3].state, SeqState::Rehome);
  EXPECT_EQ(seen[3].text, "1: MOVEL L1");
  EXPECT_EQ(seen[4].state, SeqState::MoveL);
  // the counters belong to ONE step
  EXPECT_EQ(next_step.ct_retry, 0);
  EXPECT_EQ(next_step.plan_retry, 0);
  EXPECT_EQ(next_step.state, SeqState::Next);
}

// ---- BEND ------------------------------------------------------------------------
TEST(SeqSteps, BendAboutTheCurrentPosePlusOffset) {
  Fixture f;
  seq::Progress during;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    during = f.seq().progress();
    return std::nullopt;
  };
  store::Step s = bend("B002", kPi / 4, {0.01, -0.02, 0.2});
  s.speed_pct = 100;
  expectDone(f.run(prog("main", {s})));
  ASSERT_EQ(f.calls.size(), 1u);
  EXPECT_EQ(traceOf(f.calls[0]), "BEND 1:B002 @100");
  EXPECT_FALSE(f.calls[0].bend.pivot_world_m.has_value());
  expectVec(f.calls[0].bend.offset_tool_m, {0.01, -0.02, 0.2});
  EXPECT_NEAR(f.calls[0].bend.angle_rad, kPi / 4, kTol);
  EXPECT_EQ(during.state, SeqState::Bend);
  EXPECT_EQ(during.text, "1: BEND B002");
}

TEST(SeqSteps, BendAboutACalibratedDiePoint) {
  Fixture f;
  f.ladder.plan_retries = 1;
  store::Point die;
  die.name = "die1";
  die.kind = store::kDieKind;
  die.pos_m = {1.25, 0.0, 0.9};
  f.points["die1"] = die;
  expectDone(f.run(prog("main", {bend("B1", -0.5, {0.5, 0.5, 0.5}, "die1")})));
  ASSERT_EQ(f.calls.size(), 1u);
  ASSERT_TRUE(f.calls[0].bend.pivot_world_m.has_value());
  expectVec(*f.calls[0].bend.pivot_world_m, {1.25, 0.0, 0.9});
  EXPECT_NEAR(f.calls[0].bend.angle_rad, -0.5, kTol);
  EXPECT_EQ(f.calls[0].ladder.plan_retries, 1);
}

TEST(SeqSteps, BendPointProblems) {
  Fixture f;
  expectError(f.run(prog("main", {bend("B1", 0.5, {0, 0, 0}, "die404")})), err::kProgramError,
              "BEND: die point 'die404' not in the registry");
  store::Point plain;
  plain.name = "P1";
  f.points["P1"] = plain;
  expectError(f.run(prog("main", {bend("B1", 0.5, {0, 0, 0}, "P1")})), err::kProgramError,
              "BEND: 'P1' is not a die-centre point (teach it with Points \xE2\x86\x92 \xE2\x8C\x96 Die centre\xE2\x80\xA6)");
  EXPECT_TRUE(f.calls.empty());
}

TEST(SeqSteps, BendFailureTextIsPassedOn) {
  Fixture f;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    return motion::MotionResult{motion::MotionOutcome::Failed, err::kPlanFailed,
                                "BEND failed: bend arc incomplete - reach/collision limit (fraction 80%)"};
  };
  expectError(f.run(prog("main", {bend("B1", 0.5)})), err::kPlanFailed,
              "BEND failed: bend arc incomplete - reach/collision limit (fraction 80%)");
}

// ---- DELAY / COMMENT / LABEL -------------------------------------------------------
TEST(SeqSteps, DelayWaitsExactlyItsTimeOnTheClock) {
  Fixture f;
  const double t0 = f.clock.now();
  seq::Progress during;
  f.clock.on_sleep = [&](double now) {
    if (now - t0 > 0.105 && !during.running) during = f.seq().progress();
  };
  expectDone(f.run(prog("main", {delay("D004", 250)})));
  EXPECT_NEAR(f.clock.now() - t0, 0.250, 1e-9);
  EXPECT_GE(f.clock.sleeps, 25);  // polled every 10 ms
  EXPECT_LE(f.clock.sleeps, 26);
  EXPECT_EQ(during.state, SeqState::Delay);
  EXPECT_EQ(during.text, "1: DELAY 250 ms");
  EXPECT_NEAR(during.elapsed_s, 0.11, 1e-6);
  EXPECT_NEAR(f.seq().progress().elapsed_s, 0.250, 1e-9);
  EXPECT_TRUE(f.calls.empty());
}

TEST(SeqSteps, DelayOfZeroDoesNotSleep) {
  Fixture f;
  expectDone(f.run(prog("main", {delay("D0", 0), delay("D1", 0)})));
  EXPECT_EQ(f.clock.sleeps, 0);
  EXPECT_EQ(f.dispatched(), strs({"DELAY D0", "DELAY D1"}));
}

TEST(SeqSteps, CommentAndLabelDoNothing) {
  Fixture f;
  const double t0 = f.clock.now();
  expectDone(f.run(prog("main", {comment("pick the part"), label("LBL1", "a"), comment("")})));
  EXPECT_EQ(f.dispatched(), strs({"COMMENT pick the part", "LABEL LBL1", "COMMENT "}));
  EXPECT_TRUE(f.calls.empty());
  EXPECT_TRUE(f.plc.outputs.empty());
  EXPECT_EQ(f.plc.io_reads, 0);
  EXPECT_DOUBLE_EQ(f.clock.now(), t0);
}

// ---- JUMP ----------------------------------------------------------------------------
TEST(SeqSteps, JumpForwardSkipsRows) {
  Fixture f;
  expectDone(f.run(prog("main", {jump("J1", "end"), setOut("skipped", 1, true), label("L1", "end"),
                                 setOut("O2", 2, true)})));
  EXPECT_EQ(f.dispatched(), strs({"JUMP J1", "LABEL L1", "SET_OUT O2"}));
  ASSERT_EQ(f.plc.outputs.size(), 1u);
  EXPECT_EQ(f.plc.outputs[0].index, 2);
  EXPECT_EQ(f.clock.sleeps, 0) << "a forward jump is not paced";
}

TEST(SeqSteps, JumpToAMissingLabel) {
  Fixture f;
  expectError(f.run(prog("main", {label("L1", "a"), jump("J1", "b"), setOut("O", 1, true)})), err::kProgramError,
              "JUMP: label 'b' not found");
  EXPECT_TRUE(f.plc.outputs.empty());
}

TEST(SeqSteps, JumpTargetIsMatchedExactly) {
  Fixture f;  // the reference compares the text as it is (no trimming, case matters)
  expectError(f.run(prog("main", {label("L1", "a"), jump("J1", "A")})), err::kProgramError, "JUMP: label 'A' not found");
  expectError(f.run(prog("main", {label("L1", "a"), jump("J1", "a ")})), err::kProgramError,
              "JUMP: label 'a ' not found");
  // a LABEL row without a name is not a jump target
  expectError(f.run(prog("main", {label("L1", ""), jump("J1", "")})), err::kProgramError, "JUMP: label '' not found");
}

TEST(SeqSteps, DuplicateLabelsTheLastOneWins) {
  Fixture f;  // _mk_labels is a dict comprehension: a later LABEL replaces an earlier one
  expectDone(f.run(prog("main", {jump("J1", "x"), label("first", "x"), setOut("O1", 1, true), label("second", "x"),
                                 setOut("O2", 2, true)})));
  EXPECT_EQ(f.dispatched(), strs({"JUMP J1", "LABEL second", "SET_OUT O2"}));
}

TEST(SeqSteps, BackwardJumpLoopCountsWithAVariable) {
  Fixture f;
  expectDone(f.run(prog("main", {setVar("S0", 0, "=", 0), label("L", "top"), movej("P", {1, 2, 3, 4, 5, 6}),
                                 setVar("S1", 0, "+=", 1), ifVar("I", 0, "<", 3, "top"), setOut("O", 5, true)})));
  EXPECT_EQ(f.vars.get(0), 3);
  EXPECT_EQ(f.trace(), strs({"MOVEJ 3:P @50", "MOVEJ 3:P @50", "MOVEJ 3:P @50"}));
  EXPECT_EQ(f.plc.outputs.size(), 1u);
  EXPECT_EQ(f.clock.sleeps, 0) << "a loop with a motion in it is never paced";
}

TEST(SeqSteps, AnEmptyJumpLoopStaysStoppableAndDoesNotSpin) {
  Fixture f;
  const double t0 = f.clock.now();
  f.clock.on_sleep = [&](double now) {
    if (now - t0 >= 1.0) f.abort.set();
  };
  const seq::RunResult r = f.run(prog("main", {label("L", "a"), jump("J", "a")}));
  EXPECT_EQ(r.outcome, RunOutcome::Stopped);
  EXPECT_EQ(r.code, err::kAborted);
  EXPECT_EQ(r.message, "stopped");
  // one pass per kLoopMinPeriodMs: about 50 passes of 2 rows in the second
  const size_t rows = f.dispatched().size();
  EXPECT_GE(rows, 96u);
  EXPECT_LE(rows, 104u);
  EXPECT_NEAR(f.clock.now() - t0, 1.0, 0.021);
  EXPECT_TRUE(f.calls.empty());
}

TEST(SeqSteps, ABusyWaitLoopOnAnInputPollsAtTheLoopPeriod) {
  Fixture f;
  const double t0 = f.clock.now();
  f.plc.on_read_io = [&](int n) {
    if (n == 5) f.plc.setInput(2, true);
  };
  expectDone(f.run(prog("main", {label("L", "wait"), ifInput("I", 2, true, "go"), jump("J", "wait"), label("G", "go"),
                                 setOut("O", 7, true)})));
  EXPECT_EQ(f.plc.io_reads, 5);
  EXPECT_NEAR(f.clock.now() - t0, 3 * seq::kLoopMinPeriodMs / 1000.0, 1e-9);  // passes 2..5 wait, the first does not
  ASSERT_EQ(f.plc.outputs.size(), 1u);
}

// ---- IF --------------------------------------------------------------------------------
TEST(SeqSteps, IfOnAnInputTakesBothBranches) {
  struct Case {
    bool input;
    bool wanted;
    bool hit;
  };
  for (const Case& c : {Case{true, true, true}, Case{false, true, false}, Case{false, false, true},
                        Case{true, false, false}}) {
    Fixture f;
    f.plc.setInput(11, c.input);
    f.plc.setInput(10, !c.input);  // the neighbours must not matter
    f.plc.setInput(12, !c.input);
    expectDone(f.run(prog("main", {ifInput("I1", 11, c.wanted, "hit"), setOut("miss", 0, true), jump("J", "end"),
                                   label("LH", "hit"), setOut("hit", 1, true), label("LE", "end")})));
    ASSERT_EQ(f.plc.outputs.size(), 1u);
    EXPECT_EQ(f.plc.outputs[0].index, c.hit ? 1 : 0) << "input " << c.input << " wanted " << c.wanted;
    EXPECT_EQ(f.plc.io_reads, 1) << "one FRESH read per IF";
  }
}

TEST(SeqSteps, IfInputReadFailure) {
  Fixture f;
  f.plc.io_fail = true;
  expectError(f.run(prog("main", {ifInput("I1", 3, true, "a"), label("L", "a")})), err::kPlcIo, "IF: PLC read failed");
}

TEST(SeqSteps, IoIndexOutsideTheRangeStopsTheRun) {
  Fixture f;
  expectError(f.run(prog("main", {ifInput("I7", 16, true, "a"), label("L", "a")})), err::kProgramError,
              "IF I7: X index 16 is outside 0-15");
  expectError(f.run(prog("main", {waitIn("W2", -1, true, 100)})), err::kProgramError,
              "WAIT_IN W2: X index -1 is outside 0-15");
  expectError(f.run(prog("main", {setOut("O9", 99, true)})), err::kProgramError, "SET_OUT O9: Y index 99 is outside 0-15");
  EXPECT_EQ(f.plc.io_reads, 0);
  EXPECT_TRUE(f.plc.outputs.empty());
}

TEST(SeqSteps, IfOnAVariableWithTheSixOperators) {
  struct Case {
    const char* op;
    int rhs;
    bool hit;
  };
  // D2 = 5
  for (const Case& c : {Case{">", 4, true},   Case{">", 5, false},  Case{"<", 6, true},   Case{"<", 5, false},
                        Case{">=", 5, true},  Case{">=", 6, false}, Case{"<=", 5, true},  Case{"<=", 4, false},
                        Case{"==", 5, true},  Case{"==", 4, false}, Case{"!=", 4, true},  Case{"!=", 5, false},
                        Case{"??", 4, true},  Case{"??", 5, false}}) {  // an unknown operator behaves like ">"
    Fixture f;
    f.vars.values[2] = 5;
    std::vector<std::string> texts;
    recordTexts(f, texts);
    expectDone(f.run(prog("main", {ifVar("I1", 2, c.op, c.rhs, "hit"), setOut("miss", 0, true), jump("J", "end"),
                                   label("LH", "hit"), setOut("hit", 1, true), label("LE", "end")})));
    ASSERT_EQ(f.plc.outputs.size(), 1u);
    EXPECT_EQ(f.plc.outputs[0].index, c.hit ? 1 : 0) << "5 " << c.op << " " << c.rhs;
    ASSERT_GE(texts.size(), 2u);
    EXPECT_EQ(texts[1], std::string("1: IF D2(5) ") + c.op + " " + std::to_string(c.rhs) + kArrow +
                            (c.hit ? "jump" : "next"));
    EXPECT_EQ(f.plc.io_reads, 0) << "a variable IF never talks to the PLC";
  }
}

TEST(SeqSteps, IfNegativeNumbersAndIndexClamp) {
  Fixture f;
  f.vars.values[15] = -7;
  // var_index beyond the table is clamped to D15 like the reference
  expectDone(f.run(prog("main", {ifVar("I1", 99, "<", -6, "hit"), setOut("miss", 0, true), label("LH", "hit")})));
  EXPECT_TRUE(f.plc.outputs.empty());
}

TEST(SeqSteps, IfLabelIsOnlyNeededWhenTheConditionHolds) {
  Fixture f;
  f.vars.values[0] = 1;
  expectDone(f.run(prog("main", {ifVar("I1", 0, ">", 5, "nowhere"), setOut("O", 1, true)})));
  EXPECT_EQ(f.plc.outputs.size(), 1u);
  expectError(f.run(prog("main", {ifVar("I1", 0, ">", 0, "nowhere"), setOut("O", 1, true)})), err::kProgramError,
              "IF: label 'nowhere' not found");
  EXPECT_EQ(f.plc.outputs.size(), 1u);
}

// ---- SET_OUT ---------------------------------------------------------------------------
TEST(SeqSteps, SetOutWritesTheOutput) {
  Fixture f;
  std::vector<std::string> texts;
  recordTexts(f, texts);
  expectDone(f.run(prog("main", {setOut("O1", 3, true), setOut("O2", 15, false), setOut("O3", 0, true), comment("")})));
  const std::vector<ScriptPlc::Output> want{{3, true}, {15, false}, {0, true}};
  EXPECT_EQ(f.plc.outputs, want);
  ASSERT_EQ(texts.size(), 4u);
  EXPECT_EQ(texts[0], "Running...");
  EXPECT_EQ(texts[1], "1: SET Y3 = ON");
  EXPECT_EQ(texts[2], "2: SET Y15 = OFF");
  EXPECT_EQ(texts[3], "3: SET Y0 = ON");
}

TEST(SeqSteps, SetOutWriteFailure) {
  Fixture f;
  f.plc.out_fail = true;
  expectError(f.run(prog("main", {setOut("O1", 3, true), setOut("O2", 4, true)})), err::kPlcIo,
              "SET_OUT: write Y3 failed");
  EXPECT_EQ(f.plc.outputs.size(), 1u);
}

// ---- WAIT_IN ---------------------------------------------------------------------------
TEST(SeqSteps, WaitInAlreadySatisfied) {
  Fixture f;
  f.plc.setInput(4, true);
  const double t0 = f.clock.now();
  expectDone(f.run(prog("main", {waitIn("W1", 4, true, 5000), waitIn("W2", 5, false, 5000)})));
  EXPECT_EQ(f.plc.io_reads, 2);
  EXPECT_DOUBLE_EQ(f.clock.now(), t0);
}

TEST(SeqSteps, WaitInPollsUntilTheInputComes) {
  Fixture f;
  const double t0 = f.clock.now();
  seq::Progress during;
  f.plc.on_read_io = [&](int n) {
    if (n == 2) during = f.seq().progress();
    if (n == 4) f.plc.setInput(3, true);
  };
  expectDone(f.run(prog("main", {waitIn("W1", 3, true, 5000), setOut("O", 1, true)})));
  EXPECT_EQ(f.plc.io_reads, 4);
  EXPECT_NEAR(f.clock.now() - t0, 3 * seq::kWaitInPollMs / 1000.0, 1e-9);
  EXPECT_EQ(during.state, SeqState::WaitIn);
  EXPECT_EQ(during.text, "1: WAIT X3=ON");
  EXPECT_EQ(f.plc.outputs.size(), 1u);
}

TEST(SeqSteps, WaitInForAnInputToGoOff) {
  Fixture f;
  f.plc.setInput(9, true);
  std::string text;
  f.plc.on_read_io = [&](int n) {
    text = f.seq().progress().text;
    if (n == 3) f.plc.setInput(9, false);
  };
  expectDone(f.run(prog("main", {waitIn("W1", 9, false, 1000)})));
  EXPECT_EQ(f.plc.io_reads, 3);
  EXPECT_EQ(text, "1: WAIT X9=OFF");
}

TEST(SeqSteps, WaitInTimeout) {
  Fixture f;
  const double t0 = f.clock.now();
  expectError(f.run(prog("main", {waitIn("W1", 3, true, 300), setOut("O", 1, true)})), err::kTimeout,
              "WAIT_IN: timeout waiting on X3");
  EXPECT_NEAR(f.clock.now() - t0, 0.300, 1e-9);
  EXPECT_GE(f.plc.io_reads, 16);  // one read every 20 ms, the last one AT the deadline
  EXPECT_LE(f.plc.io_reads, 17);
  EXPECT_TRUE(f.plc.outputs.empty());
}

TEST(SeqSteps, WaitInTheInputArrivingAtTheDeadlineStillCounts) {
  Fixture f;
  const double t0 = f.clock.now();
  f.clock.on_sleep = [&](double now) {
    if (now - t0 >= 0.1 - 1e-9) f.plc.setInput(3, true);
  };
  expectDone(f.run(prog("main", {waitIn("W1", 3, true, 100)})));
  EXPECT_NEAR(f.clock.now() - t0, 0.100, 1e-9);
}

TEST(SeqSteps, WaitInWithZeroTimeoutReadsOnce) {
  Fixture f;
  expectError(f.run(prog("main", {waitIn("W1", 0, true, 0)})), err::kTimeout, "WAIT_IN: timeout waiting on X0");
  EXPECT_EQ(f.plc.io_reads, 1);
  EXPECT_EQ(f.clock.sleeps, 0);
}

TEST(SeqSteps, WaitInReadFailure) {
  Fixture f;
  f.plc.on_read_io = [&](int n) { f.plc.io_fail = n >= 3; };
  expectError(f.run(prog("main", {waitIn("W1", 3, true, 5000)})), err::kPlcIo, "WAIT_IN: PLC read failed");
  EXPECT_EQ(f.plc.io_reads, 3);
}

// ---- SET_VAR -----------------------------------------------------------------------------
TEST(SeqSteps, SetVarAssignAddSubtract) {
  Fixture f;
  std::vector<std::string> texts;
  recordTexts(f, texts);
  expectDone(f.run(prog("main", {setVar("S1", 3, "=", 7), setVar("S2", 3, "+=", 5), setVar("S3", 3, "-=", 20),
                                 setVar("S4", 0, "=", -4), comment("")})));
  EXPECT_EQ(f.vars.get(3), -8);
  EXPECT_EQ(f.vars.get(0), -4);
  // the D1000+ mirror sees every change
  const std::vector<std::pair<int, int>> want{{1003, 7}, {1003, 12}, {1003, -8}, {1000, -4}};
  EXPECT_EQ(f.plc.mirror_writes, want);
  EXPECT_EQ(f.seqEvents("set_var"),
            strs({("set_var:D3 = 7" + kArrow + "7").c_str(), ("set_var:D3 += 5" + kArrow + "12").c_str(),
                  ("set_var:D3 -= 20" + kArrow + "-8").c_str(), ("set_var:D0 = -4" + kArrow + "-4").c_str()}));
  ASSERT_EQ(texts.size(), 5u);
  EXPECT_EQ(texts[1], "1: D3 = 7");
  EXPECT_EQ(texts[3], "3: D3 = -8");
  for (const Event& e : f.events) EXPECT_NE(e.level, Level::Warn);
}

TEST(SeqSteps, SetVarSticksAtTheEndsOfTheRange) {
  Fixture f;
  f.vars.values[0] = 32760;
  f.vars.values[1] = -32760;
  expectDone(f.run(prog("main", {setVar("S1", 0, "+=", 10), setVar("S2", 0, "+=", 10), setVar("S3", 1, "-=", 100),
                                 setVar("S4", 2, "-=", -32768), setVar("S5", 2, "-=", -32768),
                                 ifVar("I", 0, "==", 32767, "top"), setOut("not_top", 0, true), label("L", "top")})));
  EXPECT_EQ(f.vars.get(0), 32767);   // a counter sticks at the top, it never wraps
  EXPECT_EQ(f.vars.get(1), -32768);
  EXPECT_EQ(f.vars.get(2), 32767);   // 0 - (-32768) = 32768 -> clamped
  EXPECT_TRUE(f.plc.outputs.empty());
  const auto ev = f.seqEvents("set_var");
  ASSERT_EQ(ev.size(), 5u);
  EXPECT_EQ(ev[0], "set_var:D0 += 10" + kArrow + "32767");
  EXPECT_EQ(ev[1], "set_var:D0 += 10" + kArrow + "32767");
  EXPECT_EQ(ev[2], "set_var:D1 -= 100" + kArrow + "-32768");
  EXPECT_EQ(f.plc.mirror_writes.back(), (std::pair<int, int>{1002, 32767}));
}

TEST(SeqSteps, SetVarIndexIsClampedAndAnUnknownOperatorAssigns) {
  Fixture f;
  f.vars.values[15] = 4;
  store::Step odd = setVar("S3", 1, "*=", 9);
  expectDone(f.run(prog("main", {setVar("S1", 99, "+=", 1), setVar("S2", -3, "=", 8), odd})));
  EXPECT_EQ(f.vars.get(15), 5);
  EXPECT_EQ(f.vars.get(0), 8);
  EXPECT_EQ(f.vars.get(1), 9);
}

TEST(SeqSteps, SetVarSaveFailureIsAWarningNotAProgramError) {
  Fixture f;
  f.vars.save_fail = true;
  expectDone(f.run(prog("main", {setVar("S1", 0, "+=", 1), setOut("O", 1, true)})));
  EXPECT_EQ(f.vars.get(0), 1);
  EXPECT_EQ(f.plc.outputs.size(), 1u) << "the program carried on";
  int warns = 0;
  for (const Event& e : f.events) {
    if (e.code != "set_var") continue;
    EXPECT_EQ(e.level, Level::Warn);
    EXPECT_EQ(e.source, "seq");
    EXPECT_EQ(e.text, "D0 += 1" + kArrow + "1 (Variables were NOT saved (disk full))");
    ++warns;
  }
  EXPECT_EQ(warns, 1);
}

TEST(SeqSteps, SetVarMirrorFailureDoesNotStopTheProgram) {
  Fixture f;
  f.plc.mirror_fail = true;
  expectDone(f.run(prog("main", {setVar("S1", 4, "=", 3), ifVar("I", 4, "==", 3, "ok"), setOut("bad", 0, true),
                                 label("L", "ok")})));
  EXPECT_EQ(f.vars.get(4), 3);
  EXPECT_TRUE(f.plc.outputs.empty());
  bool store_event = false;
  for (const Event& e : f.events) store_event = store_event || (e.source == "store" && e.code == "var_mirror_fail");
  EXPECT_TRUE(store_event);
}

// ---- CALL ----------------------------------------------------------------------------------
TEST(SeqSteps, CallRunsTheSubProgramAndReturns) {
  Fixture f;
  f.programs["sub"] = prog("sub", {movej("S1", {1, 1, 1, 1, 1, 1}), movej("S2", {2, 2, 2, 2, 2, 2})});
  std::vector<seq::Progress> during;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    during.push_back(f.seq().progress());
    return std::nullopt;
  };
  expectDone(f.run(prog("main", {movej("P1", {0, 0, 0, 0, 0, 0}), call("CALL2", " sub "), movej("P9", {9, 9, 9, 9, 9, 9})})));
  EXPECT_EQ(f.trace(), strs({"MOVEJ 1:P1 @50", "MOVEJ 2:CALL2 > 1:S1 @50", "MOVEJ 2:CALL2 > 2:S2 @50", "MOVEJ 3:P9 @50"}));
  EXPECT_EQ(f.seqEvents(),
            strs({"step_dispatch:MOVEJ P1", "step_dispatch:CALL CALL2",
                  ("call_enter:CALL2" + kArrow + "sub " + kTimes + "1 (2 steps)").c_str(), "step_dispatch:MOVEJ S1",
                  "step_dispatch:MOVEJ S2", ("call_return:CALL2" + kArrow + "main").c_str(), "step_dispatch:MOVEJ P9"}));
  ASSERT_EQ(during.size(), 4u);
  // inside the CALL the open program's row stays on the CALL line
  const seq::Progress& in = during[2];
  EXPECT_EQ(in.index, 1);
  EXPECT_EQ(in.label, "2:CALL2 > 2:S2");
  EXPECT_EQ(in.step_type, "MOVEJ");
  EXPECT_EQ(in.step_name, "S2");
  EXPECT_EQ(in.depth, 1);
  EXPECT_EQ(in.frame_name, "sub");
  EXPECT_EQ(in.call_pass, 1);
  EXPECT_EQ(in.call_repeat, 1);
  EXPECT_EQ(in.text, "2: MOVEJ S2");
  ASSERT_EQ(in.stack.size(), 2u);
  EXPECT_EQ(in.stack[0].program, "main");
  EXPECT_EQ(in.stack[0].index, 1);
  EXPECT_EQ(in.stack[0].pass, 0);
  EXPECT_EQ(in.stack[1].program, "sub");
  EXPECT_EQ(in.stack[1].index, 1);
  EXPECT_EQ(in.stack[1].pass, 1);
  EXPECT_EQ(in.stack[1].repeat, 1);
  // back in the open program
  EXPECT_EQ(during[3].index, 2);
  EXPECT_EQ(during[3].depth, 0);
  EXPECT_EQ(during[3].call_repeat, 0);
  EXPECT_EQ(during[3].frame_name, "main");
  EXPECT_EQ(f.loads, 1);
}

TEST(SeqSteps, CallRepeat) {
  Fixture f;
  f.programs["sub"] = prog("sub", {movel("S1", {0.1, 0, 0}), setVar("SV", 1, "+=", 1)});
  std::vector<std::string> texts;
  std::vector<std::pair<int, int>> passes;
  f.on_event = [&](const Event& e) {
    if (e.code != "step_dispatch" || e.text != "MOVEL S1") return;
    const seq::Progress p = f.seq().progress();
    texts.push_back(p.text);
    passes.emplace_back(p.call_pass, p.call_repeat);
  };
  expectDone(f.run(prog("main", {call("C1", "sub", 3), setOut("O", 1, true)})));
  EXPECT_EQ(f.trace(), strs({"MOVEL 1:C1 > 1:S1 @50", "MOVEL 1:C1 > 1:S1 @50", "MOVEL 1:C1 > 1:S1 @50"}));
  EXPECT_EQ(f.vars.get(1), 3);
  EXPECT_EQ(texts, strs({"CALL sub 1/3...", "CALL sub 2/3...", "CALL sub 3/3..."}));
  const std::vector<std::pair<int, int>> want{{1, 3}, {2, 3}, {3, 3}};
  EXPECT_EQ(passes, want);
  EXPECT_EQ(f.seqEvents("call_enter"), strs({("call_enter:C1" + kArrow + "sub " + kTimes + "3 (2 steps)").c_str()}));
  EXPECT_EQ(f.seqEvents("call_return").size(), 1u);
  EXPECT_EQ(f.plc.outputs.size(), 1u);
  EXPECT_EQ(f.loads, 1) << "the sub-program is read once, before the run";
}

TEST(SeqSteps, CallRepeatBelowOneRunsOnce) {
  Fixture f;
  f.programs["sub"] = prog("sub", {setVar("SV", 0, "+=", 1)});
  expectDone(f.run(prog("main", {call("C1", "sub", 0), call("C2", "sub", -4)})));
  EXPECT_EQ(f.vars.get(0), 2);
}

TEST(SeqSteps, CallTextWithoutRepeat) {
  Fixture f;
  f.programs["sub"] = prog("sub", {comment("x")});
  std::string text;
  f.on_event = [&](const Event& e) {
    if (e.code == "step_dispatch" && e.text == "COMMENT x") text = f.seq().progress().text;
  };
  expectDone(f.run(prog("main", {call("C1", "sub")})));
  EXPECT_EQ(text, "CALL sub...");
}

TEST(SeqSteps, CallNestedFiveLevelsDeep) {
  Fixture f;
  for (int i = 1; i <= 5; ++i) {
    std::vector<store::Step> steps;
    if (i < 5) {
      steps.push_back(call("C" + std::to_string(i + 1), "s" + std::to_string(i + 1)));
    } else {
      steps.push_back(movej("deep", {5, 5, 5, 5, 5, 5}));
    }
    f.programs["s" + std::to_string(i)] = prog("s" + std::to_string(i), steps);
  }
  seq::Progress during;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    during = f.seq().progress();
    return std::nullopt;
  };
  expectDone(f.run(prog("main", {call("C1", "s1"), setOut("O", 1, true)})));
  EXPECT_EQ(f.trace(), strs({"MOVEJ 1:C1 > 1:C2 > 1:C3 > 1:C4 > 1:C5 > 1:deep @50"}));
  EXPECT_EQ(during.depth, 5);
  EXPECT_EQ(during.stack.size(), 6u);
  EXPECT_EQ(during.frame_name, "s5");
  EXPECT_EQ(during.index, 0);
  EXPECT_EQ(f.seqEvents("call_return").size(), 5u);
  EXPECT_EQ(f.plc.outputs.size(), 1u);
}

TEST(SeqSteps, CallNestedSixLevelsIsRefusedBeforeAnythingMoves) {
  Fixture f;
  for (int i = 1; i <= 6; ++i) {
    std::vector<store::Step> steps{movej("M" + std::to_string(i), {1, 1, 1, 1, 1, 1})};
    if (i < 6) steps.push_back(call("C" + std::to_string(i + 1), "s" + std::to_string(i + 1)));
    f.programs["s" + std::to_string(i)] = prog("s" + std::to_string(i), steps);
  }
  const seq::RunResult r = f.run(prog("main", {movej("first", {0, 0, 0, 0, 0, 0}), call("C1", "s1")}));
  EXPECT_EQ(r.code, std::string("prepare:") + err::kProgramError);
  EXPECT_EQ(r.message, "CALL 's6': nested deeper than 5 levels");
  EXPECT_TRUE(f.calls.empty());
  EXPECT_TRUE(f.events.empty());
}

TEST(SeqSteps, LabelsAreLocalToEachProgram) {
  Fixture f;
  // both programs have a label "x"; the sub's jump must find ITS row
  f.programs["sub"] = prog("sub", {jump("SJ", "x"), setOut("sub_skipped", 8, true), label("SL", "x"),
                                   setOut("sub_done", 9, true)});
  expectDone(f.run(prog("main", {call("C1", "sub"), jump("J", "x"), setOut("main_skipped", 0, true), label("L", "x"),
                                 setOut("main_done", 1, true)})));
  const std::vector<ScriptPlc::Output> want{{9, true}, {1, true}};
  EXPECT_EQ(f.plc.outputs, want);
}

TEST(SeqSteps, ALabelOfASubProgramIsNotVisibleToItsCaller) {
  Fixture f;
  f.programs["sub"] = prog("sub", {label("SL", "only_sub")});
  expectError(f.run(prog("main", {call("C1", "sub"), jump("J", "only_sub")})), err::kProgramError,
              "JUMP: label 'only_sub' not found");
  Fixture g;  // ... and the caller's labels are not visible inside the sub
  g.programs["sub"] = prog("sub", {jump("SJ", "only_main")});
  expectError(g.run(prog("main", {label("L", "only_main"), call("C1", "sub")})), err::kProgramError,
              "JUMP: label 'only_main' not found");
}

TEST(SeqSteps, CallOfAnEmptyProgram) {
  Fixture f;
  f.programs["empty"] = prog("empty", {});
  expectDone(f.run(prog("main", {call("C1", "empty", 3), setOut("O", 1, true)})));
  EXPECT_EQ(f.seqEvents(), strs({"step_dispatch:CALL C1", ("call_enter:C1" + kArrow + "empty " + kTimes + "3 (0 steps)").c_str(),
                                 ("call_return:C1" + kArrow + "main").c_str(), "step_dispatch:SET_OUT O"}));
}

TEST(SeqSteps, CallFromAnUnsavedProgram) {
  Fixture f;
  f.programs["sub"] = prog("sub", {comment("x")});
  seq::Progress during;
  f.on_event = [&](const Event& e) {
    if (e.code == "step_dispatch" && e.text == "COMMENT x") during = f.seq().progress();
  };
  expectDone(f.run(prog("", {call("C1", "sub")})));
  EXPECT_EQ(f.seqEvents("call_return"), strs({("call_return:C1" + kArrow + "(unsaved)").c_str()}));
  ASSERT_EQ(during.stack.size(), 2u);
  EXPECT_EQ(during.stack[0].program, "");
  EXPECT_EQ(during.frame_name, "sub");
}

TEST(SeqSteps, ABrokenCallTreeIsRefusedByPrepare) {
  Fixture f;
  f.programs["a"] = prog("a", {call("CA", "main")});
  seq::RunResult r = f.run(prog("main", {movej("first", {0, 0, 0, 0, 0, 0}), call("C1", "a")}));
  EXPECT_EQ(r.code, std::string("prepare:") + err::kProgramError);
  EXPECT_EQ(r.message, "CALL 'main': recursive call (main" + kArrow + "a" + kArrow + "main)");
  r = f.run(prog("main", {call("C1", "ghost")}));
  EXPECT_EQ(r.code, std::string("prepare:") + err::kProgramError);
  EXPECT_EQ(r.message, "CALL 'ghost': cannot load (ghost.json: cannot read (No such file or directory))");
  r = f.run(prog("main", {call("C7", "")}));
  EXPECT_EQ(r.message, "CALL 'C7': no program selected");
  EXPECT_TRUE(f.calls.empty());
  EXPECT_FALSE(f.seq().running());
}

// ---- the whole picture -----------------------------------------------------------------------
TEST(SeqSteps, ExactEventSequenceOfASmallProgram) {
  Fixture f;
  f.programs["sub"] = prog("sub", {delay("D", 10)});
  expectDone(f.run(prog("main", {comment("hi"), setVar("SV1", 0, "=", 2), label("L1", "top"), call("C1", "sub"),
                                 setVar("SV2", 0, "-=", 1), ifVar("I1", 0, ">", 0, "top"), setOut("O1", 1, true)})));
  const std::string enter = "call_enter:C1" + kArrow + "sub " + kTimes + "1 (1 steps)";
  const std::string ret = "call_return:C1" + kArrow + "main";
  const std::vector<std::string> want{
      "step_dispatch:COMMENT hi",
      "step_dispatch:SET_VAR SV1",
      "set_var:D0 = 2" + kArrow + "2",
      "step_dispatch:LABEL L1",
      "step_dispatch:CALL C1",
      enter,
      "step_dispatch:DELAY D",
      ret,
      "step_dispatch:SET_VAR SV2",
      "set_var:D0 -= 1" + kArrow + "1",
      "step_dispatch:IF I1",
      "step_dispatch:LABEL L1",
      "step_dispatch:CALL C1",
      enter,
      "step_dispatch:DELAY D",
      ret,
      "step_dispatch:SET_VAR SV2",
      "set_var:D0 -= 1" + kArrow + "0",
      "step_dispatch:IF I1",
      "step_dispatch:SET_OUT O1",
  };
  EXPECT_EQ(f.seqEvents(), want);
  for (const Event& e : f.events) {
    EXPECT_EQ(e.source, "seq");
    EXPECT_EQ(e.level, Level::Info);
  }
}
