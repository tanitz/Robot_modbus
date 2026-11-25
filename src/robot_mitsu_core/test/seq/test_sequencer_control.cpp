// Run control of the sequencer: prepare / run, run-to-step, loops, pause /
// resume and stop at every kind of step, fault injection, result precedence,
// determinism. All against fakes (seq_fixture.hpp). Reference:
// gui/program_ui.py _ready_to_run, _start_run, _tick, _toggle_pause,
// _do_resume, _finish.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "seq_fixture.hpp"

using namespace seqtest;
using seq::RunOutcome;
using seq::SeqState;

namespace {

void expectDone(const seq::RunResult& r) {
  EXPECT_EQ(r.outcome, RunOutcome::Done) << r.code << ": " << r.message;
  EXPECT_EQ(r.code, "");
  EXPECT_EQ(r.message, "done");
}
void expectStopped(const seq::RunResult& r) {
  EXPECT_EQ(r.outcome, RunOutcome::Stopped) << r.code << ": " << r.message;
  EXPECT_EQ(r.code, err::kAborted);
  EXPECT_EQ(r.message, "stopped");
}
void expectError(const seq::RunResult& r, const std::string& code, const std::string& message) {
  EXPECT_EQ(r.outcome, RunOutcome::Error);
  EXPECT_EQ(r.code, code);
  EXPECT_EQ(r.message, message);
}

seq::RunRequest request(store::Program program, int start = 0, bool single = false, bool loop = false, int count = 0) {
  seq::RunRequest r;
  r.program = std::move(program);
  r.start_index = start;
  r.single = single;
  r.loop = loop;
  r.loop_count = count;
  return r;
}

store::Program fourMoves() {
  return prog("main", {movej("A", {1, 0, 0, 0, 0, 0}), movej("B", {2, 0, 0, 0, 0, 0}), movej("C", {3, 0, 0, 0, 0, 0}),
                       movej("D", {4, 0, 0, 0, 0, 0})});
}

bool isMotionRow(const std::string& dispatched) {
  return dispatched.rfind("MOVEJ ", 0) == 0 || dispatched.rfind("MOVEL ", 0) == 0 || dispatched.rfind("BEND ", 0) == 0 ||
         dispatched.rfind("HOME ", 0) == 0;
}

// ---- a program with every kind of step in it ---------------------------------
// 35 rows are dispatched: the open program loops once over a backward IF, a
// sub-program is called with repeat 2, WAIT_IN gets its input after 60 ms.
void setupAllKinds(Fixture& f) {
  f.programs["sub"] = prog("sub", {movej("S1", {1, 1, 1, 1, 1, 1}), delay("SD", 100), setVar("SV", 1, "+=", 1)});
  store::Point die;
  die.name = "die";
  die.kind = store::kDieKind;
  die.pos_m = {1.0, 0.0, 1.0};
  f.points["die"] = die;
  f.plc.on_read_io = [&f](int n) {
    if (n == 4) f.plc.setInput(3, true);
  };
}
store::Program allKinds() {
  store::Step home = movej("H1", {0, 0, 0, 0, 0, 0}, 30);
  home.type = store::StepType::Home;
  return prog("main", {comment("start"), setVar("SV0", 0, "=", 0), label("LT", "top"), movej("P1", {10, 0, 0, 0, 0, 0}),
                       movel("L1", {0.3, 0.1, 0.2}), bend("B1", 0.4, {0, 0, 0}, "die"), delay("D1", 200),
                       waitIn("W1", 3, true, 300), setOut("O1", 2, true), call("C1", "sub", 2),
                       setVar("SV1", 0, "+=", 1), ifVar("I1", 0, "<", 2, "top"), home, delay("DE", 50)});
}
constexpr size_t kAllKindsRows = 36;

struct Baseline {
  std::vector<std::string> rows;
  std::vector<std::string> trace;
  std::vector<std::string> events;
  double elapsed_s{0.0};
};
Baseline baselineOfAllKinds() {
  Fixture f;
  setupAllKinds(f);
  const double t0 = f.clock.now();
  const seq::RunResult r = f.run(allKinds());
  EXPECT_EQ(r.message, "done");
  Baseline b;
  b.rows = f.dispatched();
  b.trace = f.trace();
  b.events = f.seqEvents();
  b.elapsed_s = f.clock.now() - t0;
  return b;
}

/// Calls `at(k)` when the k-th row (1-based) is dispatched.
void atRow(Fixture& f, int k, std::function<void()> at) {
  auto count = std::make_shared<int>(0);
  f.on_event = [count, k, at = std::move(at)](const Event& e) {
    if (e.code == "step_dispatch" && ++*count == k) at();
  };
}

}  // namespace

// ---- prepare / run -------------------------------------------------------------
TEST(SeqControl, ConstantsOfTheContract) {
  EXPECT_EQ(seq::kCallMaxDepth, 5);
  EXPECT_STREQ(seq::seqStateName(SeqState::WaitIn), "wait_in");
  EXPECT_STREQ(seq::seqStateName(SeqState::Idle), "idle");
  const seq::Progress p;
  EXPECT_FALSE(p.running);
  EXPECT_EQ(p.index, -1);
  EXPECT_TRUE(p.stack.empty());
  // the polls of the blocking sequencer (OPEN_ISSUES B8: 10..20 ms)
  EXPECT_LE(seq::kDelayPollMs, 20);
  EXPECT_LE(seq::kWaitInPollMs, 20);
  EXPECT_LE(seq::kLoopMinPeriodMs, 20);
}

TEST(SeqControl, AllKindsBaseline) {
  const Baseline b = baselineOfAllKinds();
  ASSERT_EQ(b.rows.size(), kAllKindsRows);
  EXPECT_EQ(b.trace, strs({"MOVEJ 4:P1 @50", "MOVEL 5:L1 @50", "BEND 6:B1 @50", "MOVEJ 10:C1 > 1:S1 @50",
                           "MOVEJ 10:C1 > 1:S1 @50", "MOVEJ 4:P1 @50", "MOVEL 5:L1 @50", "BEND 6:B1 @50",
                           "MOVEJ 10:C1 > 1:S1 @50", "MOVEJ 10:C1 > 1:S1 @50", "HOME 13:H1 @30"}));
  // 11 motions of 0.5 s, 2 x D1, 4 x SD, DE, 60 ms of WAIT_IN - and not one
  // loop-pacing wait (every pass contains a motion)
  EXPECT_NEAR(b.elapsed_s, 11 * 0.5 + 2 * 0.2 + 4 * 0.1 + 0.05 + 0.06, 1e-9);
}

TEST(SeqControl, PrepareRefusals) {
  Fixture f;
  Status st = f.seq().prepare(request(prog("main", {})));
  EXPECT_EQ(st.code, err::kBadArgs);
  EXPECT_EQ(st.message, "the program has no steps");
  st = f.seq().prepare(request(fourMoves(), 4));
  EXPECT_EQ(st.code, err::kBadArgs);
  EXPECT_EQ(st.message, "step index 4 is outside 0..3");
  st = f.seq().prepare(request(fourMoves(), -1, true));
  EXPECT_EQ(st.code, err::kBadArgs);

  f.plc.snap.link = plc::LinkState::Lost;
  st = f.seq().prepare(request(fourMoves()));
  EXPECT_EQ(st.code, err::kNotConnected);
  EXPECT_EQ(st.message, "PLC not connected");
  f.plc.snap.link = plc::LinkState::Online;

  f.plc.snap.flags.pause_latched = true;
  st = f.seq().prepare(request(fourMoves()));
  EXPECT_EQ(st.code, err::kPauseLatched);
  EXPECT_EQ(st.message, "PLC still holds a paused move (D212.8) - press Stop, then Run again");
  f.plc.snap.flags.pause_latched = false;

  st = f.seq().prepare(request(prog("main", {call("C1", "ghost")})));
  EXPECT_EQ(st.code, err::kProgramError);

  // none of the refusals staged anything
  expectError(f.seq().run(f.abort), err::kBadState, "no program run is prepared");
  EXPECT_TRUE(f.calls.empty());
  EXPECT_FALSE(f.seq().running());
  EXPECT_TRUE(f.seq().prepare(request(fourMoves())).ok());
}

TEST(SeqControl, PrepareMovesNothingAndRunExecutesIt) {
  Fixture f;
  ASSERT_TRUE(f.seq().prepare(request(fourMoves())).ok());
  EXPECT_TRUE(f.calls.empty());
  EXPECT_TRUE(f.events.empty());
  EXPECT_FALSE(f.seq().running()) << "staged is not running";
  EXPECT_EQ(f.seq().pause().code, err::kBadState);
  expectDone(f.seq().run(f.abort));
  EXPECT_EQ(f.calls.size(), 4u);
  // a staged run is used up by its run
  expectError(f.seq().run(f.abort), err::kBadState, "no program run is prepared");
}

TEST(SeqControl, PrepareReplacesAStagedRunAndDiscardWithdrawsIt) {
  Fixture f;
  ASSERT_TRUE(f.seq().prepare(request(fourMoves())).ok());
  ASSERT_TRUE(f.seq().prepare(request(prog("other", {movej("X", {7, 7, 7, 7, 7, 7})}))).ok());
  expectDone(f.seq().run(f.abort));
  EXPECT_EQ(f.trace(), strs({"MOVEJ 1:X @50"}));

  ASSERT_TRUE(f.seq().prepare(request(fourMoves())).ok());
  f.seq().discardPrepared();
  f.seq().discardPrepared();  // nothing staged: a no-op
  expectError(f.seq().run(f.abort), err::kBadState, "no program run is prepared");
  EXPECT_EQ(f.calls.size(), 1u);
}

TEST(SeqControl, BusyOnlyWhileRunExecutes) {
  Fixture f;
  Status during_prepare = Status::Ok();
  seq::RunResult during_run;
  bool running = false;
  f.on_motion = [&](int n, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    if (n == 2) {
      running = f.seq().running();
      during_prepare = f.seq().prepare(request(fourMoves()));
      during_run = f.seq().run(AbortFlag{});
      f.seq().discardPrepared();  // must not disturb the run in progress
    }
    return std::nullopt;
  };
  expectDone(f.run(fourMoves()));
  EXPECT_TRUE(running);
  EXPECT_EQ(during_prepare.code, err::kBusy);
  EXPECT_EQ(during_prepare.message, "Motion still in flight - wait for it to finish");
  EXPECT_EQ(during_run.outcome, RunOutcome::Error);
  EXPECT_EQ(during_run.code, err::kBusy);
  EXPECT_EQ(f.calls.size(), 4u);
  EXPECT_FALSE(f.seq().running());
}

TEST(SeqControl, AStopThatWonTheRaceAgainstTheStartDispatchesNothing) {
  Fixture f;
  ASSERT_TRUE(f.seq().prepare(request(fourMoves())).ok());
  f.abort.set();
  expectStopped(f.seq().run(f.abort));
  EXPECT_TRUE(f.calls.empty());
  EXPECT_TRUE(f.events.empty());
  EXPECT_EQ(f.gate.resets, 2) << "the gate is reset at the start and at the end";
  const seq::Progress p = f.seq().progress();
  EXPECT_FALSE(p.running);
  EXPECT_EQ(p.last_result, "stopped");
  EXPECT_TRUE(p.last_ok);
  EXPECT_EQ(p.text, "stopped");
}

TEST(SeqControl, TheGateIsResetAtStartAndEndOfEveryRun) {
  Fixture f;
  expectDone(f.run(fourMoves()));
  EXPECT_EQ(f.gate.resets, 2);
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    return motion::MotionResult{motion::MotionOutcome::Failed, err::kMotionTimeout, "MOVEJ timeout"};
  };
  expectError(f.run(fourMoves()), err::kMotionTimeout, "MOVEJ timeout");
  EXPECT_EQ(f.gate.resets, 4);
}

TEST(SeqControl, UnwiredDepsAreRefusedByPrepare) {
  Fixture f;
  seq::SequencerDeps deps = f.deps();
  deps.ops.moveLinear = nullptr;
  seq::Sequencer sequencer(deps, f.clock.make());
  const Status st = sequencer.prepare(request(fourMoves()));
  EXPECT_EQ(st.code, err::kInternal);
  EXPECT_EQ(st.message, "sequencer is not wired: SequencerDeps::ops.moveLinear is empty");
}

TEST(SeqControl, AnEmptyEventSinkAndPathSinkAreFine) {
  Fixture f;
  seq::SequencerDeps deps = f.deps();
  deps.events = EventSink{};
  deps.loader = seq::ProgramLoader{};
  seq::Sequencer sequencer(deps, f.clock.make());
  ASSERT_TRUE(sequencer.prepare(request(prog("main", {setVar("S", 0, "=", 1), delay("D", 20), movej("A", {1, 2, 3, 4, 5, 6})}))).ok());
  expectDone(sequencer.run(f.abort));
  EXPECT_EQ(f.calls.size(), 1u);
  // without a loader every CALL is refused before the run
  const Status st = sequencer.prepare(request(prog("main", {call("C", "sub")})));
  EXPECT_EQ(st.code, err::kProgramError);
  EXPECT_EQ(st.message, "CALL 'sub': cannot load (no program loader)");
}

TEST(SeqControl, AnExceptionInACallbackEndsTheRunAsAnInternalError) {
  Fixture f;
  seq::SequencerDeps deps = f.deps();
  int lookups = 0;
  deps.point = [&lookups](const std::string&) -> std::optional<store::Point> {
    if (++lookups == 1) throw std::runtime_error("registry exploded");
    return std::nullopt;
  };
  seq::Sequencer sequencer(deps, f.clock.make());
  ASSERT_TRUE(sequencer.prepare(request(prog("main", {movej("A", {1, 2, 3, 4, 5, 6}), movejRef("B", "P"), movej("C", {0, 0, 0, 0, 0, 0})}))).ok());
  expectError(sequencer.run(f.abort), err::kInternal, "sequencer: internal error (registry exploded) - program stopped");
  EXPECT_EQ(f.calls.size(), 1u);
  EXPECT_EQ(f.plc.stops, 1) << "what the step had started is unknown: the axes are stopped";
  EXPECT_FALSE(sequencer.running());
  EXPECT_FALSE(sequencer.progress().last_ok);
  EXPECT_EQ(f.gate.resets, 2);
  // and the sequencer is usable again
  ASSERT_TRUE(sequencer.prepare(request(fourMoves())).ok());
  expectDone(sequencer.run(f.abort));
}

// ---- run-to-step ------------------------------------------------------------------
TEST(SeqControl, RunToStepExecutesOnlyThatRow) {
  Fixture f;
  seq::Progress during;
  std::string first_text;
  f.on_event = [&](const Event& e) {
    if (e.code == "step_dispatch") first_text = f.seq().progress().text;
  };
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    during = f.seq().progress();
    return std::nullopt;
  };
  expectDone(f.runTo(fourMoves(), 2));
  EXPECT_EQ(f.trace(), strs({"MOVEJ 3:C @50"}));
  EXPECT_EQ(f.dispatched(), strs({"MOVEJ C"}));
  EXPECT_EQ(first_text, "Step...");
  EXPECT_TRUE(during.running);
  EXPECT_TRUE(during.single);
  EXPECT_EQ(during.index, 2);
  EXPECT_FALSE(f.seq().progress().single);
}

TEST(SeqControl, RunToStepOnEveryInstantKind) {
  const store::Program p = prog("main", {comment("c"), label("L", "a"), delay("D", 70), setOut("O", 4, true),
                                         setVar("S", 2, "+=", 3), waitIn("W", 1, false, 100), jump("J", "a"),
                                         ifVar("IH", 2, "==", 0, "a"), ifVar("IM", 2, "!=", 0, "a"),
                                         setOut("last", 5, true)});
  for (int i = 0; i < static_cast<int>(p.steps.size()); ++i) {
    SCOPED_TRACE("row " + std::to_string(i + 1));
    Fixture f;
    expectDone(f.runTo(p, i));
    EXPECT_EQ(f.dispatched().size(), 1u) << "exactly one row";
    EXPECT_EQ(f.plc.outputs.size(), (i == 3 || i == 9) ? 1u : 0u);
    EXPECT_EQ(f.vars.get(2), i == 4 ? 3 : 0);
  }
}

TEST(SeqControl, RunToStepOnAJumpWithoutItsLabelIsStillAnError) {
  Fixture f;
  expectError(f.runTo(prog("main", {jump("J", "nowhere"), comment("c")}), 0), err::kProgramError,
              "JUMP: label 'nowhere' not found");
}

TEST(SeqControl, RunToStepOnACallRunsTheWholeSubTree) {
  Fixture f;
  f.programs["inner"] = prog("inner", {movej("I1", {3, 3, 3, 3, 3, 3})});
  f.programs["sub"] = prog("sub", {movej("S1", {1, 1, 1, 1, 1, 1}), call("CI", "inner"), label("SL", "x"),
                                   setVar("SV", 0, "+=", 1), ifVar("SI", 0, "<", 2, "x")});
  expectDone(f.runTo(prog("main", {movej("A", {0, 0, 0, 0, 0, 0}), call("C1", "sub", 2), movej("Z", {9, 9, 9, 9, 9, 9})}), 1));
  // the CALL is ONE step: both passes, the nested CALL and the jumps inside
  EXPECT_EQ(f.trace(), strs({"MOVEJ 2:C1 > 1:S1 @50", "MOVEJ 2:C1 > 2:CI > 1:I1 @50", "MOVEJ 2:C1 > 1:S1 @50",
                             "MOVEJ 2:C1 > 2:CI > 1:I1 @50"}));
  EXPECT_EQ(f.vars.get(0), 3);
}

TEST(SeqControl, RunToStepChecksOnlyThatRowsCallTree) {
  Fixture f;
  const store::Program p = prog("main", {movej("A", {1, 0, 0, 0, 0, 0}), call("bad", "ghost")});
  expectDone(f.runTo(p, 0));
  EXPECT_EQ(f.calls.size(), 1u);
  const seq::RunResult r = f.runTo(p, 1);
  EXPECT_EQ(r.code, std::string("prepare:") + err::kProgramError);
  // a full run needs the whole tree
  EXPECT_EQ(f.run(p).code, std::string("prepare:") + err::kProgramError);
  EXPECT_EQ(f.calls.size(), 1u);
}

TEST(SeqControl, RunToStepIgnoresTheLoopSetting) {
  Fixture f;
  expectDone(f.run(request(fourMoves(), 3, true, true, 0)));
  EXPECT_EQ(f.trace(), strs({"MOVEJ 4:D @50"}));
}

TEST(SeqControl, AFullRunCanStartAtALaterRow) {
  Fixture f;
  expectDone(f.run(request(fourMoves(), 2)));
  EXPECT_EQ(f.trace(), strs({"MOVEJ 3:C @50", "MOVEJ 4:D @50"}));
}

// ---- loops ---------------------------------------------------------------------------
TEST(SeqControl, LoopNTimes) {
  Fixture f;
  std::vector<std::string> texts;
  std::vector<int> iters;
  f.on_event = [&](const Event& e) {
    if (e.code == "step_dispatch" && e.text == "MOVEJ A") {
      texts.push_back(f.seq().progress().text);
      iters.push_back(f.seq().progress().loop_iter);
    }
  };
  expectDone(f.run(prog("main", {movej("A", {1, 0, 0, 0, 0, 0}), movej("B", {2, 0, 0, 0, 0, 0})}), true, 3));
  EXPECT_EQ(f.calls.size(), 6u);
  EXPECT_EQ(f.seqEvents("loop_restart"), strs({"loop_restart:pass 2/3", "loop_restart:pass 3/3"}));
  EXPECT_EQ(texts, strs({"Running...", "Loop 2...", "Loop 3..."}));
  EXPECT_EQ(iters, (std::vector<int>{0, 1, 2}));
  const seq::Progress p = f.seq().progress();
  EXPECT_TRUE(p.loop);
  EXPECT_EQ(p.loop_count, 3);
  EXPECT_EQ(p.loop_iter, 3);
}

TEST(SeqControl, LoopSettingsThatMeanOnePass) {
  for (const auto& [loop, count] : std::vector<std::pair<bool, int>>{{false, 0}, {false, 5}, {true, 1}}) {
    Fixture f;
    expectDone(f.run(fourMoves(), loop, count));
    EXPECT_EQ(f.calls.size(), 4u) << "loop " << loop << " count " << count;
    EXPECT_TRUE(f.seqEvents("loop_restart").empty());
  }
}

TEST(SeqControl, InfiniteLoopRunsUntilStop) {
  Fixture f;
  f.on_motion = [&](int n, const MotionCall&, motion::MotionContext& ctx) -> std::optional<motion::MotionResult> {
    if (n < 11) return std::nullopt;
    f.abort.set();
    return motion::abortCause(ctx.plc, ctx.pause);
  };
  expectStopped(f.run(fourMoves(), true, 0));
  EXPECT_EQ(f.calls.size(), 11u);
  EXPECT_EQ(f.seqEvents("loop_restart"), strs({"loop_restart:pass 2", "loop_restart:pass 3"}));
  EXPECT_EQ(f.seq().progress().loop_iter, 2);
}

TEST(SeqControl, LoopRestartsAtTheFirstRowEvenWhenTheRunStartedLater) {
  Fixture f;
  expectDone(f.run(request(fourMoves(), 2, false, true, 2)));
  EXPECT_EQ(f.trace(), strs({"MOVEJ 3:C @50", "MOVEJ 4:D @50", "MOVEJ 1:A @50", "MOVEJ 2:B @50", "MOVEJ 3:C @50",
                             "MOVEJ 4:D @50"}));
}

TEST(SeqControl, SetLoopDuringARunTakesEffectAtTheEndOfThePass) {
  {
    Fixture f;  // infinite -> switched off in pass 2
    f.on_motion = [&](int n, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
      if (n == 6) f.seq().setLoop(false, 0);
      return std::nullopt;
    };
    expectDone(f.run(fourMoves(), true, 0));
    EXPECT_EQ(f.calls.size(), 8u);
    EXPECT_FALSE(f.seq().progress().loop);
  }
  {
    Fixture f;  // off -> two passes asked for during the first
    f.on_motion = [&](int n, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
      if (n == 1) f.seq().setLoop(true, 2);
      return std::nullopt;
    };
    expectDone(f.run(fourMoves()));
    EXPECT_EQ(f.calls.size(), 8u);
    EXPECT_EQ(f.seq().progress().loop_count, 2);
  }
  {
    Fixture f;  // 5 passes -> lowered to 1 while pass 2 runs: that pass is the last
    f.on_motion = [&](int n, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
      if (n == 5) f.seq().setLoop(true, 1);
      return std::nullopt;
    };
    expectDone(f.run(fourMoves(), true, 5));
    EXPECT_EQ(f.calls.size(), 8u);
  }
}

TEST(SeqControl, SetLoopBeforeARunIsShownAndPrepareOverridesIt) {
  Fixture f;
  f.seq().setLoop(true, 7);
  EXPECT_TRUE(f.seq().progress().loop);
  EXPECT_EQ(f.seq().progress().loop_count, 7);
  f.seq().setLoop(true, -3);
  EXPECT_EQ(f.seq().progress().loop_count, 0);
  expectDone(f.run(fourMoves(), true, 2));  // the request carries the setting of the run
  EXPECT_EQ(f.calls.size(), 8u);
}

TEST(SeqControl, ALoopOfInstantRowsIsPaced) {
  Fixture f;
  const double t0 = f.clock.now();
  expectDone(f.run(prog("main", {setVar("S", 0, "+=", 1)}), true, 50));
  EXPECT_EQ(f.vars.get(0), 50);
  // 49 restarts; the first is free, each of the others waits out the 20 ms period
  EXPECT_NEAR(f.clock.now() - t0, 48 * seq::kLoopMinPeriodMs / 1000.0, 1e-9);
}

// ---- pause / resume ---------------------------------------------------------------------
TEST(SeqControl, PauseAndResumeNeedARun) {
  Fixture f;
  Status st = f.seq().pause();
  EXPECT_EQ(st.code, err::kBadState);
  EXPECT_EQ(st.message, "no program is running");
  st = f.seq().resume();
  EXPECT_EQ(st.code, err::kBadState);
  EXPECT_EQ(f.gate.pause_requests, 0);
  EXPECT_EQ(f.gate.resume_requests, 0);
  expectDone(f.run(fourMoves()));
  EXPECT_EQ(f.seq().pause().code, err::kBadState) << "the run is over";
}

TEST(SeqControl, PauseGoesToTheGateWithTheStepLabel) {
  Fixture f;
  f.programs["sub"] = prog("sub", {delay("SD", 100)});
  f.gate.hold_s = 2.0;
  Status paused = Status::Error("unset", "");
  Status resumed = Status::Error("unset", "");
  seq::Progress while_requested;
  f.on_event = [&](const Event& e) {
    if (e.code == "step_dispatch" && e.text == "DELAY SD") {
      paused = f.seq().pause();
      while_requested = f.seq().progress();
      resumed = f.seq().resume();
    }
  };
  expectDone(f.run(prog("main", {comment("c"), call("C1", "sub")})));
  EXPECT_TRUE(paused.ok());
  EXPECT_TRUE(resumed.ok());
  EXPECT_EQ(f.gate.pause_requests, 1);
  EXPECT_EQ(f.gate.resume_requests, 1);
  EXPECT_EQ(f.gate.requested_where, "2:C1 > 1:SD");
  EXPECT_TRUE(while_requested.pause.requested) << "Progress::pause is the gate's view";
  ASSERT_EQ(f.gate.held.size(), 1u);
  EXPECT_EQ(f.gate.held[0].kind, motion::StallKind::Local);
  EXPECT_EQ(f.gate.held[0].where, "2:C1 > 1:SD");
  EXPECT_FALSE(f.seq().progress().pause.requested);
}

TEST(SeqControl, PauseInTheMiddleOfADelayShiftsItsDeadline) {
  Fixture f;
  const double t0 = f.clock.now();
  f.gate.hold_s = 5.0;
  bool asked = false;
  f.clock.on_sleep = [&](double now) {
    if (!asked && now - t0 >= 0.2 - 1e-9) {
      asked = true;
      EXPECT_TRUE(f.seq().pause().ok());
    }
  };
  expectDone(f.run(prog("main", {delay("D1", 500), setOut("O", 1, true)})));
  ASSERT_EQ(f.gate.held.size(), 1u);
  EXPECT_NEAR(f.gate.held[0].at_s - t0, 0.2, 1e-9);
  EXPECT_EQ(f.gate.held[0].where, "1:D1");
  // the remaining 300 ms of the DELAY are still waited after the resume
  EXPECT_NEAR(f.clock.now() - t0, 5.5, 1e-9);
  EXPECT_EQ(f.plc.outputs.size(), 1u);
}

TEST(SeqControl, PauseInTheMiddleOfAWaitInShiftsItsTimeout) {
  Fixture f;
  const double t0 = f.clock.now();
  f.gate.hold_s = 30.0;  // far longer than the time-out
  bool asked = false;
  f.clock.on_sleep = [&](double now) {
    if (!asked && now - t0 >= 0.1 - 1e-9) {
      asked = true;
      EXPECT_TRUE(f.seq().pause().ok());
    }
    if (now - t0 >= 30.2 - 1e-9) f.plc.setInput(6, true);  // 200 ms of WAITING time
  };
  expectDone(f.run(prog("main", {waitIn("W1", 6, true, 250)})));
  EXPECT_NEAR(f.clock.now() - t0, 30.2, 1e-9);

  Fixture g;  // and the budget is not extended beyond the pause: it still times out
  const double g0 = g.clock.now();
  g.gate.hold_s = 30.0;
  bool g_asked = false;
  g.clock.on_sleep = [&](double now) {
    if (!g_asked && now - g0 >= 0.1 - 1e-9) {
      g_asked = true;
      EXPECT_TRUE(g.seq().pause().ok());
    }
  };
  expectError(g.run(prog("main", {waitIn("W1", 6, true, 250)})), err::kTimeout, "WAIT_IN: timeout waiting on X6");
  EXPECT_NEAR(g.clock.now() - g0, 30.25, 1e-9);
}

TEST(SeqControl, PauseDuringTheLoopPacingWait) {
  Fixture f;
  const double t0 = f.clock.now();
  f.gate.hold_s = 4.0;
  bool asked = false;
  f.clock.on_sleep = [&](double) {
    if (!asked) {
      asked = true;
      EXPECT_TRUE(f.seq().pause().ok());
    }
  };
  expectDone(f.run(prog("main", {setVar("S", 0, "+=", 1)}), true, 5));
  EXPECT_EQ(f.vars.get(0), 5);
  ASSERT_EQ(f.gate.held.size(), 1u);
  EXPECT_NEAR(f.clock.now() - t0, 4.0 + 3 * seq::kLoopMinPeriodMs / 1000.0, 1e-9);
}

TEST(SeqControl, PauseAtEveryKindOfStepThenResume) {
  const Baseline base = baselineOfAllKinds();
  ASSERT_EQ(base.rows.size(), kAllKindsRows);
  for (int k = 1; k <= static_cast<int>(kAllKindsRows); ++k) {
    SCOPED_TRACE("pause at row " + std::to_string(k) + " (" + base.rows[static_cast<size_t>(k - 1)] + ")");
    Fixture f;
    setupAllKinds(f);
    f.gate.hold_s = 7.0;
    const double t0 = f.clock.now();
    std::string label_at_pause;
    atRow(f, k, [&] {
      label_at_pause = f.seq().currentStepLabel();
      EXPECT_TRUE(f.seq().pause().ok());
    });
    expectDone(f.run(allKinds()));
    // the same program ran, only later: every deadline moved by the pause
    EXPECT_EQ(f.trace(), base.trace);
    EXPECT_EQ(f.seqEvents(), base.events);
    EXPECT_NEAR(f.clock.now() - t0, base.elapsed_s + 7.0, 1e-9);
    EXPECT_EQ(f.gate.requested_where, label_at_pause);
    ASSERT_EQ(f.gate.held.size(), 1u);
    const bool motion_row = isMotionRow(base.rows[static_cast<size_t>(k - 1)]);
    // a motion in flight is frozen by the hardware protocol (the motion job
    // stalls); everything else is a local hold of the sequencer
    EXPECT_EQ(f.gate.held[0].kind, motion_row ? motion::StallKind::Hardware : motion::StallKind::Local);
    EXPECT_FALSE(f.gate.held[0].where.empty());
    EXPECT_EQ(f.vars.get(0), 2);
    EXPECT_EQ(f.vars.get(1), 4);
  }
}

TEST(SeqControl, APauseThatFailsEndsTheRunAtEveryKindOfStep) {
  const Baseline base = baselineOfAllKinds();
  struct Case {
    ScriptGate::End end;
    const char* code;
    const char* message;
  };
  for (const Case& c : {Case{ScriptGate::End::Cancelled, err::kMotionFailed,
                             "pause cancelled by the PLC (stop) - program stopped"},
                        Case{ScriptGate::End::PlcLost, err::kPlcLost,
                             "PLC lost (no status while paused) - program stopped"}}) {
    for (int k = 1; k <= static_cast<int>(kAllKindsRows); ++k) {
      SCOPED_TRACE(std::string(c.code) + " at row " + std::to_string(k) + " (" + base.rows[static_cast<size_t>(k - 1)] + ")");
      Fixture f;
      setupAllKinds(f);
      f.gate.hold_s = 1.5;
      f.gate.end = c.end;
      atRow(f, k, [&] { EXPECT_TRUE(f.seq().pause().ok()); });
      expectError(f.run(allKinds()), c.code, c.message);
      EXPECT_EQ(f.dispatched().size(), static_cast<size_t>(k)) << "nothing is dispatched after the failed pause";
      EXPECT_EQ(f.gate.held.size(), 1u);
      EXPECT_FALSE(f.seq().running());
      EXPECT_FALSE(f.seq().progress().last_ok);
      EXPECT_EQ(f.seq().progress().last_result, c.message);
    }
  }
}

TEST(SeqControl, StopWhilePausedAtEveryKindOfStep) {
  const Baseline base = baselineOfAllKinds();
  for (int k = 1; k <= static_cast<int>(kAllKindsRows); ++k) {
    SCOPED_TRACE("row " + std::to_string(k) + " (" + base.rows[static_cast<size_t>(k - 1)] + ")");
    Fixture f;
    setupAllKinds(f);
    f.gate.hold_s = 3.0;
    f.gate.end = ScriptGate::End::Stop;  // the operator presses STOP instead of Resume
    atRow(f, k, [&] { EXPECT_TRUE(f.seq().pause().ok()); });
    expectStopped(f.run(allKinds()));
    EXPECT_EQ(f.dispatched().size(), static_cast<size_t>(k));
    EXPECT_EQ(f.gate.held.size(), 1u);
  }
}

// ---- stop ------------------------------------------------------------------------------------
TEST(SeqControl, StopAtEveryKindOfStep) {
  const Baseline base = baselineOfAllKinds();
  for (int k = 1; k <= static_cast<int>(kAllKindsRows); ++k) {
    SCOPED_TRACE("stop at row " + std::to_string(k) + " (" + base.rows[static_cast<size_t>(k - 1)] + ")");
    Fixture f;
    setupAllKinds(f);
    atRow(f, k, [&] { f.abort.set(); });
    expectStopped(f.run(allKinds()));
    EXPECT_EQ(f.dispatched().size(), static_cast<size_t>(k)) << "no row is dispatched after the stop";
    // the motions before row k ran, a motion AT row k was entered and returned at once
    size_t motions_upto = 0;
    for (int i = 0; i < k; ++i) motions_upto += isMotionRow(base.rows[static_cast<size_t>(i)]) ? 1 : 0;
    EXPECT_EQ(f.calls.size(), motions_upto);
    EXPECT_EQ(f.gate.resets, 2);
    const seq::Progress p = f.seq().progress();
    EXPECT_FALSE(p.running);
    EXPECT_EQ(p.state, SeqState::Idle);
    EXPECT_EQ(p.index, -1);
    EXPECT_TRUE(p.stack.empty());
    EXPECT_EQ(p.last_result, "stopped");
    EXPECT_TRUE(p.last_ok);
    EXPECT_EQ(f.seq().currentStepLabel(), "");
  }
}

TEST(SeqControl, StopInTheMiddleOfADelayAndAWaitIn) {
  for (const bool wait_in : {false, true}) {
    Fixture f;
    const double t0 = f.clock.now();
    f.clock.on_sleep = [&](double now) {
      if (now - t0 >= 0.3 - 1e-9) f.abort.set();
    };
    const store::Step s = wait_in ? waitIn("W", 2, true, 60000) : delay("D", 60000);
    expectStopped(f.run(prog("main", {s, setOut("O", 1, true)})));
    EXPECT_NEAR(f.clock.now() - t0, 0.3, 1e-9) << "seen at the next poll";
    EXPECT_TRUE(f.plc.outputs.empty());
  }
}

TEST(SeqControl, StopDuringAMotionAtEveryMotionKind) {
  for (int n = 1; n <= 3; ++n) {
    Fixture f;
    f.on_motion = [&](int i, const MotionCall&, motion::MotionContext& ctx) -> std::optional<motion::MotionResult> {
      if (i != n) return std::nullopt;
      f.abort.set();  // STOP while the axes move: the motion job returns "aborted"
      return motion::abortCause(ctx.plc, ctx.pause);
    };
    expectStopped(f.run(prog("main", {movej("P", {1, 2, 3, 4, 5, 6}), movel("L", {0.3, 0, 0.3}), bend("B", 0.3),
                                      setOut("O", 1, true)})));
    EXPECT_EQ(f.calls.size(), static_cast<size_t>(n));
    EXPECT_TRUE(f.plc.outputs.empty());
  }
}

TEST(SeqControl, AMotionThatFailsWhileStopIsPressedIsAStop) {
  Fixture f;  // STOP makes the CT block end as "stopped" in the PLC: the operator's stop wins
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    f.abort.set();
    return motion::MotionResult{motion::MotionOutcome::Failed, err::kMotionFailed, "MOVEL failed: CT block stopped (STOP latch active)"};
  };
  expectStopped(f.run(prog("main", {movel("L", {0.3, 0, 0.3})})));
}

TEST(SeqControl, AMotionReportingAbortedWithoutAStopStillEndsTheRun) {
  Fixture f;
  f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
    return motion::MotionResult{motion::MotionOutcome::Aborted, err::kAborted, "stopped"};
  };
  expectStopped(f.run(fourMoves()));
  EXPECT_EQ(f.calls.size(), 1u) << "after 'aborted' nothing is started again";
}

TEST(SeqControl, StopInsideNestedCallsDropsTheWholeStack) {
  Fixture f;
  f.programs["inner"] = prog("inner", {delay("ID", 60000)});
  f.programs["sub"] = prog("sub", {call("CI", "inner", 5)});
  const double t0 = f.clock.now();
  seq::Progress during;
  f.clock.on_sleep = [&](double now) {
    if (now - t0 >= 0.05 - 1e-9) {
      during = f.seq().progress();
      f.abort.set();
    }
  };
  expectStopped(f.run(prog("main", {call("C1", "sub", 3), setOut("O", 1, true)})));
  EXPECT_EQ(during.depth, 2);
  EXPECT_EQ(during.label, "1:C1 > 1:CI > 1:ID");
  EXPECT_EQ(f.seq().progress().depth, 0);
  EXPECT_TRUE(f.seq().progress().stack.empty());
  EXPECT_TRUE(f.seqEvents("call_return").empty());
  EXPECT_TRUE(f.plc.outputs.empty());
}

// ---- faults -------------------------------------------------------------------------------------
namespace {

struct Fault {
  const char* name;
  std::function<void(plc::StatusSnapshot&)> inject;
  const char* code;
  const char* message;
};
std::vector<Fault> faults() {
  return {
      {"estop", [](plc::StatusSnapshot& s) { s.flags.estop = true; }, err::kEstop, "E-STOP active - program aborted"},
      {"alarm", [](plc::StatusSnapshot& s) { s.alarm_code = 1234; }, err::kAlarm, "PLC alarm 1234 - program aborted"},
      {"watchdog", [](plc::StatusSnapshot& s) { s.flags.hb_trip = true; }, err::kWatchdog,
       "PLC watchdog tripped (heartbeat lost) - program aborted"},
      {"link lost", [](plc::StatusSnapshot& s) { s.link = plc::LinkState::Lost; }, err::kPlcLost, "PLC lost"},
  };
}

}  // namespace

TEST(SeqControl, FaultAtEveryKindOfStep) {
  const Baseline base = baselineOfAllKinds();
  for (const Fault& fault : faults()) {
    for (int k = 1; k <= static_cast<int>(kAllKindsRows); ++k) {
      SCOPED_TRACE(std::string(fault.name) + " at row " + std::to_string(k) + " (" + base.rows[static_cast<size_t>(k - 1)] + ")");
      Fixture f;
      setupAllKinds(f);
      atRow(f, k, [&] { f.plc.edit(fault.inject); });
      expectError(f.run(allKinds()), fault.code, fault.message);
      EXPECT_EQ(f.dispatched().size(), static_cast<size_t>(k)) << "nothing is dispatched after the fault";
      EXPECT_FALSE(f.seq().running());
      EXPECT_FALSE(f.seq().progress().last_ok);
      EXPECT_EQ(f.seq().progress().text, fault.message);
      EXPECT_EQ(f.plc.stops, 0) << "the sequencer itself sends no STOP: the main loop does";
    }
  }
}

TEST(SeqControl, FaultInTheMiddleOfADelayAWaitInAndAMotion) {
  for (const Fault& fault : faults()) {
    for (const char* kind : {"delay", "wait_in", "movej", "movel", "bend"}) {
      SCOPED_TRACE(std::string(fault.name) + " during " + kind);
      Fixture f;
      const double t0 = f.clock.now();
      const std::string what = kind;
      store::Step s = what == "delay"     ? delay("D", 60000)
                      : what == "wait_in" ? waitIn("W", 2, true, 60000)
                      : what == "movej"   ? movej("P", {1, 2, 3, 4, 5, 6})
                      : what == "movel"   ? movel("L", {0.3, 0, 0.3})
                                          : bend("B", 0.3);
      f.clock.on_sleep = [&](double now) {
        if (now - t0 >= 0.2 - 1e-9) f.plc.edit(fault.inject);
      };
      f.on_motion = [&](int, const MotionCall&, motion::MotionContext& ctx) -> std::optional<motion::MotionResult> {
        f.clock.advance(0.2);
        f.plc.edit(fault.inject);  // the fault comes while the axes move ...
        return motion::abortCause(ctx.plc, ctx.pause);  // ... and the motion job reports it (bare text)
      };
      expectError(f.run(prog("main", {s, setOut("O", 1, true)})), fault.code, fault.message);
      EXPECT_NEAR(f.clock.now() - t0, 0.2, 1e-9);
      EXPECT_TRUE(f.plc.outputs.empty());
    }
  }
}

TEST(SeqControl, AFaultReportedByTheMotionKeepsItsFinishTextWhenTheFlagIsGoneAgain) {
  struct Case {
    const char* code;
    const char* bare;
    const char* finish;
  };
  for (const Case& c : {Case{err::kEstop, "E-STOP active", "E-STOP active - program aborted"},
                        Case{err::kAlarm, "PLC alarm 77", "PLC alarm 77 - program aborted"},
                        Case{err::kWatchdog, "PLC watchdog tripped (heartbeat lost)",
                             "PLC watchdog tripped (heartbeat lost) - program aborted"},
                        Case{err::kPlcLost, "PLC lost", "PLC lost"},
                        // not a bare fault text: a refusal that names the E-stop is passed on as it is
                        Case{err::kEstop, "MOVEJ refused: E-STOP active - release it, then Reset",
                             "MOVEJ refused: E-STOP active - release it, then Reset"}}) {
    Fixture f;
    f.on_motion = [&](int, const MotionCall&, motion::MotionContext&) -> std::optional<motion::MotionResult> {
      return motion::MotionResult{motion::MotionOutcome::Failed, c.code, c.bare};
    };
    expectError(f.run(fourMoves()), c.code, c.finish);
    EXPECT_EQ(f.calls.size(), 1u);
  }
}

TEST(SeqControl, ResultPrecedence) {
  {
    Fixture f;  // 1. link lost beats everything
    f.clock.on_sleep = [&](double) {
      f.plc.edit([](plc::StatusSnapshot& s) {
        s.link = plc::LinkState::Lost;
        s.flags.estop = true;
        s.alarm_code = 9;
      });
      f.abort.set();
    };
    expectError(f.run(prog("main", {delay("D", 1000)})), err::kPlcLost, "PLC lost");
  }
  {
    Fixture f;  // 2. E-stop before alarm before watchdog
    f.clock.on_sleep = [&](double) {
      f.plc.edit([](plc::StatusSnapshot& s) {
        s.flags.estop = true;
        s.alarm_code = 9;
        s.flags.hb_trip = true;
      });
    };
    expectError(f.run(prog("main", {delay("D", 1000)})), err::kEstop, "E-STOP active - program aborted");
  }
  {
    Fixture f;
    f.clock.on_sleep = [&](double) {
      f.plc.edit([](plc::StatusSnapshot& s) {
        s.alarm_code = 9;
        s.flags.hb_trip = true;
      });
    };
    expectError(f.run(prog("main", {delay("D", 1000)})), err::kAlarm, "PLC alarm 9 - program aborted");
  }
  {
    Fixture f;  // a fault beats the abort flag: the main loop sets it on FAULT entry
    f.clock.on_sleep = [&](double) {
      f.abort.set();
      f.plc.edit([](plc::StatusSnapshot& s) { s.flags.hb_trip = true; });
    };
    expectError(f.run(prog("main", {delay("D", 1000)})), err::kWatchdog,
                "PLC watchdog tripped (heartbeat lost) - program aborted");
  }
  {
    Fixture f;  // 4. an abort flag that is set when a pause point is reached is a plain stop
    f.gate.end = ScriptGate::End::Cancelled;
    f.gate.on_stall = [&](int n, motion::StallKind, const std::string&) {
      if (n == 2) {
        f.gate.requestPause("x");
        f.abort.set();
      }
    };
    expectStopped(f.run(prog("main", {delay("D", 1000)})));
  }
  {
    Fixture f;  // 3. a failed pause beats the abort flag (which the CT hook sets itself)
    f.gate.end = ScriptGate::End::Cancelled;
    f.on_motion = [&](int, const MotionCall&, motion::MotionContext& ctx) -> std::optional<motion::MotionResult> {
      f.gate.requestPause("1:L");
      // the CT stream hook: a cancelled pause SETS the abort flag
      auto hook = ctx.pause->ctStreamHook(ctx.abort);
      hook(plc::CtPhase::Drip, true);
      EXPECT_TRUE(ctx.abort.isSet());
      return motion::abortCause(ctx.plc, ctx.pause);
    };
    expectError(f.run(prog("main", {movel("L", {0.3, 0, 0.3}), setOut("O", 1, true)})), err::kMotionFailed,
                "pause cancelled by the PLC (stop) - program stopped");
    EXPECT_TRUE(f.plc.outputs.empty());
  }
  {
    Fixture f;  // a PLC fault beats a failed pause: the link went down WHILE paused
    f.gate.end = ScriptGate::End::PlcLost;
    f.gate.hold_s = 3.0;
    f.gate.on_stall = [&](int n, motion::StallKind, const std::string&) {
      if (n == 2) {
        f.gate.requestPause("x");
        f.plc.edit([](plc::StatusSnapshot& s) { s.link = plc::LinkState::Lost; });
      }
    };
    expectError(f.run(prog("main", {delay("D", 1000)})), err::kPlcLost, "PLC lost");
    EXPECT_EQ(f.gate.held.size(), 1u);
  }
}

TEST(SeqControl, AFaultThatIsAlreadyThereEndsTheRunBeforeTheFirstRow) {
  Fixture f;  // prepare() does not look at alarms (reference _ready_to_run); the first poll does
  f.plc.snap.flags.estop = true;
  expectError(f.run(fourMoves()), err::kEstop, "E-STOP active - program aborted");
  EXPECT_TRUE(f.calls.empty());
  EXPECT_TRUE(f.events.empty());
}

TEST(SeqControl, MonitorOnlyFlagsAreNotFaults) {
  Fixture f;  // without the protocol marker the status bits are not believed
  f.plc.snap.monitor_only = true;
  f.plc.snap.flags.estop = true;
  expectDone(f.run(prog("main", {delay("D", 20), setVar("S", 0, "=", 1)})));
}

// ---- determinism -------------------------------------------------------------------------------
TEST(SeqControl, TwoRunsWithTheFakeClockAreIdentical) {
  const Baseline a = baselineOfAllKinds();
  const Baseline b = baselineOfAllKinds();
  EXPECT_EQ(a.rows, b.rows);
  EXPECT_EQ(a.trace, b.trace);
  EXPECT_EQ(a.events, b.events);
  EXPECT_EQ(a.elapsed_s, b.elapsed_s) << "bit for bit";

  // and one sequencer runs the same program twice the same way
  Fixture f;
  setupAllKinds(f);
  const double t0 = f.clock.now();
  expectDone(f.run(allKinds()));
  const double t1 = f.clock.now();
  const std::vector<std::string> first = f.seqEvents();
  f.events.clear();
  f.vars.values = {};
  f.plc.setInput(3, false);
  f.plc.io_reads = 0;
  expectDone(f.run(allKinds()));
  EXPECT_EQ(f.seqEvents(), first);
  EXPECT_NEAR(f.clock.now() - t1, t1 - t0, 1e-9);
}

TEST(SeqControl, ElapsedTimeAndStateOfTheProgressFollowTheFakeClock) {
  Fixture f;
  std::vector<double> elapsed;
  f.on_event = [&](const Event& e) {
    if (e.code == "step_dispatch") elapsed.push_back(f.seq().progress().elapsed_s);
  };
  expectDone(f.run(prog("main", {delay("D1", 100), movej("P", {1, 2, 3, 4, 5, 6}), delay("D2", 30), comment("end")})));
  ASSERT_EQ(elapsed.size(), 4u);
  EXPECT_NEAR(elapsed[0], 0.0, 1e-9);
  EXPECT_NEAR(elapsed[1], 0.1, 1e-9);
  EXPECT_NEAR(elapsed[2], 0.6, 1e-9);
  EXPECT_NEAR(elapsed[3], 0.63, 1e-9);
  EXPECT_NEAR(f.seq().progress().elapsed_s, 0.63, 1e-9) << "kept after the run";
}

// ---- real threads, real clock --------------------------------------------------------------------
namespace {

template <class Pred>
bool waitFor(Pred pred, int timeout_ms = 3000) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return pred();
}
double msSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace

TEST(SeqThreaded, PauseResumeStopFromAnotherThread) {
  Fixture f;
  BlockingGate gate;
  f.custom_gate = &gate;
  f.real_clock = true;
  ASSERT_TRUE(f.seq().prepare(request(prog("main", {delay("D1", 30), movej("P", {1, 2, 3, 4, 5, 6}), delay("D2", 600000),
                                                    setOut("O", 1, true)})))
                  .ok());
  seq::RunResult result;
  std::thread worker([&] { result = f.seq().run(f.abort); });

  ASSERT_TRUE(waitFor([&] { return f.seq().progress().state == SeqState::Delay && f.seq().progress().index == 2; }));
  EXPECT_TRUE(f.seq().running());
  EXPECT_EQ(f.seq().currentStepLabel(), "3:D2");

  auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(f.seq().pause().ok());
  ASSERT_TRUE(waitFor([&] { return gate.holding(); }));
  const double pause_ms = msSince(t0);
  EXPECT_LT(pause_ms, 200.0);
  EXPECT_EQ(gate.where(), "3:D2");
  seq::Progress p = f.seq().progress();
  EXPECT_TRUE(p.running);
  EXPECT_TRUE(p.pause.requested);
  EXPECT_EQ(p.pause.phase, motion::PausePhase::Paused);
  EXPECT_EQ(p.state, SeqState::Delay) << "paused inside the DELAY";

  ASSERT_TRUE(f.seq().resume().ok());
  ASSERT_TRUE(waitFor([&] { return !f.seq().progress().pause.requested; }));
  EXPECT_TRUE(f.seq().running());

  t0 = std::chrono::steady_clock::now();
  f.abort.set();
  worker.join();
  const double stop_ms = msSince(t0);
  EXPECT_LT(stop_ms, 200.0) << "a DELAY sees the stop within one poll";
  EXPECT_EQ(result.outcome, RunOutcome::Stopped);
  EXPECT_EQ(result.message, "stopped");
  EXPECT_TRUE(f.plc.outputs.empty());
  EXPECT_FALSE(f.seq().running());
  std::printf("[ measure  ] pause request -> worker holding: %.2f ms; STOP -> run() returned: %.2f ms (DELAY poll %d ms)\n",
              pause_ms, stop_ms, seq::kDelayPollMs);
}

TEST(SeqThreaded, StopWhilePausedReleasesTheWorker) {
  Fixture f;
  BlockingGate gate;
  f.custom_gate = &gate;
  f.real_clock = true;
  ASSERT_TRUE(f.seq().prepare(request(prog("main", {waitIn("W", 5, true, 600000)}))).ok());
  seq::RunResult result;
  std::thread worker([&] { result = f.seq().run(f.abort); });
  ASSERT_TRUE(waitFor([&] { return f.seq().progress().state == SeqState::WaitIn; }));
  ASSERT_TRUE(f.seq().pause().ok());
  ASSERT_TRUE(waitFor([&] { return gate.holding(); }));
  f.abort.set();
  worker.join();
  EXPECT_EQ(result.outcome, RunOutcome::Stopped);
  EXPECT_FALSE(gate.pauseRequested()) << "the gate is reset at the end of the run";
}

TEST(SeqThreaded, RealClockDelayTakesItsTime) {
  Fixture f;
  f.real_clock = true;
  const auto t0 = std::chrono::steady_clock::now();
  const seq::RunResult r = f.run(prog("main", {delay("D", 120)}));
  const double ms = msSince(t0);
  EXPECT_EQ(r.message, "done");
  EXPECT_GE(ms, 119.0);
  EXPECT_LT(ms, 250.0);
  std::printf("[ measure  ] DELAY 120 ms on the steady clock took %.2f ms\n", ms);
}

TEST(SeqThreaded, ProgressIsReadableFromOtherThreadsWhileTheProgramRuns) {
  Fixture f;
  BlockingGate gate;  // thread-safe, unlike the scripted gate
  f.custom_gate = &gate;
  f.motion_time_s = 0.0;
  f.programs["sub"] = prog("sub", {setVar("SV", 1, "+=", 1), movej("S", {1, 1, 1, 1, 1, 1}), comment("c")});
  ASSERT_TRUE(f.seq().prepare(request(prog("main", {setVar("S0", 0, "+=", 1), call("C", "sub", 3), movel("L", {0.2, 0.1, 0.3}),
                                                    setOut("O", 1, true)}),
                                      0, false, true, 400))
                  .ok());
  std::atomic<bool> done{false};
  std::atomic<long> reads{0};
  std::atomic<int> bad{0};
  std::vector<std::thread> readers;
  for (int t = 0; t < 3; ++t) {
    readers.emplace_back([&] {
      while (!done.load()) {
        const seq::Progress p = f.seq().progress();
        const std::string label = f.seq().currentStepLabel();
        // a snapshot is consistent in itself
        if (p.running && (static_cast<int>(p.stack.size()) != p.depth + 1 || p.index < 0)) ++bad;
        if (!p.running && (!p.stack.empty() || p.index != -1)) ++bad;
        (void)f.seq().running();
        f.seq().setLoop(true, 400);
        ++reads;
        (void)label;
      }
    });
  }
  const auto t0 = std::chrono::steady_clock::now();
  const seq::RunResult r = f.seq().run(f.abort);
  const double ms = msSince(t0);
  done.store(true);
  for (auto& t : readers) t.join();
  EXPECT_EQ(r.message, "done");
  EXPECT_EQ(bad.load(), 0);
  EXPECT_EQ(f.vars.get(0), 400);
  EXPECT_EQ(f.vars.get(1), 1200);
  EXPECT_EQ(f.calls.size(), 1600u);
  const size_t rows = f.dispatched().size();
  EXPECT_EQ(rows, 400u * 13u);
  std::printf("[ measure  ] %zu rows (400 passes, CALL x3) in %.1f ms = %.1f us per row, %ld progress() reads meanwhile\n",
              rows, ms, 1000.0 * ms / static_cast<double>(rows), reads.load());
}
