// seq/sequencer.cpp - the program sequencer.
//
// Port of the execution engine of gui/program_ui.py (ProgramPanel._start_run,
// _tick, _dispatch, _advance, _pop_frame, _resolve_joints,
// _resolve_movel_target, _finish, current_step_label) as straight blocking
// code on the motion worker thread (OPEN_ISSUES B8). Everything it needs from
// the rest of the core comes through SequencerDeps.
//
// LOCKS
//   mu_      the published state: the staged run, `running`, the loop setting
//            and the Progress snapshot. Held only for copies / assignments -
//            never across a deps callback, an event, a motion or a sleep.
//   ctl_mu_  serialises pause() / resume() against the start and the end of a
//            run, so that a pause request can neither be lost by the reset of
//            the gate at the start nor survive the reset at the end. Never
//            taken by progress() / currentStepLabel() / running() (an event
//            sink may call those from inside PauseGate::requestPause).
//   Order: ctl_mu_ before mu_.
//
// The worker's own state (call stack, loop counter, ...) is touched by run()
// only and needs no lock.
#include "robot_mitsu_core/seq/sequencer.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <limits>
#include <map>
#include <mutex>
#include <thread>
#include <utility>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"

namespace rmc::seq {

namespace {

using motion::MotionOutcome;
using motion::MotionResult;
using store::Step;
using store::StepType;

constexpr const char* kArrow = " \xE2\x86\x92 ";  // " → " (U+2192), as in the reference's texts
constexpr const char* kTimes = "\xC3\x97";        // "×" (U+00D7)

constexpr double kDelayPollS = kDelayPollMs / 1000.0;
constexpr double kWaitInPollS = kWaitInPollMs / 1000.0;
constexpr double kLoopMinPeriodS = kLoopMinPeriodMs / 1000.0;

const char* const kUnsavedName = "(unsaved)";

std::string varName(int index) { return "D" + std::to_string(index); }  // gui/variables.py VAR_NAMES
int clampVarIndex(int index) { return std::max(0, std::min(store::kVarCount - 1, index)); }
const char* onOff(bool on) { return on ? "ON" : "OFF"; }

/// LABEL name -> row (ProgramPanel._mk_labels). A name used twice: the LAST
/// row wins, as in the reference's dict comprehension.
std::map<std::string, int> makeLabels(const std::vector<Step>& steps) {
  std::map<std::string, int> labels;
  for (int i = 0; i < static_cast<int>(steps.size()); ++i)
    if (steps[i].type == StepType::Label && !steps[i].target.empty()) labels[steps[i].target] = i;
  return labels;
}

/// true when `m` is one of the bare rule-2 texts of motion::abortCause() -
/// the sequencer's finish text is that text plus " - program aborted".
bool isBareFaultText(const MotionResult& m) {
  if (m.code == err::kEstop) return m.message == "E-STOP active";
  if (m.code == err::kWatchdog) return m.message == "PLC watchdog tripped (heartbeat lost)";
  if (m.code == err::kAlarm) {
    const std::string prefix = "PLC alarm ";
    if (m.message.compare(0, prefix.size(), prefix) != 0 || m.message.size() == prefix.size()) return false;
    return m.message.find_first_not_of("-0123456789", prefix.size()) == std::string::npos;
  }
  return false;
}

RunResult makeError(std::string code, std::string message) {
  return RunResult{RunOutcome::Error, std::move(code), std::move(message)};
}
RunResult programError(std::string message) { return makeError(err::kProgramError, std::move(message)); }
RunResult stoppedResult() { return RunResult{RunOutcome::Stopped, err::kAborted, "stopped"}; }
RunResult doneResult() { return RunResult{RunOutcome::Done, "", "done"}; }

/// A run that passed prepare(): the program copy and every program its CALLs
/// can reach.
struct Staged {
  RunRequest request;
  SubPrograms subs;
};

/// One level of the CALL stack while running. levels[0] is the open program.
struct CallLevel {
  std::string name;                      ///< program name; "" = the unsaved open program
  const std::vector<Step>* steps{nullptr};
  std::map<std::string, int> labels;     ///< labels are local to each program
  int idx{0};                            ///< row in flight (levels below the top: their CALL line)
  int pass{0};                           ///< CALL repeat pass, 1-based; 0 for the open program
  int repeat{0};                         ///< CALL repeat total; 0 for the open program
  std::string call_name;                 ///< name of the CALL step that entered this level
};

using Flow = std::optional<RunResult>;  ///< result of one sequencer action: nullopt = carry on

}  // namespace

struct Sequencer::Impl {
  Impl(SequencerDeps d, SequencerClock c) : deps(std::move(d)), clock(std::move(c)) {}

  SequencerDeps deps;
  SequencerClock clock;

  std::mutex ctl_mu;
  mutable std::mutex mu;
  // ---- guarded by mu ----
  std::optional<Staged> staged;
  bool running{false};
  bool loop{false};
  int loop_count{0};
  Progress prog;        ///< everything but `pause` and `elapsed_s` (filled by progress())
  double t0_s{0.0};     ///< clock time of the run start
  double final_elapsed_s{0.0};

  // ---- worker only (valid inside run()) ----
  Staged job;
  AbortFlag abort;
  std::vector<CallLevel> levels;
  bool single{false};
  int loop_iter{0};
  double last_back_s{0.0};  ///< clock time of the last backward transfer (loop pacing)
  int instant_rows{0};      ///< rows / level changes since the worker last waited (kInstantRowBurst)
  std::string label;        ///< current_step_label() of the step in flight

  // ---- clock ----------------------------------------------------------------
  double now() const { return clock.now_s ? clock.now_s() : steadyNowS(); }
  void sleepS(double seconds) {
    if (seconds <= 0.0) return;
    instant_rows = 0;
    if (clock.sleep_ms) {
      clock.sleep_ms(seconds * 1000.0);
    } else {
      std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
    }
  }

  // ---- events (no lock held) ---------------------------------------------------
  void emit(rmc::Level level, const char* code, std::string text) const {
    if (!deps.events) return;
    deps.events(Event{level, "seq", code, std::move(text)});
  }

  // ---- published state -----------------------------------------------------------
  static std::string displayName(const CallLevel& lv) { return lv.name.empty() ? kUnsavedName : lv.name; }

  /// current_step_label(): "<row>:<name>" joined over the CALL path, "" when
  /// the current level has run off its end.
  std::string computeLabel() const {
    const CallLevel& cur = levels.back();
    if (cur.idx < 0 || cur.idx >= static_cast<int>(cur.steps->size())) return "";
    std::string out;
    for (const CallLevel& lv : levels) {
      if (!out.empty()) out += " > ";
      out += std::to_string(lv.idx + 1) + ":" + (*lv.steps)[static_cast<size_t>(lv.idx)].name;
    }
    return out;
  }

  /// Publish where the run is (row, label, CALL stack) with `state`; `text`
  /// replaces the status line when given. Resets the per-step retry counters.
  void publishPosition(SeqState state, const std::string* text = nullptr) {
    std::string lbl = computeLabel();
    std::vector<StackFrame> stack = computeStack();
    {
      std::lock_guard<std::mutex> lock(mu);
      fillPosition(state, lbl, std::move(stack));
      if (text != nullptr) prog.text = *text;
    }
    label = std::move(lbl);
  }
  std::vector<StackFrame> computeStack() const {
    std::vector<StackFrame> stack;
    stack.reserve(levels.size());
    for (const CallLevel& lv : levels) stack.push_back(StackFrame{lv.name, lv.idx, lv.pass, lv.repeat});
    return stack;
  }
  /// The position fields of `prog`; the caller holds `mu`.
  void fillPosition(SeqState state, const std::string& lbl, std::vector<StackFrame> stack) {
    const CallLevel& cur = levels.back();
    const CallLevel& top = levels.front();
    const bool in_range = cur.idx >= 0 && cur.idx < static_cast<int>(cur.steps->size());
    const Step* step = in_range ? &(*cur.steps)[static_cast<size_t>(cur.idx)] : nullptr;
    prog.state = state;
    prog.index = (top.idx >= 0 && top.idx < static_cast<int>(top.steps->size())) ? top.idx : -1;
    prog.label = lbl;
    prog.step_type = step != nullptr ? store::stepTypeName(step->type) : "";
    prog.step_name = step != nullptr ? step->name : "";
    prog.stack = std::move(stack);
    prog.depth = static_cast<int>(levels.size()) - 1;
    prog.frame_name = displayName(cur);
    prog.call_pass = cur.pass;
    prog.call_repeat = cur.repeat;
    prog.loop_iter = loop_iter;
    prog.ct_retry = 0;
    prog.plan_retry = 0;
  }

  void setStateText(SeqState state, const std::string& text) {
    std::lock_guard<std::mutex> lock(mu);
    prog.state = state;
    prog.text = text;
  }
  void setText(const std::string& text) {
    std::lock_guard<std::mutex> lock(mu);
    prog.text = text;
  }

  // ---- why a run ends ----------------------------------------------------------------
  /// THE precedence (sequencer.hpp RUN CONTROL): link lost, E-stop / alarm /
  /// watchdog, a failed pause, then the abort flag. nullopt = keep running.
  Flow endCause() const {
    const MotionResult cause = motion::abortCause(deps.plc, &deps.pause);
    if (cause.outcome == MotionOutcome::Failed) {
      std::string text = cause.message;
      if (isBareFaultText(cause)) text += " - program aborted";
      return makeError(cause.code.empty() ? std::string(err::kMotionFailed) : cause.code, std::move(text));
    }
    if (abort.isSet()) return stoppedResult();
    return std::nullopt;
  }

  /// A local pause point: blocks while the run is paused. `shift_s` (may be
  /// nullptr) is a running deadline that moves by the paused time.
  Flow stallLocal(double* shift_s) {
    const motion::StallResult stalled = deps.pause.stall(motion::StallKind::Local, abort, label.c_str());
    if (shift_s != nullptr) *shift_s += stalled.stalled_s;
    if (stalled.proceed()) return std::nullopt;
    if (Flow end = endCause()) return end;
    if (stalled.outcome == motion::StallOutcome::Aborted) return stoppedResult();
    return makeError(stalled.outcome == motion::StallOutcome::PlcLost ? err::kPlcLost : err::kMotionFailed,
                     stalled.message.empty() ? std::string("pause failed - program stopped") : stalled.message);
  }

  /// Wait until the clock reaches `deadline_s` (which pauses push back),
  /// polling at least every `poll_s` for the reasons a run ends.
  Flow waitUntil(double& deadline_s, double poll_s) {
    for (;;) {
      if (Flow end = endCause()) return end;
      if (Flow end = stallLocal(&deadline_s)) return end;
      const double left = deadline_s - now();
      if (left <= 0.0) return std::nullopt;
      sleepS(std::min(poll_s, left));
    }
  }

  /// Loop pacing: a backward transfer of control is made at most once per
  /// kLoopMinPeriodMs (see the constant).
  Flow paceBackward() {
    double deadline = last_back_s + kLoopMinPeriodS;
    Flow end = waitUntil(deadline, kLoopMinPeriodS);
    last_back_s = now();
    return end;
  }

  /// A long run of rows that take no time (a hostile or generated program:
  /// thousands of COMMENT / SET_VAR rows, CALLs fanning out over five levels)
  /// must not hold a CPU core without ever yielding: after kInstantRowBurst
  /// of them the worker waits one loop period (pausable, abortable).
  Flow yieldAfterBurst() {
    if (++instant_rows < kInstantRowBurst) return std::nullopt;
    double deadline = now() + kLoopMinPeriodS;
    Flow end = waitUntil(deadline, kLoopMinPeriodS);
    instant_rows = 0;
    return end;
  }

  // ---- control flow ----------------------------------------------------------------------
  /// _advance(): run-to-step ends after ONE step of the open program (a CALL
  /// is one step: inside it the rows advance normally).
  Flow advance() {
    if (single && levels.size() == 1) return doneResult();
    ++levels.back().idx;
    return std::nullopt;
  }

  Flow jumpTo(const Step& s, const char* what) {
    CallLevel& cur = levels.back();
    const auto it = cur.labels.find(s.target);
    if (it == cur.labels.end()) return programError(std::string(what) + ": label '" + s.target + "' not found");
    // run-to-step executes ONLY this row: the jump is its whole effect (the
    // reference went on to the LABEL row, a no-op, and finished there)
    if (single && levels.size() == 1) return doneResult();
    const bool backward = it->second <= cur.idx;
    cur.idx = it->second;
    return backward ? paceBackward() : std::nullopt;
  }

  /// _pop_frame(): end of a sub-program - the next pass, or back to the
  /// caller and on to the row after its CALL.
  Flow popLevel() {
    CallLevel& top = levels.back();
    if (top.pass < top.repeat) {
      ++top.pass;
      top.idx = 0;
      // (the reference printed "<done + 1>/<repeat>" with `done` already
      // counting the pass that starts - one too many; this is the pass number)
      const std::string text =
          "CALL " + top.name + " " + std::to_string(top.pass) + "/" + std::to_string(top.repeat) + "...";
      publishPosition(SeqState::Next, &text);
      return paceBackward();
    }
    const std::string call_name = top.call_name;
    levels.pop_back();
    emit(rmc::Level::Info, "call_return", call_name + kArrow + displayName(levels.back()));
    publishPosition(SeqState::Next);
    return advance();
  }

  /// End of the open program: another pass when the loop setting (read NOW)
  /// asks for one, else done.
  Flow endOfProgram() {
    if (single) return doneResult();
    if (loop_iter < std::numeric_limits<int>::max() - 1) ++loop_iter;  // an endless loop must not overflow
    bool enabled = false;
    int want = 0;
    {
      std::lock_guard<std::mutex> lock(mu);
      enabled = loop;
      want = loop_count;
      prog.loop_iter = loop_iter;
    }
    if (!enabled || (want != 0 && loop_iter >= want)) return doneResult();
    levels.front().idx = 0;
    const std::string text = "Loop " + std::to_string(loop_iter + 1) + "...";
    publishPosition(SeqState::Next, &text);
    emit(rmc::Level::Info, "loop_restart",
         "pass " + std::to_string(loop_iter + 1) + (want != 0 ? "/" + std::to_string(want) : std::string()));
    return paceBackward();
  }

  // ---- steps ----------------------------------------------------------------------------------
  std::string rowPrefix() const { return std::to_string(levels.back().idx + 1) + ": "; }

  /// set C: an X / Y index outside 0-15 stops the run with a message.
  static Flow checkIoIndex(const Step& s, const char* device) {
    if (s.io_index >= 0 && s.io_index <= 15) return std::nullopt;
    return programError(std::string(store::stepTypeName(s.type)) + " " + s.name + ": " + device + " index " +
                        std::to_string(s.io_index) + " is outside 0-15");
  }

  /// How a motion step that did not end "Done" ends the run.
  Flow motionEnd(const MotionResult& m) const {
    // a fault / failed pause / STOP that is in force now decides, whatever
    // the motion function itself reported (one precedence for everybody)
    if (Flow end = endCause()) return end;
    if (m.outcome == MotionOutcome::Aborted) return stoppedResult();
    std::string text = m.message.empty() ? std::string("motion failed") : m.message;
    if (isBareFaultText(m)) text += " - program aborted";
    return makeError(m.code.empty() ? std::string(err::kMotionFailed) : m.code, std::move(text));
  }

  motion::MotionContext makeContext(SeqState base, const std::string& text) {
    instant_rows = 0;  // a motion step: the worker blocks in the motion function
    motion::MotionContext ctx{deps.plc, deps.planner, deps.pose, abort, &deps.pause,
                              deps.events, deps.path, label, {}};
    // the retry ladder's phases -> Progress (worker thread)
    ctx.on_phase = [this, base, text](const motion::PhaseInfo& info) {
      SeqState state = base;
      if (info.phase == motion::MotionPhase::Backoff) state = SeqState::Backoff;
      if (info.phase == motion::MotionPhase::Settle) state = SeqState::Settle;
      if (info.phase == motion::MotionPhase::Rehome) state = SeqState::Rehome;
      std::lock_guard<std::mutex> lock(mu);
      prog.state = state;
      prog.ct_retry = info.ct_retry;
      prog.plan_retry = info.plan_retry;
      prog.text = info.text.empty() ? text : text + ": " + info.text;
    };
    return ctx;
  }

  Flow stepMoveJ(const Step& s) {
    const char* type = store::stepTypeName(s.type);  // "MOVEJ" / "HOME"
    Joints6 joints_rad = s.joints_rad;
    if (!s.point_ref.empty()) {
      const std::optional<store::Point> pt = deps.point(s.point_ref);
      if (!pt) return programError("MOVEJ: global point '" + s.point_ref + "' not in the registry");
      joints_rad = pt->joints_rad;
    }
    const std::string text = rowPrefix() + type + " " + s.name;
    setStateText(SeqState::MoveJ, text);
    motion::MotionContext ctx = makeContext(SeqState::MoveJ, text);
    motion::MoveJointsOptions options;
    options.what = type;
    const MotionResult m = deps.ops.moveJoints(ctx, radToDeg(joints_rad), std::clamp(s.speed_pct, 1, 100), options);
    return m.ok() ? advance() : motionEnd(m);
  }

  Flow stepMoveL(const Step& s) {
    const std::string text = rowPrefix() + "MOVEL " + s.name;
    motion::MotionContext ctx = makeContext(SeqState::MoveL, text);
    Pose base;
    if (s.point_ref == store::kLastRef) {
      // a RELATIVE move: the offset continues from where the robot is now
      const Result<Pose> tip = deps.ops.tipPose(ctx);
      if (!tip.ok()) {
        if (Flow end = endCause()) return end;
        std::string why = std::string("MOVEL: no current pose (TF) yet for ") + store::kLastRef;
        if (!tip.message().empty()) why += " (" + tip.message() + ")";
        return makeError(tip.code().empty() ? std::string(err::kNoPose) : tip.code(), std::move(why));
      }
      base = tip.value();
    } else if (!s.point_ref.empty()) {
      const std::optional<store::Point> pt = deps.point(s.point_ref);
      if (!pt) return programError("MOVEL: global point '" + s.point_ref + "' not in the registry");
      base = makePose(pt->pos_m, pt->euler_rad);
    } else {
      base = makePose(s.pos_m, s.euler_rad);
    }
    const Pose target =
        applyOffset(base, s.off_pos_m, s.off_rot_rad, s.off_frame == "tool" ? Frame::Tool : Frame::World);
    setStateText(SeqState::MoveL, text);
    const MotionResult m = deps.ops.moveLinear(ctx, target, std::clamp(s.speed_pct, 1, 100), deps.ladder);
    return m.ok() ? advance() : motionEnd(m);
  }

  Flow stepBend(const Step& s) {
    motion::BendRequest request;
    if (!s.point_ref.empty()) {
      const std::optional<store::Point> pt = deps.point(s.point_ref);
      if (!pt) return programError("BEND: die point '" + s.point_ref + "' not in the registry");
      if (pt->kind != store::kDieKind)
        return programError("BEND: '" + s.point_ref +
                            "' is not a die-centre point (teach it with Points \xE2\x86\x92 \xE2\x8C\x96 Die centre\xE2\x80\xA6)");
      request.pivot_world_m = pt->pos_m;
    }
    request.offset_tool_m = s.offset_m;
    request.angle_rad = s.bend_angle_rad;
    const std::string text = rowPrefix() + "BEND " + s.name;
    setStateText(SeqState::Bend, text);
    motion::MotionContext ctx = makeContext(SeqState::Bend, text);
    const MotionResult m = deps.ops.bendProgram(ctx, request, std::clamp(s.speed_pct, 1, 100), deps.ladder);
    return m.ok() ? advance() : motionEnd(m);
  }

  Flow stepDelay(const Step& s) {
    setStateText(SeqState::Delay, rowPrefix() + "DELAY " + std::to_string(s.delay_ms) + " ms");
    double deadline = now() + s.delay_ms / 1000.0;
    if (Flow end = waitUntil(deadline, kDelayPollS)) return end;
    return advance();
  }

  Flow stepIf(const Step& s) {
    bool hit = false;
    if (s.if_src == "var") {
      // v3.3: from the core's registry, never from the PLC mirror
      const int i = clampVarIndex(s.var_index);
      const int cur = deps.var_get(i);
      hit = store::compareVar(s.cmp_op, cur, s.var_value);
      setText(rowPrefix() + "IF " + varName(i) + "(" + std::to_string(cur) + ") " + s.cmp_op + " " +
              std::to_string(s.var_value) + kArrow + (hit ? "jump" : "next"));
    } else {
      if (Flow bad = checkIoIndex(s, "X")) return bad;
      const Result<plc::IoSnapshot> io = deps.plc.readIo();
      if (!io.ok()) {
        if (Flow end = endCause()) return end;
        return makeError(io.code().empty() ? std::string(err::kPlcIo) : io.code(), "IF: PLC read failed");
      }
      hit = io.value().input(s.io_index) == s.io_state;
    }
    return hit ? jumpTo(s, "IF") : advance();
  }

  Flow stepSetVar(const Step& s) {
    const int i = clampVarIndex(s.var_index);
    const std::string what = varName(i) + " " + s.var_op + " " + std::to_string(s.var_value) + kArrow;
    const Result<int> applied = deps.var_apply(i, s.var_op, s.var_value);
    int value = 0;
    if (applied.ok()) {
      value = applied.value();
      emit(rmc::Level::Info, "set_var", what + std::to_string(value));
    } else {
      // the value is right in the core's memory; only the save / the mirror
      // failed: say so, never stop the program for it (gui/variables.py)
      value = deps.var_get(i);
      emit(rmc::Level::Warn, "set_var", what + std::to_string(value) + " (" + applied.message() + ")");
    }
    setText(rowPrefix() + varName(i) + " = " + std::to_string(value));
    return advance();
  }

  Flow stepSetOut(const Step& s) {
    if (Flow bad = checkIoIndex(s, "Y")) return bad;
    const Status written = deps.plc.writeOutput(s.io_index, s.io_state);
    if (!written.ok()) {
      if (Flow end = endCause()) return end;
      return makeError(written.code, "SET_OUT: write Y" + std::to_string(s.io_index) + " failed");
    }
    setText(rowPrefix() + "SET Y" + std::to_string(s.io_index) + " = " + onOff(s.io_state));
    return advance();
  }

  Flow stepWaitIn(const Step& s) {
    if (Flow bad = checkIoIndex(s, "X")) return bad;
    setStateText(SeqState::WaitIn, rowPrefix() + "WAIT X" + std::to_string(s.io_index) + "=" + onOff(s.io_state));
    double deadline = now() + s.timeout_ms / 1000.0;
    for (;;) {
      if (Flow end = endCause()) return end;
      if (Flow end = stallLocal(&deadline)) return end;
      const Result<plc::IoSnapshot> io = deps.plc.readIo();
      if (!io.ok()) {
        if (Flow end = endCause()) return end;
        return makeError(io.code().empty() ? std::string(err::kPlcIo) : io.code(), "WAIT_IN: PLC read failed");
      }
      if (io.value().input(s.io_index) == s.io_state) return advance();
      const double left = deadline - now();
      if (left <= 0.0) return makeError(err::kTimeout, "WAIT_IN: timeout waiting on X" + std::to_string(s.io_index));
      sleepS(std::min(kWaitInPollS, left));
    }
  }

  Flow stepCall(const Step& s) {
    const std::string name = callTargetName(s.target);
    const auto it = job.subs.find(name);
    if (it == job.subs.end())  // prepare() validated the tree: cannot happen
      return programError("CALL: program '" + s.target + "' not loaded");
    if (static_cast<int>(levels.size()) - 1 >= kCallMaxDepth)
      return programError("CALL: nested deeper than " + std::to_string(kCallMaxDepth) + " levels");
    const int repeat = std::max(1, s.repeat);
    CallLevel sub;
    sub.name = name;
    sub.steps = &it->second;
    sub.labels = makeLabels(it->second);
    sub.idx = 0;
    sub.pass = 1;
    sub.repeat = repeat;
    sub.call_name = s.name;
    const size_t rows = it->second.size();
    levels.push_back(std::move(sub));
    emit(rmc::Level::Info, "call_enter",
         s.name + kArrow + name + " " + kTimes + std::to_string(repeat) + " (" + std::to_string(rows) + " steps)");
    const std::string text = "CALL " + name + (repeat > 1 ? " 1/" + std::to_string(repeat) + "..." : "...");
    publishPosition(SeqState::Next, &text);
    return std::nullopt;
  }

  /// _dispatch(): run one row to its end.
  Flow dispatch(const Step& s) {
    emit(rmc::Level::Info, "step_dispatch", std::string(store::stepTypeName(s.type)) + " " + s.name);
    switch (s.type) {
      case StepType::MoveJ:
      case StepType::Home: return stepMoveJ(s);
      case StepType::MoveL: return stepMoveL(s);
      case StepType::Bend: return stepBend(s);
      case StepType::Delay: return stepDelay(s);
      case StepType::Jump: return jumpTo(s, "JUMP");
      case StepType::If: return stepIf(s);
      case StepType::SetVar: return stepSetVar(s);
      case StepType::SetOut: return stepSetOut(s);
      case StepType::WaitIn: return stepWaitIn(s);
      case StepType::Call: return stepCall(s);
      case StepType::Comment:
      case StepType::Label: return advance();
    }
    return programError("unknown step type in row " + std::to_string(levels.back().idx + 1));
  }

  /// The 'next' state of the reference's _tick, as a loop.
  RunResult execute() {
    for (;;) {
      if (Flow end = endCause()) return *end;
      if (Flow end = yieldAfterBurst()) return *end;
      {
        const CallLevel& cur = levels.back();
        if (cur.idx >= static_cast<int>(cur.steps->size())) {
          const Flow end = levels.size() > 1 ? popLevel() : endOfProgram();
          if (end) return *end;
          continue;
        }
      }
      publishPosition(SeqState::Next);
      // between steps a pause is a local hold: nothing is moving
      if (Flow end = stallLocal(nullptr)) return *end;
      if (Flow end = endCause()) return *end;
      // the row lives in the staged job (stable for the whole run); a CALL
      // only grows `levels`
      const CallLevel& cur = levels.back();
      const Step& step = (*cur.steps)[static_cast<size_t>(cur.idx)];
      if (Flow end = dispatch(step)) return *end;
    }
  }

  // ---- wiring check ------------------------------------------------------------------------
  Status wired() const {
    const char* missing = !deps.ops.moveJoints    ? "ops.moveJoints"
                          : !deps.ops.moveLinear  ? "ops.moveLinear"
                          : !deps.ops.bendProgram ? "ops.bendProgram"
                          : !deps.ops.tipPose     ? "ops.tipPose"
                          : !deps.point           ? "point"
                          : !deps.var_get         ? "var_get"
                          : !deps.var_apply       ? "var_apply"
                                                  : nullptr;
    if (missing == nullptr) return Status::Ok();
    return Status::Error(err::kInternal, std::string("sequencer is not wired: SequencerDeps::") + missing + " is empty");
  }
};

// ---------------------------------------------------------------------------------------------
Sequencer::Sequencer(SequencerDeps deps) : Sequencer(std::move(deps), SequencerClock{}) {}
Sequencer::Sequencer(SequencerDeps deps, SequencerClock clock)
    : impl_(std::make_unique<Impl>(std::move(deps), std::move(clock))) {}
Sequencer::~Sequencer() = default;

Status Sequencer::prepare(RunRequest request) {
  Impl& d = *impl_;
  {
    std::lock_guard<std::mutex> lock(d.mu);
    if (d.running) return Status::Error(err::kBusy, "Motion still in flight - wait for it to finish");
  }
  if (Status wired = d.wired(); !wired.ok()) return wired;
  const int rows = static_cast<int>(request.program.steps.size());
  if (rows == 0) return Status::Error(err::kBadArgs, "the program has no steps");
  if (request.start_index < 0 || request.start_index >= rows)
    return Status::Error(err::kBadArgs, "step index " + std::to_string(request.start_index) + " is outside 0.." +
                                            std::to_string(rows - 1));
  // _ready_to_run()
  if (!d.deps.plc.online()) return Status::Error(err::kNotConnected, "PLC not connected");
  if (d.deps.plc.pauseState().latched)
    // a pause latch left on the ladder would drop every start of the new run;
    // only a STOP clears it - no program is running that could resume it
    return Status::Error(err::kPauseLatched,
                         "PLC still holds a paused move (D212.8) - press Stop, then Run again");
  // _start_run(): expand + check the CALL tree before anything moves.
  // Run-to-step only ever runs that row, so only its sub-tree has to be sound.
  std::vector<store::Step> one_row;
  if (request.single) one_row.push_back(request.program.steps[static_cast<size_t>(request.start_index)]);
  Result<SubPrograms> subs =
      resolveCalls(request.single ? one_row : request.program.steps, request.program.name, d.deps.loader);
  if (!subs.ok()) return subs.status();

  std::lock_guard<std::mutex> lock(d.mu);
  if (d.running) return Status::Error(err::kBusy, "Motion still in flight - wait for it to finish");
  d.loop = request.loop;
  d.loop_count = std::max(0, request.loop_count);
  d.prog.loop = d.loop;
  d.prog.loop_count = d.loop_count;
  d.staged = Staged{std::move(request), std::move(subs).value()};
  return Status::Ok();
}

void Sequencer::discardPrepared() {
  std::lock_guard<std::mutex> lock(impl_->mu);
  impl_->staged.reset();  // while run() executes there is none: run() took it
}

RunResult Sequencer::run(const AbortFlag& abort) {
  Impl& d = *impl_;
  {
    std::lock_guard<std::mutex> ctl(d.ctl_mu);
    {
      std::lock_guard<std::mutex> lock(d.mu);
      if (d.running) return makeError(err::kBusy, "a program run is already executing");
      if (!d.staged) return makeError(err::kBadState, "no program run is prepared");
      d.job = std::move(*d.staged);
      d.staged.reset();
    }
    // forget a pause of an earlier job BEFORE the run counts as running: a
    // pause() from now on belongs to this run and must survive
    d.deps.pause.reset();
    d.abort = abort;
    d.single = d.job.request.single;
    d.loop_iter = 0;
    d.last_back_s = -std::numeric_limits<double>::infinity();
    d.instant_rows = 0;
    d.levels.clear();
    d.levels.reserve(static_cast<size_t>(kCallMaxDepth) + 1);
    CallLevel top;
    top.name = d.job.request.program.name;
    top.steps = &d.job.request.program.steps;
    top.labels = makeLabels(d.job.request.program.steps);
    top.idx = d.job.request.start_index;
    d.levels.push_back(std::move(top));
    const double t0 = d.now();
    std::string first_label = d.computeLabel();
    std::vector<StackFrame> first_stack = d.computeStack();
    {
      std::lock_guard<std::mutex> lock(d.mu);
      d.running = true;
      d.t0_s = t0;
      const bool loop = d.loop;
      const int loop_count = d.loop_count;
      const std::string last_result = d.prog.last_result;
      const bool last_ok = d.prog.last_ok;
      d.prog = Progress{};
      d.prog.running = true;
      d.prog.single = d.single;
      d.prog.state = SeqState::Next;
      d.prog.loop = loop;
      d.prog.loop_count = loop_count;
      d.prog.last_result = last_result;
      d.prog.last_ok = last_ok;
      d.prog.text = d.single ? "Step..." : "Running...";
      // running and the position become visible together: a reader never
      // sees a running program without a row
      d.fillPosition(SeqState::Next, first_label, std::move(first_stack));
    }
    d.label = std::move(first_label);
  }

  RunResult result;
  bool crashed = false;
  try {
    // a STOP that won the race against the start: nothing is dispatched
    result = abort.isSet() ? stoppedResult() : d.execute();
  } catch (const std::exception& ex) {
    result = makeError(err::kInternal, std::string("sequencer: internal error (") + ex.what() + ") - program stopped");
    crashed = true;
  } catch (...) {
    result = makeError(err::kInternal, "sequencer: internal error - program stopped");
    crashed = true;
  }
  if (crashed) {
    // what the interrupted step had started is unknown: stop the axes
    try {
      (void)d.deps.plc.stop();
    } catch (...) {  // the result already reports the failure
    }
  }

  // the worker's own state goes BEFORE the run stops counting as running:
  // from that moment prepare() + run() of the next job may begin on another
  // thread and own these members
  d.levels.clear();
  d.label.clear();
  d.job = Staged{};
  double elapsed = 0.0;
  try {
    elapsed = d.now() - d.t0_s;
  } catch (...) {  // an injected clock that throws must not leave the run "running"
  }
  {
    std::lock_guard<std::mutex> ctl(d.ctl_mu);
    {
      std::lock_guard<std::mutex> lock(d.mu);
      d.running = false;
      d.final_elapsed_s = elapsed;
      Progress idle;
      idle.loop = d.loop;
      idle.loop_count = d.loop_count;
      idle.loop_iter = d.prog.loop_iter;
      idle.text = result.message;
      idle.last_result = result.message;
      idle.last_ok = result.outcome != RunOutcome::Error;
      d.prog = std::move(idle);
    }
    try {
      d.deps.pause.reset();
    } catch (...) {  // the result is what matters; nothing may escape the worker
    }
  }
  return result;
}

Status Sequencer::pause() {
  Impl& d = *impl_;
  std::lock_guard<std::mutex> ctl(d.ctl_mu);
  std::string where;
  {
    std::lock_guard<std::mutex> lock(d.mu);
    if (!d.running) return Status::Error(err::kBadState, "no program is running");
    where = d.prog.label;
  }
  d.deps.pause.requestPause(where);
  return Status::Ok();
}

Status Sequencer::resume() {
  Impl& d = *impl_;
  std::lock_guard<std::mutex> ctl(d.ctl_mu);
  {
    std::lock_guard<std::mutex> lock(d.mu);
    if (!d.running) return Status::Error(err::kBadState, "no program is running");
  }
  d.deps.pause.requestResume();
  return Status::Ok();
}

void Sequencer::setLoop(bool enabled, int count) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  impl_->loop = enabled;
  impl_->loop_count = std::max(0, count);
  impl_->prog.loop = impl_->loop;
  impl_->prog.loop_count = impl_->loop_count;
}

bool Sequencer::running() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->running;
}

Progress Sequencer::progress() const {
  const Impl& d = *impl_;
  Progress out;
  bool running = false;
  double t0 = 0.0;
  {
    std::lock_guard<std::mutex> lock(d.mu);
    out = d.prog;
    running = d.running;
    t0 = d.t0_s;
    out.elapsed_s = d.final_elapsed_s;
  }
  if (running) out.elapsed_s = std::max(0.0, d.now() - t0);
  out.pause = d.deps.pause.view();  // the gate has its own lock; ours is released
  return out;
}

std::string Sequencer::currentStepLabel() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->prog.label;
}

}  // namespace rmc::seq
