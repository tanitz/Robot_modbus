// robot_mitsu_core/seq/sequencer.hpp
//
// Sequencer - runs a program: 13 step types, CALL stack (depth 5), labels
// local to each program, loop N / infinite, run-to-step, pause / resume,
// stop. Port of the execution engine of gui/program_ui.py (ProgramPanel
// _start_run, _tick, _dispatch, _advance, _pop_frame, _resolve_joints,
// _resolve_movel_target, _finish, current_step_label).
//
// SHAPE: the reference is a 100 ms Qt-timer state machine; here run() is
// straight blocking code on the motion worker thread (JobRunner). The
// observable behaviour is the reference's: the same step semantics, the same
// messages, the same retry ladder (motion::runWithRetryLadder), the same
// pause protocol (motion::PauseCoordinator). Polls are faster (10..20 ms
// instead of 100 ms).
//
// STEP SEMANTICS (binding)
//   (every motion goes through deps.ops - never through a free function of
//    motion/ - and every point / variable through the deps callbacks)
//   MOVEJ / HOME  joints = bound global point (point_ref, deps.point) or the
//                 step's own -> deps.ops.moveJoints(deg, step speed, what =
//                 "MOVEJ" / "HOME"). Missing point:
//                 "MOVEJ: global point '<ref>' not in the registry".
//   MOVEL         base pose = current tip pose (point_ref == "<last point>",
//                 from deps.ops.tipPose), a global point's pose, or the
//                 step's pos/euler; then the offset (off_pos/off_rot in
//                 off_frame) via rmc::applyOffset -> deps.ops.moveLinear(
//                 deps.ladder). Errors "MOVEL: no current pose (TF) yet for
//                 <last point>" (plus the tipPose message) / "MOVEL: global
//                 point '<ref>' not in the registry".
//   BEND          pivot = bound die point (must have kind "die", else "BEND:
//                 '<ref>' is not a die-centre point ...") or current pose +
//                 offset -> deps.ops.bendProgram(step speed, deps.ladder).
//   DELAY         wait delay_ms (pausable: the deadline shifts by the pause).
//   COMMENT/LABEL no-op.
//   JUMP          to the label in the CURRENT program; "JUMP: label '<t>' not found".
//   IF            if_src "input": fresh X read (Plc::readIo; failure "IF: PLC
//                 read failed"), hit = X[io_index] == io_state; if_src "var":
//                 hit = compareVar(cmp_op, deps.var_get(var_index),
//                 var_value) - the core's registry, never the PLC. Hit ->
//                 jump to label ("IF: label '<t>' not found"), else next line.
//   SET_VAR       deps.var_apply(var_index, var_op, var_value); a save or
//                 mirror failure (error result / event of the store) is an
//                 event "set_var" at Warn level, not a program error.
//   SET_OUT       Plc::writeOutput(io_index, io_state); failure
//                 "SET_OUT: write Y<n> failed".
//   WAIT_IN       poll X[io_index] (fresh reads, every 20 ms) until ==
//                 io_state; "WAIT_IN: timeout waiting on X<n>" after
//                 timeout_ms; "WAIT_IN: PLC read failed". Pausable.
//   CALL          push a frame (caller steps / index / labels / name), run
//                 the sub-program `repeat` times, pop and continue after the
//                 CALL line. Depth > 5: "CALL: nested deeper than 5 levels".
//   io_index outside 0..15 at run time: "<TYPE> <name>: X|Y index <i> is
//   outside 0-15".
//
// RUN CONTROL (binding)
//   * prepare() validates and loads the CALL tree; nothing moves. Refusals
//     (reference _ready_to_run): PLC not connected; a run is executing; the
//     ladder still holds a pause latch ("PLC still holds a paused move
//     (D212.8) - press Stop, then Run again"). prepare() REPLACES a staged
//     run that has not started; `busy` is returned only while run()
//     executes. discardPrepared() withdraws a staged run (the caller's
//     CoreStateMachine::begin / JobRunner::start failed after prepare()).
//   * the stop latch (D212.B) is NOT waited for here: the motion functions do
//     it (motion_jobs.hpp COMMON RULES) and report code `stopping`, which the
//     sequencer passes on as "PLC still stopping (stop latch never cleared)".
//   * WHY A RUN ENDS - one precedence, evaluated at every poll (between
//     steps, in DELAY / WAIT_IN, after every stall and whenever the abort
//     flag is seen) with motion::abortCause(deps.plc, &deps.pause); a motion
//     step's MotionResult already follows it:
//       1. link lost            -> Error  plc_lost  "PLC lost"
//       2. E-stop / alarm / watchdog -> Error with that code and
//          "E-STOP active - program aborted" / "PLC alarm <n> - program
//          aborted" / "PLC watchdog tripped (heartbeat lost) - program
//          aborted"
//       3. a failed pause (deps.pause.lastFailure()) -> Error with its code
//          and text ("pause cancelled by the PLC (stop) - program stopped",
//          "PLC lost (no status while paused) - program stopped")
//       4. abort flag           -> Stopped aborted  "stopped"
//     Rules 1-3 are checked FIRST, so a fault ends the run as that fault
//     whether the sequencer or the main loop (which sets the abort flag on
//     FAULT entry) noticed it first. After any of these nothing is started
//     again.
//   * single == true ("run to step"): execute ONLY step start_index of the
//     open program, then finish "done". A CALL counts as one step (its whole
//     sub-tree runs).
//   * end of the top-level list: loop enabled and (count == 0 or iterations
//     < count) -> restart at step 0, else finish "done". The loop setting is
//     read at that moment, so setLoop() during a run takes effect.
//   * pause()/resume() go to deps.pause (pause() passes currentStepLabel()
//     as `where`); between steps and in DELAY / WAIT_IN the sequencer stalls
//     locally (stall(Local, ..., <step label>)), during a motion the motion
//     job runs the hardware protocol.
//
// EVENTS (binding - who emits what, so nothing is logged twice or never):
//   the sequencer emits  step_dispatch, call_enter, call_return, set_var,
//                        loop_restart;
//   it does NOT emit     pause / resume / pause_local / pause_late /
//                        resume_not_ready (the PauseGate), movel_* (the
//                        motion functions), program_finish (app/, from the
//                        RunResult, with data).
//   Planned paths: the motion functions call ctx.path themselves (also for a
//   MOVEJ); the sequencer only passes deps.path on in the MotionContext.
//
// THREADING: prepare(), discardPrepared(), pause(), resume(), setLoop(),
// progress(), currentStepLabel() are thread-safe and non-blocking (prepare
// reads files). run() blocks on the worker thread until the program ends.
// RE-ENTRANCY: deps.events, deps.path and every deps callback are called
// with NO internal lock held - a sink may call progress() /
// currentStepLabel() (app/ does, to stamp motion-log rows).
#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/motion/pause_coordinator.hpp"
#include "robot_mitsu_core/motion/planner.hpp"
#include "robot_mitsu_core/plc/plc_interface.hpp"
#include "robot_mitsu_core/seq/call_resolver.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::seq {

struct RunRequest {
  store::Program program;  ///< a COPY of the open program (name "" = unsaved)
  int start_index{0};      ///< first step (0-based); the step to run when single
  bool single{false};      ///< run-to-step: only step start_index
  bool loop{false};
  int loop_count{0};       ///< 0 = infinite (only with loop)
};

/// What the sequencer is doing (the reference's _state values).
enum class SeqState { Idle, Next, MoveJ, MoveL, Bend, Backoff, Settle, Rehome, Delay, WaitIn };
constexpr const char* seqStateName(SeqState s) {
  switch (s) {
    case SeqState::Idle: return "idle";
    case SeqState::Next: return "next";
    case SeqState::MoveJ: return "movej";
    case SeqState::MoveL: return "movel";
    case SeqState::Bend: return "bend";
    case SeqState::Backoff: return "backoff";
    case SeqState::Settle: return "settle";
    case SeqState::Rehome: return "rehome";
    case SeqState::Delay: return "delay";
    case SeqState::WaitIn: return "wait_in";
  }
  return "?";
}

/// One level of the CALL stack (state frame `program.stack`, outermost
/// first): which program, which row of THAT program is in flight, and the
/// CALL repeat that is running it.
struct StackFrame {
  std::string program;  ///< program name ("" for an unsaved open program)
  int index{-1};        ///< 0-based row in that program
  int pass{0};          ///< CALL repeat pass, 1-based; 0 for the open program
  int repeat{0};        ///< CALL repeat total; 0 for the open program
};

/// Thread-safe snapshot for the state frame (`program` object) and the UI.
struct Progress {
  bool running{false};
  bool single{false};
  SeqState state{SeqState::Idle};
  /// Index (0-based) in the OPEN program of the step in flight; inside a CALL
  /// it stays on the CALL line (the table only shows the open program). -1
  /// when idle.
  int index{-1};
  /// "<row>:<name>" with the CALL path, e.g. "3:CALL2 > 2:L002"
  /// (current_step_label). "" when idle.
  std::string label;
  std::string step_type;    ///< type name of the step in flight (also inside a CALL)
  std::string step_name;
  /// The CALL path in machine-readable form: [open program, sub, sub-sub...],
  /// empty when idle. `label` is the same thing as display text.
  std::vector<StackFrame> stack;
  int depth{0};             ///< CALL stack depth (0 = open program) == stack.size() - 1 while running
  std::string frame_name;   ///< program name of the current frame ("(unsaved)" for an unsaved one)
  int call_pass{0};         ///< CALL repeat: current pass (1-based), 0 outside a CALL
  int call_repeat{0};       ///< CALL repeat: total passes
  bool loop{false};
  int loop_count{0};
  int loop_iter{0};         ///< completed passes of the top-level program
  int ct_retry{0};          ///< MOVEL / BEND CT-timeout retries used for this step
  int plan_retry{0};        ///< plan retries used for this step
  std::string text;         ///< status line, the reference's label text: "3: MOVEL L003", "Loop 2...", "CALL sub 2/3..."
  motion::PauseView pause;  ///< pause state
  std::string last_result;  ///< message of the last finished run ("done", "stopped", "MOVEL failed: ...")
  bool last_ok{true};
  double elapsed_s{0.0};    ///< since the run started
};

enum class RunOutcome { Done, Stopped, Error };
struct RunResult {
  RunOutcome outcome{RunOutcome::Error};
  std::string code;     ///< "" for Done, "aborted" for Stopped, else the error code
  std::string message;  ///< "done" / "stopped" / the reference's finish text
};

/// Everything the sequencer needs from the rest of the core, as interfaces
/// and callbacks ONLY - no concrete class of motion/ or store/. A unit test
/// supplies a fake plc::Plc (test/support/null_plc.hpp), lambdas for `ops`,
/// a fake PauseGate and in-memory maps for the points / variables; app/
/// wires the real objects (MotionOps::real(), PauseCoordinator,
/// PointStore::get, VariableStore::get / apply, ProgramStore::load).
struct SequencerDeps {
  plc::Plc& plc;
  motion::Planner& planner;       ///< passed on in the MotionContext; the sequencer does not plan itself
  motion::PoseSource& pose;       ///< passed on in the MotionContext
  motion::PauseGate& pause;
  motion::MotionOps ops;          ///< moveJoints / moveLinear / bendProgram / tipPose
  /// Global point by name (store::PointStore::get); nullopt = not in the registry.
  std::function<std::optional<store::Point>(const std::string& name)> point;
  /// D{index} (store::VariableStore::get).
  std::function<int(int index)> var_get;
  /// SET_VAR (store::VariableStore::apply) -> the new value.
  std::function<Result<int>(int index, const std::string& op, long long operand)> var_apply;
  ProgramLoader loader;           ///< for CALL targets
  motion::LadderOptions ladder;   ///< MOVEL / BEND retry ladder; app fills prefill from motion.movel_prefill
  EventSink events;               ///< see EVENTS above
  PathSink path;
};

// ---- additions of the seq implementer (additive) -----------------------------

/// Poll periods of the blocking sequencer (OPEN_ISSUES B8: "polls are
/// 10..20 ms"; the reference ticked every 100 ms).
inline constexpr int kDelayPollMs = 10;    ///< DELAY: abort / fault / pause are seen at least this often
inline constexpr int kWaitInPollMs = 20;   ///< WAIT_IN: one fresh X read per poll
/// A BACKWARD transfer of control (JUMP / IF to a label at or above the
/// current row, a loop restart, the next pass of a CALL repeat) is made at
/// most once per this period. The reference could not spin: its tick
/// dispatched one step every 100 ms. Blocking code can - `LABEL a / JUMP a`
/// would otherwise burn a CPU core and flood the event sink. A loop whose
/// pass takes longer than this (any loop with a motion or a DELAY in it)
/// never waits; the wait is pausable and abortable like a DELAY.
inline constexpr int kLoopMinPeriodMs = 20;
/// (reviewer, additive) Rows that take no time (COMMENT, LABEL, SET_VAR,
/// SET_OUT, IF, forward JUMP, CALL entry / return) are executed at most this
/// many in a row; then the worker waits kLoopMinPeriodMs once (pausable and
/// abortable like a DELAY). Loop pacing alone does not bound a FORWARD-only
/// burst: CALLs that fan out over five levels of long sub-programs are
/// rows^6 instant rows. A motion, a DELAY, a WAIT_IN that waits or a pacing
/// wait restarts the count; no real program comes near the limit.
inline constexpr int kInstantRowBurst = 500;

/// The time source of the sequencer's own waits (DELAY, WAIT_IN time-out,
/// the loop pacing above, Progress::elapsed_s). Production leaves both empty:
/// rmc::steadyNowS() and std::this_thread::sleep_for. A unit test supplies a
/// fake pair (sleep_ms advances now_s) and gets a run that is deterministic
/// and takes no wall time. No internal lock is held while they are called.
/// sleep_ms runs on the worker thread only; now_s is also called by
/// progress() on the caller's thread and must be thread-safe.
struct SequencerClock {
  std::function<double()> now_s;            ///< seconds, monotonic
  std::function<void(double ms)> sleep_ms;  ///< block for `ms` (<= kWaitInPollMs per call)
};

class Sequencer {
 public:
  explicit Sequencer(SequencerDeps deps);
  /// As above with an injected clock (tests).
  Sequencer(SequencerDeps deps, SequencerClock clock);
  ~Sequencer();
  Sequencer(const Sequencer&) = delete;
  Sequencer& operator=(const Sequencer&) = delete;

  /// Validate and stage a run (see RUN CONTROL). Errors: bad_args (empty
  /// program, index out of range), busy (only while run() executes),
  /// not_connected, pause_latched, program_error (CALL tree). On success the
  /// next run() executes it; a previously staged run is replaced.
  Status prepare(RunRequest request);
  /// Withdraw a staged run that will not be started. No-op when nothing is
  /// staged or a run is executing.
  void discardPrepared();

  /// Execute the staged run to its end. BLOCKING, worker thread only.
  /// Without a staged run: Error bad_state. deps.pause is reset at the start
  /// and at the end. When `abort` is already set on entry (a STOP won the
  /// race against the start, JobRunner STOP VERSUS START) the result is
  /// Stopped "stopped" and nothing is dispatched.
  RunResult run(const AbortFlag& abort);

  /// Pause / resume the active run. Errors: bad_state when nothing runs.
  Status pause();
  Status resume();
  /// Change the loop setting (also during a run).
  void setLoop(bool enabled, int count);

  bool running() const;
  Progress progress() const;
  /// current_step_label(): "" when idle. For the motion log rows.
  std::string currentStepLabel() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::seq
