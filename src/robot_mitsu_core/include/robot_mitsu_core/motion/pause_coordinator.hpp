// robot_mitsu_core/motion/pause_coordinator.hpp
//
// PauseGate - the abstract pause / resume seam that motion jobs and the
// sequencer program against (so seq/ and motion/ unit tests can use a fake).
// PauseCoordinator - THE production implementation, with the ladder v3.4
// protocol (set D). Port of gui/program_ui.py _toggle_pause, _hw_pause,
// _late_latch, _tick_paused_34, _do_resume and gui/PLC.py _pause_stall.
// (The old-ladder pulse protocol is NOT ported: without the marker the core
// is monitor-only.)
//
// HOW IT IS USED
//   requester (server thread, via app/seq):  requestPause() / requestResume()
//   worker thread (the running job):         stall(kind, abort, where) at
//       every poll point. stall() returns at once when no pause is requested;
//       otherwise it BLOCKS on the worker thread, runs the protocol and
//       returns how long the job was stalled so the job can shift its
//       deadlines (DELAY / WAIT_IN / MOVEJ timeout / CT done-wait).
//
// WHAT stall() DOES
//   kind == Local  (nothing is moving: between steps, DELAY, WAIT_IN,
//                   planning, CT prefill / pre-arm, plan back-off):
//       wait until resume or abort. No PLC bit is written (a pause latched
//       while idle would make the next start be refused).
//   kind == Hardware (a classic move is in flight, or a CT block is armed):
//       1. send ONE Plc::pauseRequest(); phase = Pausing;
//       2. poll the status (every kPausePollS):
//          - D212.8 seen               -> latched; D212.9 -> phase = Paused;
//          - never latched: repeat the request every kPauseRepeatS for
//            kPauseLatchS, then FALL BACK to a local pause: stall() returns
//            {FellBack} immediately so the worker keeps feeding a block that
//            may still flow; the pause stays requested and the job holds at
//            its next Local stall point. Event "pause_local".
//          - latched, then gone        -> a stop cancelled it: {Cancelled},
//            "pause cancelled by the PLC (stop) - program stopped";
//          - no status for kPauseNoStatusS -> {PlcLost}, "PLC lost (no status
//            while paused) - program stopped";
//       3. resume requested: wait for D212.9, send ONE Plc::resumeRequest(),
//          return {Resumed}. If D212.9 does not come within kResumeReadyS the
//          resume request is DROPPED (phase back to Paused, note "restart not
//          ready", event "resume_not_ready") and the operator presses Resume
//          again.
//       LATE LATCH: after a fall-back, every later stall() call (any kind)
//       checks the cached D212.8; when the ladder latched after all (it keeps
//       a request pending during its CT start hold) the pause is treated as a
//       hardware pause again (event "pause_late").
//   abort set -> {Aborted} from any wait, checked BEFORE anything else (also
//   before a reset() that happens at the same time). A Local stall ends ONLY
//   by resume, abort or reset(): it does not watch the PLC. E-stop / alarm /
//   link loss end it because app/ sets the job's abort flag when the core
//   enters FAULT; the caller then finds the real cause with
//   motion::abortCause() (motion_jobs.hpp).
//
// EVENTS (binding - the gate is the ONLY emitter of these codes; the
// sequencer and the motion jobs emit none of them):
//   pause             requestPause(where), text "<where>"
//   resume            requestResume(), text "<where of the pause>"
//   pause_local       a hardware pause fell back to a local one
//   pause_late        the ladder latched after a fall-back
//   resume_not_ready  D212.9 did not come within kResumeReadyS
//
// THREADING: requestPause/requestResume/view/reset/lastFailure are
// thread-safe and never block. stall() is called only by the one worker
// thread. No internal lock is held while an event is emitted or the Plc is
// called.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/plc/plc_interface.hpp"

namespace rmc::motion {

enum class PausePhase {
  None,      ///< not paused
  Pausing,   ///< hardware pause requested, axes decelerating / latch not confirmed
  Paused,    ///< holding (hardware latched and at rest, or a local pause)
  Resuming,  ///< resume requested, waiting for D212.9 / the worker to continue
};
constexpr const char* pausePhaseName(PausePhase p) {
  switch (p) {
    case PausePhase::None: return "";
    case PausePhase::Pausing: return "pausing";
    case PausePhase::Paused: return "paused";
    case PausePhase::Resuming: return "resuming";
  }
  return "";
}

struct PauseView {
  bool requested{false};         ///< a pause is in force (from requestPause until the resume completed)
  PausePhase phase{PausePhase::None};
  bool hardware{false};          ///< the ladder holds the axes (D212.8), else a local pause
  std::string note;              ///< e.g. "restart not ready - press Resume again"
  double paused_s{0.0};          ///< time since requestPause
};

enum class StallKind { Local, Hardware };
enum class StallOutcome { NotPaused, Resumed, FellBack, Cancelled, PlcLost, Aborted };
struct StallResult {
  StallOutcome outcome{StallOutcome::NotPaused};
  double stalled_s{0.0};  ///< add this to every running deadline
  std::string message;    ///< set for Cancelled / PlcLost
  /// true when the job may carry on (NotPaused, Resumed, FellBack).
  bool proceed() const {
    return outcome == StallOutcome::NotPaused || outcome == StallOutcome::Resumed ||
           outcome == StallOutcome::FellBack;
  }
};

/// The pause seam. motion::MotionContext::pause and seq::SequencerDeps::pause
/// are of this type; tests implement a fake (e.g. "never paused", or "pause
/// at the 3rd stall, resume after 50 ms").
class PauseGate {
 public:
  virtual ~PauseGate() = default;

  // ---- requester side (any thread, non-blocking) ----
  /// Ask the running job to pause. Idempotent. `where` = the step label /
  /// job name at that moment (for the "pause" event and the motion log).
  virtual void requestPause(const std::string& where = "") = 0;
  /// Ask a paused job to resume. No-op when not paused or already resuming.
  virtual void requestResume() = 0;
  /// Forget everything (also lastFailure); a worker blocked in stall()
  /// returns {Resumed} - or {Aborted} when its abort flag is set. Called by
  /// the job owner at job START and END (port of the pause part of
  /// _start_run / _finish). Never touches the PLC.
  virtual void reset() = 0;
  virtual PauseView view() const = 0;
  virtual bool pauseRequested() const = 0;

  // ---- worker side ----
  /// See "WHAT stall() DOES" above. `where` = step label / phase for events.
  virtual StallResult stall(StallKind kind, const AbortFlag& abort, const char* where) = 0;
  /// The non-proceed result (Cancelled / PlcLost) of the most recent stall
  /// since reset(), or ok. code = motion_failed ("pause cancelled by the PLC
  /// (stop) - program stopped") / plc_lost ("PLC lost (no status while
  /// paused) - program stopped"). An Aborted stall is NOT a failure (ok).
  /// motion::abortCause() reads it - this is how the two reference texts
  /// reach the result of a run.
  virtual Status lastFailure() const = 0;

  /// Adapter for plc::CtStreamHooks::pause_stall: Local before the arm,
  /// Hardware after it; returns the stalled seconds. On a Cancelled / PlcLost
  /// / Aborted outcome `abort` is SET so that the stream quits at once (the
  /// outcome stays readable through lastFailure()). Non-virtual: built on
  /// stall(), so every implementation gets it.
  /// A stall shorter than this is reported to the CT stream as "not paused".
  static constexpr double kMinStallS = 0.005;
  std::function<double(plc::CtPhase, bool armed)> ctStreamHook(const AbortFlag& abort) {
    return [this, abort](plc::CtPhase phase, bool armed) {
      const char* where = phase == plc::CtPhase::Prefill  ? "ct prefill"
                          : phase == plc::CtPhase::PreArm ? "ct pre-arm"
                          : phase == plc::CtPhase::Drip   ? "ct drip"
                                                          : "ct wait";
      const StallResult r = stall(armed ? StallKind::Hardware : StallKind::Local, abort, where);
      if (!r.proceed()) abort.set();
      // 2026-11-23: after a fall-back each Hardware stall returns at once with a
      // few microseconds "stalled". That is no pause: reporting it made the CT
      // wait emit ~100 ct_stream_pause/resume pairs a second and keep resetting
      // its no-BUSY timer.
      return r.stalled_s >= kMinStallS ? r.stalled_s : 0.0;
    };
  }
};

class PauseCoordinator final : public PauseGate {
 public:
  explicit PauseCoordinator(plc::Plc& plc, EventSink events = {});
  ~PauseCoordinator() override;
  PauseCoordinator(const PauseCoordinator&) = delete;
  PauseCoordinator& operator=(const PauseCoordinator&) = delete;

  void requestPause(const std::string& where = "") override;
  void requestResume() override;
  void reset() override;
  PauseView view() const override;
  bool pauseRequested() const override;
  StallResult stall(StallKind kind, const AbortFlag& abort, const char* where) override;
  Status lastFailure() const override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::motion
