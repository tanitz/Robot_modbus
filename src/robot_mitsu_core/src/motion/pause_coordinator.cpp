// motion/pause_coordinator.hpp - PauseCoordinator, the ladder v3.4 pause
// protocol (set D) on the worker thread.
//
// Port of gui/program_ui.py _toggle_pause / _hw_pause / _late_latch /
// _tick_paused_34 / _do_resume and gui/PLC.py _pause_stall. The reference
// spread the protocol over a Qt click handler, a 100 ms tick and a worker
// that stalled on an Event; here the ONE worker thread runs all of it inside
// stall(), so "pause click while the block arms" cannot race.
//
// Locking: `mutex_` guards the small state block below. It is never held
// while the Plc is called or an event is emitted.
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <string>
#include <utility>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/motion/pause_coordinator.hpp"

namespace rmc::motion {

namespace {

constexpr const char* kTextCancelled = "pause cancelled by the PLC (stop) - program stopped";
constexpr const char* kTextLost = "PLC lost (no status while paused) - program stopped";
constexpr const char* kNoteNotReady = "restart not ready - press Resume again";
/// One wait for the next cyclic status read; short, so that the abort flag
/// and a resume request are seen quickly.
constexpr int kStatusWaitMs = 60;

}  // namespace

struct PauseCoordinator::Impl {
  Impl(plc::Plc& plc_in, EventSink events_in) : plc(plc_in), events(std::move(events_in)) {}

  plc::Plc& plc;
  EventSink events;

  mutable std::mutex mutex_;
  std::condition_variable wake_;

  // ---- guarded by mutex_ ----
  bool requested{false};       ///< a pause is in force
  bool resume_requested{false};
  PausePhase phase{PausePhase::None};
  bool hardware{false};        ///< D212.8 confirmed for this pause
  bool fell_back{false};       ///< a hardware pause became a local one (no latch)
  std::string note;
  std::string where;           ///< `where` of requestPause
  double pause_t0_s{0.0};
  double resume_req_s{0.0};
  uint64_t generation{0};      ///< bumped by reset()
  Status last_failure{};

  void emit(Level level, const char* code, std::string text) const {
    if (events) events(Event{level, "motion", code, std::move(text)});
  }

  /// Everything back to "not paused" (resume completed). Caller holds mutex_.
  void clearLocked() {
    requested = false;
    resume_requested = false;
    phase = PausePhase::None;
    hardware = false;
    fell_back = false;
    note.clear();
  }

  StallResult finish(StallOutcome outcome, double t0_s, std::string message = {}) const {
    StallResult r;
    r.outcome = outcome;
    r.stalled_s = steadyNowS() - t0_s;
    if (r.stalled_s < 0.0) r.stalled_s = 0.0;
    r.message = std::move(message);
    return r;
  }

  StallResult fail(StallOutcome outcome, double t0_s, const char* code, const char* text) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_failure = Status::Error(code, text);
    }
    return finish(outcome, t0_s, text);
  }

  enum class LocalEnd { Resumed, Aborted, LateLatch };

  /// Hold until resume / abort / reset. With `watch_latch` (after a
  /// fall-back) the cached D212.8 is checked every poll: the ladder may latch
  /// after all, and then the resume must go through the hardware protocol.
  LocalEnd localWait(const AbortFlag& abort, uint64_t gen, bool watch_latch) {
    const auto poll = std::chrono::duration<double>(kPausePollS);
    for (;;) {
      if (abort.isSet()) return LocalEnd::Aborted;
      if (watch_latch && plc.pauseState().latched) return LocalEnd::LateLatch;
      std::unique_lock<std::mutex> lock(mutex_);
      if (generation != gen) return LocalEnd::Resumed;  // reset(): everything is forgotten already
      if (resume_requested) {
        clearLocked();
        return LocalEnd::Resumed;
      }
      if (phase != PausePhase::Paused) phase = PausePhase::Paused;
      wake_.wait_for(lock, poll);
    }
  }

  /// The hardware protocol. `send_request`: this pause has not asked the
  /// ladder yet (false when entered through a late latch).
  StallResult hardwareWait(const AbortFlag& abort, uint64_t gen, double t0_s, bool send_request);
};

StallResult PauseCoordinator::Impl::hardwareWait(const AbortFlag& abort, uint64_t gen, double t0_s,
                                                 bool send_request) {
  double request_s = steadyNowS();     // time of the first pause request (latch window)
  double last_request_s = request_s;   // time of the newest one (repeat period)
  double status_s = request_s;         // time of the newest good status read
  double last_resume_try_s = 0.0;
  bool seen = false;                   // D212.8 confirmed on a fresh read
  if (send_request) {
    plc.pauseRequest();  // ONE request; a failed write is repeated below like an ignored one
  } else {
    // late latch: no new request - and the latch window is over, so a fresh
    // read that does not confirm the latch falls back again at once
    request_s -= kPauseLatchS;
  }

  for (;;) {
    if (abort.isSet()) return finish(StallOutcome::Aborted, t0_s);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (generation != gen) return finish(StallOutcome::Resumed, t0_s);
    }

    const Result<plc::StatusSnapshot> st = plc.readStatus(kStatusWaitMs);
    const double now = steadyNowS();
    if (!st.ok() || !st.value().valid || st.value().link != plc::LinkState::Online) {
      // A failed read decides nothing about the latch - but it must not be
      // waited for without a limit.
      if (now - status_s > kPauseNoStatusS) return fail(StallOutcome::PlcLost, t0_s, err::kPlcLost, kTextLost);
      sleepUnlessAborted(abort, kPausePollS * 1000.0);
      continue;
    }
    status_s = now;
    const bool latched = st.value().flags.pause_latched;
    const bool ready = st.value().flags.pause_ready;

    if (latched) {
      seen = true;
      std::lock_guard<std::mutex> lock(mutex_);
      if (generation == gen) {
        hardware = true;
        fell_back = false;
        if (!resume_requested) phase = ready ? PausePhase::Paused : PausePhase::Pausing;
      }
    } else if (seen) {
      // latched, then gone: a stop trigger cancelled the pause; the
      // interrupted move is dead - never restart it
      return fail(StallOutcome::Cancelled, t0_s, err::kMotionFailed, kTextCancelled);
    } else if (now - request_s < kPauseLatchS) {
      // The ladder ignores - and consumes - a request while no axis is BUSY,
      // which is also true for the first scans after a CT start: ask again.
      if (now - last_request_s >= kPauseRepeatS) {
        plc.pauseRequest();
        last_request_s = now;
      }
      sleepUnlessAborted(abort, kPausePollS * 1000.0);
      continue;
    } else {
      // never latched: nothing was moving. The pause becomes a local one;
      // the worker goes on (a block that may still flow must keep being fed)
      // and holds at its next Local stall point.
      std::string label;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (generation != gen) return finish(StallOutcome::Resumed, t0_s);
        hardware = false;
        fell_back = true;
        if (!resume_requested) phase = PausePhase::Paused;
        label = where;
      }
      emit(Level::Info, "pause_local", label + " no latch (nothing was moving)");
      return finish(StallOutcome::FellBack, t0_s);
    }

    // latched: follow a resume request
    bool want_resume = false;
    double resume_since_s = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      want_resume = resume_requested;
      resume_since_s = resume_req_s;
    }
    if (want_resume) {
      if (ready && now - last_resume_try_s >= kPauseRepeatS) {
        last_resume_try_s = now;
        if (plc.resumeRequest().ok()) {  // the ladder restarts the axes
          std::lock_guard<std::mutex> lock(mutex_);
          if (generation == gen) clearLocked();
          return finish(StallOutcome::Resumed, t0_s);
        }
      }
      if (now - resume_since_s > kResumeReadyS) {
        // 'paused and ready' never came, or the request could not be
        // written: give the button back instead of hanging in RESUMING
        std::string label;
        bool dropped = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (generation == gen && resume_requested) {
            resume_requested = false;
            phase = PausePhase::Paused;
            note = kNoteNotReady;
            label = where;
            dropped = true;
          }
        }
        if (dropped) {
          char buf[96];
          std::snprintf(buf, sizeof(buf), " latched=%d ready=%d waited_s=%.0f", latched ? 1 : 0, ready ? 1 : 0,
                        kResumeReadyS);
          emit(Level::Warn, "resume_not_ready", label + buf);
        }
      }
    }
    sleepUnlessAborted(abort, kPausePollS * 1000.0);
  }
}

PauseCoordinator::PauseCoordinator(plc::Plc& plc, EventSink events) : impl_(new Impl(plc, std::move(events))) {}

PauseCoordinator::~PauseCoordinator() = default;

void PauseCoordinator::requestPause(const std::string& where) {
  {
    std::lock_guard<std::mutex> lock(impl_->mutex_);
    if (impl_->requested) return;  // idempotent
    impl_->requested = true;
    impl_->resume_requested = false;
    impl_->phase = PausePhase::Pausing;  // until the worker holds (Local) or the ladder reports rest (D212.9)
    impl_->hardware = false;
    impl_->fell_back = false;
    impl_->note.clear();
    impl_->where = where;
    impl_->pause_t0_s = steadyNowS();
  }
  impl_->wake_.notify_all();
  impl_->emit(Level::Info, "pause", where);
}

void PauseCoordinator::requestResume() {
  std::string where;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex_);
    if (!impl_->requested || impl_->resume_requested) return;
    impl_->resume_requested = true;
    impl_->resume_req_s = steadyNowS();
    impl_->phase = PausePhase::Resuming;
    impl_->note.clear();
    where = impl_->where;
  }
  impl_->wake_.notify_all();
  impl_->emit(Level::Info, "resume", where);
}

void PauseCoordinator::reset() {
  {
    std::lock_guard<std::mutex> lock(impl_->mutex_);
    impl_->clearLocked();
    impl_->where.clear();
    impl_->last_failure = Status::Ok();
    ++impl_->generation;
  }
  impl_->wake_.notify_all();
}

PauseView PauseCoordinator::view() const {
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  PauseView v;
  v.requested = impl_->requested;
  v.phase = impl_->phase;
  v.hardware = impl_->hardware;
  v.note = impl_->note;
  v.paused_s = impl_->requested ? steadyNowS() - impl_->pause_t0_s : 0.0;
  return v;
}

bool PauseCoordinator::pauseRequested() const {
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  return impl_->requested;
}

Status PauseCoordinator::lastFailure() const {
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  return impl_->last_failure;
}

StallResult PauseCoordinator::stall(StallKind kind, const AbortFlag& abort, const char* where) {
  (void)where;  // events carry the label of requestPause(); the phase is the caller's business
  // abort is checked BEFORE anything else - also before a reset() that
  // happens at the same time
  if (abort.isSet()) {
    StallResult r;
    r.outcome = StallOutcome::Aborted;
    return r;
  }

  uint64_t gen = 0;
  bool fell_back = false;
  bool hardware = false;
  bool resume = false;
  std::string label;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex_);
    if (!impl_->requested) return StallResult{};  // NotPaused
    gen = impl_->generation;
    fell_back = impl_->fell_back;
    hardware = impl_->hardware;
    resume = impl_->resume_requested;
    label = impl_->where;
  }
  const double t0 = steadyNowS();

  // LATE LATCH: after a fall-back every later stall (any kind) looks at the
  // cached D212.8 - the ladder keeps a request pending during its CT start
  // hold and may latch after all. Without this the PLC would stay paused
  // while the PC resumes locally and never sends the resume request.
  if (fell_back && impl_->plc.pauseState().latched) {
    impl_->emit(Level::Info, "pause_late", label + " latch seen after the local fall-back");
    {
      std::lock_guard<std::mutex> lock(impl_->mutex_);
      if (impl_->generation == gen) {
        impl_->fell_back = false;
        if (!impl_->resume_requested) impl_->phase = PausePhase::Pausing;
      }
    }
    return impl_->hardwareWait(abort, gen, t0, /*send_request=*/false);
  }

  if (kind == StallKind::Hardware && !fell_back) {
    if (resume && !hardware) {
      // Pause and Resume were both pressed before the worker reached a stall
      // point: the ladder was never asked - there is nothing to hold or to
      // restart.
      std::lock_guard<std::mutex> lock(impl_->mutex_);
      if (impl_->generation == gen && impl_->resume_requested) impl_->clearLocked();
      return impl_->finish(StallOutcome::Resumed, t0);
    }
    // A move is in flight / a CT block is armed: the ladder must hold the
    // axes. A hardware stall never returns while its pause is still a
    // hardware pause (only Resumed / FellBack / a failure / abort), so
    // `hardware` is false here and the request is sent exactly once.
    return impl_->hardwareWait(abort, gen, t0, /*send_request=*/!hardware);
  }

  if (kind == StallKind::Hardware) {
    // fell back and still not latched: the block may flow - keep feeding it.
    // A resume asked for meanwhile ends the (local) pause right here.
    if (resume) {
      std::lock_guard<std::mutex> lock(impl_->mutex_);
      if (impl_->generation == gen && impl_->resume_requested) impl_->clearLocked();
      return impl_->finish(StallOutcome::Resumed, t0);
    }
    return impl_->finish(StallOutcome::FellBack, t0);
  }

  // Local: nothing is moving. No PLC bit is written (a pause latched while
  // idle would make the next start be refused).
  for (;;) {
    switch (impl_->localWait(abort, gen, fell_back)) {
      case Impl::LocalEnd::Aborted:
        return impl_->finish(StallOutcome::Aborted, t0);
      case Impl::LocalEnd::Resumed:
        return impl_->finish(StallOutcome::Resumed, t0);
      case Impl::LocalEnd::LateLatch: {
        impl_->emit(Level::Info, "pause_late", label + " latch seen after the local fall-back");
        {
          std::lock_guard<std::mutex> lock(impl_->mutex_);
          if (impl_->generation == gen) {
            impl_->fell_back = false;
            if (!impl_->resume_requested) impl_->phase = PausePhase::Pausing;
          }
        }
        const StallResult r = impl_->hardwareWait(abort, gen, t0, /*send_request=*/false);
        if (r.outcome != StallOutcome::FellBack) return r;
        // the cached latch was not confirmed by a fresh read: local again
        fell_back = true;
        break;
      }
    }
  }
}

}  // namespace rmc::motion
