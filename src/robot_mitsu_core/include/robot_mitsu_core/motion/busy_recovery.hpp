// robot_mitsu_core/motion/busy_recovery.hpp
//
// ADDED in the final round (finding LAD-2). BUSY STUCK AFTER A STOP.
//
// The simple-motion module may keep [Md.141] BUSY set on axes that were
// stopped inside a continuous-path table (v3.2 field note; simulator model
// M5, PLCSIM_CT_STOP_BUSY=until_abort). The ladder shows that as D212.D (any
// axis BUSY), and the core's START ONLY FROM REST then refuses every CT start
// (MOVEL, Cartesian jog, bend) for as long as the bit stays - which is for
// ever, because only a NEW start replaces the stopped operation (simulator
// trait CtStartHold.TraitBusyStuckAfterAStopMakesTheNextArmANoOp: a classic
// point_move is accepted by the stopped axes and clears BUSY).
//
// THE RECOVERY (bounded, at most once per stop):
//   WHEN  D212.D is still set kBusyStuckAfterStopS after the stop latch was
//         last seen (or our last STOP write), the positions have been quiet
//         for that long, the stop latch is released, no E-stop / alarm /
//         watchdog trip is present, the ladder has the protocol marker (never
//         in MONITOR-ONLY), the positioning gate is already open (Module
//         Ready, Servo ON, Manual Mode - the recovery never switches the
//         servo on by itself) and the core is IDLE with no job and no jog;
//   THEN  ONE classic point_move to the CURRENT actual position (zero travel)
//         through the normal validated path (clearStuckBusy(): startBlocked,
//         target check, armPosition, pointMove, waitCmdAck) as a job on the
//         motion worker, so STOP aborts it like any other motion;
//   AND   when D212.D is still set kBusyRecoveryCheckS after that attempt
//         ended: the STUCK state - app/ raises the notice kBusyStuckText and
//         refuses every motion start with it instead of letting the starts
//         time out one by one. STUCK ends when the bit drops, when the link
//         goes away, or with rearm() (the operator's Reset), which also
//         allows one more attempt.
//   A later stop (StatusSnapshot::stop_count changed) allows the next attempt;
//   the stop a failed attempt sends itself to withdraw its request does not.
//   ONLY BUSY THAT NEVER DROPPED SINCE THAT STOP is "stuck" (final
//   integration): once the watch has seen D212.D clear after the stop, a bit
//   that is set later belongs to something newer - e.g. the one module cycle
//   of BUSY of an operator's zero-travel go-to, which is still in the status
//   snapshot for a moment after its job has ended. Without this rule every
//   second go-to "to where the arm stands" long after a STOP was answered
//   with a recovery move and two warn events nobody had asked for.
//
// BusyStuckWatch is the pure decision (HEADER-ONLY, no I/O, no clock of its
// own); app/ feeds it the snapshot every main-loop tick and runs
// clearStuckBusy() as a job when it says so. NOT thread-safe: the caller
// serialises update() / attempt*() / rearm().
#pragma once

#include <cstdint>
#include <string>
#include <utility>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/plc/plc_types.hpp"

namespace rmc::motion {

inline constexpr double kBusyStuckAfterStopS = 1.5;   ///< BUSY this long after the stop, positions quiet -> recover
inline constexpr double kBusyRecoveryCheckS = 1.5;    ///< BUSY still set this long after the attempt -> STUCK
inline constexpr double kBusyRecoveryWaitS = 1.0;     ///< clearStuckBusy(): wait for the bit after the ack
inline constexpr double kBusyRecoveryRetryS = 1.0;    ///< the job could not be started (state changed): look again after
inline constexpr int kBusyRecoverySpeedPct = 5;       ///< speed word of the zero-travel move
inline constexpr const char* kBusyClearedText = "BUSY stuck after stop - cleared with a zero-travel move";
inline constexpr const char* kBusyStuckText = "PLC axes still BUSY after stop - press Reset / check the module";

class BusyStuckWatch {
 public:
  enum class Action {
    None,
    Start,         ///< start clearStuckBusy() now; then attemptStarted() or attemptNotStarted()
    Cleared,       ///< the attempt worked: D212.D dropped (event kBusyClearedText)
    Stuck,         ///< the attempt did not help: notice + refuse starts (kBusyStuckText)
    StuckCleared,  ///< STUCK is over (the bit dropped / the link went away)
  };

  /// `now_s` on the clock of StatusSnapshot::stamp_s (rmc::steadyNowS()).
  /// `idle`: the core is IDLE and neither a job nor a jog is active or starting.
  Action update(const plc::StatusSnapshot& s, double now_s, bool idle) {
    const bool usable = s.link == plc::LinkState::Online && s.valid && !s.monitor_only && s.flags.proto34;
    if (!usable) {
      // a new connection counts its stops from 0 again
      has_handled_ = false;
      last_clear_s_ = -1.0;  // nothing is known about BUSY while the link is away
      if (phase_ != Phase::Running) phase_ = Phase::Watching;
      return endStuck();
    }
    if (!s.flags.any_busy) last_clear_s_ = now_s;  // also while our own job runs
    if (phase_ == Phase::Running) return Action::None;  // the job reports its own end
    if (!s.flags.any_busy) {
      if (phase_ == Phase::Verify) {
        phase_ = Phase::Watching;
        stuck_ = false;
        return attempt_ok_ ? Action::Cleared : Action::None;
      }
      return endStuck();
    }
    // ---- D212.D is set ----
    if (phase_ == Phase::Verify) {
      if (now_s - attempt_end_s_ < kBusyRecoveryCheckS) return Action::None;
      phase_ = Phase::Watching;
      if (stuck_) return Action::None;
      stuck_ = true;
      return Action::Stuck;
    }
    if (stuck_) return Action::None;
    if (!idle || now_s < not_before_s_) return Action::None;
    if (s.flags.estop || s.alarm_code != 0 || s.flags.hb_trip || s.flags.stopping) return Action::None;
    if (s.stop_count == 0 || !(s.last_stop_s > 0.0)) return Action::None;  // only after a stop
    if (has_handled_ && s.stop_count == handled_stop_count_) return Action::None;  // once per stop
    // BUSY was seen clear after this stop: what is set now is not its leftover
    if (last_clear_s_ > s.last_stop_s) return Action::None;
    if (!(now_s - s.last_stop_s >= kBusyStuckAfterStopS)) return Action::None;
    if (!(s.last_motion_s > 0.0) || !(now_s - s.last_motion_s >= kBusyStuckAfterStopS)) return Action::None;
    // the gate must be open already: the recovery never switches the servo on
    if (!(s.flags.module_ready && s.flags.servo_on && s.flags.manual_mode)) return Action::None;
    return Action::Start;
  }

  void attemptStarted() { phase_ = Phase::Running; }
  /// The job could not be started (the state changed under us): no attempt
  /// was made, look again after kBusyRecoveryRetryS.
  void attemptNotStarted(double now_s) {
    phase_ = Phase::Watching;
    not_before_s_ = now_s + kBusyRecoveryRetryS;
  }
  /// The job ended. `s` = the snapshot NOW: its stop_count includes the stop
  /// a failed attempt sent to withdraw its request, so that stop does not
  /// allow another attempt. `ok` = clearStuckBusy() returned Done.
  void attemptEnded(const plc::StatusSnapshot& s, double now_s, bool ok) {
    phase_ = Phase::Verify;
    attempt_end_s_ = now_s;
    attempt_ok_ = ok;
    has_handled_ = true;
    handled_stop_count_ = s.stop_count;
  }
  /// The operator's Reset: STUCK is acknowledged and one more attempt is allowed.
  void rearm() {
    stuck_ = false;
    has_handled_ = false;
    if (phase_ == Phase::Verify) phase_ = Phase::Watching;
  }

  bool stuck() const { return stuck_; }
  bool running() const { return phase_ == Phase::Running; }

 private:
  enum class Phase { Watching, Running, Verify };
  Action endStuck() {
    if (!stuck_) return Action::None;
    stuck_ = false;
    return Action::StuckCleared;
  }

  Phase phase_{Phase::Watching};
  bool stuck_{false};
  bool has_handled_{false};
  uint32_t handled_stop_count_{0};
  double attempt_end_s_{0.0};
  bool attempt_ok_{false};
  double not_before_s_{0.0};
  double last_clear_s_{-1.0};  ///< when D212.D was last seen clear on this link (-1 = never)
};

/// The zero-travel move (see THE RECOVERY). Worker thread only; bounded by
/// the ack time-out (kMoveJAckS) + kBusyRecoveryWaitS; abortable.
///   Done    "no axis is BUSY - nothing to clear" / kBusyClearedText
///   Failed  the startBlocked() / target / gate / point_move refusal, or
///           motion_failed "... still BUSY after the zero-travel move";
///           a request that was not acknowledged is withdrawn with
///           Plc::stop() exactly as moveJoints() does
///   Aborted / PLC faults: abortCause().
/// HEADER-ONLY on purpose (like JobRunner::setEventSink): it uses only the
/// Plc interface and the header-only helpers, so a caller also links against
/// the frozen motion stubs.
inline MotionResult clearStuckBusy(MotionContext& ctx) {
  const std::string what = "BUSY recovery";
  const auto failed = [](std::string code, std::string message) {
    return MotionResult{MotionOutcome::Failed, std::move(code), std::move(message)};
  };
  const auto ended = [&ctx]() { return ctx.abort.isSet() || plcFaulted(ctx.plc); };
  const auto withdraw = [&ctx, &what]() {
    const Status st = ctx.plc.stop();
    if (!st.ok() && ctx.events)
      ctx.events(Event{Level::Error, "motion", "stop_failed",
                       what + ": the STOP that withdraws the refused move could not be written (" + st.message + ")"});
  };
  if (ended()) return abortCause(ctx.plc, ctx.pause);
  const plc::StatusSnapshot snap = ctx.plc.snapshot();
  if (snap.link != plc::LinkState::Online) return abortCause(ctx.plc, ctx.pause);  // plc_lost
  if (!snap.valid) return failed(err::kNoPose, "no PLC status yet");
  if (snap.monitor_only) return failed(err::kMonitorOnly, what + " refused: monitor only");
  if (!snap.flags.any_busy) return MotionResult{MotionOutcome::Done, "", "no axis is BUSY - nothing to clear"};
  // the stop latch must be released and no fault present: a start now is a
  // normal start (startBlocked(true) also covers the CT release hold)
  if (Status blocked = ctx.plc.startBlocked(true); !blocked.ok())
    return failed(blocked.code, what + " refused: " + blocked.message);
  const Result<Joints6> clean = checkTargetDeg(snap.actual_model_deg);
  if (!clean.ok()) return failed(clean.code(), what + " not possible where the arm stands: " + clean.message());
  if (ctx.on_phase) {
    PhaseInfo info;
    info.phase = MotionPhase::Moving;
    ctx.on_phase(info);
  }

  const Status armed = ctx.plc.armPosition(false);
  if (!armed.ok()) {
    if (ctx.abort.isSet()) return abortCause(ctx.plc, ctx.pause);
    return failed(armed.code, what + " refused: " + armed.message);
  }
  if (ended()) return abortCause(ctx.plc, ctx.pause);  // after an abort NOTHING new is started
  const Result<int32_t> seq = ctx.plc.pointMove(clean.value(), kBusyRecoverySpeedPct);
  if (!seq.ok()) {
    if (ctx.abort.isSet()) return abortCause(ctx.plc, ctx.pause);
    return failed(seq.code(), what + " refused: " + (seq.message().empty() ? "point_move write failed" : seq.message()));
  }
  const plc::AckResult ack = ctx.plc.waitCmdAck(seq.value(), ctx.abort, static_cast<int>(kMoveJAckS * 1000.0));
  switch (ack.outcome) {
    case plc::AckOutcome::Acked:
      break;
    case plc::AckOutcome::Rejected:
      return failed(ack.code.empty() ? std::string(err::kPlcRejected) : ack.code,
                    what + " refused: " + (ack.message.empty() ? "PLC refused the move" : ack.message));
    case plc::AckOutcome::Timeout:
      withdraw();  // never leave a start request queued
      if (ended()) return abortCause(ctx.plc, ctx.pause);
      return failed(err::kPlcTimeout, what + ": the zero-travel move was not acknowledged by the PLC");
    case plc::AckOutcome::Aborted:
      if (!plcFaulted(ctx.plc)) withdraw();
      return abortCause(ctx.plc, ctx.pause);
    case plc::AckOutcome::Lost: {
      const MotionResult cause = abortCause(ctx.plc, ctx.pause);
      if (cause.outcome == MotionOutcome::Failed || ctx.abort.isSet()) return cause;
      return failed(err::kPlcLost, "PLC lost");
    }
  }
  if (ack.dropped)
    return failed(ack.code.empty() ? std::string(err::kPlcRejected) : ack.code,
                  what + " refused: " + (ack.message.empty() ? "the PLC dropped the request" : ack.message));

  // the stopped operation is replaced: BUSY must drop now (bounded wait)
  const double deadline = steadyNowS() + kBusyRecoveryWaitS;
  for (;;) {
    if (ended()) return abortCause(ctx.plc, ctx.pause);
    const Result<plc::StatusSnapshot> now = ctx.plc.readStatus(100);
    if (now.ok() && now.value().valid && !now.value().flags.any_busy)
      return MotionResult{MotionOutcome::Done, "", kBusyClearedText};
    if (steadyNowS() >= deadline)
      return failed(err::kMotionFailed, what + ": the axes are still BUSY after the zero-travel move");
    sleepUnlessAborted(ctx.abort, 10.0);
  }
}

}  // namespace rmc::motion
