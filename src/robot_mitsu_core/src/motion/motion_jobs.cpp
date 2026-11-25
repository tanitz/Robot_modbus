// motion/motion_jobs.hpp - the blocking motion primitives.
//
// Ports (gui/program_ui.py unless stated): _dispatch MOVEJ / HOME and the
// 'movej_wait' tick (moveJoints), _movel_worker (runCtPath), the states
// 'movel_run' / 'movel_backoff' / 'movel_settle' / 'movel_rehome'
// (runWithRetryLadder), _dispatch MOVEL / BEND (moveLinear / bendProgram),
// gui/Jog_controll.py _bend_begin (bendManual), gui/gui_main.py
// _plan_refusal (plan-start guard, limits on every waypoint).
//
// Everything here runs on the ONE motion worker thread (JobRunner) and keeps
// no state between calls. Every wait is bounded and checks ctx.abort and the
// PLC fault flags; why a motion ended is always decided by abortCause().
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"

namespace rmc::motion {

namespace {

constexpr double kPollMs = 10.0;        ///< position poll of a classic move
constexpr int kStatusWaitMs = 100;      ///< one wait for the next cyclic status read
constexpr double kPoseRecheckMs = 20.0; ///< verifiedTipPose re-read period

/// A result plus where it came from: `from_cause` = decided by abortCause()
/// (STOP, a PLC fault, a failed pause). Such a result is final - the retry
/// ladder returns it unchanged and never retries.
struct Outcome {
  MotionResult result;
  bool from_cause{false};
  /// the operator paused this block while it was ARMED (drip / wait phase) -
  /// the axes were frozen part-way along the line (continue_after_pause)
  bool paused_armed{false};
};

MotionResult failed(std::string code, std::string message) {
  return MotionResult{MotionOutcome::Failed, std::move(code), std::move(message)};
}
MotionResult done(std::string message = {}) { return MotionResult{MotionOutcome::Done, "", std::move(message)}; }

void emit(const MotionContext& ctx, Level level, const char* code, std::string text) {
  if (ctx.events) ctx.events(Event{level, "motion", code, std::move(text)});
}

void setPhase(const MotionContext& ctx, MotionPhase phase, int ct_retry, int plan_retry, std::string text = {}) {
  if (!ctx.on_phase) return;
  PhaseInfo info;
  info.phase = phase;
  info.ct_retry = ct_retry;
  info.plan_retry = plan_retry;
  info.text = std::move(text);
  ctx.on_phase(info);
}

/// The per-poll check: STOP, or a PLC fault (link, E-stop, alarm, watchdog).
std::optional<MotionResult> checkEnd(const MotionContext& ctx) {
  if (ctx.abort.isSet() || plcFaulted(ctx.plc)) return abortCause(ctx.plc, ctx.pause);
  return std::nullopt;
}

/// A stall point. -> a final result when the pause ended the motion; else
/// `*extend_s` grows by the time spent stalled. `outcome` (optional) gets the
/// gate's answer.
std::optional<MotionResult> stallPoint(const MotionContext& ctx, StallKind kind, const char* where,
                                       double* extend_s, StallOutcome* outcome = nullptr) {
  if (outcome != nullptr) *outcome = StallOutcome::NotPaused;
  if (ctx.pause == nullptr) return std::nullopt;
  const StallResult r = ctx.pause->stall(kind, ctx.abort, where);
  if (outcome != nullptr) *outcome = r.outcome;
  if (!r.proceed()) {
    MotionResult cause = abortCause(ctx.plc, ctx.pause);
    if (cause.outcome == MotionOutcome::Aborted && !ctx.abort.isSet()) {
      // the gate ended the motion without a recorded failure and nobody
      // pressed STOP: still a failure, never "stopped"
      return failed(err::kMotionFailed, r.message.empty() ? "pause ended the motion" : r.message);
    }
    return cause;
  }
  if (extend_s != nullptr && r.stalled_s > 0.0) *extend_s += r.stalled_s;
  return std::nullopt;
}

/// The cached status, or why there is none.
std::optional<MotionResult> onlineSnapshot(const MotionContext& ctx, plc::StatusSnapshot* out) {
  *out = ctx.plc.snapshot();
  if (out->link != plc::LinkState::Online) return abortCause(ctx.plc, ctx.pause);  // plc_lost
  if (!out->valid) return failed(err::kNoPose, "no PLC status yet");
  for (double v : out->actual_model_deg)
    if (!std::isfinite(v)) return failed(err::kNoPose, "PLC reports a non-finite joint position");
  return std::nullopt;
}

/// THE STOP LATCH is waited out here (bounded by kStopWaitS).
std::optional<Outcome> waitStopLatch(const MotionContext& ctx) {
  const Status st = ctx.plc.waitStopped(ctx.abort, static_cast<int>(kStopWaitS * 1000.0));
  if (st.ok()) return std::nullopt;
  if (auto end = checkEnd(ctx)) return Outcome{*end, true};
  if (st.code == err::kStopping) {
    return Outcome{failed(err::kStopping, "PLC still stopping (stop latch never cleared)"), false};
  }
  return Outcome{failed(st.code, st.message.empty() ? "PLC did not become ready for a start" : st.message), false};
}

/// START ONLY FROM REST: wait until the status reads show the arm at rest
/// (RestDetector: two reads kPreStartSteadyMs apart that agree, or - for a
/// slow axis - no drift over kRestSlowWindowMs). Bounded by kSettleTimeoutS
/// (then the caller carries on); pausable (Local), abortable.
std::optional<Outcome> waitRest(const MotionContext& ctx, const char* where) {
  double deadline = steadyNowS() + kSettleTimeoutS;
  RestDetector rest;
  for (;;) {
    if (auto end = checkEnd(ctx)) return Outcome{*end, true};
    double stalled = 0.0;
    if (auto end = stallPoint(ctx, StallKind::Local, where, &stalled)) return Outcome{*end, true};
    if (stalled > 0.0) {
      deadline += stalled;
      rest.reset();
    }
    const Result<plc::StatusSnapshot> st = ctx.plc.readStatus(kStatusWaitMs);
    if (st.ok() && st.value().valid && rest.feed(st.value(), steadyNowS())) return std::nullopt;
    if (steadyNowS() >= deadline) return std::nullopt;
    sleepUnlessAborted(ctx.abort, static_cast<double>(kPreStartSteadyMs));
  }
}

/// PLAN-START GUARD (gui_main.py _plan_refusal): the block must open where
/// the servo IS.
std::optional<MotionResult> planStartRefusal(const Joints6& start_deg, const Joints6& actual_deg) {
  for (int j = 0; j < kNumJoints; ++j) {
    const auto k = static_cast<size_t>(j);
    if (!(std::fabs(start_deg[k] - actual_deg[k]) <= kPlanStartTolDeg)) {  // also true for NaN
      char buf[224];
      std::snprintf(buf, sizeof(buf),
                    "the plan starts at %s = %.2f deg but the servo is at %.2f deg (more than %.1f deg apart) - "
                    "plan again from the current position",
                    kJointLabels[k], start_deg[k], actual_deg[k], kPlanStartTolDeg);
      return failed(err::kPlanFailed, buf);
    }
  }
  return std::nullopt;
}

/// Withdraw a request the ladder did not take (it would stay queued and start
/// when its gate opens - OPEN_ISSUES "From plcsim" P2.5).
void withdraw(const MotionContext& ctx, const std::string& what) {
  const Status st = ctx.plc.stop();
  if (!st.ok()) {
    emit(ctx, Level::Error, "stop_failed",
         what + ": the STOP that withdraws the refused move could not be written (" + st.message + ")");
  }
}

std::string labelOr(const MotionContext& ctx, const char* what) { return ctx.label.empty() ? std::string(what) : ctx.label; }

bool finitePose(const Pose& p) {
  return std::isfinite(p.pos_m[0]) && std::isfinite(p.pos_m[1]) && std::isfinite(p.pos_m[2]) &&
         std::isfinite(p.q.w) && std::isfinite(p.q.x) && std::isfinite(p.q.y) && std::isfinite(p.q.z);
}

// ---------------------------------------------------------------------------
Outcome runCtPathImpl(MotionContext& ctx, const std::vector<Joints6>& points_rad, const Pacing& pacing,
                      const CtPathOptions& options) {
  if (auto end = checkEnd(ctx)) return {*end, true};
  if (points_rad.size() < 2) return {failed(err::kPlanFailed, "path too short (fewer than 2 points)"), false};

  // ---- degrees, finite, inside the limits: EVERY waypoint, before anything is loaded
  const Joints6 start_deg = radToDeg(points_rad.front());
  std::vector<Joints6> rest_deg;
  rest_deg.reserve(points_rad.size() - 1);
  for (int j = 0; j < kNumJoints; ++j) {
    if (!std::isfinite(start_deg[static_cast<size_t>(j)]))
      return {failed(err::kPlanFailed, "plan point 1 holds a non-finite value (NaN/Inf)"), false};
  }
  const size_t n_plan = points_rad.size() - 1;
  for (size_t k = 1; k < points_rad.size(); ++k) {
    const Result<Joints6> clean = checkTargetDeg(radToDeg(points_rad[k]));
    if (!clean.ok()) {
      char buf[48];
      std::snprintf(buf, sizeof(buf), "waypoint %zu/%zu: ", k, n_plan);
      return {failed(clean.code(), buf + clean.message()), false};
    }
    rest_deg.push_back(clean.value());
  }

  // ---- plan-start guard (first look: cheap, nothing has been touched yet)
  plc::StatusSnapshot snap;
  if (auto end = onlineSnapshot(ctx, &snap)) return {*end, true};
  if (auto refusal = planStartRefusal(start_deg, snap.actual_model_deg)) return {*refusal, false};

  // ---- pacing + downsampling (plc/ct_math.hpp - the same code the driver uses)
  const double servo_max_dps = ctx.plc.servoMaxDps();
  if (!(servo_max_dps > 0.0) || !std::isfinite(servo_max_dps))
    return {failed(err::kInternal, "servo max speed is not a positive number"), false};
  std::vector<double> times;
  int speed_word = 1;
  if (pacing.kind == Pacing::Kind::JointPct) {
    if (!std::isfinite(pacing.pct)) return {failed(err::kBadArgs, "speed is not a number"), false};
    times = plc::ctSegTimes(rest_deg, start_deg, pacing.pct, servo_max_dps);
    speed_word = static_cast<int>(std::lround(std::max(1.0, std::min(100.0, pacing.pct))));
    if (pacing.tip_cap_mms > 0.0 && pacing.seg_len_m > 0.0 && std::isfinite(pacing.tip_cap_mms) &&
        std::isfinite(pacing.seg_len_m) && !times.empty()) {
      // TOOL-SPEED CAP (SAF-2): no planned segment (<= seg_len_m of tool
      // travel) in less than seg_len_m / cap. Done BEFORE the downsampling,
      // which only merges segments and adds their times.
      const double min_s = pacing.seg_len_m / (pacing.tip_cap_mms / 1000.0);
      double fastest_before = times.front();
      double fastest_after = std::max(times.front(), min_s);
      double peak_dps = 0.0;
      Joints6 prev = start_deg;
      for (size_t k = 0; k < times.size(); ++k) {
        fastest_before = std::min(fastest_before, times[k]);
        times[k] = std::max(times[k], min_s);
        fastest_after = std::min(fastest_after, times[k]);
        peak_dps = std::max(peak_dps, plc::maxJointDelta(rest_deg[k], prev) / times[k]);
        prev = rest_deg[k];
      }
      const double before_mms = pacing.seg_len_m / fastest_before * 1000.0;
      const double tip_mms = pacing.seg_len_m / fastest_after * 1000.0;
      const bool limited = fastest_before < min_s;
      if (limited)  // D112 = the block's actual peak joint speed (as the Cartesian pacing does)
        speed_word = static_cast<int>(std::lround(std::max(1.0, std::min(100.0, 100.0 * peak_dps / servo_max_dps))));
      char buf[160];
      if (limited)
        std::snprintf(buf, sizeof(buf), "tool speed limited to %.0f mm/s (%.0f %% would be up to %.0f mm/s)", tip_mms,
                      pacing.pct, before_mms);
      else
        std::snprintf(buf, sizeof(buf), "tool speed up to %.0f mm/s (limit %.0f mm/s)", tip_mms, pacing.tip_cap_mms);
      emit(ctx, Level::Info, "tip_speed", labelOr(ctx, "line") + ": " + buf);
      if (ctx.on_phase) {
        PhaseInfo info;
        info.phase = MotionPhase::Moving;
        info.text = buf;
        info.tip_speed_mms = tip_mms;
        ctx.on_phase(info);
      }
    }
  } else {
    if (!(pacing.nominal_s > 0.0) || !std::isfinite(pacing.nominal_s))
      return {failed(err::kBadArgs, "segment time is not a positive number"), false};
    plc::CartSegTimes cart = plc::ctSegTimesCart(rest_deg, start_deg, pacing.nominal_s, servo_max_dps);
    times = std::move(cart.times_s);
    // D112 = the block's actual peak joint speed, kept for consistency (OPEN_ISSUES C6)
    speed_word = static_cast<int>(std::lround(std::max(1.0, std::min(100.0, cart.peak_pct))));
  }
  {
    auto thinned = plc::ctDownsample(rest_deg, times);
    if (thinned.first.size() < rest_deg.size()) {
      emit(ctx, Level::Info, "movel_downsample",
           std::to_string(rest_deg.size()) + " -> " + std::to_string(thinned.first.size()) + " waypoints");
    }
    rest_deg = std::move(thinned.first);
    times = std::move(thinned.second);
  }
  if (rest_deg.empty() || times.size() < rest_deg.size())
    return {failed(err::kInternal, "CT pacing produced no segment times"), false};

  // ---- the planned path, BEFORE anything is loaded (3D view + motion log)
  if (ctx.path) {
    PlannedPath planned;
    planned.label = ctx.label;
    planned.points_deg.reserve(rest_deg.size() + 1);
    planned.times_s.reserve(rest_deg.size() + 1);
    planned.points_deg.push_back(start_deg);
    planned.times_s.push_back(0.0);
    for (size_t k = 0; k < rest_deg.size(); ++k) {
      planned.points_deg.push_back(rest_deg[k]);
      planned.times_s.push_back(times[k]);
    }
    ctx.path(planned);
  }

  // ---- stop latch, rest, the guard again at the moment that counts
  double unused = 0.0;
  if (auto end = stallPoint(ctx, StallKind::Local, "ct start", &unused)) return {*end, true};
  if (auto out = waitStopLatch(ctx)) return *out;
  if (auto out = waitRest(ctx, "ct start")) return *out;
  if (auto end = onlineSnapshot(ctx, &snap)) return {*end, true};
  if (auto refusal = planStartRefusal(start_deg, snap.actual_model_deg)) return {*refusal, false};
  if (auto end = checkEnd(ctx)) return {*end, true};

  // ---- gate
  Status st = ctx.plc.jogSpeed(speed_word);  // keep D112 = the block's pct
  if (st.ok()) st = ctx.plc.armPosition(options.force_arm);
  if (!st.ok()) {
    if (ctx.abort.isSet()) return {abortCause(ctx.plc, ctx.pause), true};
    return {failed(st.code, st.message.empty() ? "CT start refused (gate write failed)" : st.message), false};
  }
  // a STOP / fault that arrived during the gate writes: load nothing
  if (auto end = checkEnd(ctx)) return {*end, true};

  // ---- the block
  plc::CtStreamHooks hooks;
  hooks.abort = ctx.abort;
  bool paused_armed = false;
  if (ctx.pause != nullptr) {
    // ctStream calls the hook on this thread
    hooks.pause_stall = [inner = ctx.pause->ctStreamHook(ctx.abort), &paused_armed](plc::CtPhase phase, bool armed) {
      const double s = inner(phase, armed);
      if (armed && s > 0.0) paused_armed = true;
      return s;
    };
  }
  plc::CtStreamOptions stream_options;
  stream_options.prefill = options.prefill;
  const plc::CtStreamResult res = ctx.plc.ctStream(rest_deg, times, start_deg, hooks, stream_options);

  // The gate conditions are read BEFORE the release (its cleanse may change
  // what the status shows), the release happens whatever the outcome.
  plc::CtGate gate;
  if (res.outcome == plc::CtStreamOutcome::Refused) gate = ctx.plc.ctArmReady();
  const Status released = ctx.plc.ctOwner(false);
  if (!released.ok() && ctx.plc.online()) {
    emit(ctx, Level::Warn, "ct_release_failed", "CT ownership release failed: " + released.message);
  }

  if (res.outcome == plc::CtStreamOutcome::Done) return {done(), false};

  // Everything else: a STOP, a PLC fault or a failed pause wins over the
  // stream's own word - whichever thread noticed it first.
  {
    const MotionResult cause = abortCause(ctx.plc, ctx.pause);
    if (cause.outcome == MotionOutcome::Failed || ctx.abort.isSet()) return {cause, true};
  }
  switch (res.outcome) {
    case plc::CtStreamOutcome::Aborted:
      // the stream saw an abort that is gone again: still a stop
      return {MotionResult{MotionOutcome::Aborted, err::kAborted, "stopped"}, true};
    case plc::CtStreamOutcome::Timeout:
      return {failed(err::kMotionTimeout, "servo never reached the target (CT timeout)"), false, paused_armed};
    case plc::CtStreamOutcome::Stopped: {
      if (res.code == err::kPlcLost) return {failed(err::kPlcLost, "PLC lost"), true};
      return {failed(err::kMotionFailed,
                     "CT block stopped (" + (res.message.empty() ? std::string("point load failed") : res.message) +
                         ")"),
              false};
    }
    case plc::CtStreamOutcome::Refused:
    default: {
      if (res.code == err::kPlcLost) return {failed(err::kPlcLost, "PLC lost"), true};
      // the recorded reason first, then the gate conditions it does not name
      std::string parts = res.message;
      for (const std::string& m : gate.missing) {
        if (res.message.find(m) != std::string::npos) continue;
        if (!parts.empty()) parts += "; ";
        parts += m;
      }
      if (parts.empty()) parts = "check servo/gate";
      const bool fault_code = res.code == err::kEstop || res.code == err::kAlarm || res.code == err::kWatchdog;
      return {failed(res.code.empty() ? std::string(err::kMotionFailed) : res.code, "CT start refused (" + parts + ")"),
              fault_code};
    }
  }
}

}  // namespace

// ---------------------------------------------------------------------------
Result<Joints6> currentJointsRad(const plc::Plc& plc) {
  const plc::StatusSnapshot s = plc.snapshot();
  if (s.link != plc::LinkState::Online) return Status::Error(err::kNoPose, "no joint state: PLC not connected");
  if (!s.valid) return Status::Error(err::kNoPose, "no joint state: no PLC status yet");
  for (double v : s.actual_model_deg)
    if (!std::isfinite(v)) return Status::Error(err::kNoPose, "no joint state: PLC reports a non-finite position");
  return degToRad(s.actual_model_deg);
}

Result<Pose> verifiedTipPose(const plc::Plc& plc, Planner& planner, const PoseSource& pose, const AbortFlag* abort) {
  const double deadline = steadyNowS() + static_cast<double>(kPoseAgreeWaitMs) / 1000.0;
  for (;;) {
    if (abort != nullptr && abort->isSet()) return Status::Error(err::kAborted, "stopped");
    const Result<Joints6> joints = currentJointsRad(plc);
    if (!joints.ok()) return joints.status();
    const Result<Pose> fk = planner.computeFk(joints.value());
    if (!fk.ok()) return fk.status();
    const std::optional<Pose> tf = pose.tipPose();

    double dist_m = 0.0;
    double angle_rad = 0.0;
    if (tf.has_value()) {
      const Pose& a = *tf;
      const Pose& b = fk.value();
      dist_m = std::sqrt((a.pos_m[0] - b.pos_m[0]) * (a.pos_m[0] - b.pos_m[0]) +
                         (a.pos_m[1] - b.pos_m[1]) * (a.pos_m[1] - b.pos_m[1]) +
                         (a.pos_m[2] - b.pos_m[2]) * (a.pos_m[2] - b.pos_m[2]));
      angle_rad = rotationAngleBetween(quatToMat(a.q), quatToMat(b.q));
      // written so that NaN never agrees
      if (dist_m <= kPoseAgreeM && angle_rad <= kPoseAgreeRad) return a;
    }
    if (steadyNowS() >= deadline) {
      if (!tf.has_value()) return Status::Error(err::kNoPose, "no tool pose (TF) yet");
      char buf[200];
      std::snprintf(buf, sizeof(buf),
                    "tool pose (TF) disagrees with the PLC joints by %.1f mm / %.2f deg - is another node "
                    "publishing /joint_states or /tf?",
                    dist_m * 1000.0, angle_rad * kRadToDeg);
      return Status::Error(err::kNoPose, buf);
    }
    if (abort != nullptr) {
      sleepUnlessAborted(*abort, kPoseRecheckMs);
    } else {
      sleepUnlessAborted(AbortFlag{}, kPoseRecheckMs);
    }
  }
}

// ---------------------------------------------------------------------------
MotionResult moveJoints(MotionContext& ctx, const Joints6& target_model_deg, int speed_pct,
                        const MoveJointsOptions& options) {
  const std::string what = options.what != nullptr ? options.what : "MOVEJ";
  if (auto end = checkEnd(ctx)) return *end;

  // limits first: nothing is written for a target the driver would refuse
  const Result<Joints6> clean = checkTargetDeg(target_model_deg);
  if (!clean.ok()) return failed(clean.code(), what + " refused: " + clean.message());
  const Joints6 target = clean.value();
  const int speed = std::max(1, std::min(100, speed_pct));
  if (!(options.tol_deg > 0.0) || !(options.ack_timeout_s > 0.0) || !(options.timeout_s > 0.0))
    return failed(err::kBadArgs, what + ": tolerance and time-outs must be positive");

  plc::StatusSnapshot snap;
  if (auto end = onlineSnapshot(ctx, &snap)) return *end;
  if (ctx.path) {
    PlannedPath planned;
    planned.label = ctx.label;
    planned.points_deg = {snap.actual_model_deg, target};
    planned.times_s = {0.0, 0.0};
    ctx.path(planned);
  }
  setPhase(ctx, MotionPhase::Moving, 0, 0);

  double unused = 0.0;
  if (auto end = stallPoint(ctx, StallKind::Local, "move start", &unused)) return *end;
  if (auto out = waitStopLatch(ctx)) return out->result;
  if (auto out = waitRest(ctx, "move start")) return out->result;
  if (auto end = checkEnd(ctx)) return *end;

  Status st = ctx.plc.armPosition(options.force_arm);
  if (!st.ok()) {
    if (ctx.abort.isSet()) return abortCause(ctx.plc, ctx.pause);
    return failed(st.code, what + " refused: " + st.message);
  }
  // a STOP / fault that arrived during the gate write: the start bit is never
  // written behind it (COMMON RULES: after an abort NOTHING new is started)
  if (auto end = checkEnd(ctx)) return *end;
  const Result<int32_t> seq = ctx.plc.pointMove(target, speed);
  if (!seq.ok()) {
    if (ctx.abort.isSet()) return abortCause(ctx.plc, ctx.pause);
    return failed(seq.code(), what + " refused: " + (seq.message().empty() ? "point_move write failed" : seq.message()));
  }

  const plc::AckResult ack =
      ctx.plc.waitCmdAck(seq.value(), ctx.abort, static_cast<int>(options.ack_timeout_s * 1000.0));
  switch (ack.outcome) {
    case plc::AckOutcome::Acked:
      break;
    case plc::AckOutcome::Rejected:
      // the ladder refused the target and cleared D124.1 itself: nothing is queued
      return failed(ack.code.empty() ? std::string(err::kPlcRejected) : ack.code,
                    what + " refused: " + (ack.message.empty() ? "PLC refused the move" : ack.message));
    case plc::AckOutcome::Timeout:
      withdraw(ctx, what);
      if (auto end = checkEnd(ctx)) return *end;
      return failed(err::kPlcTimeout, what + " refused by PLC (check servo/mode)");
    case plc::AckOutcome::Aborted:
      // The start bit IS written and nobody knows whether the ladder took it:
      // a STOP whose pulse went out BEFORE that write does not cancel it, and
      // a request the first gate holds back stays queued (P2.5). Withdraw it
      // like every other request this function gives up on - except behind a
      // PLC fault, where the ladder has dropped it and a STOP pulse would
      // acknowledge a watchdog trip behind the operator's back.
      if (!plcFaulted(ctx.plc)) withdraw(ctx, what);
      return abortCause(ctx.plc, ctx.pause);
    case plc::AckOutcome::Lost: {
      const MotionResult cause = abortCause(ctx.plc, ctx.pause);
      if (cause.outcome == MotionOutcome::Failed || ctx.abort.isSet()) return cause;
      return failed(err::kPlcLost, "PLC lost");  // the link came back meanwhile: still not "stopped"
    }
  }
  if (ack.dropped) {
    // Cmd_Ack advanced, but with E-stop / stop latch / watchdog in the same
    // read: the ladder consumed the request without moving. Nothing is
    // queued, so no STOP is sent (it would also acknowledge a watchdog trip
    // behind the operator's back).
    return failed(ack.code.empty() ? std::string(err::kPlcRejected) : ack.code,
                  what + " refused: " + (ack.message.empty() ? "the PLC dropped the request" : ack.message));
  }

  // ---- wait for the target
  double deadline = steadyNowS() + options.timeout_s;
  bool drop_watch = ack.flags_at_ack.pause_latched;  // triggered-then-paused, or dropped: settled below
  bool drop_armed = false;
  double drop_t0 = 0.0;
  Joints6 drop_ref{};
  for (;;) {
    if (auto end = checkEnd(ctx)) return *end;

    double stalled = 0.0;
    StallOutcome stall_outcome = StallOutcome::NotPaused;
    if (auto end = stallPoint(ctx, StallKind::Hardware, what.c_str(), &stalled, &stall_outcome)) return *end;
    deadline += stalled;

    if (auto end = onlineSnapshot(ctx, &snap)) return *end;
    const Joints6& actual = snap.actual_model_deg;
    if (drop_watch && (!drop_armed || stall_outcome == StallOutcome::Resumed)) {
      // counted from the end of the stall (or from the ack when nobody pauses)
      drop_armed = true;
      drop_t0 = steadyNowS();
      drop_ref = actual;
    }

    bool reached = true;
    for (int j = 0; j < kNumJoints; ++j) {
      const auto k = static_cast<size_t>(j);
      if (!(std::fabs(actual[k] - target[k]) <= options.tol_deg)) reached = false;
    }
    if (reached) return done();

    const double now = steadyNowS();
    if (drop_watch) {
      if (plc::maxJointDelta(actual, drop_ref) > kSettleTolDeg) {
        drop_watch = false;  // it moves: the request was triggered
      } else if (now - drop_t0 >= kMoveJDropCheckS) {
        withdraw(ctx, what);
        return failed(err::kMotionFailed,
                      what + ": the PLC dropped the move while a pause was latched - not executed");
      }
    }
    if (now > deadline) {
      withdraw(ctx, what);
      if (auto end = checkEnd(ctx)) return *end;
      return failed(err::kMotionTimeout, what + " timeout");
    }
    sleepUnlessAborted(ctx.abort, kPollMs);
  }
}

// ---------------------------------------------------------------------------
MotionResult runCtPath(MotionContext& ctx, const std::vector<Joints6>& points_rad, const Pacing& pacing,
                       const CtPathOptions& options) {
  setPhase(ctx, MotionPhase::Moving, 0, 0);
  return runCtPathImpl(ctx, points_rad, pacing, options).result;
}

// ---------------------------------------------------------------------------
MotionResult runWithRetryLadder(MotionContext& ctx, const PlanFn& plan, int speed_pct, const char* what_in,
                                const LadderOptions& options) {
  const std::string what = what_in != nullptr ? what_in : "MOVEL";
  const std::string label = labelOr(ctx, what.c_str());
  if (!plan) return failed(err::kInternal, what + " failed: no planner call");
  if (auto end = checkEnd(ctx)) return *end;
  const int pct = std::max(1, std::min(100, speed_pct));
  const int max_ct = std::max(0, options.ct_retries);
  const int max_plan = std::max(0, options.plan_retries);
  const char* short_text = options.short_path_text != nullptr ? options.short_path_text
                                                              : "straight line falls short of the target";
  int ct_retry = 0;
  int plan_retry = 0;
  int continues = 0;
  constexpr int kMaxContinues = 20;   // a run paused more often than this falls back to the normal retry

  // The step's true start pose: a retry MOVEJs back here so that its re-plan
  // is the taught line again. Taken at rest (a previous MOVEJ counts as done
  // at kMoveJTolDeg while its axes are still creeping).
  if (auto out = waitRest(ctx, "plan")) return out->result;
  plc::StatusSnapshot snap;
  if (auto end = onlineSnapshot(ctx, &snap)) return *end;
  const Joints6 home_deg = snap.actual_model_deg;

  for (;;) {
    if (auto end = checkEnd(ctx)) return *end;
    double unused = 0.0;
    if (auto end = stallPoint(ctx, StallKind::Local, "plan", &unused)) return *end;

    // ---- plan
    setPhase(ctx, MotionPhase::Planning, ct_retry, plan_retry);
    if (auto end = onlineSnapshot(ctx, &snap)) return *end;
    const Joints6 start_rad = degToRad(snap.actual_model_deg);
    // each plan retry shrinks max_step: every waypoint moves along the line,
    // so a marginal IK solve lands somewhere else
    const double step_m = options.step_m * std::pow(kPlanStepShrink, plan_retry);
    const Result<CartesianPath> planned = plan(start_rad, step_m);
    if (auto end = checkEnd(ctx)) return *end;  // stopped / fault while planning

    std::string plan_error;
    std::string plan_code = err::kPlanFailed;
    if (!planned.ok()) {
      if (planned.code() == err::kAborted) return abortCause(ctx.plc, ctx.pause);
      plan_error = planned.message().empty() ? "no path" : planned.message();
      plan_code = planned.code();
    } else if (planned.value().points_rad.size() < 2) {
      plan_error = planned.value().message.empty() ? "no path" : planned.value().message;
    } else if (options.require_full_path && planned.value().fraction < kFullPathFraction) {
      plan_error = std::string(short_text) + " (" + planned.value().message + ")";
    }
    if (!plan_error.empty() && continues > 0 && planned.ok() && planned.value().points_rad.size() < 2 &&
        planned.value().fraction >= kFullPathFraction) {
      // continuing after a pause, and the arm had stopped (practically) on the target
      return done("target reached after the pause");
    }
    if (!plan_error.empty()) {
      emit(ctx, Level::Warn, "movel_plan_fail", label + " " + plan_error);
      if (plan_retry >= max_plan) return failed(plan_code, what + " failed: " + plan_error);
      ++plan_retry;
      const double base_s = std::isfinite(options.plan_backoff_s) && options.plan_backoff_s >= 0.0
                                ? options.plan_backoff_s
                                : kPlanBackoffS;
      const double backoff_s = base_s * std::pow(2.0, plan_retry - 1);  // 2, 4, 8, 16 s
      char buf[160];
      std::snprintf(buf, sizeof(buf), " plan %d/%d backoff %.0fs", plan_retry, max_plan, backoff_s);
      emit(ctx, Level::Warn, "movel_retry", label + buf);
      std::snprintf(buf, sizeof(buf), "plan failed - waiting %.0fs then retrying %d/%d", backoff_s, plan_retry,
                    max_plan);
      setPhase(ctx, MotionPhase::Backoff, ct_retry, plan_retry, buf);
      // the arm is parked the whole time (nothing moved): no settle / rehome
      double until = steadyNowS() + backoff_s;
      while (steadyNowS() < until) {
        if (auto end = checkEnd(ctx)) return *end;
        double stalled = 0.0;
        if (auto end = stallPoint(ctx, StallKind::Local, "plan back-off", &stalled)) return *end;
        until += stalled;
        sleepUnlessAborted(ctx.abort, std::min(20.0, std::max(0.0, (until - steadyNowS()) * 1000.0)));
      }
      continue;
    }

    // ---- run
    setPhase(ctx, MotionPhase::Moving, ct_retry, plan_retry);
    CtPathOptions ct_options;
    ct_options.prefill = options.prefill;
    // on a CT-timeout retry the whole gate is sent again: a stale / failed
    // gate is the prime suspect for a block that never started
    ct_options.force_arm = ct_retry > 0;
    Pacing pacing = Pacing::jointPct(pct);
    if (options.max_tip_speed_mms > 0.0) {  // SAF-2: the planned points are at most step_m apart
      pacing.tip_cap_mms = options.max_tip_speed_mms;
      pacing.seg_len_m = step_m;
    }
    const Outcome run = runCtPathImpl(ctx, planned.value().points_rad, pacing, ct_options);
    if (run.result.ok()) return run.result;
    if (run.from_cause || run.result.outcome == MotionOutcome::Aborted) return run.result;  // never retried
    // Only a CT timeout of a block the operator paused while it was armed. NOT
    // kMotionFailed: that is a PLC stop latch (a STOP from another station, a
    // rejected point) and must end the move.
    if (options.continue_after_pause && run.paused_armed && continues < kMaxContinues &&
        run.result.code == err::kMotionTimeout) {
      // Paused mid-line, and the block ended short of the target: the arm
      // stands ON the taught line. Re-planning from here to the same target is
      // the rest of that line - no rehome back to the step start.
      ++continues;
      emit(ctx, Level::Warn, "movel_continue", label + " paused mid-line - re-plan from the stop point");
      setPhase(ctx, MotionPhase::Settle, ct_retry, plan_retry, "continuing from where the arm stopped");
      if (auto out = waitRest(ctx, "plan")) return out->result;
      continue;                      // plan again from the actual pose (plan() starts from the snapshot)
    }

    if (run.result.code == err::kMotionTimeout && ct_retry < max_ct) {
      // CT timeout: an axis missed its start / ran a stale slot. Wait for the
      // arm to settle, MOVEJ back to the step's own start, then re-plan.
      ++ct_retry;
      char buf[64];
      std::snprintf(buf, sizeof(buf), " %d/%d after timeout", ct_retry, max_ct);
      emit(ctx, Level::Warn, "movel_retry", label + buf);
      std::snprintf(buf, sizeof(buf), "timeout - retry %d/%d", ct_retry, max_ct);
      setPhase(ctx, MotionPhase::Settle, ct_retry, plan_retry, buf);

      // phase 1: two readings kSettlePollS apart that agree - a stale-slot
      // axis may still be creeping. Bounded: rehome anyway after the deadline.
      double settle_deadline = steadyNowS() + kSettleTimeoutS;
      bool have_prev = false;
      Joints6 prev{};
      for (;;) {
        if (auto end = checkEnd(ctx)) return *end;
        double stalled = 0.0;
        if (auto end = stallPoint(ctx, StallKind::Local, "settle", &stalled)) return *end;
        settle_deadline += stalled;
        const Result<plc::StatusSnapshot> st = ctx.plc.readStatus(kStatusWaitMs);
        if (st.ok() && st.value().valid) {
          const Joints6& act = st.value().actual_model_deg;
          const bool still_moving = !have_prev || plc::maxJointDelta(act, prev) > kSettleTolDeg;
          prev = act;
          have_prev = true;
          if (!still_moving) break;
        }
        if (steadyNowS() >= settle_deadline) break;
        sleepUnlessAborted(ctx.abort, kSettlePollS * 1000.0);
      }
      if (auto end = checkEnd(ctx)) return *end;

      // phase 2 + 3: back to where this step began
      emit(ctx, Level::Warn, "movel_rehome", label + " back to step start");
      setPhase(ctx, MotionPhase::Rehome, ct_retry, plan_retry);
      const std::string rehome_what = what + " rehome";
      MoveJointsOptions rehome;
      rehome.force_arm = true;
      rehome.what = rehome_what.c_str();
      const MotionResult back = moveJoints(ctx, home_deg, pct, rehome);
      if (!back.ok()) return back;
      // The rehome counts as done at kMoveJTolDeg while its axes are still
      // arriving: a plan (and a BEND pivot, which is the tool pose + offset)
      // taken now would start up to that far off the step start. Plan from
      // rest, as the first attempt did.
      if (auto out = waitRest(ctx, "plan")) return out->result;
      continue;  // plan again from the step start, with force_arm
    }
    return failed(run.result.code, what + " failed: " + run.result.message);
  }
}

// ---------------------------------------------------------------------------
MotionResult moveLinear(MotionContext& ctx, const Pose& target, int speed_pct, const LadderOptions& options) {
  if (!finitePose(target)) return failed(err::kBadArgs, "MOVEL: the target pose holds a non-finite value");
  Pose goal = target;
  goal.q = quatNormalized(target.q);
  // Already there? (kMoveLAlreadyThereM) - judged at rest from FK of the PLC
  // actuals; any doubt (FK not available) leaves it to the ladder as before.
  if (auto out = waitRest(ctx, "plan")) return out->result;
  {
    plc::StatusSnapshot snap;
    if (auto end = onlineSnapshot(ctx, &snap)) return *end;
    const Result<Pose> here = ctx.planner.computeFk(degToRad(snap.actual_model_deg));
    if (auto end = checkEnd(ctx)) return *end;
    if (here.ok() && finitePose(here.value())) {
      const Pose& h = here.value();
      const double dx = goal.pos_m[0] - h.pos_m[0];
      const double dy = goal.pos_m[1] - h.pos_m[1];
      const double dz = goal.pos_m[2] - h.pos_m[2];
      const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
      const Quat qh = quatNormalized(h.q);
      const double dot = std::fabs(qh.w * goal.q.w + qh.x * goal.q.x + qh.y * goal.q.y + qh.z * goal.q.z);
      const double rot = 2.0 * std::acos(std::min(1.0, dot));
      if (dist <= kMoveLAlreadyThereM && rot <= kMoveLAlreadyThereRad) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "already at the target (%.2f mm, %.2f deg) - nothing to move", dist * 1000.0,
                      rot * kRadToDeg);
        return done(buf);
      }
    }
  }
  const PlanFn plan = [&ctx, goal](const Joints6& start_rad, double max_step_m) {
    return ctx.planner.computeCartesianPath(start_rad, {goal}, max_step_m);
  };
  LadderOptions movel_options = options;
  movel_options.continue_after_pause = true;   // the target is absolute: re-planning mid-line is the rest of the line
  return runWithRetryLadder(ctx, plan, speed_pct, "MOVEL", movel_options);
}

namespace {

/// Tip pose + pivot + orbit waypoints of a bend, from the VERIFIED tool pose.
Result<std::vector<Pose>> bendWaypoints(MotionContext& ctx, const BendRequest& request) {
  const Result<Pose> tip = verifiedTipPose(ctx.plc, ctx.planner, ctx.pose, &ctx.abort);
  if (!tip.ok()) return tip.status();
  const Vec3 pivot = request.pivot_world_m.has_value() ? *request.pivot_world_m
                                                        : pivotFromOffset(tip.value(), request.offset_tool_m);
  std::vector<Pose> waypoints = pivotWaypoints(tip.value(), pivot, request.angle_rad, kCartStepRad);
  if (waypoints.empty()) return Status::Error(err::kBadArgs, "bend: pivot or angle is not usable");
  return waypoints;
}

std::optional<MotionResult> bendRequestRefusal(const BendRequest& request) {
  if (!std::isfinite(request.angle_rad)) return failed(err::kBadArgs, "bend angle is not a number");
  if (std::fabs(request.angle_rad) < 1e-6) return failed(err::kBadArgs, "bend angle = 0");
  const Vec3& off = request.offset_tool_m;
  if (!std::isfinite(off[0]) || !std::isfinite(off[1]) || !std::isfinite(off[2]))
    return failed(err::kBadArgs, "bend offset is not a number");
  if (request.pivot_world_m.has_value()) {
    const Vec3& p = *request.pivot_world_m;
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]))
      return failed(err::kBadArgs, "bend pivot is not a number");
  }
  return std::nullopt;
}

}  // namespace

MotionResult bendProgram(MotionContext& ctx, const BendRequest& request, int speed_pct,
                         const LadderOptions& options) {
  if (auto refusal = bendRequestRefusal(request)) return *refusal;
  LadderOptions bend_options = options;
  bend_options.short_path_text = "bend arc incomplete - reach/collision limit";
  // The pivot is recomputed by every plan attempt: after a rehome the pose -
  // and so the pivot - is the original one.
  const PlanFn plan = [&ctx, request](const Joints6& start_rad, double max_step_m) -> Result<CartesianPath> {
    const Result<std::vector<Pose>> waypoints = bendWaypoints(ctx, request);
    if (!waypoints.ok()) return waypoints.status();
    return ctx.planner.computeCartesianPath(start_rad, waypoints.value(), max_step_m);
  };
  return runWithRetryLadder(ctx, plan, speed_pct, "BEND", bend_options);
}

MotionResult bendManual(MotionContext& ctx, const BendRequest& request, double speed_dps_in) {
  double speed_dps = speed_dps_in;
  if (auto end = checkEnd(ctx)) return *end;
  if (auto refusal = bendRequestRefusal(request)) return *refusal;
  if (!(speed_dps > 0.0) || !std::isfinite(speed_dps)) return failed(err::kBadArgs, "bend speed must be > 0 deg/s");
  // manual mode: never faster than the reorient cap of the jog, whatever the
  // caller hands in (the reference's spin box ended at CARTJOG_MAX_ROT_DPS)
  speed_dps = std::min(speed_dps, kCartMaxRotDps);

  // waypoint every kCartStepRad but land EXACTLY on the angle
  const double total = std::fabs(request.angle_rad);
  const int n = std::max(1, static_cast<int>(std::ceil(total / kCartStepRad - 1e-9)));
  const double step_rad = total / static_cast<double>(n);
  const double nominal_s = step_rad * kRadToDeg / speed_dps;

  setPhase(ctx, MotionPhase::Planning, 0, 0);
  if (auto out = waitRest(ctx, "plan")) return out->result;
  plc::StatusSnapshot snap;
  if (auto end = onlineSnapshot(ctx, &snap)) return *end;
  const Joints6 start_rad = degToRad(snap.actual_model_deg);
  const Result<std::vector<Pose>> waypoints = bendWaypoints(ctx, request);
  if (auto end = checkEnd(ctx)) return *end;
  if (!waypoints.ok()) return failed(waypoints.code(), "Bend failed: " + waypoints.message());
  const Result<CartesianPath> planned = ctx.planner.computeCartesianPath(start_rad, waypoints.value(), kCartStepM);
  if (auto end = checkEnd(ctx)) return *end;
  if (!planned.ok()) return failed(planned.code(), "Bend failed: " + planned.message());
  if (planned.value().points_rad.size() < 2) return failed(err::kPlanFailed, "Bend failed: no path");

  setPhase(ctx, MotionPhase::Moving, 0, 0);
  CtPathOptions ct_options;
  ct_options.prefill = kCartJogPrefill;
  const Outcome run = runCtPathImpl(ctx, planned.value().points_rad, Pacing::cartesian(nominal_s), ct_options);
  if (!run.result.ok()) return run.result;
  // a partial arc is executed as far as it was planned - say so
  const bool partial = planned.value().fraction < kFullPathFraction;
  return done(std::string(partial ? "partial bend arc executed (" : "bend done (") + planned.value().message + ")");
}

// ---------------------------------------------------------------------------
MotionResult goToPose(MotionContext& ctx, const Pose& target, int speed_pct, bool linear) {
  if (!finitePose(target)) return failed(err::kBadArgs, "Go to pose: the target pose holds a non-finite value");
  if (linear) {
    LadderOptions options;
    options.ct_retries = 0;
    options.plan_retries = 0;
    return moveLinear(ctx, target, speed_pct, options);
  }
  if (auto end = checkEnd(ctx)) return *end;
  setPhase(ctx, MotionPhase::Planning, 0, 0);
  // seeded where the arm will really start from
  if (auto out = waitRest(ctx, "plan")) return out->result;
  plc::StatusSnapshot snap;
  if (auto end = onlineSnapshot(ctx, &snap)) return *end;
  Pose goal = target;
  goal.q = quatNormalized(target.q);
  const Result<Joints6> ik = ctx.planner.computeIk(goal, degToRad(snap.actual_model_deg), true);
  if (auto end = checkEnd(ctx)) return *end;
  if (!ik.ok()) return failed(ik.code(), "Go to pose failed: " + ik.message());
  const Result<Joints6> clean = checkTargetDeg(radToDeg(ik.value()));
  if (!clean.ok()) return failed(clean.code(), "Go to pose refused: " + clean.message());
  MoveJointsOptions options;
  options.what = "Go to pose";
  return moveJoints(ctx, clean.value(), speed_pct, options);
}

}  // namespace rmc::motion
