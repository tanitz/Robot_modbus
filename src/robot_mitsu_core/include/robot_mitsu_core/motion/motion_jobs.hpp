// robot_mitsu_core/motion/motion_jobs.hpp
//
// The blocking motion primitives. Each function runs ONE motion to its end on
// the calling (worker) thread and is abortable (ctx.abort) and pausable
// (ctx.pause). They are what the sequencer steps, the go-to / bend commands
// and the Cartesian jog are built from.
//
// Ports (gui/program_ui.py unless stated):
//   moveJoints      _dispatch MOVEJ/HOME + _tick 'movej_wait'; gui/points.py
//                   PointsPanel._goto (go-to-point)
//   runCtPath       _movel_worker; gui/Jog_controll.py _cart_worker /
//                   _on_cart_path (pacing, downsample); gui/gui_main.py
//                   _ct_plan_start_error (the plan-start guard)
//   moveLinear      _dispatch MOVEL + 'movel_run' / 'movel_backoff' /
//                   'movel_settle' / 'movel_rehome' (the retry ladder)
//   bendProgram     _dispatch BEND (same ladder, pivot planner)
//   bendManual      gui/Jog_controll.py _bend_begin
//   goToPose        replaces GuiNode.move_tip_to_pose (see OPEN_ISSUES.md:
//                   no MoveGroup planning any more)
//
// COMMON RULES (binding)
//   * never called while another job runs (JobRunner guarantees it);
//   * every function first checks ctx.abort; after an abort NOTHING new is
//     started;
//   * THE STOP LATCH is waited out HERE and only here: moveJoints and
//     runCtPath call Plc::waitStopped (bounded by kStopWaitS) before they
//     arm. A time-out is Failed, code `stopping`, "PLC still stopping (stop
//     latch never cleared)". The sequencer does NOT wait a second time;
//   * START ONLY FROM REST: the ladder takes "an axis is BUSY" for "my start
//     was accepted" (sections 15 / 24): a point_move or a CT arm sent while
//     an axis is still finishing the previous motion is acknowledged and then
//     runs on some axes only, or not at all (OPEN_ISSUES "From plcsim" P2.1,
//     P2.4). A step that follows another within milliseconds would hit this
//     (the reference's 100 ms tick hid it; a MOVEJ counts as done at
//     kMoveJTolDeg while its axes are still creeping). Therefore, after
//     waitStopped and BEFORE armPosition, moveJoints and runCtPath wait until
//     two status reads kPreStartSteadyMs apart differ by less than
//     kSettleTolDeg on every axis (bounded by kSettleTimeoutS, then they
//     carry on; pausable with a Local stall, abortable);
//   * every function that used CT releases ownership (Plc::ctOwner(false))
//     before it returns, whatever the outcome;
//   * A REQUEST THE LADDER DID NOT TAKE IS WITHDRAWN: when moveJoints gives up
//     on a point_move (ack time-out, motion time-out, drop) it sends
//     Plc::stop() before it returns. The ladder keeps an unacknowledged
//     Cmd_Seq + D124.1 QUEUED and would start that move the moment its gate
//     opens - e.g. at the next Servo ON (OPEN_ISSUES "From plcsim" P2.5);
//   * WHY A MOTION ENDED is decided by abortCause() below and by nothing
//     else - at every poll, and whenever the abort flag, a non-proceed stall
//     or a stream outcome Aborted / Stopped / Refused(estop, alarm, watchdog,
//     plc_lost) is seen. It gives the SAME answer whichever thread noticed
//     the problem first (the main loop sets the abort flag on FAULT entry,
//     the pause hook sets it on a cancelled pause): a fault is reported as
//     the fault, not as "stopped";
//   * alarm / E-stop / watchdog / link loss during a motion -> Failed with
//     that code, never a retry (a retry would request Servo ON by itself);
//   * the planned joint path of EVERY motion is handed to ctx.path before
//     anything is loaded (3D view + motion log): runCtPath for a CT block;
//     moveJoints for a classic move, as {current, target} with times {0, 0};
//   * events: the motion functions emit movel_retry, movel_plan_fail,
//     movel_rehome, movel_downsample. They do NOT emit pause / resume (the
//     PauseGate does) nor step_dispatch / program events (the sequencer / app);
//   * messages are the reference texts ("MOVEJ refused by PLC (check
//     servo/mode)", "servo never reached the target (CT timeout)", "CT start
//     refused (...)", "straight line falls short of the target (...)").
// ADDED BY THE REVIEW (nothing above is changed):
//   * "at rest" of START ONLY FROM REST is decided by RestDetector (below);
//   * moveJoints also withdraws (Plc::stop()) a point_move whose acknowledge
//     it stops waiting for because the abort flag was set - unless a PLC
//     fault is present; a STOP / fault during the gate write means the start
//     bit is never written;
//   * the retry ladder waits for rest again after the rehome, before it
//     plans the retry;
//   * bendManual never runs faster than kCartMaxRotDps.
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/motion/pause_coordinator.hpp"
#include "robot_mitsu_core/motion/planner.hpp"
#include "robot_mitsu_core/plc/plc_interface.hpp"

namespace rmc::motion {

/// What a running motion is doing right now (for the UI progress text and
/// the sequencer's Progress).
enum class MotionPhase { Idle, Planning, Moving, Backoff, Settle, Rehome };
struct PhaseInfo {
  MotionPhase phase{MotionPhase::Idle};
  int ct_retry{0};      ///< CT-timeout retries used so far (max kMoveLRetries)
  int plan_retry{0};    ///< plan retries used so far (max kPlanRetries)
  std::string text;     ///< e.g. "plan failed - waiting 4s then retrying 2/4"
  /// ADDED in the final round (SAF-2, additive): > 0 when the block that is
  /// about to run is paced under a tool-speed cap (Pacing::tip_cap_mms) - the
  /// peak tool speed it will run at, mm/s. 0 = no cap applies.
  double tip_speed_mms{0.0};
};

struct MotionContext {
  plc::Plc& plc;
  Planner& planner;
  PoseSource& pose;
  AbortFlag abort;
  PauseGate* pause{nullptr};              ///< nullptr = not pausable
  EventSink events;                       ///< may be empty
  PathSink path;                          ///< may be empty
  std::string label;                      ///< step label / job name for events and paths
  std::function<void(const PhaseInfo&)> on_phase;  ///< may be empty; called on the worker thread
};

enum class MotionOutcome { Done, Aborted, Failed };
struct MotionResult {
  MotionOutcome outcome{MotionOutcome::Failed};
  std::string code;     ///< "" for Done, "aborted" for Aborted, else the error code
  std::string message;
  bool ok() const { return outcome == MotionOutcome::Done; }
};

// ---------------------------------------------------------------------------
/// THE precedence for "why did this motion / run end" (HEADER-ONLY, complete;
/// used by every motion function and by the sequencer, so the answer does not
/// depend on which thread saw the problem first):
///   1. link not Online                 -> Failed  plc_lost  "PLC lost"
///   2. E-stop                          -> Failed  estop     "E-STOP active"
///      alarm != 0                      -> Failed  alarm     "PLC alarm <n>"
///      watchdog trip                   -> Failed  watchdog  "PLC watchdog tripped (heartbeat lost)"
///   3. pause->lastFailure() not ok     -> Failed  its code and message
///      ("pause cancelled by the PLC (stop) - program stopped",
///       "PLC lost (no status while paused) - program stopped")
///   4. otherwise                       -> Aborted aborted   "stopped"
/// The sequencer appends " - program aborted" to the three texts of rule 2
/// (the reference's finish texts); manual jobs use them as they are.
/// Reads only the cached snapshot: non-blocking.
inline MotionResult abortCause(const plc::Plc& plc, const PauseGate* pause) {
  const plc::StatusSnapshot s = plc.snapshot();
  if (s.link != plc::LinkState::Online) return {MotionOutcome::Failed, err::kPlcLost, "PLC lost"};
  if (s.valid && !s.monitor_only) {
    if (s.flags.estop) return {MotionOutcome::Failed, err::kEstop, "E-STOP active"};
    if (s.alarm_code != 0)
      return {MotionOutcome::Failed, err::kAlarm, "PLC alarm " + std::to_string(s.alarm_code)};
    if (s.flags.hb_trip) return {MotionOutcome::Failed, err::kWatchdog, "PLC watchdog tripped (heartbeat lost)"};
  }
  if (pause != nullptr) {
    const Status f = pause->lastFailure();
    if (!f.ok()) return {MotionOutcome::Failed, f.code, f.message};
  }
  return {MotionOutcome::Aborted, err::kAborted, "stopped"};
}
/// true when abortCause() would report a PLC fault (rules 1-2) right now -
/// the per-poll check of a wait loop.
inline bool plcFaulted(const plc::Plc& plc) {
  const MotionResult r = abortCause(plc, nullptr);
  return r.outcome == MotionOutcome::Failed;
}

// ---------------------------------------------------------------------------
/// ADDED by the motion review (additive, HEADER-ONLY, complete): THE "is the
/// arm at rest?" decision of START ONLY FROM REST, shared by moveJoints /
/// runCtPath / the retry ladder and the Cartesian jog. Rest is judged from the
/// actual positions (model degrees) of successive status reads, and - through
/// feed(StatusSnapshot) - additionally from D212.D (any axis BUSY, I1) when the
/// ladder has the protocol marker:
///   * the first reading is the reference;
///   * a reading kSettleTolDeg or more away from the reference: moving - it
///     becomes the new reference;
///   * a reading at least kPreStartSteadyMs after the reference and less than
///     kRestQuietDeg away: AT REST (the normal case - no extra wait);
///   * in between (a slow axis, or position jitter): keep comparing with the
///     SAME reference; AT REST only when kRestSlowWindowMs passed without the
///     arm leaving kSettleTolDeg (see motion_constants.hpp for why).
/// Not thread-safe: one detector per wait, on the worker thread.
class RestDetector {
 public:
  /// Feed one status read taken at `now_s` (steadyNowS()). -> true: at rest.
  bool feed(const Joints6& actual_deg, double now_s) {
    if (!have_ref_) {
      ref_ = actual_deg;
      ref_s_ = now_s;
      have_ref_ = true;
      return false;
    }
    double delta = 0.0;
    bool finite = true;
    for (int j = 0; j < kNumJoints; ++j) {
      const auto k = static_cast<size_t>(j);
      const double d = actual_deg[k] > ref_[k] ? actual_deg[k] - ref_[k] : ref_[k] - actual_deg[k];
      if (!(d == d)) finite = false;  // NaN never proves rest
      if (d > delta) delta = d;
    }
    if (!finite || delta >= kSettleTolDeg) {
      ref_ = actual_deg;
      ref_s_ = now_s;
      return false;
    }
    const double dt_ms = (now_s - ref_s_) * 1000.0;
    if (dt_ms + 0.5 < static_cast<double>(kPreStartSteadyMs)) return false;  // too early to tell
    if (delta < kRestQuietDeg) return true;
    return dt_ms + 0.5 >= static_cast<double>(kRestSlowWindowMs);
  }
  /// ADDED in the integration round (I1, additive): feed a whole status
  /// snapshot. With the protocol marker the ladder reports D212.D = any axis
  /// BUSY ([Md.141]); while it is set the arm is NOT at rest, whatever the
  /// positions say (a slow axis creeping below kRestQuietDeg / a straggler of
  /// a CT block - MR4). Without the marker (or a ladder that never sets the
  /// bit) the position test alone decides, as before. The positions are fed
  /// in either case, so the steady time already counts while the bit is set.
  bool feed(const plc::StatusSnapshot& snap, double now_s) {
    const bool positions_at_rest = feed(snap.actual_model_deg, now_s);
    if (snap.flags.proto34 && snap.flags.any_busy) return false;
    return positions_at_rest;
  }
  /// Forget the reference (after a pause: the readings before it say nothing).
  void reset() { have_ref_ = false; }

 private:
  bool have_ref_{false};
  Joints6 ref_{};
  double ref_s_{0.0};
};

// ---------------------------------------------------------------------------
/// THE tool pose for anything that is stored or moved to (teach, record,
/// calibration sample, jog line start, bend pivot, MOVEL "<last point>").
/// TF arrives over a ROS topic; ARCHITECTURE 2.4 demands that nothing a third
/// party publishes can steer a motion, so the TF pose is accepted only when
/// it agrees with FK of the PLC's own actual joints:
///   joints = currentJointsRad(plc)                     (no_pose when none)
///   fk     = planner.computeFk(joints)                 (planner_unavailable / timeout pass through)
///   tf     = pose.tipPose()
///   agree  = |tf.pos - fk.pos| <= kPoseAgreeM and the rotation between the
///            two quaternions <= kPoseAgreeRad
/// Not agreeing (or no TF yet): re-read joints + TF + FK every 20 ms for up
/// to kPoseAgreeWaitMs (TF lags the joints by 20-40 ms while the arm
/// settles), then no_pose "tool pose (TF) disagrees with the PLC joints by
/// <d> mm / <a> deg - is another node publishing /joint_states or /tf?" (or
/// "no tool pose (TF) yet"). -> the TF pose (bit-identical to what the UI
/// shows). BLOCKING up to the FK time-out + kPoseAgreeWaitMs: worker or
/// command-pool thread, never the main loop / the executor. `abort` (may be
/// nullptr) ends the wait with `aborted`.
Result<Pose> verifiedTipPose(const plc::Plc& plc, Planner& planner, const PoseSource& pose,
                             const AbortFlag* abort = nullptr);

// ---------------------------------------------------------------------------
struct MoveJointsOptions {
  double tol_deg{kMoveJTolDeg};        ///< done when every axis is this close
  double ack_timeout_s{kMoveJAckS};
  double timeout_s{kMoveJTimeoutS};
  bool force_arm{false};               ///< re-send the whole gate (rehome after a CT timeout)
  const char* what{"MOVEJ"};           ///< prefix of messages: "MOVEJ" / "HOME" / "Go to" / "MOVEL rehome"
};
/// Classic joint move: ctx.path({current, target}) -> waitStopped (bounded by
/// kStopWaitS) -> armPosition -> pointMove -> waitCmdAck:
///   Rejected            "<what> refused: PLC refused the move ...";
///   Timeout             Plc::stop() (withdraw the queued request), then
///                       "<what> refused by PLC (check servo/mode)";
///   Acked + dropped     Failed, AckResult::code, "<what> refused: <AckResult::message>"
///                       (the ladder consumed the request without moving);
///   Acked               wait until every axis is within tol (timeout:
///                       "<what> timeout").
/// While waiting it calls ctx.pause->stall(Hardware) each poll and extends
/// its deadlines by the stalled time; each poll also checks plcFaulted().
/// Acked with flags_at_ack.pause_latched (not `dropped`): the move may have
/// been triggered and then paused (the normal case - the stall handles it),
/// or dropped because the latch was already set. It is settled after the
/// pause is over: when, counted from the end of that stall, no axis moved
/// more than kSettleTolDeg for kMoveJDropCheckS and the target is not
/// reached -> Failed motion_failed "<what>: the PLC dropped the move while a
/// pause was latched - not executed".
MotionResult moveJoints(MotionContext& ctx, const Joints6& target_model_deg, int speed_pct,
                        const MoveJointsOptions& options = {});

// ---------------------------------------------------------------------------
/// How a CT block is paced.
struct Pacing {
  enum class Kind { JointPct, Cartesian };
  Kind kind{Kind::JointPct};
  double pct{30.0};        ///< JointPct: bottleneck axis at pct % of servo max (ct_seg_times)
  double nominal_s{0.1};   ///< Cartesian: seconds per waypoint (ct_seg_times_cart)
  /// ADDED in the final round (SAF-2, additive, JointPct only): TOOL-SPEED
  /// CAP. When both are > 0 no segment is run in less than seg_len_m /
  /// tip_cap_mms, i.e. the tool never moves faster than tip_cap_mms as long
  /// as no planned segment is longer than seg_len_m - which holds for every
  /// Planner::computeCartesianPath(max_step_m = seg_len_m) result (points are
  /// at most max_step apart; the same assumption the Cartesian jog paces
  /// with). Segments the % speed already runs slower are not changed. The
  /// block reports its peak tool speed through ctx.on_phase
  /// (PhaseInfo::tip_speed_mms) and the event `tip_speed`.
  double tip_cap_mms{0.0};
  double seg_len_m{0.0};
  static Pacing jointPct(double pct) { return {Kind::JointPct, pct, 0.0}; }
  static Pacing cartesian(double nominal_s) { return {Kind::Cartesian, 0.0, nominal_s}; }
};

struct CtPathOptions {
  int prefill{kCartJogPrefill};
  bool force_arm{false};
};
/// Run an already planned joint path (points_rad[0] = start) as ONE CT block:
/// PLAN-START GUARD (points_rad[0] must be within kPlanStartTolDeg of the PLC
/// actuals on every joint, else Failed plan_failed "the plan starts at J<n> =
/// <a> deg but the servo is at <b> deg (more than 0.5 deg apart) - plan again
/// from the current position"; nothing is loaded) -> pacing (plc/ct_math.hpp)
/// -> ctDownsample (event movel_downsample when it thinned) -> ctx.path ->
/// waitStopped -> jogSpeed(pct or the block's peak pct) -> armPosition ->
/// ctStream (with ctx.pause->ctStreamHook) -> ctOwner(false).
/// Outcome mapping:
///   stream Done -> Done;
///   Aborted / Stopped / Refused with a PLC fault or a failed pause -> abortCause();
///   Timeout -> Failed, code motion_timeout, "servo never reached the target (CT timeout)";
///   Stopped -> Failed, motion_failed, "CT block stopped (<reason>)";
///   Refused -> Failed, the stream's code, "CT start refused (<reason>; <missing gate conditions>)".
MotionResult runCtPath(MotionContext& ctx, const std::vector<Joints6>& points_rad, const Pacing& pacing,
                       const CtPathOptions& options = {});

// ---------------------------------------------------------------------------
struct LadderOptions {
  bool require_full_path{true};   ///< fraction < kFullPathFraction is a plan failure
  int prefill{kMoveLPrefill};
  int ct_retries{kMoveLRetries};  ///< after a CT timeout: settle -> MOVEJ back to the step start -> re-plan
  int plan_retries{kPlanRetries}; ///< back-off 2, 4, 8, 16 s; max_step shrinks by 0.75 per retry
  double step_m{kCartStepM};
  /// Text of the "path is not complete" plan failure; "(<planner message>)"
  /// is appended. moveLinear uses the default; bendProgram passes "bend arc
  /// incomplete - reach/collision limit" (the reference's BEND text).
  const char* short_path_text{"straight line falls short of the target"};
  /// ADDED by the motion implementer (additive, last member): the BASE of the
  /// plan back-off, seconds; it doubles per attempt (reference:
  /// PROG_PLAN_BACKOFF_S = 2 -> 2, 4, 8, 16 s). Production code leaves the
  /// default; unit tests shorten it.
  double plan_backoff_s{kPlanBackoffS};
  /// ADDED in the final round (SAF-2, additive, last member): > 0 = the tool
  /// speed of the line is capped at this many mm/s (Pacing::tip_cap_mms with
  /// seg_len_m = the plan's max_step). 0 (default, every PROGRAM step) = %
  /// pacing only, as before. app/ sets motion.cart_speed_mms_max for the
  /// MANUAL straight-line go-to (move.pose linear).
  double max_tip_speed_mms{0.0};
  /// ADDED 2026-11-23 (field test, additive): a block that was PAUSED mid-line
  /// and then ends short of its target (CT timeout / stopped) is continued
  /// from where the arm stopped - settle, then re-plan from the actual pose to
  /// the same target - instead of the settle -> rehome -> re-plan retry, which
  /// drove the arm BACK along the line first. Does not use ct_retries. Only
  /// for a plan whose target does not depend on the start pose (MOVEL: true;
  /// BEND keeps false - its arc is relative to the start).
  bool continue_after_pause{false};
};
/// A planner call for the retry ladder: given the current start joints (rad)
/// and the max_step for this attempt, return the Cartesian path.
using PlanFn = std::function<Result<CartesianPath>(const Joints6& start_rad, double max_step_m)>;

/// THE retry ladder of the reference sequencer, generic over the planner:
///   snapshot the start joints ("home") -> plan(start, step) ->
///     plan failed / fraction short (options.short_path_text): event
///       movel_plan_fail; if plan retries are left: wait base * 2^(n-1) s
///       (pausable with a Local stall, abortable), shrink the step, plan
///       again; else Failed plan_failed "<what> failed: <msg>";
///   runCtPath(JointPct speed) ->
///     Done -> Done;
///     Timeout and CT retries left: event movel_retry; wait until two
///       readings kSettlePollS apart differ less than kSettleTolDeg (or
///       kSettleTimeoutS), event movel_rehome, moveJoints(home, force_arm,
///       what "<what> rehome"), then plan again from there with force_arm;
///     Aborted, or Failed with a PLC fault / failed pause (abortCause) ->
///       returned unchanged - never retried;
///     anything else -> Failed "<what> failed: <msg>".
/// `what` = "MOVEL" / "BEND".
MotionResult runWithRetryLadder(MotionContext& ctx, const PlanFn& plan, int speed_pct, const char* what,
                                const LadderOptions& options = {});

/// Program MOVEL: straight line from the current pose to `target`
/// (compute_cartesian_path with ONE waypoint) through the retry ladder.
MotionResult moveLinear(MotionContext& ctx, const Pose& target, int speed_pct, const LadderOptions& options = {});

struct BendRequest {
  /// Absolute pivot (a calibrated die-centre point). When empty the pivot is
  /// the current tip pose (verifiedTipPose) + offset_tool_m, snapshotted when
  /// the motion is planned.
  std::optional<Vec3> pivot_world_m;
  Vec3 offset_tool_m{0, 0, 0};
  double angle_rad{0.0};  ///< about World-Y through the pivot; sign = direction
};
/// Program BEND: full arc required, speed in %, retry ladder (it replaces
/// options.short_path_text by the bend text). The pivot is recomputed by each
/// plan attempt (after a rehome the pose - and so the pivot - is the original
/// one). |angle| < 1e-6: Failed bad_args "bend angle = 0".
MotionResult bendProgram(MotionContext& ctx, const BendRequest& request, int speed_pct,
                         const LadderOptions& options = {});
/// Bend panel: single shot, Cartesian pacing at `speed_dps` about the pivot
/// (nominal_s = step_deg / speed_dps), a partial arc is executed as far as it
/// was planned, no retries.
MotionResult bendManual(MotionContext& ctx, const BendRequest& request, double speed_dps);

/// Go to an absolute tip pose.
///   linear == false: compute_ik (seed = current joints, avoid collisions) ->
///     checkTargetDeg -> moveJoints (what "Go to pose"). The path between is
///     the servo's joint interpolation and is NOT collision-checked.
///   linear == true: moveLinear with ct/plan retries = 0.
MotionResult goToPose(MotionContext& ctx, const Pose& target, int speed_pct, bool linear = false);

/// Current joints in radians from the PLC snapshot, or an error (no_pose)
/// when the link is not online / no valid status yet.
Result<Joints6> currentJointsRad(const plc::Plc& plc);

// ---------------------------------------------------------------------------
/// The three motions a program step can start, as replaceable functions - the
/// seam that lets the sequencer be unit-tested without this module being
/// finished (seq::SequencerDeps::ops). Production: MotionOps::real(), which
/// binds the free functions above; a test passes lambdas that record the call
/// and return a MotionResult.
struct MotionOps {
  std::function<MotionResult(MotionContext&, const Joints6& target_model_deg, int speed_pct,
                             const MoveJointsOptions&)> moveJoints;
  std::function<MotionResult(MotionContext&, const Pose& target, int speed_pct, const LadderOptions&)> moveLinear;
  std::function<MotionResult(MotionContext&, const BendRequest&, int speed_pct, const LadderOptions&)> bendProgram;
  /// The current tool pose for MOVEL "<last point>" (production:
  /// verifiedTipPose(ctx.plc, ctx.planner, ctx.pose, &ctx.abort)).
  std::function<Result<Pose>(MotionContext&)> tipPose;

  /// The production binding (header-only, complete).
  static MotionOps real() {
    MotionOps ops;
    ops.moveJoints = [](MotionContext& ctx, const Joints6& target_model_deg, int speed_pct,
                        const MoveJointsOptions& options) {
      return rmc::motion::moveJoints(ctx, target_model_deg, speed_pct, options);
    };
    ops.moveLinear = [](MotionContext& ctx, const Pose& target, int speed_pct, const LadderOptions& options) {
      return rmc::motion::moveLinear(ctx, target, speed_pct, options);
    };
    ops.bendProgram = [](MotionContext& ctx, const BendRequest& request, int speed_pct,
                         const LadderOptions& options) {
      return rmc::motion::bendProgram(ctx, request, speed_pct, options);
    };
    ops.tipPose = [](MotionContext& ctx) { return verifiedTipPose(ctx.plc, ctx.planner, ctx.pose, &ctx.abort); };
    return ops;
  }
};

}  // namespace rmc::motion
