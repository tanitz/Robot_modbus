// robot_mitsu_core/motion/jog_controller.hpp
//
// JogController - joint hold-to-jog (D126 bits) and Cartesian tap / hold jog
// (straight line -> one CT block, auto-extend). Port of class JogController in
// gui/Jog_controll.py; the tap-vs-hold decision (280 ms) stays in the UI as
// in the reference (GoToPosePanel._on_btn_pressed) - the core gets an explicit
// "step" or "hold" request.
//
// DEADMAN (ARCHITECTURE 5, layer 2): a JOINT jog and a Cartesian HOLD are
// "held" sessions. The UI sends jog.keepalive every 100 ms; tick() stops the
// session when the newest keepalive is older than
// JogOptions::keepalive_timeout_ms (300 ms) - event "jog_deadman". The start
// call itself counts as the first keepalive. A keepalive counts with the
// time the server RECEIVED it (steady clock), not the time it was handled:
// one that sat in a queue does not refresh the deadman beyond its real age.
// A Cartesian STEP (tap) is not held: it completes its step size by itself
// (reference behaviour) and is ended early only by stop()/abortAll().
// app/ additionally calls stop() when the controlling WebSocket closes or the
// control token is released.
//
// SESSIONS: at most one. Every accepted start gets a SESSION ID (> 0, unique
// per core run, never reused). keepalive() and stop() name the session they
// mean: a stale timer of an earlier button cannot keep a newer session alive
// and a late jog.stop cannot end it. A Cartesian session runs on the shared
// JobRunner, so it also excludes every other motion job.
//
// STOP VERSUS START (binding - common/cancel.hpp StopEpoch): every start
// takes the stop epoch the CALLER sampled before its own checks.
//   * on entry: !deps.stop_epoch.current(epoch) -> `aborted` ("stopped"),
//     nothing is written;
//   * joint: after the jog bit was written the epoch is checked AGAIN; when
//     it changed, the start undoes itself (jogBit off, one retry, then
//     Plc::safeStop()) and returns `aborted`;
//   * Cartesian: the session is started with JobRunner::start(...,
//     still_valid = epoch is current), and the worker re-checks before the
//     plan is armed.
//   abortAll() also ends whatever start is in progress on another thread
//   (internal generation counter), so the order "stop first, then the start
//   finishes" can never leave a jog bit set or a line running.
// REQUIRED TESTS (motion implementer): for joint and Cartesian starts, (a) the
// epoch is bumped before the call, (b) it is bumped / abortAll() is called
// between the start's first and last write (fake Plc that calls back from
// jogBit) - in both cases D126 ends 0 and active() is false.
//   joint  : armPosition -> jogSpeed(speed_pct) -> jogBit(joint, sign, on).
//            stop: jogBit(off), one retry, then safeStop() ("Jog release write
//            FAILED - STOP sent instead").
//   step   : verifiedTipPose -> lineWaypoints for exactly one step (mm or
//            deg) -> plan -> runCtPath(Cartesian pacing, options.prefill);
//            ends at its own pattern-0 point.
//   hold   : line of kCartMaxDistM / kCartMaxRotRad from verifiedTipPose;
//            when the line ends with
//            Done while the hold is still alive, wait kCartExtendDelayMs and
//            plan a fresh line from the current pose (auto-extend) - it only
//            truly stops at reach / collision limits (empty plan) or on stop().
//            stop: Plc::stop() first (one retry), then the abort flag.
//   pacing : translation nominal_s = (dist / n) / (speed_mms / 1000) with
//            n = ceil(dist / kCartStepM); rotation step = max_rot / ceil(max_rot
//            / kCartStepRad), nominal_s = step_deg / rot_dps, rot_dps =
//            max(kCartMinRotDps, speed_mms / kCartMaxLinMms * kCartMaxRotDps).
//            speed_mms is clamped to 1..kCartMaxLinMms.
//
// LIMIT NOTICE (notify_limits): while a joint jog is held and the axis parks
// within kLimitHitDeg of the limit it is jogged TOWARDS, one event
// "jog_limit" (Warn, "J3 at limit +150.0 deg - axis stopped in hardware (only
// - jog possible)") per hold; JogStatus::limit_joint shows it.
//
// NOTES OF THE IMPLEMENTATION (motion implementer; additions, nothing above
// is changed):
//   * abortAll() never calls the done callback itself (it is "flags only" and
//     may be called with the caller's locks held). The end of a JOINT session
//     it forgot is delivered by the next tick(); a Cartesian session reports
//     its end from the worker as always. active() is false at once either way.
//   * tick() on alarm / E-stop / watchdog during a JOINT jog also sends ONE
//     jog-bit release (then safeStop() if that fails) while the link is
//     Online: a jog bit left in D126 would run the axis again at the next
//     Servo ON. On link loss nothing can be written and nothing is.
//   * a Cartesian line is planned only after the stop latch cleared and the
//     arm is at rest (a re-press right behind a release would otherwise be
//     planned from a pose the arm is still leaving); an auto-extend line that
//     would move no joint by 0.05 deg ends the hold ("reach limit") instead
//     of creeping on in micro-steps.
// NOTES OF THE REVIEW (additions):
//   * stop(reason, 0) - "whatever is active" - also cancels a start that is
//     still in progress on another thread (that start returns `aborted` and
//     undoes its writes, exactly as after abortAll()). stop() with a session
//     id never touches a start in progress.
//   * an exception that escapes a Cartesian job ends the session: STOP, CT
//     ownership released, done callback with ok = false ("internal error in
//     the jog job: ..."), event code "internal".
//
// THREADING: all methods are thread-safe. start*/stop are [S] (short Modbus
// writes) and return before any Cartesian motion begins. tick() is called by
// the core main loop (>= 20 Hz) and never blocks on I/O except for the stop
// writes it issues on a deadman expiry. No internal lock is held while an
// event / path sink, the done callback or the Plc is called.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/motion/job_runner.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/motion/planner.hpp"
#include "robot_mitsu_core/plc/plc_interface.hpp"

namespace rmc::motion {

enum class JogKind { None, Joint, CartStep, CartHold };
constexpr const char* jogKindName(JogKind k) {
  switch (k) {
    case JogKind::None: return "";
    case JogKind::Joint: return "joint";
    case JogKind::CartStep: return "cart_step";
    case JogKind::CartHold: return "cart_hold";
  }
  return "";
}

struct JogStatus {
  bool active{false};
  uint64_t session{0};      ///< id of the active session, 0 when none
  JogKind kind{JogKind::None};
  int joint{-1};            ///< Joint: 0..5
  std::string axis;         ///< Cartesian: "x".."rz"
  int sign{0};              ///< +1 / -1
  std::string frame;        ///< "world" | "tool"
  std::string phase;        ///< "" | "planning" | "moving" | "extending" | "stopping"
  int limit_joint{-1};      ///< joint parked on its limit during this hold, else -1
  double keepalive_age_ms{0.0};
  std::string last_message; ///< result of the last finished session ("released", "line end reached (...)", error text)
  bool last_ok{true};
};

/// Tunables that come from the configuration (app/config.hpp `motion`).
struct JogOptions {
  int keepalive_timeout_ms{kJogKeepaliveTimeoutMs};  ///< motion.jog_keepalive_timeout_ms
  int prefill{kCartJogPrefill};                      ///< motion.cart_jog_prefill
};

struct JogDeps {
  plc::Plc& plc;
  Planner& planner;
  PoseSource& pose;
  JobRunner& runner;
  EventSink events;
  PathSink path;
  StopEpoch stop_epoch;   ///< the core's ONE stop epoch (a shared copy); the controller never bumps it
  JogOptions options{};
  /// ADDED by the motion implementer (additive, last member): the clock of
  /// the deadman, seconds. Empty (the default, production) = rmc::steadyNowS().
  /// Unit tests inject a fake clock; it must be thread-safe and monotonic.
  std::function<double()> now_s{};
};

class JogController {
 public:
  explicit JogController(JogDeps deps);
  ~JogController();
  JogController(const JogController&) = delete;
  JogController& operator=(const JogController&) = delete;

  // Every start: `stop_epoch` = deps.stop_epoch.now() sampled by the caller
  // BEFORE its state / control checks (see STOP VERSUS START). -> the session
  // id. Errors: bad_args, busy (a session or job is active), aborted (a STOP
  // came in between), the startBlocked() codes, plc_io.

  /// Joint hold-to-jog. joint 0..5, sign +1 / -1 (MODEL frame), speed 1..100.
  Result<uint64_t> startJoint(int joint, int sign, int speed_pct, uint64_t stop_epoch);
  /// One Cartesian step (tap). `step_m_or_rad`: METRES for x / y / z, RADIANS
  /// for rx / ry / rz; > 0 and at most kCartStepMaxM / kCartStepMaxRad (else
  /// bad_args). Returns once the session is accepted; planning and motion
  /// follow on the worker.
  Result<uint64_t> startCartStep(CartAxis axis, int sign, Frame frame, double step_m_or_rad, double speed_mms,
                                 uint64_t stop_epoch);
  /// Cartesian hold (deadman + auto-extend).
  Result<uint64_t> startCartHold(CartAxis axis, int sign, Frame frame, double speed_mms, uint64_t stop_epoch);

  /// Refresh the deadman of held session `session` with a keepalive that was
  /// received at `received_s` (rmc::steadyNowS() clock; the server stamps the
  /// frame when it is read). -> true only while THAT session is a live held
  /// session (joint or Cartesian hold). false - and nothing refreshed - for
  /// another / an ended session, for a step session, and when `received_s`
  /// is already older than the keepalive time-out.
  bool keepalive(uint64_t session, double received_s);
  /// End the session (button released / deadman / control lost). Idempotent;
  /// ok when nothing was active. `session` 0 = whatever session is active
  /// (control lost, WebSocket closed); otherwise a no-op (ok) unless it is
  /// the active session. `reason` goes to the done message / event.
  Status stop(const std::string& reason = "released", uint64_t session = 0);
  /// STOP path (JogController.abort_all): flags only - forget every held
  /// button, cancel a start that is in progress on another thread and tell
  /// the worker to quit; NO Modbus (the caller sends Plc::safeStop()). Never
  /// blocks. The caller has bumped the stop epoch BEFORE calling this.
  void abortAll();

  /// Deadman check, limit notice, end of session on alarm / E-stop /
  /// watchdog / link loss. Call at >= 20 Hz with the newest snapshot.
  void tick(const plc::StatusSnapshot& snapshot);

  bool active() const;
  JogStatus status() const;
  /// Called (worker thread or the thread that called stop) every time a
  /// session ends: its id, ok + message, as cart_jog_done / the joint
  /// release (app/ turns it into the `jog_done` event and ends the JOG
  /// activity). Called with no internal lock held.
  void setDoneCallback(std::function<void(uint64_t session, bool ok, const std::string& message)> callback);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::motion
