// motion/jog_controller.hpp - joint hold-to-jog and Cartesian tap / hold jog.
// Port of class JogController in gui/Jog_controll.py (_jog_start, _jog_stop,
// notify_limits, _cart_begin, _on_cart_path, _cart_worker, _cart_stop,
// _on_session_done / _extend_if_held, abort_all).
//
// One slot (Free / Starting / Active / Stopping) guarded by one mutex. The
// mutex is never held while the Plc, the planner, a sink or the done callback
// is called. A Cartesian session runs on the shared JobRunner; its job keeps
// the controller's core alive through a shared_ptr.
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"

namespace rmc::motion {

namespace {

constexpr int kStatusWaitMs = 100;
/// An auto-extend line that moves no joint further than this is the reach /
/// collision limit: the hold ends instead of creeping on in micro-steps.
constexpr double kExtendMinTravelDeg = 0.05;

const char* frameName(Frame f) { return f == Frame::Tool ? "tool" : "world"; }

struct Session {
  uint64_t id{0};
  JogKind kind{JogKind::None};
  int joint{-1};
  CartAxis axis{CartAxis::X};
  int sign{0};
  Frame frame{Frame::World};
  double step{0.0};        ///< CartStep: metres or radians
  double speed_mms{0.0};
  uint64_t epoch{0};       ///< the stop epoch the caller sampled
  std::string label;       ///< "jog J3+" / "jog x+" / "step z-"

  // ---- guarded by Core::mutex ----
  SharedFlag stop_flag;                 ///< stop() / abortAll() / deadman / fault: the session is to end
  std::optional<AbortFlag> job_abort;   ///< the JobRunner's flag, once the worker runs the job
  bool stop_sent{false};                ///< a Cartesian stop() is under way / done
  std::string stop_reason;              ///< done message of a stopped session
  bool stop_ok{true};
};

struct FaultInfo {
  const char* code;
  std::string text;
};
/// The precedence of motion::abortCause(), on the snapshot tick() was given.
std::optional<FaultInfo> faultOf(const plc::StatusSnapshot& s) {
  if (s.link != plc::LinkState::Online) return FaultInfo{err::kPlcLost, "PLC lost"};
  if (s.valid && !s.monitor_only) {
    if (s.flags.estop) return FaultInfo{err::kEstop, "E-STOP active"};
    if (s.alarm_code != 0) return FaultInfo{err::kAlarm, "PLC alarm " + std::to_string(s.alarm_code)};
    if (s.flags.hb_trip) return FaultInfo{err::kWatchdog, "PLC watchdog tripped (heartbeat lost)"};
  }
  return std::nullopt;
}

/// The pause seam of a Cartesian jog line, used as a STOP-EPOCH GUARD: a jog
/// is never paused, but every stall point of the motion (the rest wait before
/// the gate, the CT stream's prefill / pre-arm / drip / wait points) asks it.
/// When the stop epoch the caller sampled is no longer current, the line's
/// abort flag is set and the motion ends as "stopped" - so a STOP that has
/// bumped the epoch but has not (yet) reached abortAll() can never let a block
/// be armed behind it.
class EpochGuardGate final : public PauseGate {
 public:
  EpochGuardGate(StopEpoch epoch, uint64_t sampled) : epoch_(std::move(epoch)), sampled_(sampled) {}
  void requestPause(const std::string& = "") override {}
  void requestResume() override {}
  void reset() override {}
  PauseView view() const override { return {}; }
  bool pauseRequested() const override { return false; }
  StallResult stall(StallKind, const AbortFlag& abort, const char*) override {
    StallResult r;
    if (!abort.isSet() && epoch_.current(sampled_)) return r;  // NotPaused
    abort.set();
    r.outcome = StallOutcome::Aborted;
    return r;
  }
  Status lastFailure() const override { return Status::Ok(); }

 private:
  StopEpoch epoch_;
  uint64_t sampled_;
};

}  // namespace

// ---------------------------------------------------------------------------
struct JogControllerCore : std::enable_shared_from_this<JogControllerCore> {
  explicit JogControllerCore(JogDeps d) : deps(std::move(d)) {}

  enum class Slot { Free, Starting, Active, Stopping };
  struct PendingDone {
    uint64_t id;
    bool ok;
    std::string message;
  };
  using DoneCallback = std::function<void(uint64_t, bool, const std::string&)>;

  JogDeps deps;

  mutable std::mutex mutex;
  std::condition_variable jobs_cv;
  // ---- guarded by mutex ----
  Slot slot{Slot::Free};
  std::shared_ptr<Session> active;   ///< set while slot is Active / Stopping
  std::string phase;
  int limit_joint{-1};
  bool limit_notified{false};
  double last_keepalive_s{0.0};
  uint64_t generation{0};            ///< bumped by abortAll(): cancels a start in progress
  uint64_t next_id{1};
  std::string last_message;
  bool last_ok{true};
  DoneCallback done_cb;
  std::vector<PendingDone> pending_done;  ///< ends of sessions forgotten by abortAll(), delivered by tick()
  int cart_jobs{0};                  ///< Cartesian jobs accepted by the runner and not finished

  double now() const { return deps.now_s ? deps.now_s() : steadyNowS(); }
  double timeoutS() const { return static_cast<double>(std::max(1, deps.options.keepalive_timeout_ms)) / 1000.0; }

  void emit(Level level, const char* code, std::string text) const {
    if (deps.events) deps.events(Event{level, "motion", code, std::move(text)});
  }

  bool stale(uint64_t my_generation, uint64_t epoch) {
    std::lock_guard<std::mutex> lock(mutex);
    return generation != my_generation || !deps.stop_epoch.current(epoch);
  }

  /// The session is over: free the slot if it is still this session's, keep
  /// the result, call the done callback (no lock held).
  void finish(uint64_t id, bool ok, const std::string& message) {
    DoneCallback cb;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (active && active->id == id) {
        active.reset();
        slot = Slot::Free;
        phase.clear();
        limit_joint = -1;
        limit_notified = false;
      }
      last_message = message;
      last_ok = ok;
      cb = done_cb;
    }
    if (cb) cb(id, ok, message);
  }

  /// Clear ONE jog bit, verified: one retry, then a full safe stop.
  /// -> ok when the release write was confirmed; else what happened instead.
  Status releaseJointBit(int joint, int sign) {
    if (deps.plc.jogBit(joint, sign, false).ok()) return Status::Ok();
    if (deps.plc.jogBit(joint, sign, false).ok()) return Status::Ok();
    const bool stopped = deps.plc.safeStop().ok();
    const std::string text = std::string("Jog release write FAILED - ") +
                             (stopped ? "STOP sent instead" : "STOP failed too, PLC watchdog must stop the axis");
    emit(Level::Error, "jog_release_failed", text);
    return Status::Error(err::kPlcIo, text);
  }

  Status validateCart(int sign, double speed_mms) const {
    if (sign != 1 && sign != -1) return Status::Error(err::kBadArgs, "jog direction must be +1 or -1");
    if (!std::isfinite(speed_mms) || !(speed_mms > 0.0))
      return Status::Error(err::kBadArgs, "jog speed must be a positive number of mm/s");
    return Status::Ok();
  }

  Result<uint64_t> startCart(std::shared_ptr<Session> s);
  Status stopSession(const std::string& reason, uint64_t session, bool ok_flag);

  // ---- worker side ----
  struct LineResult {
    bool ok{true};
    std::string message;
    bool extend{false};
  };
  void setPhase(const std::shared_ptr<Session>& s, const char* text) {
    std::lock_guard<std::mutex> lock(mutex);
    if (active == s && slot == Slot::Active && !s->stop_sent) phase = text;
  }
  /// (ok, message) of a session that ended because it was told to.
  LineResult stoppedResult(const std::shared_ptr<Session>& s) {
    std::lock_guard<std::mutex> lock(mutex);
    LineResult r;
    r.ok = s->stop_ok;
    r.message = s->stop_reason.empty() ? std::string("stopped") : s->stop_reason;
    return r;
  }
  bool holdAlive(const std::shared_ptr<Session>& s) {
    std::lock_guard<std::mutex> lock(mutex);
    return active == s && slot == Slot::Active && !s->stop_flag.isSet() && !s->stop_sent;
  }
  LineResult runLine(const std::shared_ptr<Session>& s, MotionContext& ctx, bool extension);
  /// An exception ended a Cartesian job: nobody knows how far the block got.
  /// STOP (a block that may be armed must not run on unfed), release the CT
  /// ownership runCtPath could not release, and report it. Never throws.
  LineResult jobFailure(const char* what) noexcept {
    LineResult r;
    r.ok = false;
    try {
      r.message = std::string("internal error in the jog job: ") + what;
      Status stopped = deps.plc.stop();
      if (!stopped.ok()) stopped = deps.plc.stop();
      deps.plc.ctOwner(false);
      if (!stopped.ok() && deps.plc.online()) r.message += " - STOP write FAILED, PLC watchdog must stop the axes";
    } catch (...) {
    }
    try {
      emit(Level::Error, err::kInternal, r.message);
    } catch (...) {
    }
    return r;
  }
  void cartJob(const std::shared_ptr<Session>& s, const AbortFlag& abort);
};

// ---------------------------------------------------------------------------
Result<uint64_t> JogControllerCore::startCart(std::shared_ptr<Session> s) {
  if (!deps.stop_epoch.current(s->epoch)) return Status::Error(err::kAborted, "stopped");
  uint64_t my_generation = 0;
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (slot != Slot::Free) return Status::Error(err::kBusy, "a jog session is active");
    if (deps.runner.busy()) return Status::Error(err::kBusy, deps.runner.currentName() + " still running");
    slot = Slot::Starting;
    my_generation = generation;
  }
  const auto release_slot = [this] {
    std::lock_guard<std::mutex> lock(mutex);
    slot = Slot::Free;
    active.reset();
    phase.clear();
  };

  // alarm / E-stop / watchdog / paused move / no link: refuse now, with the
  // reason. The stop latch is NOT a refusal here - the worker waits it out
  // (a re-press lands right behind the STOP of the previous release).
  const Status blocked = deps.plc.startBlocked(false);
  if (!blocked.ok()) {
    release_slot();
    return Status::Error(blocked.code, "Cart jog refused: " + blocked.message);
  }

  {
    std::lock_guard<std::mutex> lock(mutex);
    if (generation != my_generation || !deps.stop_epoch.current(s->epoch)) {
      slot = Slot::Free;
      return Status::Error(err::kAborted, "stopped");
    }
    s->id = next_id++;
    active = s;
    slot = Slot::Active;
    phase = "planning";
    limit_joint = -1;
    limit_notified = false;
    last_keepalive_s = now();  // the start counts as the first keepalive
    ++cart_jobs;
  }

  std::shared_ptr<JogControllerCore> self = shared_from_this();
  const StopEpoch epoch = deps.stop_epoch;
  const uint64_t sampled = s->epoch;
  const Status started = deps.runner.start(
      s->label,
      [self, s](const AbortFlag& abort) { self->cartJob(s, abort); },
      [self] {
        std::lock_guard<std::mutex> lock(self->mutex);
        --self->cart_jobs;
        self->jobs_cv.notify_all();
      },
      [epoch, sampled, s] { return epoch.current(sampled) && !s->stop_flag.isSet(); });
  if (!started.ok()) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      --cart_jobs;
      if (active == s) {
        active.reset();
        slot = Slot::Free;
        phase.clear();
      }
    }
    jobs_cv.notify_all();
    return Status::Error(started.code, started.message);
  }
  return s->id;
}

// ---------------------------------------------------------------------------
Status JogControllerCore::stopSession(const std::string& reason, uint64_t session, bool ok_flag) {
  std::shared_ptr<Session> s;
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (slot == Slot::Starting && session == 0) {
      // "Whatever is active" (control lost, WebSocket closed, a release that
      // came before the start was answered) while a start is still writing on
      // another thread: there is no session to end yet, and the start would
      // go on to run it - a tap without any deadman. Cancel that start like
      // abortAll() does; it undoes its own writes and returns `aborted`.
      ++generation;
      return Status::Ok();
    }
    if (slot != Slot::Active || !active) return Status::Ok();        // nothing active (or already stopping)
    if (session != 0 && active->id != session) return Status::Ok();  // a late stop of an older button
    s = active;
    if (s->kind == JogKind::Joint) {
      slot = Slot::Stopping;  // keeps a new start out until the bit is cleared
      phase = "stopping";
    } else {
      if (s->stop_sent) return Status::Ok();
      s->stop_sent = true;  // from here on the line's own result no longer counts (runLine)
      if (s->stop_reason.empty()) {
        s->stop_reason = reason;
        s->stop_ok = ok_flag;
      }
      phase = "stopping";
    }
  }

  if (s->kind == JogKind::Joint) {
    // the release write is what stops the axis - verify it
    const Status released = releaseJointBit(s->joint, s->sign);
    if (released.ok()) {
      finish(s->id, ok_flag, reason);
      return Status::Ok();
    }
    finish(s->id, false, released.message);
    return released;
  }

  // Cartesian: STOP first (fastest reaction - the ladder decel-stops all axes
  // by itself), then tell the worker to quit loading / waiting.
  Status stopped = deps.plc.stop();
  if (!stopped.ok()) stopped = deps.plc.stop();
  if (!stopped.ok()) {
    emit(Level::Error, "jog_stop_failed", "Jog STOP write FAILED - PLC watchdog must stop the axes");
  }
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!stopped.ok()) {
      s->stop_reason = "Jog STOP write FAILED - PLC watchdog must stop the axes";
      s->stop_ok = false;
    }
    s->stop_flag.set();
    if (s->job_abort.has_value()) s->job_abort->set();
  }
  return stopped.ok() ? Status::Ok() : Status::Error(err::kPlcIo, "Jog STOP write FAILED - PLC watchdog must stop the axes");
}

// ---------------------------------------------------------------------------
JogControllerCore::LineResult JogControllerCore::runLine(const std::shared_ptr<Session>& s, MotionContext& ctx,
                                                         bool extension) {
  const AbortFlag& abort = ctx.abort;
  const auto fault_or = [&](std::string fallback) {
    LineResult r;
    const MotionResult cause = abortCause(deps.plc, nullptr);
    if (cause.outcome == MotionOutcome::Failed) {
      r.ok = false;
      r.message = cause.message;
    } else if (abort.isSet()) {
      r = stoppedResult(s);
    } else {
      r.ok = false;
      r.message = std::move(fallback);
    }
    return r;
  };

  setPhase(s, extension ? "extending" : "planning");
  if (abort.isSet()) return stoppedResult(s);
  // the worker re-checks the stop epoch before anything is planned or armed
  if (!deps.stop_epoch.current(s->epoch)) {
    abort.set();
    return stoppedResult(s);
  }

  // Plan from where the arm really stands: behind the stop latch of a
  // previous release, and at rest.
  const Status latch = deps.plc.waitStopped(abort, static_cast<int>(kStopWaitS * 1000.0));
  if (!latch.ok()) return fault_or("start refused: PLC still stopping (stop latch)");
  {
    double deadline = steadyNowS() + kSettleTimeoutS;
    RestDetector rest;
    for (;;) {
      if (abort.isSet() || plcFaulted(deps.plc)) return fault_or("stopped");
      const Result<plc::StatusSnapshot> st = deps.plc.readStatus(kStatusWaitMs);
      if (st.ok() && st.value().valid && rest.feed(st.value(), steadyNowS())) break;
      if (steadyNowS() >= deadline) break;
      sleepUnlessAborted(abort, static_cast<double>(kPreStartSteadyMs));
    }
  }

  // ---- line geometry and pacing
  double max_dist_m = kCartMaxDistM;
  double max_rot_rad = kCartMaxRotRad;
  if (s->kind == JogKind::CartStep) {
    if (isRotation(s->axis)) {
      max_rot_rad = s->step;
    } else {
      max_dist_m = s->step;
    }
  }
  const double speed_mms = std::max(1.0, std::min(kCartMaxLinMms, s->speed_mms));
  double step_rad = kCartStepRad;
  double nominal_s = 0.0;
  if (!isRotation(s->axis)) {
    // MoveIt spaces the line evenly: ceil(dist / max_step) segments
    const int n = std::max(1, static_cast<int>(std::ceil(max_dist_m / kCartStepM - 1e-9)));
    nominal_s = (max_dist_m / static_cast<double>(n)) / (speed_mms / 1000.0);
  } else {
    // rotation is waypointed here: divide so that the last waypoint lands
    // EXACTLY on max_rot (a 5 deg tap is 5 deg, not 2 x 2 deg)
    const int n = std::max(1, static_cast<int>(std::ceil(max_rot_rad / kCartStepRad - 1e-9)));
    step_rad = max_rot_rad / static_cast<double>(n);
    const double rot_dps = std::max(kCartMinRotDps, speed_mms / kCartMaxLinMms * kCartMaxRotDps);
    nominal_s = (step_rad * kRadToDeg) / rot_dps;
  }

  // ---- plan
  const Result<Pose> tip = verifiedTipPose(deps.plc, deps.planner, deps.pose, &abort);
  if (!tip.ok()) {
    if (tip.code() == err::kAborted || abort.isSet()) return fault_or("stopped");
    return LineResult{false, tip.message(), false};
  }
  const Result<Joints6> start = currentJointsRad(deps.plc);
  if (!start.ok()) return fault_or(start.message());
  const std::vector<Pose> waypoints =
      lineWaypoints(tip.value(), s->axis, s->sign, s->frame, max_dist_m, step_rad, max_rot_rad);
  if (waypoints.empty()) return LineResult{false, "no path", false};
  const Result<CartesianPath> path = deps.planner.computeCartesianPath(start.value(), waypoints, kCartStepM);
  if (abort.isSet()) return fault_or("stopped");  // released before the path arrived
  if (!path.ok()) return LineResult{false, path.message().empty() ? "no path" : path.message(), false};
  const std::vector<Joints6>& points = path.value().points_rad;
  if (points.size() < 2) return LineResult{false, "no path", false};
  if (extension) {
    double travel_deg = 0.0;
    for (const Joints6& p : points)
      travel_deg = std::max(travel_deg, plc::maxJointDelta(radToDeg(p), radToDeg(points.front())));
    if (travel_deg < kExtendMinTravelDeg) {
      return LineResult{true, "line end reached (reach limit, " + path.value().message + ")", false};
    }
  }
  if (!deps.stop_epoch.current(s->epoch)) {  // ... and again before the plan is armed
    abort.set();
    return stoppedResult(s);
  }

  // ---- run it as ONE CT block
  setPhase(s, "moving");
  CtPathOptions options;
  options.prefill = deps.options.prefill;
  const MotionResult run = runCtPath(ctx, points, Pacing::cartesian(nominal_s), options);
  LineResult r;
  switch (run.outcome) {
    case MotionOutcome::Done:
      r.ok = true;
      r.message = "line end reached (" + path.value().message + ")";
      r.extend = s->kind == JogKind::CartHold;
      break;
    case MotionOutcome::Aborted:
      r = stoppedResult(s);
      break;
    case MotionOutcome::Failed: {
      bool stop_under_way = false;
      {
        std::lock_guard<std::mutex> lock(mutex);
        stop_under_way = s->stop_sent;
      }
      if (stop_under_way && !plcFaulted(deps.plc)) {
        // The release's STOP reached the ladder before the abort flag reached
        // the stream (a point load refused behind the stop latch): that is
        // the release, not a failure. Wait for stop() to finish its writes.
        const double until = steadyNowS() + 2.0;
        while (!s->stop_flag.isSet() && steadyNowS() < until) sleepUnlessAborted(AbortFlag{}, 1.0);
        r = stoppedResult(s);
      } else {
        r.ok = false;
        r.message = run.message;
      }
      break;
    }
  }
  return r;
}

void JogControllerCore::cartJob(const std::shared_ptr<Session>& s, const AbortFlag& abort) {
  {
    std::lock_guard<std::mutex> lock(mutex);
    s->job_abort = abort;
    if (s->stop_flag.isSet()) abort.set();  // stopped before the worker picked the job up
  }
  EpochGuardGate guard(deps.stop_epoch, s->epoch);
  MotionContext ctx{deps.plc, deps.planner, deps.pose, abort, &guard, deps.events, deps.path, s->label, {}};
  LineResult result;
  bool extension = false;
  // Whatever happens in here, the session ENDS: an exception out of a sink,
  // the planner or the driver would otherwise leave the slot Active for good
  // (every later jog `busy`, the UI showing a jog that no thread runs).
  try {
    for (;;) {
      result = runLine(s, ctx, extension);
      if (!result.extend || !holdAlive(s)) break;
      // the planned line ran out while the button is still held: chain a fresh
      // line from the current pose after a short delay
      setPhase(s, "extending");
      if (!sleepUnlessAborted(abort, static_cast<double>(kCartExtendDelayMs)) || !holdAlive(s)) {
        if (abort.isSet()) result = stoppedResult(s);
        break;
      }
      extension = true;
    }
  } catch (const std::exception& e) {
    result = jobFailure(e.what());
  } catch (...) {
    result = jobFailure("unknown exception");
  }
  finish(s->id, result.ok, result.message);
}

// ---------------------------------------------------------------------------
struct JogController::Impl {
  std::shared_ptr<JogControllerCore> core;
};

JogController::JogController(JogDeps deps) : impl_(new Impl) {
  impl_->core = std::make_shared<JogControllerCore>(std::move(deps));
}

JogController::~JogController() {
  JogControllerCore& c = *impl_->core;
  // End whatever is active (with the stop writes), then wait for a Cartesian
  // job of ours: it references the Plc / planner the owner is about to
  // destroy. Every wait inside the job is bounded and takes the abort flag.
  // The owner is going away: no done callback into it from here on.
  {
    std::lock_guard<std::mutex> lock(c.mutex);
    c.done_cb = nullptr;
    c.pending_done.clear();
  }
  c.stopSession("shutdown", 0, true);
  {
    std::lock_guard<std::mutex> lock(c.mutex);
    ++c.generation;
    if (c.active) {
      c.active->stop_flag.set();
      if (c.active->job_abort.has_value()) c.active->job_abort->set();
    }
  }
  std::unique_lock<std::mutex> lock(c.mutex);
  c.jobs_cv.wait(lock, [&c] { return c.cart_jobs == 0; });
}

Result<uint64_t> JogController::startJoint(int joint, int sign, int speed_pct, uint64_t stop_epoch) {
  JogControllerCore& c = *impl_->core;
  if (joint < 0 || joint >= kNumJoints) return Status::Error(err::kBadArgs, "jog joint must be 0..5");
  if (sign != 1 && sign != -1) return Status::Error(err::kBadArgs, "jog direction must be +1 or -1");
  if (speed_pct < 1 || speed_pct > 100) return Status::Error(err::kBadArgs, "jog speed must be 1..100 %");
  if (!c.deps.stop_epoch.current(stop_epoch)) return Status::Error(err::kAborted, "stopped");

  uint64_t my_generation = 0;
  {
    std::lock_guard<std::mutex> lock(c.mutex);
    if (c.slot != JogControllerCore::Slot::Free) return Status::Error(err::kBusy, "a jog session is active");
    if (c.deps.runner.busy()) return Status::Error(err::kBusy, c.deps.runner.currentName() + " still running");
    c.slot = JogControllerCore::Slot::Starting;
    my_generation = c.generation;
  }
  const auto release_slot = [&c] {
    std::lock_guard<std::mutex> lock(c.mutex);
    c.slot = JogControllerCore::Slot::Free;
  };
  const auto refused = [&](const Status& st, const char* fallback) {
    release_slot();
    return Status::Error(st.code, "Jog refused: " + (st.message.empty() ? std::string(fallback) : st.message));
  };

  // Manual Mode + Servo ON; refused on alarm / E-stop / stop latch / pause
  Status st = c.deps.plc.armPosition();
  if (!st.ok()) return refused(st, "gate write failed");
  if (c.stale(my_generation, stop_epoch)) {
    release_slot();
    return Status::Error(err::kAborted, "stopped");
  }
  // D112 is the JOG speed: a jog must never run at a speed left by something else
  st = c.deps.plc.jogSpeed(speed_pct);
  if (!st.ok()) return refused(st, "speed write failed");
  if (c.stale(my_generation, stop_epoch)) {
    release_slot();
    return Status::Error(err::kAborted, "stopped");
  }
  st = c.deps.plc.jogBit(joint, sign, true);
  if (!st.ok()) {
    // An unconfirmed write may still have reached the PLC: clear the bit
    // (clearing is always sent), and stop if even that cannot be confirmed.
    if (!c.deps.plc.jogBit(joint, sign, false).ok() && st.code == err::kPlcIo) c.deps.plc.safeStop();
    return refused(st, "D126 write failed");
  }

  // The bit is set. A STOP that came in meanwhile found no session to end:
  // check the epoch AGAIN and undo the start.
  auto s = std::make_shared<Session>();
  s->kind = JogKind::Joint;
  s->joint = joint;
  s->sign = sign;
  s->epoch = stop_epoch;
  s->label = std::string("jog ") + kJointLabels[static_cast<size_t>(joint)] + (sign > 0 ? "+" : "-");
  bool is_stale = false;
  {
    std::lock_guard<std::mutex> lock(c.mutex);
    if (c.generation != my_generation || !c.deps.stop_epoch.current(stop_epoch)) {
      is_stale = true;
    } else {
      s->id = c.next_id++;
      c.active = s;
      c.slot = JogControllerCore::Slot::Active;
      c.phase = "moving";
      c.limit_joint = -1;
      c.limit_notified = false;
      c.last_keepalive_s = c.now();  // the start counts as the first keepalive
    }
  }
  if (is_stale) {
    c.releaseJointBit(joint, sign);
    release_slot();
    return Status::Error(err::kAborted, "stopped");
  }
  return s->id;
}

Result<uint64_t> JogController::startCartStep(CartAxis axis, int sign, Frame frame, double step_m_or_rad,
                                              double speed_mms, uint64_t stop_epoch) {
  JogControllerCore& c = *impl_->core;
  const Status valid = c.validateCart(sign, speed_mms);
  if (!valid.ok()) return valid;
  const double max_step = isRotation(axis) ? kCartStepMaxRad : kCartStepMaxM;
  if (!std::isfinite(step_m_or_rad) || !(step_m_or_rad > 0.0) || step_m_or_rad > max_step * (1.0 + 1e-9)) {
    return Status::Error(err::kBadArgs, isRotation(axis) ? "jog step must be > 0 and at most 5 deg"
                                                         : "jog step must be > 0 and at most 50 mm");
  }
  auto s = std::make_shared<Session>();
  s->kind = JogKind::CartStep;
  s->axis = axis;
  s->sign = sign;
  s->frame = frame;
  s->step = std::min(step_m_or_rad, max_step);
  s->speed_mms = speed_mms;
  s->epoch = stop_epoch;
  s->label = std::string("step ") + cartAxisName(axis) + (sign > 0 ? "+" : "-");
  return c.startCart(std::move(s));
}

Result<uint64_t> JogController::startCartHold(CartAxis axis, int sign, Frame frame, double speed_mms,
                                              uint64_t stop_epoch) {
  JogControllerCore& c = *impl_->core;
  const Status valid = c.validateCart(sign, speed_mms);
  if (!valid.ok()) return valid;
  auto s = std::make_shared<Session>();
  s->kind = JogKind::CartHold;
  s->axis = axis;
  s->sign = sign;
  s->frame = frame;
  s->speed_mms = speed_mms;
  s->epoch = stop_epoch;
  s->label = std::string("jog ") + cartAxisName(axis) + (sign > 0 ? "+" : "-");
  return c.startCart(std::move(s));
}

bool JogController::keepalive(uint64_t session, double received_s) {
  JogControllerCore& c = *impl_->core;
  std::lock_guard<std::mutex> lock(c.mutex);
  if (c.slot != JogControllerCore::Slot::Active || !c.active || c.active->id != session) return false;
  const Session& s = *c.active;
  if (s.kind != JogKind::Joint && s.kind != JogKind::CartHold) return false;  // a step needs no keepalive
  if (s.stop_flag.isSet() || s.stop_sent) return false;
  const double now = c.now();
  if (!std::isfinite(received_s)) return false;
  if (received_s > now) received_s = now;  // never refresh into the future
  if (now - received_s > c.timeoutS()) return false;  // sat in a queue for too long: its real age counts
  if (received_s > c.last_keepalive_s) c.last_keepalive_s = received_s;
  return true;
}

Status JogController::stop(const std::string& reason, uint64_t session) {
  return impl_->core->stopSession(reason.empty() ? std::string("released") : reason, session, true);
}

void JogController::abortAll() {
  JogControllerCore& c = *impl_->core;
  std::lock_guard<std::mutex> lock(c.mutex);
  ++c.generation;  // cancels a start that is in progress on another thread
  if (c.slot != JogControllerCore::Slot::Active || !c.active) return;  // a stop in progress finishes by itself
  const std::shared_ptr<Session> s = c.active;
  s->stop_flag.set();
  if (s->job_abort.has_value()) s->job_abort->set();
  if (s->stop_reason.empty()) s->stop_reason = "stopped";
  if (s->kind == JogKind::Joint) {
    // forgotten here; the caller's safeStop() clears D126. The end is
    // reported by the next tick().
    c.pending_done.push_back({s->id, true, "stopped"});
    c.last_message = "stopped";
    c.last_ok = true;
  }
  c.active.reset();
  c.slot = JogControllerCore::Slot::Free;
  c.phase.clear();
  c.limit_joint = -1;
  c.limit_notified = false;
}

void JogController::tick(const plc::StatusSnapshot& snapshot) {
  JogControllerCore& c = *impl_->core;
  using Slot = JogControllerCore::Slot;

  // ends of sessions that abortAll() forgot
  std::vector<JogControllerCore::PendingDone> pending;
  JogControllerCore::DoneCallback cb;
  {
    std::lock_guard<std::mutex> lock(c.mutex);
    pending.swap(c.pending_done);
    cb = c.done_cb;
  }
  if (cb) {
    for (const auto& p : pending) cb(p.id, p.ok, p.message);
  }

  // SAF-4: while a HELD session (joint or Cartesian hold) is active the
  // driver withholds the heartbeat after the SHORT main-loop silence. Set
  // from here on purpose: this is the main loop - when it stalls, the last
  // value stays and the short limit applies to exactly that stall.
  {
    bool held = false;
    {
      std::lock_guard<std::mutex> lock(c.mutex);
      held = c.active != nullptr && (c.active->kind == JogKind::Joint || c.active->kind == JogKind::CartHold);
    }
    c.deps.plc.setHoldJogActive(held);
  }

  std::shared_ptr<Session> s;
  bool deadman = false;
  double age_ms = 0.0;
  std::string limit_text;
  const std::optional<FaultInfo> fault = faultOf(snapshot);
  {
    std::lock_guard<std::mutex> lock(c.mutex);
    if (c.slot != Slot::Active || !c.active) return;
    s = c.active;
    if (fault.has_value()) {
      if (s->kind == JogKind::Joint) {
        c.slot = Slot::Stopping;
        c.phase = "stopping";
      } else {
        // the worker quits; its motion reports the fault itself
        if (s->stop_reason.empty()) {
          s->stop_reason = fault->text;
          s->stop_ok = false;
        }
        s->stop_flag.set();
        if (s->job_abort.has_value()) s->job_abort->set();
      }
    } else if ((s->kind == JogKind::Joint || s->kind == JogKind::CartHold) && !s->stop_sent &&
               !s->stop_flag.isSet()) {
      age_ms = (c.now() - c.last_keepalive_s) * 1000.0;
      if (age_ms > c.timeoutS() * 1000.0) deadman = true;
    }
    if (!fault.has_value() && !deadman && s->kind == JogKind::Joint && snapshot.valid) {
      // The module stops an axis at its stroke limit in hardware and says
      // nothing: announce it once per hold.
      const JointLimit lim = jointLimitDeg(s->joint);
      const double v = snapshot.actual_model_deg[static_cast<size_t>(s->joint)];
      const bool at = s->sign > 0 ? v >= lim.hi - kLimitHitDeg : v <= lim.lo + kLimitHitDeg;
      if (at && !c.limit_notified) {
        c.limit_notified = true;
        c.limit_joint = s->joint;
        char buf[160];
        std::snprintf(buf, sizeof(buf), "%s at limit %+.1f deg - axis stopped in hardware (only %s jog possible)",
                      kJointLabels[static_cast<size_t>(s->joint)], s->sign > 0 ? lim.hi : lim.lo,
                      s->sign > 0 ? "-" : "+");
        limit_text = buf;
      } else if (!at) {
        c.limit_notified = false;  // jogged back off the stop
        c.limit_joint = -1;
      }
    }
  }

  if (fault.has_value()) {
    if (s->kind == JogKind::Joint) {
      // A jog bit left in D126 would run the axis again at the next Servo ON.
      // On link loss nothing can be written (the calls return at once).
      if (snapshot.link == plc::LinkState::Online) c.releaseJointBit(s->joint, s->sign);
      c.finish(s->id, false, fault->text);
    }
    return;
  }
  if (deadman) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), " keepalive lost for %.0f ms - jog stopped", age_ms);
    c.emit(Level::Warn, "jog_deadman", s->label + buf);
    c.stopSession("keepalive lost (deadman) - jog stopped", s->id, false);
    return;
  }
  if (!limit_text.empty()) c.emit(Level::Warn, "jog_limit", limit_text);
}

bool JogController::active() const {
  JogControllerCore& c = *impl_->core;
  std::lock_guard<std::mutex> lock(c.mutex);
  return c.active != nullptr;
}

JogStatus JogController::status() const {
  JogControllerCore& c = *impl_->core;
  std::lock_guard<std::mutex> lock(c.mutex);
  JogStatus out;
  out.last_message = c.last_message;
  out.last_ok = c.last_ok;
  if (!c.active) return out;
  const Session& s = *c.active;
  out.active = true;
  out.session = s.id;
  out.kind = s.kind;
  out.sign = s.sign;
  out.phase = c.phase;
  if (s.kind == JogKind::Joint) {
    out.joint = s.joint;
    out.limit_joint = c.limit_joint;
  } else {
    out.axis = cartAxisName(s.axis);
    out.frame = frameName(s.frame);
  }
  if (s.kind == JogKind::Joint || s.kind == JogKind::CartHold) {
    out.keepalive_age_ms = std::max(0.0, (c.now() - c.last_keepalive_s) * 1000.0);
  }
  return out;
}

void JogController::setDoneCallback(std::function<void(uint64_t session, bool ok, const std::string& message)> callback) {
  JogControllerCore& c = *impl_->core;
  std::lock_guard<std::mutex> lock(c.mutex);
  c.done_cb = std::move(callback);
}

}  // namespace rmc::motion
