// test/motion/fake_plc.hpp - fakes for the motion unit tests.
//
//   FakePlc      a plc::Plc with a small, time-based model of the ladder:
//                a classic point_move runs linearly for `move_duration_s`,
//                a pause request latches only while something moves (as the
//                ladder), STOP cancels move and pause, D126 is a bit mask.
//                Every call is logged (`calls`), most can be made to fail.
//                Thread-safe (worker thread + test thread).
//   FakePlanner  ToyPlanner that records every request.
//   ScriptGate   a PauseGate that answers stall() from a script.
//   Recorder     thread-safe event / path / phase sinks.
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "null_plc.hpp"
#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/motion/pause_coordinator.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"
#include "toy_kinematics.hpp"

namespace rmc::test {

class FakePlc : public NullPlc {
 public:
  using StreamFn = std::function<plc::CtStreamResult(FakePlc&, const std::vector<Joints6>&,
                                                     const std::vector<double>&, const Joints6&,
                                                     const plc::CtStreamHooks&, const plc::CtStreamOptions&)>;
  struct StreamCall {
    std::vector<Joints6> waypoints;
    std::vector<double> times;
    Joints6 start{};
    plc::CtStreamOptions options;
  };

  // ---- knobs (set before the code under test runs, or through the setters) ----
  double move_duration_s{0.05};        ///< a point_move takes this long
  bool moves_run{true};                ///< false: a point_move is acknowledged and nothing moves
  double stream_duration_s{0.03};      ///< the default CT stream "runs" this long after the arm
  double stream_timeout_extra_s{2.0};  ///< ... and gives up (Timeout) this long after that
  double pause_ready_delay_s{0.03};    ///< D212.9 comes this long after the latch
  bool pause_latches{true};            ///< false: the ladder never latches (ignores the request)
  bool ready_never{false};             ///< D212.9 never comes
  Status arm_status{};                 ///< armPosition result
  Status point_move_status{};          ///< pointMove error (ok = a seq is returned)
  Status jog_speed_status{};
  Status jog_on_status{};              ///< jogBit(on) result
  int jog_off_failures{0};             ///< the next N jogBit(off) calls fail
  Status safe_stop_status{};
  Status stop_status{};
  int stop_failures{0};                ///< the next N stop() calls fail
  Status wait_stopped_status{};
  Status start_blocked{};
  Status resume_status{};
  int read_status_failures{0};         ///< the next N readStatus() calls fail (plc_lost)
  bool read_status_dead{false};        ///< every readStatus() fails
  plc::CtGate gate{true, {}};
  std::deque<plc::AckResult> acks;     ///< scripted waitCmdAck results; empty = clean Acked
  std::deque<StreamFn> stream_scripts; ///< scripted ctStream behaviours; empty = defaultStream
  std::function<void(int joint, int sign, bool on)> on_jog_bit;  ///< called (no lock) after the write was applied
  std::function<void()> on_arm;        ///< called (no lock) from armPosition

  FakePlc() { snap.flags.servo_on = true; snap.flags.manual_mode = true; }

  // ---- inspection ----
  std::vector<std::string> callLog() const {
    std::lock_guard<std::mutex> lock(mu_);
    return calls_;
  }
  int count(const std::string& prefix) const {
    std::lock_guard<std::mutex> lock(mu_);
    int n = 0;
    for (const auto& c : calls_)
      if (c.compare(0, prefix.size(), prefix) == 0) ++n;
    return n;
  }
  /// Index of the first logged call that starts with `prefix` at or after `from`, or -1.
  int indexOf(const std::string& prefix, int from = 0) const {
    std::lock_guard<std::mutex> lock(mu_);
    for (size_t i = static_cast<size_t>(std::max(0, from)); i < calls_.size(); ++i)
      if (calls_[i].compare(0, prefix.size(), prefix) == 0) return static_cast<int>(i);
    return -1;
  }
  void clearLog() {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.clear();
  }
  uint16_t d126() const {
    std::lock_guard<std::mutex> lock(mu_);
    return d126_;
  }
  std::vector<StreamCall> streams() const {
    std::lock_guard<std::mutex> lock(mu_);
    return streams_;
  }
  std::vector<Joints6> pointMoves() const {
    std::lock_guard<std::mutex> lock(mu_);
    return point_moves_;
  }
  std::vector<int> pointMoveSpeeds() const {
    std::lock_guard<std::mutex> lock(mu_);
    return point_move_speeds_;
  }

  // ---- state setters (thread-safe) ----
  void setActual(const Joints6& deg) {
    std::lock_guard<std::mutex> lock(mu_);
    settleLocked();
    actual_ = deg;
    moving_ = false;
    drift_acc_ = 0.0;
    drift_t0_ = nowS();
  }
  Joints6 actual() const {
    std::lock_guard<std::mutex> lock(mu_);
    return positionLocked(nowS());
  }
  void setFlags(const std::function<void(plc::StatusSnapshot&)>& fn) {
    std::lock_guard<std::mutex> lock(mu_);
    fn(snap);
  }
  /// A constant creep (deg/s on J1) on top of everything - "the arm never
  /// settles". setDrift(0) freezes the arm where the creep brought it.
  void setDrift(double dps) {
    std::lock_guard<std::mutex> lock(mu_);
    const double now = nowS();
    drift_acc_ += drift_dps_ * (now - drift_t0_);
    drift_dps_ = dps;
    drift_t0_ = now;
  }
  void latchPauseNow() {  // the ladder latches although nobody asked just now (late latch)
    std::lock_guard<std::mutex> lock(mu_);
    settleLocked();
    if (moving_ && !latched_) move_done_before_pause_ += nowS() - move_t0_;
    latched_ = true;
    latch_t_ = nowS();
  }
  void dropPauseLatch() {
    std::lock_guard<std::mutex> lock(mu_);
    latched_ = false;
  }

  // ---- plc::Plc ----
  plc::StatusSnapshot snapshot() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return snapshotLocked();
  }
  Result<plc::StatusSnapshot> readStatus(int = 300) override {
    std::lock_guard<std::mutex> lock(mu_);
    if (read_status_dead) return Status::Error(err::kPlcLost, "PLC lost");
    if (read_status_failures > 0) {
      --read_status_failures;
      return Status::Error(err::kPlcLost, "PLC lost");
    }
    ++seq_;
    return snapshotLocked();
  }
  plc::PauseState pauseState() const override {
    const plc::StatusSnapshot s = snapshot();
    return {s.flags.pause_latched, s.flags.pause_ready};
  }
  Status startBlocked(bool = true) const override {
    std::lock_guard<std::mutex> lock(mu_);
    return start_blocked;
  }
  plc::CtGate ctArmReady() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return gate;
  }

  Status safeStop() override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("safeStop");
    if (!safe_stop_status.ok()) return safe_stop_status;
    d126_ = 0;
    stopLocked();
    return Status::Ok();
  }
  Status stop() override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("stop");
    if (stop_failures > 0) {
      --stop_failures;
      return Status::Error(err::kPlcIo, "stop write failed");
    }
    if (!stop_status.ok()) return stop_status;
    stopLocked();
    return Status::Ok();
  }
  Status waitStopped(const AbortFlag& abort, int = 5000) override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("waitStopped");
    if (abort.isSet()) return Status::Error(err::kAborted, "stopped");
    return wait_stopped_status;
  }
  Status armPosition(bool force = false) override {
    std::function<void()> hook;
    Status st;
    {
      std::lock_guard<std::mutex> lock(mu_);
      calls_.push_back(force ? "armPosition(force)" : "armPosition");
      hook = on_arm;
      st = arm_status;
    }
    if (hook) hook();
    return st;
  }
  Status jogSpeed(int pct) override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("jogSpeed(" + std::to_string(pct) + ")");
    return jog_speed_status;
  }
  Status jogBit(int joint, int sign, bool on) override {
    std::function<void(int, int, bool)> hook;
    {
      std::lock_guard<std::mutex> lock(mu_);
      calls_.push_back("jogBit(" + std::to_string(joint) + "," + (sign > 0 ? "+" : "-") + "," + (on ? "on" : "off") +
                       ")");
      const uint16_t bit = static_cast<uint16_t>(1u << (joint * 2 + (sign > 0 ? 0 : 1)));
      if (on) {
        if (!jog_on_status.ok()) return jog_on_status;
        d126_ = static_cast<uint16_t>(d126_ | bit);
      } else {
        if (jog_off_failures > 0) {
          --jog_off_failures;
          return Status::Error(err::kPlcIo, "D126 write failed");
        }
        d126_ = static_cast<uint16_t>(d126_ & ~bit);
      }
      hook = on_jog_bit;
    }
    if (hook) hook(joint, sign, on);
    return Status::Ok();
  }
  Status jogStop() override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("jogStop");
    d126_ = 0;
    return Status::Ok();
  }

  Result<int32_t> pointMove(const Joints6& model_deg, int speed_pct = 30, int = 80, int = 80, int = 0) override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("pointMove");
    if (!point_move_status.ok()) return point_move_status;
    point_moves_.push_back(model_deg);
    point_move_speeds_.push_back(speed_pct);
    pending_target_ = model_deg;
    return ++cmd_seq_;
  }
  plc::AckResult waitCmdAck(int32_t, const AbortFlag& abort, int = 2000) override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("waitCmdAck");
    plc::AckResult r;
    if (abort.isSet()) {
      r.outcome = plc::AckOutcome::Aborted;
      return r;
    }
    if (!acks.empty()) {
      r = acks.front();
      acks.pop_front();
    } else {
      r.outcome = plc::AckOutcome::Acked;
      r.flags_at_ack = snapshotLocked().flags;
    }
    if (ack_clears_busy && r.outcome == plc::AckOutcome::Acked && !r.dropped) snap.flags.any_busy = false;
    // the ladder triggers the move when it acknowledges a request it did not drop
    if (r.outcome == plc::AckOutcome::Acked && !r.dropped && moves_run && pending_target_.has_value() &&
        !(r.flags_at_ack.pause_latched && drop_when_latched)) {
      beginMoveLocked();
      move_to_ = *pending_target_;
      move_t0_ = nowS();
      move_done_before_pause_ = 0.0;
      moving_ = true;
    }
    pending_target_.reset();
    return r;
  }
  bool drop_when_latched{false};  ///< an ack that shows the pause latch = the move was dropped
  /// Final round: an acknowledged point_move replaces the stopped operation -
  /// D212.D (snap.flags.any_busy) drops with the ack (the simulator's trait).
  bool ack_clears_busy{false};

  // SAF-4: what JogController::tick() tells the driver
  void setHoldJogActive(bool active) override {
    std::lock_guard<std::mutex> lock(mu_);
    hold_jog_ = active;
    ++hold_jog_calls_;
  }
  bool holdJog() const {
    std::lock_guard<std::mutex> lock(mu_);
    return hold_jog_;
  }
  int holdJogCalls() const {
    std::lock_guard<std::mutex> lock(mu_);
    return hold_jog_calls_;
  }

  Status ctOwner(bool on) override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back(on ? "ctOwner(1)" : "ctOwner(0)");
    return Status::Ok();
  }
  plc::CtStreamResult ctStream(const std::vector<Joints6>& waypoints, const std::vector<double>& times,
                               const Joints6& start, const plc::CtStreamHooks& hooks,
                               const plc::CtStreamOptions& options = {}) override {
    StreamFn fn;
    {
      std::lock_guard<std::mutex> lock(mu_);
      calls_.push_back("ctStream");
      streams_.push_back({waypoints, times, start, options});
      if (!stream_scripts.empty()) {
        fn = stream_scripts.front();
        stream_scripts.pop_front();
      }
    }
    return fn ? fn(*this, waypoints, times, start, hooks, options) : defaultStream(waypoints, hooks);
  }

  /// A well-behaved block: the stall points of the real stream, then the
  /// actuals follow the path for stream_duration_s and end ON the last point.
  plc::CtStreamResult defaultStream(const std::vector<Joints6>& waypoints, const plc::CtStreamHooks& hooks) {
    plc::CtStreamResult r;
    const double t_begin = nowS();
    const auto aborted = [&] {
      r.outcome = plc::CtStreamOutcome::Aborted;
      r.code = err::kAborted;
      r.elapsed_s = nowS() - t_begin;
      return r;
    };
    if (hooks.pause_stall) hooks.pause_stall(plc::CtPhase::Prefill, false);
    if (hooks.abort.isSet()) return aborted();
    if (hooks.pause_stall) hooks.pause_stall(plc::CtPhase::PreArm, false);
    if (hooks.abort.isSet()) return aborted();
    {
      std::lock_guard<std::mutex> lock(mu_);
      beginMoveLocked();
      move_to_ = waypoints.back();
      move_t0_ = nowS();
      move_done_before_pause_ = 0.0;
      move_duration_override_ = stream_duration_s;
      moving_ = true;
      ct_active_ = true;
    }
    if (hooks.on_started) hooks.on_started();
    double deadline = nowS() + stream_duration_s + stream_timeout_extra_s;
    for (;;) {
      if (hooks.abort.isSet()) {
        std::lock_guard<std::mutex> lock(mu_);
        ct_active_ = false;
        return aborted();
      }
      if (hooks.pause_stall) deadline += hooks.pause_stall(plc::CtPhase::Wait, true);
      {
        std::lock_guard<std::mutex> lock(mu_);
        settleLocked();
        // like the driver: only "every axis at the final target" ends the
        // wait; a block that was stopped short waits for abort / time-out
        if (!moving_ && !latched_ && plc::maxJointDelta(actual_, waypoints.back()) < 0.1) {
          ct_active_ = false;
          move_duration_override_ = -1.0;
          r.outcome = plc::CtStreamOutcome::Done;
          r.elapsed_s = nowS() - t_begin;
          return r;
        }
      }
      if (nowS() > deadline) {
        std::lock_guard<std::mutex> lock(mu_);
        ct_active_ = false;
        move_duration_override_ = -1.0;
        r.outcome = plc::CtStreamOutcome::Timeout;
        r.code = err::kMotionTimeout;
        return r;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  Status pauseRequest() override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("pauseRequest");
    settleLocked();
    // the ladder ignores - and consumes - a request while no axis is BUSY
    if (pause_latches && moving_ && !latched_) {
      move_done_before_pause_ += nowS() - move_t0_;
      latched_ = true;
      latch_t_ = nowS();
    }
    return Status::Ok();
  }
  Status resumeRequest() override {
    std::lock_guard<std::mutex> lock(mu_);
    calls_.push_back("resumeRequest");
    if (!resume_status.ok()) return resume_status;
    if (latched_) {
      latched_ = false;
      move_t0_ = nowS();  // the interrupted positioning continues
    }
    return Status::Ok();
  }

  static double nowS() { return steadyNowS(); }

 private:
  double durationLocked() const { return move_duration_override_ >= 0.0 ? move_duration_override_ : move_duration_s; }
  /// A new move starts where the arm IS (the creep so far included).
  void beginMoveLocked() {
    settleLocked();
    const double now = nowS();
    actual_ = positionLocked(now);
    moving_ = false;
    drift_acc_ = 0.0;
    drift_t0_ = now;
    move_from_ = actual_;
  }
  /// Where the move model has the arm (without the creep).
  Joints6 basePositionLocked(double now) const {
    Joints6 p = actual_;
    if (moving_) {
      const double run = move_done_before_pause_ + (latched_ ? 0.0 : now - move_t0_);
      const double f = durationLocked() <= 0.0 ? 1.0 : std::max(0.0, std::min(1.0, run / durationLocked()));
      for (size_t j = 0; j < 6; ++j) p[j] = move_from_[j] + (move_to_[j] - move_from_[j]) * f;
    }
    return p;
  }
  Joints6 positionLocked(double now) const {
    Joints6 p = basePositionLocked(now);
    p[0] += drift_acc_ + drift_dps_ * (now - drift_t0_);
    return p;
  }
  /// Fold a finished move into actual_.
  void settleLocked() const {
    if (!moving_ || latched_) return;
    const double run = move_done_before_pause_ + (nowS() - move_t0_);
    if (run >= durationLocked()) {
      actual_ = move_to_;
      moving_ = false;
    }
  }
  void stopLocked() {
    if (moving_) {
      actual_ = basePositionLocked(nowS());
      moving_ = false;
    }
    latched_ = false;  // any stop cancels a pause
  }
  plc::StatusSnapshot snapshotLocked() const {
    settleLocked();
    plc::StatusSnapshot s = snap;
    const double now = nowS();
    s.actual_model_deg = positionLocked(now);
    s.actual_wire_deg = s.actual_model_deg;
    s.seq = seq_;
    s.stamp_s = now;
    s.flags.pause_latched = latched_;
    s.flags.pause_ready = latched_ && !ready_never && (now - latch_t_ >= pause_ready_delay_s);
    s.ct_active = ct_active_;
    s.d126_shadow = d126_;
    return s;
  }

  mutable std::mutex mu_;
  bool hold_jog_{false};
  int hold_jog_calls_{0};
  std::vector<std::string> calls_;
  std::vector<StreamCall> streams_;
  std::vector<Joints6> point_moves_;
  std::vector<int> point_move_speeds_;
  uint16_t d126_{0};
  int32_t cmd_seq_{0};
  uint64_t seq_{0};
  std::optional<Joints6> pending_target_;
  mutable Joints6 actual_{0, 0, 0, 0, 0, 0};
  mutable bool moving_{false};
  Joints6 move_from_{};
  Joints6 move_to_{};
  double move_t0_{0.0};
  double move_done_before_pause_{0.0};
  double move_duration_override_{-1.0};
  bool latched_{false};
  double latch_t_{0.0};
  bool ct_active_{false};
  double drift_dps_{0.0};
  double drift_t0_{0.0};
  double drift_acc_{0.0};
};

/// ToyPlanner that records what it was asked.
class FakePlanner : public ToyPlanner {
 public:
  std::vector<double> max_steps;
  std::vector<Joints6> starts;
  std::vector<std::vector<Pose>> requests;
  int ik_calls{0};
  int fk_calls{0};
  std::optional<Status> ik_error;
  std::optional<Joints6> ik_answer;       ///< overrides the toy IK
  std::optional<Status> fk_error;
  std::function<void()> on_cartesian;     ///< called at the start of every computeCartesianPath
  std::deque<std::function<Result<motion::CartesianPath>(const Joints6&, const std::vector<Pose>&, double)>> scripts;

  Result<motion::CartesianPath> computeCartesianPath(const Joints6& start_rad, const std::vector<Pose>& waypoints,
                                                     double max_step_m, int timeout_ms = 0) override {
    {
      std::lock_guard<std::mutex> lock(mu_);
      max_steps.push_back(max_step_m);
      starts.push_back(start_rad);
      requests.push_back(waypoints);
    }
    if (on_cartesian) on_cartesian();
    if (!scripts.empty()) {
      auto fn = scripts.front();
      scripts.pop_front();
      ++cartesian_calls;
      return fn(start_rad, waypoints, max_step_m);
    }
    return ToyPlanner::computeCartesianPath(start_rad, waypoints, max_step_m, timeout_ms);
  }
  Result<Joints6> computeIk(const Pose& tip, const Joints6& seed, bool avoid = true, int timeout_ms = 0) override {
    ++ik_calls;
    if (ik_error.has_value()) return *ik_error;
    if (ik_answer.has_value()) return *ik_answer;
    return ToyPlanner::computeIk(tip, seed, avoid, timeout_ms);
  }
  Result<Pose> computeFk(const Joints6& joints_rad, int timeout_ms = 0) override {
    ++fk_calls;
    if (fk_error.has_value()) return *fk_error;
    return ToyPlanner::computeFk(joints_rad, timeout_ms);
  }
  size_t requestCount() const {
    std::lock_guard<std::mutex> lock(mu_);
    return requests.size();
  }

 private:
  mutable std::mutex mu_;
};

/// A pose source with a settable answer (TF that lags / lies / is missing).
class FixedPose : public motion::PoseSource {
 public:
  std::optional<Pose> tipPose(double = 500.0) const override {
    std::lock_guard<std::mutex> lock(mu_);
    ++calls_;
    if (fn_) return fn_(calls_);
    return pose_;
  }
  void set(std::optional<Pose> p) {
    std::lock_guard<std::mutex> lock(mu_);
    pose_ = std::move(p);
  }
  void setFn(std::function<std::optional<Pose>(int call)> fn) {
    std::lock_guard<std::mutex> lock(mu_);
    fn_ = std::move(fn);
  }

 private:
  mutable std::mutex mu_;
  mutable int calls_{0};
  std::optional<Pose> pose_;
  std::function<std::optional<Pose>(int)> fn_;
};

/// A PauseGate driven by a script: the Nth stall() call (1-based) of a kind
/// answers with the scripted result; everything else is NotPaused.
class ScriptGate : public motion::PauseGate {
 public:
  struct Entry {
    int call;                       ///< 1-based index over ALL stall() calls
    motion::StallOutcome outcome;
    double stalled_s;
    std::function<void()> action;   ///< run inside the stall (e.g. sleep, set a failure)
  };
  std::vector<Entry> script;
  Status failure{};
  std::vector<std::pair<motion::StallKind, std::string>> stalls;
  /// stalled_s of a Hardware stall that no script entry answers (a test sets
  /// it to say "the operator paused the armed block for this long")
  double hardware_stalled_s{0.0};

  void requestPause(const std::string& = "") override {}
  void requestResume() override {}
  void reset() override {}
  motion::PauseView view() const override { return {}; }
  bool pauseRequested() const override { return false; }
  motion::StallResult stall(motion::StallKind kind, const AbortFlag&, const char* where) override {
    stalls.emplace_back(kind, where ? where : "");
    const int n = static_cast<int>(stalls.size());
    motion::StallResult r;
    if (kind == motion::StallKind::Hardware) r.stalled_s = hardware_stalled_s;
    for (const Entry& e : script) {
      if (e.call == n) {
        if (e.action) e.action();
        r.outcome = e.outcome;
        r.stalled_s = e.stalled_s;
      }
    }
    return r;
  }
  Status lastFailure() const override { return failure; }
  int countKind(motion::StallKind kind) const {
    int n = 0;
    for (const auto& s : stalls)
      if (s.first == kind) ++n;
    return n;
  }
};

/// Thread-safe sinks.
class Recorder {
 public:
  EventSink events() {
    return [this](const Event& e) {
      std::lock_guard<std::mutex> lock(mu_);
      events_.push_back(e);
      event_times_.push_back(steadyNowS());
    };
  }
  PathSink paths() {
    return [this](const PlannedPath& p) {
      std::lock_guard<std::mutex> lock(mu_);
      paths_.push_back(p);
    };
  }
  std::function<void(const motion::PhaseInfo&)> phases() {
    return [this](const motion::PhaseInfo& p) {
      std::lock_guard<std::mutex> lock(mu_);
      phases_.push_back(p);
    };
  }
  std::vector<Event> eventList() const {
    std::lock_guard<std::mutex> lock(mu_);
    return events_;
  }
  /// "code: text" of every event, in order.
  std::vector<std::string> eventLines() const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<std::string> out;
    for (const Event& e : events_) out.push_back(e.code + ": " + e.text);
    return out;
  }
  std::vector<std::string> codes() const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<std::string> out;
    for (const Event& e : events_) out.push_back(e.code);
    return out;
  }
  int countCode(const std::string& code) const {
    std::lock_guard<std::mutex> lock(mu_);
    int n = 0;
    for (const Event& e : events_)
      if (e.code == code) ++n;
    return n;
  }
  /// steadyNowS() of the first event with this code, or -1.
  double timeOf(const std::string& code) const {
    std::lock_guard<std::mutex> lock(mu_);
    for (size_t i = 0; i < events_.size(); ++i)
      if (events_[i].code == code) return event_times_[i];
    return -1.0;
  }
  std::vector<PlannedPath> pathList() const {
    std::lock_guard<std::mutex> lock(mu_);
    return paths_;
  }
  std::vector<motion::PhaseInfo> phaseList() const {
    std::lock_guard<std::mutex> lock(mu_);
    return phases_;
  }

 private:
  mutable std::mutex mu_;
  std::vector<Event> events_;
  std::vector<double> event_times_;
  std::vector<PlannedPath> paths_;
  std::vector<motion::PhaseInfo> phases_;
};

/// Poll `pred` every millisecond for up to timeout_ms.
template <class Pred>
bool waitFor(Pred pred, int timeout_ms = 3000) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return pred();
}

}  // namespace rmc::test
