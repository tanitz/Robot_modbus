// robot_mitsu_core/common/cancel.hpp
//
// Cooperative cancellation shared between the thread that requests a stop and
// the worker that runs a blocking job. HEADER-ONLY, complete.
// Port of the threading.Event objects of the reference (`abort`, `pause`).
//
// Also here: StopEpoch (the "stop generation" that closes the race between a
// STOP and a start that is being checked on another thread) and steadyNowS()
// (THE monotonic clock of the core).
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>

namespace rmc {

/// A shared boolean flag. Copies refer to the SAME flag. Thread-safe.
class SharedFlag {
 public:
  SharedFlag() : flag_(std::make_shared<std::atomic<bool>>(false)) {}
  void set() const { flag_->store(true, std::memory_order_release); }
  void clear() const { flag_->store(false, std::memory_order_release); }
  bool isSet() const { return flag_->load(std::memory_order_acquire); }

 private:
  std::shared_ptr<std::atomic<bool>> flag_;
};

/// Set by STOP / shutdown / PLC fault; a job that sees it set returns
/// "aborted" at its next poll point and must NOT start anything new.
using AbortFlag = SharedFlag;

/// Seconds on the steady (monotonic) clock, arbitrary origin. THE clock for
/// every age / deadline / grace period in the core (StatusSnapshot::stamp_s,
/// jog keepalives, the connect grace, command receive times). It never jumps
/// when NTP steps the wall clock. server/ (which includes no common/ header)
/// stamps with the same expression.
inline double steadyNowS() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

/// The STOP GENERATION. One instance is owned by app/ and shared (copies refer
/// to the SAME counter) with everything that can START a motion.
///
/// THE RULE (binding - it is what makes STOP win against a start that races on
/// another thread; the reference could not have this race, it is one Qt thread):
///   * whoever stops (the `stop` command, FAULT entry, plc.disconnect,
///     shutdown) calls bump() FIRST, then sets abort flags / forgets jogs /
///     sends Plc::safeStop();
///   * whoever starts (every motion command, every jog start) takes
///     e = now() BEFORE its first check (state, control token, arguments) and
///     hands `e` to the thing that performs the start (JobRunner::start's
///     still_valid, JogController::start*): a start whose epoch is no longer
///     current does NOT move anything - it ends as `aborted` ("stopped").
/// A start that samples the epoch AFTER the bump is a new request made after
/// the stop: it is allowed (and waits the stop latch out as usual).
class StopEpoch {
 public:
  StopEpoch() : counter_(std::make_shared<std::atomic<uint64_t>>(1)) {}
  /// Current generation (> 0).
  uint64_t now() const { return counter_->load(std::memory_order_acquire); }
  /// Start a new generation; returns it. Never blocks.
  uint64_t bump() const { return counter_->fetch_add(1, std::memory_order_acq_rel) + 1; }
  /// true while `epoch` (a value taken with now()) is still the current one.
  bool current(uint64_t epoch) const { return now() == epoch; }

 private:
  std::shared_ptr<std::atomic<uint64_t>> counter_;
};

/// Sleep up to `ms`, in slices of at most 1 ms... 5 ms, returning early (false)
/// when `abort` gets set. true = slept the whole time.
inline bool sleepUnlessAborted(const AbortFlag& abort, double ms) {
  using clock = std::chrono::steady_clock;
  const auto end = clock::now() + std::chrono::duration<double, std::milli>(ms);
  while (clock::now() < end) {
    if (abort.isSet()) return false;
    const auto left = std::chrono::duration<double, std::milli>(end - clock::now()).count();
    std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(left < 5.0 ? (left > 0 ? left : 0) : 5.0));
  }
  return !abort.isSet();
}

}  // namespace rmc
