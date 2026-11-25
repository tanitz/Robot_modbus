// robot_mitsu_core/motion/job_runner.hpp
//
// JobRunner - THE one worker thread for the running motion job (sequencer
// run / go-to / bend / Cartesian jog session). ARCHITECTURE 3, thread (4).
// At most one job at a time: start() while a job runs is `busy`. That is the
// lowest-level guarantee that two motion sources never interleave; the core
// state machine (app/) sits on top of it.
//
// STOP VERSUS START (binding - see common/cancel.hpp StopEpoch): a STOP that
// arrives while a start is still being checked on another thread finds no
// job to abort. Two rules close that window:
//   1. start() installs the job's fresh abort flag and marks the runner busy
//      in ONE critical section; from that moment abort() sets the flag of
//      THAT job, whether the worker has begun to execute it or not.
//   2. `still_valid` (the caller binds it to `epoch.current(e)` with the stop
//      epoch `e` it sampled BEFORE its checks) is evaluated on the worker
//      immediately before the job function is called. false -> the abort flag
//      is set first; the job still runs (it sees the flag at its first check
//      and returns "aborted" without moving) and on_done still fires, so the
//      owner's bookkeeping (CoreStateMachine::end, job_done / program_finish
//      "stopped") is the same as for any stopped job.
// REQUIRED TESTS (motion implementer, with a plain job that records what it
// saw): (a) abort() between start() and the worker picking the job up;
// (b) still_valid() false; in both the job observes its flag SET on entry.
//
// THREADING: all methods are thread-safe. The job function runs on the
// worker thread; `on_done` is called on the worker thread right after the job
// function returned and the runner is idle again (so on_done may start a new
// job). No internal lock is held while job / still_valid / on_done run.
#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/result.hpp"

namespace rmc::motion {

class JobRunner {
 public:
  using Job = std::function<void(const AbortFlag& abort)>;

  JobRunner();
  /// abort() + join. A job that ignores its abort flag blocks the destructor:
  /// every blocking call inside a job takes the flag.
  ~JobRunner();
  JobRunner(const JobRunner&) = delete;
  JobRunner& operator=(const JobRunner&) = delete;

  /// Start `job` with a FRESH abort flag. Errors: busy ("<name> still
  /// running"). Exceptions escaping the job are caught, reported as an
  /// "internal" error event and never kill the thread. `still_valid`: see
  /// STOP VERSUS START; empty = always valid.
  Status start(std::string name, Job job, std::function<void()> on_done = {},
               std::function<bool()> still_valid = {});

  bool busy() const;
  /// Name of the running job, "" when idle.
  std::string currentName() const;
  /// Set the abort flag of the current job - running OR accepted by start()
  /// and not yet begun (no-op when idle). Never blocks. Does NOT send a PLC
  /// stop - the caller does (Plc::safeStop) for the fastest reaction.
  void abort();
  /// Wait until idle. false on timeout.
  bool waitIdle(int timeout_ms);

  /// ADDED by the motion implementer (additive, HEADER-ONLY on purpose: it
  /// needs no symbol from the library, so a caller also links against the
  /// frozen stub): where the "internal" error event of an exception that
  /// escaped a job / still_valid / on_done goes (Error, source "motion", code
  /// "internal", text "<job name>: <what()>"). Without a sink the text is
  /// written to stderr. Thread-safe; the sink is called on the worker thread
  /// with no internal lock held.
  void setEventSink(EventSink events) {
    std::lock_guard<std::mutex> lock(sink_box_->mutex);
    sink_box_->sink = std::move(events);
  }

 private:
  struct Impl;
  struct SinkBox {
    std::mutex mutex;
    EventSink sink;
  };
  std::shared_ptr<SinkBox> sink_box_{std::make_shared<SinkBox>()};  // declared before impl_: the worker reads it
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::motion
