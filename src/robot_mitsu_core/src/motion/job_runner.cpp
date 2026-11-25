// motion/job_runner.hpp - THE one motion worker thread.
//
// One slot, one thread. start() installs the job together with its fresh
// abort flag and marks the runner busy in ONE critical section, so abort()
// hits that job from that moment on - whether the worker has picked it up or
// not (STOP VERSUS START, rule 1). `still_valid` is evaluated on the worker
// immediately before the job function (rule 2).
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/job_runner.hpp"

namespace rmc::motion {

struct JobRunner::Impl {
  struct Pending {
    std::string name;
    Job job;
    std::function<void()> on_done;
    std::function<bool()> still_valid;
    AbortFlag abort;
  };

  explicit Impl(std::shared_ptr<SinkBox> sink_box) : sink_box_(std::move(sink_box)) {
    thread_ = std::thread([this] { run(); });
  }

  ~Impl() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      quit_ = true;
      if (busy_) abort_.set();
    }
    wake_.notify_all();
    if (thread_.joinable()) thread_.join();
  }

  void report(const std::string& name, const char* where, const char* what) {
    const std::string text = (name.empty() ? std::string("job") : name) + ": exception in " + where + ": " + what;
    EventSink sink;
    {
      std::lock_guard<std::mutex> lock(sink_box_->mutex);
      sink = sink_box_->sink;
    }
    if (sink) {
      try {
        sink(Event{Level::Error, "motion", err::kInternal, text});
        return;
      } catch (...) {
        // fall through to stderr: the report must not be lost
      }
    }
    std::fprintf(stderr, "[robot_mitsu_core] motion internal error: %s\n", text.c_str());
  }

  /// Run `fn`; an escaping exception is reported and swallowed (the worker
  /// thread must survive every job). -> false when it threw.
  template <class Fn>
  bool guarded(const std::string& name, const char* where, Fn&& fn) {
    try {
      fn();
      return true;
    } catch (const std::exception& e) {
      report(name, where, e.what());
    } catch (...) {
      report(name, where, "unknown exception");
    }
    return false;
  }

  void run() {
    for (;;) {
      Pending p;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [this] { return pending_.has_value() || quit_; });
        if (!pending_.has_value()) return;  // quit and nothing accepted
        p = std::move(*pending_);
        pending_.reset();
        // A job accepted before / while shutting down still runs - with its
        // flag set - so that its owner's on_done bookkeeping happens.
        if (quit_) p.abort.set();
      }

      if (p.still_valid) {
        bool valid = false;
        // an exception counts as "not valid": nothing may move on a guess
        guarded(p.name, "still_valid", [&] { valid = p.still_valid(); });
        if (!valid) p.abort.set();
      }
      guarded(p.name, "job", [&] { p.job(p.abort); });

      {
        std::lock_guard<std::mutex> lock(mutex_);
        busy_ = false;
        name_.clear();
        abort_ = AbortFlag{};  // a late abort() must not reach the finished job's owner
      }
      idle_.notify_all();
      // The runner is idle again: on_done may start the next job.
      if (p.on_done) guarded(p.name, "on_done", [&] { p.on_done(); });
    }
  }

  std::shared_ptr<SinkBox> sink_box_;
  mutable std::mutex mutex_;
  std::condition_variable wake_;
  std::condition_variable idle_;
  std::optional<Pending> pending_;
  bool busy_{false};
  bool quit_{false};
  std::string name_;
  AbortFlag abort_;  ///< the flag of the current job (meaningful while busy_)
  std::thread thread_;
};

JobRunner::JobRunner() : impl_(new Impl(sink_box_)) {}

JobRunner::~JobRunner() = default;  // Impl::~Impl: abort + join

Status JobRunner::start(std::string name, Job job, std::function<void()> on_done,
                        std::function<bool()> still_valid) {
  if (!job) return Status::Error(err::kBadArgs, "job runner: empty job");
  {
    std::lock_guard<std::mutex> lock(impl_->mutex_);
    if (impl_->quit_) return Status::Error(err::kAborted, "job runner is shutting down");
    if (impl_->busy_) return Status::Error(err::kBusy, impl_->name_ + " still running");
    Impl::Pending p;
    p.name = name;
    p.job = std::move(job);
    p.on_done = std::move(on_done);
    p.still_valid = std::move(still_valid);
    p.abort = AbortFlag{};  // FRESH flag
    impl_->abort_ = p.abort;
    impl_->busy_ = true;
    impl_->name_ = std::move(name);
    impl_->pending_ = std::move(p);
  }
  impl_->wake_.notify_all();
  return Status::Ok();
}

bool JobRunner::busy() const {
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  return impl_->busy_;
}

std::string JobRunner::currentName() const {
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  return impl_->busy_ ? impl_->name_ : std::string();
}

void JobRunner::abort() {
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  if (impl_->busy_) impl_->abort_.set();
}

bool JobRunner::waitIdle(int timeout_ms) {
  std::unique_lock<std::mutex> lock(impl_->mutex_);
  return impl_->idle_.wait_for(lock, std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 0),
                               [this] { return !impl_->busy_; });
}

}  // namespace rmc::motion
