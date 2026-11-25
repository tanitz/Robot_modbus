// JobRunner - the single motion worker. Includes the REQUIRED TESTS of
// job_runner.hpp (STOP versus START): (a) abort() between start() and the
// worker picking the job up, (b) still_valid() false - in both the job
// observes its abort flag SET on entry.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <stdexcept>
#include <thread>

#include "fake_plc.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/job_runner.hpp"

using namespace rmc;
using namespace rmc::motion;
using rmc::test::waitFor;

TEST(JobRunner, RunsAJobWithAFreshUnsetFlagAndCallsOnDone) {
  JobRunner runner;
  EXPECT_FALSE(runner.busy());
  EXPECT_EQ(runner.currentName(), "");
  std::atomic<int> seen_flag{-1};
  std::atomic<bool> done{false};
  std::atomic<bool> busy_in_on_done{true};
  std::thread::id job_thread, done_thread;
  ASSERT_TRUE(runner
                  .start(
                      "go-to",
                      [&](const AbortFlag& abort) {
                        seen_flag = abort.isSet() ? 1 : 0;
                        job_thread = std::this_thread::get_id();
                      },
                      [&] {
                        busy_in_on_done = runner.busy();  // idle again when on_done runs
                        done_thread = std::this_thread::get_id();
                        done = true;
                      })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return done.load(); }));
  EXPECT_EQ(seen_flag.load(), 0);
  EXPECT_FALSE(busy_in_on_done.load());
  EXPECT_EQ(job_thread, done_thread);
  EXPECT_NE(job_thread, std::this_thread::get_id());
  EXPECT_TRUE(runner.waitIdle(1000));
  EXPECT_FALSE(runner.busy());
}

TEST(JobRunner, SecondStartIsBusyWithTheRunningName) {
  JobRunner runner;
  std::promise<void> release;
  std::shared_future<void> gate = release.get_future().share();
  std::atomic<bool> running{false};
  ASSERT_TRUE(runner
                  .start("program A3",
                         [&, gate](const AbortFlag&) {
                           running = true;
                           gate.wait();
                         })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return running.load(); }));
  EXPECT_TRUE(runner.busy());
  EXPECT_EQ(runner.currentName(), "program A3");
  bool second_ran = false;
  const Status st = runner.start("jog x+", [&](const AbortFlag&) { second_ran = true; });
  EXPECT_EQ(st.code, err::kBusy);
  EXPECT_EQ(st.message, "program A3 still running");
  EXPECT_FALSE(runner.waitIdle(30));
  release.set_value();
  EXPECT_TRUE(runner.waitIdle(2000));
  EXPECT_FALSE(second_ran);
  EXPECT_EQ(runner.currentName(), "");
}

TEST(JobRunner, AbortSetsTheFlagOfTheRunningJobOnly) {
  JobRunner runner;
  runner.abort();  // idle: no-op
  std::atomic<bool> running{false}, saw_abort{false};
  ASSERT_TRUE(runner
                  .start("move",
                         [&](const AbortFlag& abort) {
                           running = true;
                           while (!abort.isSet()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
                           saw_abort = true;
                         })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return running.load(); }));
  runner.abort();
  EXPECT_TRUE(runner.waitIdle(2000));
  EXPECT_TRUE(saw_abort.load());
  // the next job gets a FRESH flag: the old abort does not leak into it
  std::atomic<int> next_flag{-1};
  ASSERT_TRUE(runner.start("next", [&](const AbortFlag& abort) { next_flag = abort.isSet() ? 1 : 0; }).ok());
  EXPECT_TRUE(runner.waitIdle(2000));
  EXPECT_EQ(next_flag.load(), 0);
}

// REQUIRED TEST (a): abort() between start() and the worker picking the job
// up. Made deterministic: job B is started - and aborted - from the on_done of
// job A, i.e. ON the worker thread, which therefore cannot have begun B yet.
TEST(JobRunner, RequiredAbortBetweenStartAndPickup) {
  JobRunner runner;
  std::atomic<int> b_flag_on_entry{-1};
  std::atomic<bool> b_done{false};
  std::atomic<bool> b_was_pending_busy{false};
  Status b_start;
  ASSERT_TRUE(runner
                  .start(
                      "A", [](const AbortFlag&) {},
                      [&] {
                        b_start = runner.start(
                            "B", [&](const AbortFlag& abort) { b_flag_on_entry = abort.isSet() ? 1 : 0; },
                            [&] { b_done = true; });
                        b_was_pending_busy = runner.busy() && runner.currentName() == "B";
                        runner.abort();  // B is accepted, not begun
                      })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return b_done.load(); }));
  EXPECT_TRUE(b_start.ok());
  EXPECT_TRUE(b_was_pending_busy.load());
  EXPECT_EQ(b_flag_on_entry.load(), 1) << "the job must see its abort flag SET on entry";
}

// (a) once more, with the abort coming from another thread at the very moment
// the worker is about to call the job (still_valid runs on the worker
// immediately before the job function).
TEST(JobRunner, RequiredAbortRightBeforeTheJobFunction) {
  JobRunner runner;
  std::atomic<int> flag_on_entry{-1};
  std::atomic<bool> done{false};
  ASSERT_TRUE(runner
                  .start(
                      "late stop", [&](const AbortFlag& abort) { flag_on_entry = abort.isSet() ? 1 : 0; },
                      [&] { done = true; },
                      [&] {
                        std::thread stopper([&] { runner.abort(); });
                        stopper.join();
                        return true;  // the epoch looked current - the abort itself must still win
                      })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return done.load(); }));
  EXPECT_EQ(flag_on_entry.load(), 1);
}

// REQUIRED TEST (b): still_valid() false -> the flag is set first, the job
// still runs and on_done still fires.
TEST(JobRunner, RequiredStillValidFalse) {
  JobRunner runner;
  StopEpoch epoch;
  const uint64_t sampled = epoch.now();  // the caller samples BEFORE its checks
  epoch.bump();                          // a STOP arrives while the start is being checked
  std::atomic<int> flag_on_entry{-1};
  std::atomic<bool> job_ran{false}, done{false};
  ASSERT_TRUE(runner
                  .start(
                      "move.joints",
                      [&](const AbortFlag& abort) {
                        flag_on_entry = abort.isSet() ? 1 : 0;
                        job_ran = true;
                      },
                      [&] { done = true; }, [epoch, sampled] { return epoch.current(sampled); })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return done.load(); }));
  EXPECT_TRUE(job_ran.load());
  EXPECT_EQ(flag_on_entry.load(), 1);
  // a start that samples the epoch AFTER the bump is a new request: allowed
  const uint64_t fresh = epoch.now();
  flag_on_entry = -1;
  done = false;
  ASSERT_TRUE(runner
                  .start(
                      "move.joints", [&](const AbortFlag& abort) { flag_on_entry = abort.isSet() ? 1 : 0; },
                      [&] { done = true; }, [epoch, fresh] { return epoch.current(fresh); })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return done.load(); }));
  EXPECT_EQ(flag_on_entry.load(), 0);
}

TEST(JobRunner, ThrowingStillValidCountsAsInvalid) {
  JobRunner runner;
  test::Recorder rec;
  runner.setEventSink(rec.events());
  std::atomic<int> flag_on_entry{-1};
  std::atomic<bool> done{false};
  ASSERT_TRUE(runner
                  .start(
                      "guess", [&](const AbortFlag& abort) { flag_on_entry = abort.isSet() ? 1 : 0; },
                      [&] { done = true; }, []() -> bool { throw std::runtime_error("no epoch"); })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return done.load(); }));
  EXPECT_EQ(flag_on_entry.load(), 1);
  EXPECT_EQ(rec.countCode("internal"), 1);
}

TEST(JobRunner, ExceptionsAreReportedAndTheWorkerSurvives) {
  JobRunner runner;
  test::Recorder rec;
  runner.setEventSink(rec.events());
  std::atomic<bool> done{false};
  ASSERT_TRUE(
      runner.start("bad job", [](const AbortFlag&) { throw std::runtime_error("boom"); }, [&] { done = true; }).ok());
  ASSERT_TRUE(waitFor([&] { return done.load(); }));  // on_done still fires
  ASSERT_TRUE(waitFor([&] { return rec.countCode("internal") == 1; }));
  const Event e = rec.eventList().front();
  EXPECT_EQ(e.level, Level::Error);
  EXPECT_EQ(e.source, "motion");
  EXPECT_NE(e.text.find("bad job"), std::string::npos);
  EXPECT_NE(e.text.find("boom"), std::string::npos);

  // on_done that throws, and a non-std exception: still alive afterwards
  done = false;
  ASSERT_TRUE(runner.start("bad done", [](const AbortFlag&) {}, [] { throw 42; }).ok());
  ASSERT_TRUE(waitFor([&] { return rec.countCode("internal") == 2; }));
  ASSERT_TRUE(runner.waitIdle(1000));
  std::atomic<bool> ran{false};
  ASSERT_TRUE(runner.start("good", [&](const AbortFlag&) { ran = true; }).ok());
  ASSERT_TRUE(waitFor([&] { return ran.load(); }));
}

TEST(JobRunner, EmptyJobIsRefused) {
  JobRunner runner;
  EXPECT_EQ(runner.start("nothing", JobRunner::Job{}).code, err::kBadArgs);
  EXPECT_FALSE(runner.busy());
}

TEST(JobRunner, DestructorAbortsAndJoins) {
  std::atomic<bool> saw_abort{false}, done{false};
  {
    JobRunner runner;
    std::atomic<bool> running{false};
    ASSERT_TRUE(runner
                    .start(
                        "long",
                        [&](const AbortFlag& abort) {
                          running = true;
                          while (!abort.isSet()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
                          saw_abort = true;
                        },
                        [&] { done = true; })
                    .ok());
    ASSERT_TRUE(waitFor([&] { return running.load(); }));
  }  // ~JobRunner
  EXPECT_TRUE(saw_abort.load());
  EXPECT_TRUE(done.load());
}

TEST(JobRunner, AJobAcceptedDuringShutdownStillRunsAborted) {
  std::atomic<int> flag_on_entry{-1};
  std::atomic<bool> done{false};
  {
    JobRunner runner;
    // the destructor may run before the worker picked the job up
    ASSERT_TRUE(runner
                    .start(
                        "last", [&](const AbortFlag& abort) { flag_on_entry = abort.isSet() ? 1 : 0; },
                        [&] { done = true; })
                    .ok());
  }
  EXPECT_TRUE(done.load());  // the owner's bookkeeping happened
  EXPECT_NE(flag_on_entry.load(), -1);
}

TEST(JobRunner, OnDoneMayChainTheNextJob) {
  JobRunner runner;
  std::atomic<int> order{0};
  std::atomic<int> first_at{0}, second_at{0};
  std::atomic<bool> finished{false};
  ASSERT_TRUE(runner
                  .start(
                      "one", [&](const AbortFlag&) { first_at = ++order; },
                      [&] {
                        ASSERT_TRUE(runner
                                        .start(
                                            "two", [&](const AbortFlag&) { second_at = ++order; },
                                            [&] { finished = true; })
                                        .ok());
                      })
                  .ok());
  ASSERT_TRUE(waitFor([&] { return finished.load(); }));
  EXPECT_EQ(first_at.load(), 1);
  EXPECT_EQ(second_at.load(), 2);
}
