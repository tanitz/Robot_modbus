// test/seq/test_review.cpp - regression tests of the independent review of
// the seq module (2026-11-19): hostile programs (user data) and the hand-over
// between two runs.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <map>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "robot_mitsu_core/seq/call_resolver.hpp"
#include "seq_fixture.hpp"

using namespace seqtest;  // NOLINT(google-build-using-namespace)

namespace {

const std::string kArrowR = " \xE2\x86\x92 ";

/// The resolver as the reference wrote it (gui/program_ui.py _resolve_calls,
/// plus the alias rule of call_resolver.hpp): no remembered sub-trees. The
/// production resolver must give the same answer and the same text.
struct NaiveResolver {
  const std::map<std::string, store::Program>& files;
  std::map<std::string, std::vector<store::Step>> cache;
  std::map<std::string, std::string> resolved;
  std::vector<std::pair<std::string, std::string>> path;

  bool onPath(const std::string& n) const {
    for (const auto& e : path)
      if (e.first == n || e.second == n) return true;
    return false;
  }
  std::string pathText() const {
    std::string out;
    for (const auto& e : path) {
      if (!out.empty()) out += kArrowR;
      out += e.first;
    }
    return out;
  }
  std::string walk(const std::vector<store::Step>& steps, int depth) {
    for (const store::Step& s : steps) {
      if (s.type != store::StepType::Call) continue;
      const std::string name = seq::callTargetName(s.target);
      if (name.empty()) return "CALL '" + s.name + "': no program selected";
      if (onPath(name)) return "CALL '" + name + "': recursive call (" + pathText() + kArrowR + name + ")";
      if (depth + 1 > seq::kCallMaxDepth)
        return "CALL '" + name + "': nested deeper than " + std::to_string(seq::kCallMaxDepth) + " levels";
      if (cache.find(name) == cache.end()) {
        const auto it = files.find(name);
        if (it == files.end()) return "CALL '" + name + "': cannot load (missing)";
        const std::string r = seq::callTargetName(it->second.name);
        resolved[name] = r.empty() ? name : r;
        cache[name] = it->second.steps;
      }
      const std::string res = resolved[name];
      if (res != name && onPath(res))
        return "CALL '" + name + "': recursive call (" + pathText() + kArrowR + name + " = " + res + ")";
      path.emplace_back(name, res);
      const std::string sub = walk(cache.at(name), depth + 1);
      path.pop_back();
      if (!sub.empty()) return sub;
    }
    return "";
  }
};

seq::ProgramLoader loaderOf(const std::map<std::string, store::Program>& files, int* loads = nullptr) {
  return [&files, loads](const std::string& name) -> Result<store::Program> {
    if (loads != nullptr) ++*loads;
    const auto it = files.find(name);
    if (it == files.end()) return Status::Error(err::kNotFound, "missing");
    return it->second;
  };
}

}  // namespace

// DEFECT (review): the resolver walked a sub-program again for every CALL row
// that names it - rows^depth steps. Five saved files of 300 CALL rows each
// kept prepare() (a command thread) busy for hours.
TEST(SeqReview, AWideAndDeepCallTreeIsCheckedOncePerProgram) {
  std::map<std::string, store::Program> files;
  const int rows = 300;
  for (int level = 1; level <= 5; ++level) {
    std::vector<store::Step> steps;
    for (int i = 0; i < rows; ++i) {
      if (level < 5) {
        steps.push_back(call("C" + std::to_string(i), "L" + std::to_string(level + 1)));
      } else {
        steps.push_back(comment("leaf"));
      }
    }
    files["L" + std::to_string(level)] = prog("L" + std::to_string(level), steps);
  }
  std::vector<store::Step> roots;
  for (int i = 0; i < rows; ++i) roots.push_back(call("R" + std::to_string(i), "L1"));
  int loads = 0;
  const auto t0 = std::chrono::steady_clock::now();
  const Result<seq::SubPrograms> r = seq::resolveCalls(roots, "", loaderOf(files, &loads));
  const double took_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().size(), 5u);
  EXPECT_EQ(loads, 5);
  EXPECT_LT(took_s, 2.0);  // the unremembered walk is 300^5 rows
}

// A remembered sub-tree must still be refused where it is too deep.
TEST(SeqReview, ARememberedSubTreeIsStillTooDeepFurtherDown) {
  std::map<std::string, store::Program> files;
  files["S"] = prog("S", {call("c", "T")});
  files["T"] = prog("T", {call("c", "U")});
  files["U"] = prog("U", {comment("leaf")});
  files["A"] = prog("A", {call("c", "B")});
  files["B"] = prog("B", {call("c", "C")});
  files["C"] = prog("C", {call("c", "S")});
  // S (three levels) is fine straight below the open program ...
  const Result<seq::SubPrograms> ok = seq::resolveCalls({call("1", "S")}, "", loaderOf(files));
  EXPECT_TRUE(ok.ok()) << ok.message();
  // ... and not below A > B > C, also when it was walked (and remembered) first
  const Result<seq::SubPrograms> deep = seq::resolveCalls({call("1", "S"), call("2", "A")}, "", loaderOf(files));
  ASSERT_FALSE(deep.ok());
  EXPECT_EQ(deep.code(), err::kProgramError);
  EXPECT_EQ(deep.message(), "CALL 'U': nested deeper than 5 levels");
}

// The remembered walk gives the reference's answer and text on random CALL
// graphs (cycles, aliases, missing files, empty targets, depth overruns).
TEST(SeqReview, ResolverAgreesWithTheUnrememberedWalkOnRandomTrees) {
  std::mt19937 rng(20261119);
  int refused = 0, accepted = 0;
  for (int round = 0; round < 4000; ++round) {
    const int n = 2 + static_cast<int>(rng() % 7);
    // the later a program, the more it tends to call "downwards": gives a mix
    // of sound trees, deep chains and cycles
    const bool mostly_dag = rng() % 3 != 0;
    std::map<std::string, store::Program> files;
    auto randomSteps = [&](int self) {
      std::vector<store::Step> steps;
      const int count = static_cast<int>(rng() % 4);
      for (int k = 0; k < count; ++k) {
        const unsigned dice = rng() % 40;
        if (dice == 0) {
          steps.push_back(call("empty", "  "));
        } else if (dice == 1) {
          steps.push_back(call("gone", "missing"));
        } else if (dice < 8) {
          steps.push_back(comment("x"));
        } else {
          int target = static_cast<int>(rng() % static_cast<unsigned>(n));
          if (mostly_dag && self >= 0 && target <= self && rng() % 8 != 0) target = self + 1 + static_cast<int>(rng() % 2);
          std::string name = "P" + std::to_string(target);
          if (rng() % 9 == 0) name = "alias" + std::to_string(target);  // a second spelling of the same file
          if (rng() % 11 == 0) name = " " + name + " ";
          steps.push_back(call("c" + std::to_string(k), name));
        }
      }
      return steps;
    };
    for (int i = 0; i < n; ++i) {
      const std::string name = "P" + std::to_string(i);
      files[name] = prog(name, randomSteps(i));
      files["alias" + std::to_string(i)] = files[name];  // resolves to the name "P<i>"
    }
    const std::vector<store::Step> roots = randomSteps(-1);
    const std::string root_name = rng() % 2 == 0 ? "" : "P0";

    NaiveResolver naive{files, {}, {}, {}};
    if (!root_name.empty()) naive.path.emplace_back(root_name, root_name);
    const std::string want = naive.walk(roots, 0);
    const Result<seq::SubPrograms> got = seq::resolveCalls(roots, root_name, loaderOf(files));
    if (want.empty()) {
      ++accepted;
      ASSERT_TRUE(got.ok()) << "round " << round << ": " << got.message();
      EXPECT_EQ(got.value().size(), naive.cache.size()) << "round " << round;
    } else {
      ++refused;
      ASSERT_FALSE(got.ok()) << "round " << round << ": wanted " << want;
      EXPECT_EQ(got.message(), want) << "round " << round;
    }
  }
  // the generator must exercise both answers
  EXPECT_GT(refused, 300);
  EXPECT_GT(accepted, 300);
}

// DEFECT (review): only BACKWARD jumps were paced. A forward-only burst of
// rows that take no time (CALLs fanning out over long sub-programs) ran
// without the worker ever waiting.
TEST(SeqReview, ALongRunOfInstantRowsYields) {
  Fixture f;
  std::vector<store::Step> steps;
  const int rows = 4 * seq::kInstantRowBurst + 10;
  for (int i = 0; i < rows; ++i) steps.push_back(comment("c"));
  const double t0 = f.clock.now();
  const seq::RunResult r = f.run(prog("burst", steps));
  EXPECT_EQ(r.outcome, seq::RunOutcome::Done) << r.message;
  EXPECT_EQ(static_cast<int>(f.dispatched().size()), rows);
  EXPECT_EQ(f.clock.sleeps, 4);
  EXPECT_NEAR(f.clock.now() - t0, 4 * seq::kLoopMinPeriodMs / 1000.0, 1e-9);
}

TEST(SeqReview, TheBurstCountsAcrossCallLevelsAndAMotionRestartsIt) {
  Fixture f;
  std::vector<store::Step> sub;
  for (int i = 0; i < 99; ++i) sub.push_back(setVar("v", 0, "+=", 1));
  f.programs["sub"] = prog("sub", sub);
  // 20 passes of 99 instant rows = 1980 rows + the pass changes: forward only
  // from the open program's point of view (one CALL row)
  f.motion_time_s = 0.0;
  const seq::RunResult r = f.run(prog("main", {call("C", "sub", 20)}));
  EXPECT_EQ(r.outcome, seq::RunOutcome::Done) << r.message;
  EXPECT_EQ(f.vars.get(0), 1980);
  EXPECT_GE(f.clock.sleeps, 3);

  // a program whose bursts are separated by motions never waits
  Fixture g;
  std::vector<store::Step> steps;
  for (int k = 0; k < 4; ++k) {
    for (int i = 0; i < seq::kInstantRowBurst - 10; ++i) steps.push_back(comment("c"));
    steps.push_back(movej("P", {1, 2, 3, 4, 5, 6}));
  }
  EXPECT_EQ(g.run(prog("mixed", steps)).outcome, seq::RunOutcome::Done);
  EXPECT_EQ(g.clock.sleeps, 0);
}

TEST(SeqReview, StopAndPauseAreHonouredInTheBurstWait) {
  {
    Fixture f;
    std::vector<store::Step> steps;
    for (int i = 0; i < 3 * seq::kInstantRowBurst; ++i) steps.push_back(comment("c"));
    f.clock.on_sleep = [&](double) { f.abort.set(); };
    const seq::RunResult r = f.run(prog("burst", steps));
    EXPECT_EQ(r.outcome, seq::RunOutcome::Stopped);
    EXPECT_EQ(r.message, "stopped");
    EXPECT_LE(static_cast<int>(f.dispatched().size()), seq::kInstantRowBurst);
  }
  {
    Fixture f;
    std::vector<store::Step> steps;
    for (int i = 0; i < 2 * seq::kInstantRowBurst; ++i) steps.push_back(comment("c"));
    f.gate.hold_s = 5.0;
    bool asked = false;
    f.clock.on_sleep = [&](double) {
      if (!asked) f.gate.requestPause("burst");
      asked = true;
    };
    const double t0 = f.clock.now();
    const seq::RunResult r = f.run(prog("burst", steps));
    EXPECT_EQ(r.outcome, seq::RunOutcome::Done) << r.message;
    ASSERT_EQ(f.gate.held.size(), 1u);
    EXPECT_EQ(f.gate.held[0].kind, motion::StallKind::Local);
    EXPECT_GE(f.clock.now() - t0, 5.0);
  }
}

TEST(SeqReview, AFaultEndsAnEndlessLoopOfInstantRowsAsThatFault) {
  Fixture f;
  int sleeps = 0;
  f.clock.on_sleep = [&](double) {
    if (++sleeps == 30) f.plc.edit([](plc::StatusSnapshot& s) { s.flags.estop = true; });
  };
  const seq::RunResult r =
      f.run(prog("spin", {label("L", "a"), setVar("v", 1, "+=", 1), ifVar("I", 1, ">", -1, "a"), comment("never")}));
  EXPECT_EQ(r.outcome, seq::RunOutcome::Error);
  EXPECT_EQ(r.code, err::kEstop);
  EXPECT_EQ(r.message, "E-STOP active - program aborted");
  EXPECT_EQ(sleeps, 30);
}

// DEFECT (review): run() cleared its call stack and the staged job AFTER it
// had published "not running" - a prepare() + run() of the next job on
// another thread could already own them (data race; the new job's program
// could be wiped). Run under ThreadSanitizer to see the old behaviour.
TEST(SeqReview, TheNextRunMayStartTheMomentTheLastOneIsNoLongerRunning) {
  Fixture f;
  f.real_clock = true;
  f.motion_time_s = 0.0;
  f.programs["sub"] = prog("sub", {comment("a"), setVar("v", 2, "+=", 1)});
  const store::Program p = prog("main", {call("C", "sub"), comment("end")});
  seq::Sequencer& s = f.seq();
  const int rounds = 300;
  std::atomic<int> done_a{0}, done_b{0}, bad{0};
  std::mutex prepare_mu;
  auto worker = [&](std::atomic<int>& done) {
    for (int i = 0; i < rounds;) {
      seq::RunRequest req;
      req.program = p;
      bool staged = false;
      {
        // the fixture's loader counts its calls without a lock
        std::lock_guard<std::mutex> lock(prepare_mu);
        staged = s.prepare(req).ok();
      }
      if (!staged) {  // busy: the other thread's run executes
        std::this_thread::yield();
        continue;
      }
      const seq::RunResult r = s.run(AbortFlag{});
      if (r.outcome == seq::RunOutcome::Done) {
        ++done;
        ++i;
      } else if (r.code != err::kBusy && r.code != err::kBadState) {
        // busy / bad_state: the other thread took the staged run - fine here
        ++bad;
        ++i;
      }
    }
  };
  std::thread a(worker, std::ref(done_a));
  std::thread b(worker, std::ref(done_b));
  a.join();
  b.join();
  EXPECT_EQ(bad.load(), 0);
  EXPECT_EQ(done_a.load(), rounds);
  EXPECT_EQ(done_b.load(), rounds);
  EXPECT_EQ(f.vars.get(2), 2 * rounds);
  EXPECT_FALSE(s.running());
}
