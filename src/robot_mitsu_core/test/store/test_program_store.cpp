// store/program_store.hpp: name -> path rule (program_path), list, load,
// save (atomic, validated), delete.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <mutex>
#include <thread>

#include <sys/stat.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"
#include "robot_mitsu_core/store/json_file.hpp"
#include "robot_mitsu_core/store/program_store.hpp"
#include "robot_mitsu_core/store/py_compat.hpp"
#include "store_test_util.hpp"

using namespace rmc::store;
using rmc::Result;
using rmc::Status;
using namespace rmc::store::testutil;
using nlohmann::json;
namespace err = rmc::err;

namespace {

Program sampleProgram(int steps = 3) {
  Program p;
  for (int i = 0; i < steps; ++i) {
    Step s;
    s.type = (i % 2 == 0) ? StepType::MoveJ : StepType::Delay;
    s.name = "S" + std::to_string(i);
    s.joints_rad = {0.1 * (i % 30), -0.2, 0.3, 0.0, 0.5, 0.0};  // J1 stays inside +-185 deg
    s.delay_ms = 100 + i;
    p.steps.push_back(s);
  }
  return p;
}

struct Dirs {
  TempDir tmp;
  std::string root;      ///< the programs directory, resolved
  ProgramStore store;
  Dirs() : root(resolvePath(tmp.path()).value() + "/programs"), store(root) {}
};

}  // namespace

TEST(ProgramStore, DirectoryIsCreatedByTheFirstSaveNotByTheConstructor) {
  Dirs d;
  EXPECT_EQ(d.store.dir(), d.root);
  EXPECT_FALSE(fileExists(d.root));
  EXPECT_TRUE(d.store.list().empty());           // missing directory = empty list
  EXPECT_FALSE(d.store.exists("A3"));
  EXPECT_EQ(d.store.pathFor("A3").value(), d.root + "/A3.json");  // the rule works before the folder exists
  Result<Program> r = d.store.load("A3");
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kNotFound);
  EXPECT_EQ(r.message(), "A3.json: cannot read (No such file or directory)");
  EXPECT_EQ(d.store.remove("A3").code, err::kNotFound);
  EXPECT_FALSE(fileExists(d.root));

  ASSERT_TRUE(d.store.save("A3", sampleProgram(), false).ok());
  EXPECT_TRUE(fileExists(d.root + "/A3.json"));
  EXPECT_EQ(listDir(d.root), std::vector<std::string>{"A3.json"});
}

TEST(ProgramStore, SaveLoadRoundTrip) {
  Dirs d;
  Program p = sampleProgram(5);
  p.steps[1].extra_json = R"({"blend":0.25,"zone":{"mm":5}})";
  p.extra_json = R"({"meta":{"author":"สมชาย"}})";
  p.version = 22;
  ASSERT_TRUE(d.store.save("งานพับ 1", p, false).ok());

  const Result<Program> r = d.store.load("งานพับ 1");
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().name, "งานพับ 1");
  EXPECT_EQ(r.value().version, 22);
  EXPECT_EQ(r.value().extra_json, p.extra_json);
  ASSERT_EQ(r.value().steps.size(), 5u);
  EXPECT_EQ(r.value().steps[1].extra_json, p.steps[1].extra_json);
  EXPECT_EQ(r.value().steps[4].joints_rad, p.steps[4].joints_rad);
  EXPECT_EQ(r.value().steps[3].delay_ms, 103);
  ASSERT_EQ(r.value().warnings.size(), 4u);  // version, meta, blend, zone
  EXPECT_EQ(r.value().warnings[0], "file version 22 is newer than 21 - unknown fields are kept but not understood");

  // saving what was loaded gives the same bytes: nothing is lost, nothing reordered
  const std::string first = readFile(d.root + "/งานพับ 1.json");
  ASSERT_TRUE(d.store.save("copy", r.value(), false).ok());
  EXPECT_EQ(readFile(d.root + "/copy.json"), first);
  EXPECT_NE(first.find("\"cmp_op\": \">\",\n   \"blend\": 0.25,\n   \"zone\": {\n    \"mm\": 5\n   }"), std::string::npos);
  EXPECT_EQ(first.rfind("{\n \"version\": 22,\n \"steps\": [", 0), 0u);
}

TEST(ProgramStore, WrittenFileIsWhatTheOldGuiWrites) {
  Dirs d;
  Program p;
  Step s;
  s.type = StepType::Delay;
  s.name = "D1";
  p.steps = {s};
  ASSERT_TRUE(d.store.save("x", p, false).ok());
  const std::string text = readFile(d.root + "/x.json");
  EXPECT_EQ(text.rfind("{\n \"version\": 21,\n \"steps\": [\n  {\n   \"type\": \"DELAY\",\n   \"name\": \"D1\",\n"
                       "   \"joints\": [\n    0.0,",
                       0),
            0u);
  EXPECT_EQ(text.substr(text.size() - 9), "\n  }\n ]\n}");  // no trailing newline, like json.dump
}

TEST(ProgramStore, OverwriteRule) {
  Dirs d;
  ASSERT_TRUE(d.store.save("A", sampleProgram(1), false).ok());
  const std::string before = readFile(d.root + "/A.json");
  const rmc::Status st = d.store.save("A", sampleProgram(4), false);
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kExists);
  EXPECT_EQ(st.message, "'A' already exists");
  EXPECT_EQ(readFile(d.root + "/A.json"), before);
  ASSERT_TRUE(d.store.save("A", sampleProgram(4), true).ok());
  EXPECT_EQ(d.store.load("A").value().steps.size(), 4u);
  EXPECT_EQ(listDir(d.root), std::vector<std::string>{"A.json"});  // no temp file left
}

TEST(ProgramStore, SaveValidatesWithTheLoadersRules) {
  Dirs d;
  ASSERT_TRUE(d.store.save("good", sampleProgram(2), false).ok());
  const std::string before = readFile(d.root + "/good.json");

  const auto refused = [&](const std::function<void(Program&)>& breakIt, const std::string& expected) {
    Program p = sampleProgram(3);
    breakIt(p);
    for (const char* name : {"good", "fresh"}) {
      const rmc::Status st = d.store.save(name, p, true);
      ASSERT_FALSE(st.ok()) << expected;
      EXPECT_EQ(st.code, err::kInvalidFile);
      EXPECT_EQ(st.message, expected);
    }
    EXPECT_EQ(readFile(d.root + "/good.json"), before) << "a refused save touched the old file";
    EXPECT_EQ(listDir(d.root), std::vector<std::string>{"good.json"});
  };
  refused([](Program& p) { p.steps[2].speed_pct = 0; },
          "Not saved: step 3 (MOVEJ 'S2'): field 'speed' must be a whole number 1..100, not 0");
  refused([](Program& p) { p.steps[0].joints_rad[2] = 3.0; },
          "Not saved: step 1 (MOVEJ 'S0'): field 'joints': J3 target 171.89 deg is above its limit 150.00 deg");
  refused([](Program& p) { p.steps[1].pos_m[0] = std::nan(""); },
          "Not saved: step 2 (DELAY 'S1'): field 'pos' must be 3 finite numbers (m), not [nan, 0.0, 0.0]");
  refused([](Program& p) { p.steps[1].type = static_cast<StepType>(50); },
          "Not saved: step 2: field 'type' = 'INVALID(50)' is not a known step type");
  refused([](Program& p) { p.steps[1].name = "bad\xFF"; },
          "Not saved: step 2 (DELAY 'bad\\xff'): field 'name' must be a text, not 'bad\\xff'");
  refused([](Program& p) { p.steps[0].extra_json = "[1]"; },
          "Not saved: step 1: the unknown fields kept with this step must be the text of one JSON object");
  refused([](Program& p) { p.extra_json = "{oops"; },
          "Not saved: the unknown top-level fields kept with the program must be the text of one JSON object");
  refused([](Program& p) { p.version = -4; p.extra_json = "{\"version\": 5}"; p.steps[0].var_op = "?"; },
          "Not saved: step 1 (MOVEJ 'S0'): field 'var_op' must be one of = += -=, not '?'");
}

TEST(ProgramStore, NameRuleAppliesToEveryCall) {
  Dirs d;
  ASSERT_TRUE(d.store.save("ok", sampleProgram(), false).ok());
  for (const std::string& name :
       {std::string(""), std::string("."), std::string(".."), std::string(".hidden"), std::string("../ok"),
        std::string("../../etc/passwd"), std::string("/etc/passwd"), std::string("sub/ok"), std::string("a\\b"),
        std::string("ok\n"), std::string("ok\0", 3), std::string("o​k"), std::string(201, 'x'),
        std::string("bad\xFF")}) {
    EXPECT_EQ(d.store.pathFor(name).code(), err::kBadName) << py::reprStr(name);
    EXPECT_EQ(d.store.load(name).code(), err::kBadName) << py::reprStr(name);
    EXPECT_EQ(d.store.save(name, sampleProgram(), true).code, err::kBadName) << py::reprStr(name);
    EXPECT_EQ(d.store.remove(name).code, err::kBadName) << py::reprStr(name);
    EXPECT_FALSE(d.store.exists(name)) << py::reprStr(name);
  }
  EXPECT_EQ(listDir(d.root), std::vector<std::string>{"ok.json"});
  EXPECT_EQ(listDir(d.tmp.path()), std::vector<std::string>{"programs"});  // nothing escaped
  EXPECT_EQ(d.store.pathFor("../ok").message(),
            "program name '../ok' is not allowed - it must not be empty, start with '.', or contain '/', '\\' or "
            "control characters");
}

TEST(ProgramStore, ThaiAndOtherNamesWork) {
  Dirs d;
  const std::vector<std::string> names = {"โปรแกรมดัด", "งานพับ แผ่น 2", "ปิ๊กอัพ-01", "名前", "программа", "a b",
                                          "x.json", "v1,2+3 [draft] (old)", "100%", "😀", std::string(200, 'n')};
  for (const std::string& name : names) {
    ASSERT_TRUE(d.store.save(name, sampleProgram(2), false).ok()) << name;
    EXPECT_TRUE(d.store.exists(name)) << name;
    const Result<Program> r = d.store.load(name);
    ASSERT_TRUE(r.ok()) << name << ": " << r.message();
    EXPECT_EQ(r.value().name, name);
    EXPECT_EQ(d.store.pathFor(name).value(), d.root + "/" + name + ".json");
  }
  const std::vector<ProgramInfo> listed = d.store.list();
  ASSERT_EQ(listed.size(), names.size());
  std::vector<std::string> sorted = names;
  std::sort(sorted.begin(), sorted.end());  // byte order = code point order, as Python's sorted()
  for (size_t i = 0; i < listed.size(); ++i) EXPECT_EQ(listed[i].name, sorted[i]);
  for (const std::string& name : names) EXPECT_TRUE(d.store.remove(name).ok()) << name;
  EXPECT_TRUE(d.store.list().empty());
}

TEST(ProgramStore, SymbolicLinksCannotLeadOutOfTheDirectory) {
  Dirs d;
  ASSERT_TRUE(d.store.save("real", sampleProgram(2), false).ok());
  const std::string outside = d.tmp.file("outside.json");
  writeFile(outside, readFile(d.root + "/real.json"));
  ASSERT_EQ(::mkdir(d.tmp.file("elsewhere").c_str(), 0700), 0);
  ASSERT_EQ(::symlink(outside.c_str(), (d.root + "/abs.json").c_str()), 0);
  ASSERT_EQ(::symlink("../outside.json", (d.root + "/rel.json").c_str()), 0);
  ASSERT_EQ(::symlink("real.json", (d.root + "/inside.json").c_str()), 0);
  ASSERT_EQ(::symlink("../elsewhere/new.json", (d.root + "/dangling.json").c_str()), 0);
  ASSERT_EQ(::symlink("loop.json", (d.root + "/loop.json").c_str()), 0);

  for (const char* name : {"abs", "rel", "dangling", "loop"}) {
    const Result<std::string> path = d.store.pathFor(name);
    ASSERT_FALSE(path.ok()) << name;
    EXPECT_EQ(path.code(), err::kBadName);
    EXPECT_EQ(path.message(), std::string("program '") + name + "' is not a file inside " + d.root);
    EXPECT_EQ(d.store.load(name).code(), err::kBadName);
    EXPECT_EQ(d.store.save(name, sampleProgram(7), true).code, err::kBadName);
    EXPECT_FALSE(d.store.exists(name));
  }
  EXPECT_EQ(json::parse(readFile(outside))["steps"].size(), 2u);        // not overwritten through the link
  EXPECT_TRUE(listDir(d.tmp.file("elsewhere")).empty());                 // nothing created through the link

  // a link that stays inside the folder is an alias
  EXPECT_EQ(d.store.pathFor("inside").value(), d.root + "/real.json");
  EXPECT_EQ(d.store.load("inside").value().steps.size(), 2u);
  ASSERT_TRUE(d.store.save("inside", sampleProgram(6), true).ok());
  EXPECT_EQ(d.store.load("real").value().steps.size(), 6u);             // written through, the link stays
  struct stat st {};
  ASSERT_EQ(::lstat((d.root + "/inside.json").c_str(), &st), 0);
  EXPECT_TRUE(S_ISLNK(st.st_mode));
  // deleting the alias removes the link, not the program
  ASSERT_TRUE(d.store.remove("inside").ok());
  EXPECT_FALSE(fileExists(d.root + "/inside.json"));
  EXPECT_TRUE(d.store.exists("real"));
}

TEST(ProgramStore, ProgramsDirectoryMayItselfBeALink) {
  TempDir tmp;
  const std::string base = resolvePath(tmp.path()).value();
  ASSERT_EQ(::mkdir((base + "/real_dir").c_str(), 0700), 0);
  ASSERT_EQ(::symlink("real_dir", (base + "/programs").c_str()), 0);
  ProgramStore store(base + "/programs");
  ASSERT_TRUE(store.save("A", sampleProgram(), false).ok());
  EXPECT_EQ(store.pathFor("A").value(), base + "/real_dir/A.json");
  EXPECT_TRUE(store.load("A").ok());
  EXPECT_EQ(store.list().size(), 1u);
}

TEST(ProgramStore, ListLeavesOutWhatIsNotAProgram) {
  Dirs d;
  ASSERT_TRUE(d.store.save("b", sampleProgram(1), false).ok());
  ASSERT_TRUE(d.store.save("a", sampleProgram(2), false).ok());
  ASSERT_TRUE(d.store.save("C", sampleProgram(1), false).ok());
  writeFile(d.root + "/notes.txt", "x");
  writeFile(d.root + "/.hidden.json", "{}");
  writeFile(d.root + "/.json", "{}");
  writeFile(d.root + "/.a.json.tmp-123", "left over temp file");
  writeFile(d.root + "/a.json.corrupt-1", "backup");
  writeFile(d.root + "/A.JSON", "{}");
  writeFile(d.root + "/bad\x01name.json", "{}");
  writeFile(d.root + "/broken.json", "{ this is listed: the loader reports it when it is opened");
  ASSERT_EQ(::mkdir((d.root + "/folder.json").c_str(), 0700), 0);
  ASSERT_EQ(::symlink("nowhere.json", (d.root + "/dangling.json").c_str()), 0);

  const std::vector<ProgramInfo> listed = d.store.list();
  std::vector<std::string> names;
  for (const ProgramInfo& info : listed) names.push_back(info.name);
  EXPECT_EQ(names, (std::vector<std::string>{"C", "a", "b", "broken"}));
  for (const ProgramInfo& info : listed) {
    EXPECT_GT(info.size_bytes, 0);
    EXPECT_GT(info.mtime_s, 1700000000);
  }
  EXPECT_EQ(listed[1].size_bytes, static_cast<int64_t>(readFile(d.root + "/a.json").size()));
}

TEST(ProgramStore, LoadErrorsNameTheFile) {
  Dirs d;
  ASSERT_TRUE(d.store.save("ok", sampleProgram(), false).ok());
  writeFile(d.root + "/syntax.json", "{\"version\": 21, \"steps\": [");
  writeFile(d.root + "/nan.json", "{\"steps\": [{\"type\": \"DELAY\", \"name\": \"D\", \"pos\": [NaN, 0, 0]}]}");
  writeFile(d.root + "/badstep.json", "{\"steps\": [{\"type\": \"DELAY\", \"name\": \"D\"}, {\"type\": \"MOVEJ\", "
                                      "\"name\": \"P003\", \"joints\": [0, 0, 0, 0, 0, 0], \"speed\": 0}]}");
  writeFile(d.root + "/empty.json", "");
  ASSERT_EQ(::mkdir((d.root + "/folder.json").c_str(), 0700), 0);

  Result<Program> r = d.store.load("syntax");
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kInvalidFile);
  EXPECT_EQ(r.message().rfind("syntax.json: not valid JSON (", 0), 0u) << r.message();
  r = d.store.load("nan");
  EXPECT_EQ(r.code(), err::kInvalidFile);
  EXPECT_EQ(r.message().rfind("nan.json: not valid JSON (", 0), 0u) << r.message();
  r = d.store.load("empty");
  EXPECT_EQ(r.code(), err::kInvalidFile);
  r = d.store.load("badstep");
  EXPECT_EQ(r.code(), err::kInvalidFile);
  EXPECT_EQ(r.message(), "badstep.json: step 2 (MOVEJ 'P003'): field 'speed' must be a whole number 1..100, not 0");
  r = d.store.load("folder");
  EXPECT_EQ(r.code(), err::kIo);
  EXPECT_EQ(r.message(), "folder.json: cannot read (Is a directory)");
  r = d.store.load("missing");
  EXPECT_EQ(r.code(), err::kNotFound);
  if (!isRoot()) {
    ASSERT_EQ(::chmod((d.root + "/ok.json").c_str(), 0000), 0);
    r = d.store.load("ok");
    EXPECT_EQ(r.code(), err::kIo);
    EXPECT_EQ(r.message(), "ok.json: cannot read (Permission denied)");
  }
}

TEST(ProgramStore, SaveFailureIsReportedAndLeavesTheOldFile) {
  if (isRoot()) GTEST_SKIP() << "root writes everywhere";
  Dirs d;
  ASSERT_TRUE(d.store.save("A", sampleProgram(2), false).ok());
  const std::string before = readFile(d.root + "/A.json");
  ASSERT_EQ(::chmod(d.root.c_str(), 0500), 0);
  rmc::Status st = d.store.save("A", sampleProgram(9), true);
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_EQ(st.message.rfind("'A' was NOT saved: ", 0), 0u) << st.message;
  EXPECT_NE(st.message.find("Permission denied"), std::string::npos) << st.message;
  st = d.store.save("B", sampleProgram(1), false);
  EXPECT_EQ(st.code, err::kIo);
  st = d.store.remove("A");
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_NE(st.message.find("was NOT deleted"), std::string::npos) << st.message;
  ASSERT_EQ(::chmod(d.root.c_str(), 0700), 0);
  EXPECT_EQ(readFile(d.root + "/A.json"), before);
  EXPECT_EQ(listDir(d.root), std::vector<std::string>{"A.json"});
  EXPECT_EQ(d.store.load("A").value().steps.size(), 2u);
}

TEST(ProgramStore, Remove) {
  Dirs d;
  ASSERT_TRUE(d.store.save("A", sampleProgram(), false).ok());
  ASSERT_TRUE(d.store.save("B", sampleProgram(), false).ok());
  ASSERT_TRUE(d.store.remove("A").ok());
  EXPECT_FALSE(d.store.exists("A"));
  EXPECT_TRUE(d.store.exists("B"));
  const rmc::Status st = d.store.remove("A");
  EXPECT_EQ(st.code, err::kNotFound);
  EXPECT_EQ(st.message, "program 'A' does not exist");
  EXPECT_EQ(listDir(d.root), std::vector<std::string>{"B.json"});
}

TEST(ProgramStore, ConcurrentUseIsSafe) {
  // 4 writers on 2 names (40 saves each: every save fsyncs, which takes tens of
  // ms on a loaded disk), 2 readers, 1 lister, 1 deleter: every load sees a
  // complete valid program (or "not found"), nothing crashes, no temp file stays
  Dirs d;
  ASSERT_TRUE(d.store.save("P0", sampleProgram(1), true).ok());
  std::atomic<bool> stop{false};
  std::atomic<int> bad{0};
  std::atomic<int> loads{0};
  std::mutex first_mutex;
  std::string first_problem;
  auto note = [&](const std::string& what) {
    ++bad;
    std::lock_guard<std::mutex> lock(first_mutex);
    if (first_problem.empty()) first_problem = what;
  };
  std::vector<std::thread> threads;
  for (int w = 0; w < 4; ++w)
    threads.emplace_back([&, w] {
      for (int i = 0; i < 40; ++i) {
        const rmc::Status st = d.store.save("P" + std::to_string(w % 2), sampleProgram(1 + (i * 7 + w) % 40), true);
        if (!st.ok()) note("save: " + st.message);
      }
    });
  for (int r = 0; r < 2; ++r)
    threads.emplace_back([&, r] {
      while (!stop.load()) {
        const Result<Program> p = d.store.load("P" + std::to_string(r));
        if (p.ok()) {
          ++loads;
          if (p.value().steps.empty() || p.value().steps.size() > 40) note("load: wrong step count");
        } else if (p.code() != err::kNotFound) {
          note("load: " + p.message());
        }
      }
    });
  threads.emplace_back([&] {
    while (!stop.load())
      for (const ProgramInfo& info : d.store.list())
        if (info.name != "P0" && info.name != "P1" && info.name != "gone") note("list: " + info.name);
  });
  threads.emplace_back([&] {
    while (!stop.load()) {
      (void)d.store.save("gone", sampleProgram(2), true);
      const rmc::Status st = d.store.remove("gone");
      if (!st.ok()) note("remove: " + st.message);
    }
  });
  for (int w = 0; w < 4; ++w) threads[static_cast<size_t>(w)].join();
  stop = true;
  for (size_t i = 4; i < threads.size(); ++i) threads[i].join();
  EXPECT_EQ(bad.load(), 0) << first_problem;
  EXPECT_GT(loads.load(), 0);
  for (const std::string& file : listDir(d.root)) EXPECT_EQ(file.find(".tmp-"), std::string::npos) << file;
}
