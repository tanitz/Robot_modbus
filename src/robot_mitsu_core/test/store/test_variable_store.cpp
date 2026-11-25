// store/variable_store.hpp: program variables D0..D15 (Variables).
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>

#include <sys/stat.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/variable_store.hpp"
#include "store_test_util.hpp"

using namespace rmc::store;
using rmc::Result;
using rmc::Status;
using namespace rmc::store::testutil;
using nlohmann::json;
namespace err = rmc::err;

namespace {

const char* const kWhatNow =
    "ALL variables D0-D15 start at 0 - check any counter a program relies on (Vars tab) before pressing Run.";

/// Records what the store sends to the "PLC".
struct FakePlc {
  std::mutex mutex;
  std::vector<std::pair<int, int>> singles;
  std::vector<VarValues> alls;
  VarValues mirror{};
  bool ok{true};

  void attach(VariableStore& store, bool with_all = true) {
    store.setMirror([this](int index, int value) {
      std::lock_guard<std::mutex> lock(mutex);
      singles.emplace_back(index, value);
      if (ok) mirror[static_cast<size_t>(index)] = value;
      return ok;
    });
    if (with_all)
      store.setMirrorAll([this](const VarValues& values) {
        std::lock_guard<std::mutex> lock(mutex);
        alls.push_back(values);
        if (ok) mirror = values;
        return ok;
      });
  }
};

}  // namespace

TEST(VariableStore, FirstRunAllZeroNoWarningNoFile) {
  TempDir tmp;
  const std::string path = tmp.file("variable/variables.json");
  VariableStore store(path);
  EXPECT_EQ(store.path(), path);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), "");
  EXPECT_EQ(store.all(), VarValues{});
  EXPECT_FALSE(fileExists(tmp.file("variable")));
  EXPECT_EQ(store.get(-1), 0);
  EXPECT_EQ(store.get(16), 0);
}

TEST(VariableStore, SetClampsMirrorsSavesNotifies) {
  TempDir tmp;
  const std::string path = tmp.file("variable/variables.json");
  VariableStore store(path);
  FakePlc plc;
  plc.attach(store);
  int notified = 0;
  store.setChangeListener([&] { ++notified; });
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(notified, 1);
  const uint64_t rev = store.revision();

  Result<int> r = store.set(3, 1234);
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value(), 1234);
  EXPECT_EQ(store.get(3), 1234);
  EXPECT_EQ(store.revision(), rev + 1);
  EXPECT_EQ(notified, 2);
  ASSERT_EQ(plc.singles.size(), 1u);
  EXPECT_EQ(plc.singles[0], std::make_pair(3, 1234));
  EXPECT_TRUE(plc.alls.empty());
  EXPECT_EQ(readFile(path), "{\n \"version\": 1,\n \"values\": [\n  0,\n  0,\n  0,\n  1234,\n  0,\n  0,\n  0,\n  0,\n"
                            "  0,\n  0,\n  0,\n  0,\n  0,\n  0,\n  0,\n  0\n ]\n}");  // what the old GUI writes

  // a counter sticks at the end of the 16-bit range, it never wraps
  EXPECT_EQ(store.set(0, 40000).value(), 32767);
  EXPECT_EQ(store.set(1, -40000).value(), -32768);
  EXPECT_EQ(store.set(2, std::numeric_limits<long long>::max()).value(), 32767);
  EXPECT_EQ(store.set(2, std::numeric_limits<long long>::min()).value(), -32768);
  EXPECT_EQ(plc.singles.back(), std::make_pair(2, -32768));  // the PLC gets the clamped value

  for (int bad_index : {-1, 16, 1000}) {
    r = store.set(bad_index, 1);
    ASSERT_FALSE(r.ok());
    EXPECT_EQ(r.code(), err::kBadArgs);
    EXPECT_EQ(store.apply(bad_index, "+=", 1).code(), err::kBadArgs);
  }
  EXPECT_EQ(notified, 6);
  EXPECT_EQ(listDir(tmp.file("variable")), std::vector<std::string>{"variables.json"});
}

TEST(VariableStore, ApplyFoldsLikeSetVar) {
  TempDir tmp;
  VariableStore store(tmp.file("v.json"));
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.apply(0, "=", 10).value(), 10);
  EXPECT_EQ(store.apply(0, "+=", 5).value(), 15);
  EXPECT_EQ(store.apply(0, "-=", 20).value(), -5);
  EXPECT_EQ(store.apply(0, "nonsense", 7).value(), 7);  // unknown operator behaves like "=" (VAR_OPS.get default)
  EXPECT_EQ(store.apply(0, "+=", 100000).value(), 32767);
  EXPECT_EQ(store.apply(0, "+=", 1).value(), 32767);      // sticks
  EXPECT_EQ(store.apply(0, "-=", 1).value(), 32766);
  EXPECT_EQ(store.apply(0, "-=", std::numeric_limits<long long>::max()).value(), -32768);  // no overflow
  EXPECT_EQ(store.apply(0, "+=", std::numeric_limits<long long>::max()).value(), 32767);
  EXPECT_EQ(store.apply(0, "-=", std::numeric_limits<long long>::min()).value(), 32767);
  EXPECT_EQ(store.apply(0, "=", std::numeric_limits<long long>::min()).value(), -32768);
  EXPECT_EQ(store.get(0), -32768);
}

TEST(VariableStore, ValuesSurviveARestart) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  {
    VariableStore store(path);
    ASSERT_TRUE(store.load().ok());
    ASSERT_TRUE(store.set(0, 9230).ok());
    ASSERT_TRUE(store.set(1, 18463).ok());
    ASSERT_TRUE(store.set(15, -7).ok());
  }
  VariableStore store(path);
  EXPECT_EQ(store.get(0), 0);  // the constructor does not read
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), "");
  EXPECT_EQ(store.get(0), 9230);
  EXPECT_EQ(store.get(1), 18463);
  EXPECT_EQ(store.get(15), -7);
  EXPECT_EQ(store.get(2), 0);
}

TEST(VariableStore, OlderFileFormsLoadAndAreRewrittenInOurs) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  writeFile(path, "[5, 6, 7]");  // bare, short list
  VariableStore store(path);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), "");
  EXPECT_EQ(store.get(2), 7);
  EXPECT_EQ(store.get(3), 0);
  ASSERT_TRUE(store.set(2, 7).ok());  // same value: the file is still brought to the current form
  EXPECT_EQ(json::parse(readFile(path)), json::parse(R"({"version": 1, "values": [5,6,7,0,0,0,0,0,0,0,0,0,0,0,0,0]})"));
}

TEST(VariableStore, UnchangedValuesAreNotWrittenAgain) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  VariableStore store(path);
  FakePlc plc;
  plc.attach(store);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.set(0, 5).ok());
  struct stat before {};
  ASSERT_EQ(::stat(path.c_str(), &before), 0);
  // "SET_VAR D0 = 5" at the top of a loop: mirrored every time, written to the disk once
  for (int i = 0; i < 50; ++i) ASSERT_EQ(store.set(0, 5).value(), 5);
  struct stat after {};
  ASSERT_EQ(::stat(path.c_str(), &after), 0);
  EXPECT_EQ(before.st_ino, after.st_ino) << "the file was replaced although nothing changed";
  EXPECT_EQ(plc.singles.size(), 51u);
  // a real change writes
  ASSERT_TRUE(store.set(0, 6).ok());
  ASSERT_EQ(::stat(path.c_str(), &after), 0);
  EXPECT_NE(before.st_ino, after.st_ino);
  // after a (re)load of a file in our form the same holds
  VariableStore again(path);
  ASSERT_TRUE(again.load().ok());
  ASSERT_EQ(::stat(path.c_str(), &before), 0);
  ASSERT_TRUE(again.set(0, 6).ok());
  ASSERT_EQ(::stat(path.c_str(), &after), 0);
  EXPECT_EQ(before.st_ino, after.st_ino);
}

TEST(VariableStore, ResetAllIsOneMirrorAllCallAndOneSave) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  VariableStore store(path);
  FakePlc plc;
  plc.attach(store);
  ASSERT_TRUE(store.load().ok());
  for (int i = 0; i < 16; ++i) ASSERT_TRUE(store.set(i, 100 + i).ok());
  plc.singles.clear();
  int notified = 0;
  store.setChangeListener([&] { ++notified; });
  ASSERT_TRUE(store.resetAll().ok());
  EXPECT_EQ(store.all(), VarValues{});
  EXPECT_TRUE(plc.singles.empty());
  ASSERT_EQ(plc.alls.size(), 1u);
  EXPECT_EQ(plc.alls[0], VarValues{});
  EXPECT_EQ(notified, 1);
  EXPECT_EQ(json::parse(readFile(path))["values"], json::parse("[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]"));

  // without a mirror-all callback: 16 single writes
  VariableStore single(tmp.file("v2.json"));
  FakePlc plc2;
  plc2.attach(single, false);
  ASSERT_TRUE(single.load().ok());
  ASSERT_TRUE(single.resetAll().ok());
  ASSERT_EQ(plc2.singles.size(), 16u);
  for (int i = 0; i < 16; ++i) EXPECT_EQ(plc2.singles[static_cast<size_t>(i)], std::make_pair(i, 0));
}

TEST(VariableStore, MirrorAllPushesEverythingAfterAConnect) {
  TempDir tmp;
  VariableStore store(tmp.file("v.json"));
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.set(0, 11).ok());   // "offline": no callback set, variables still work
  ASSERT_TRUE(store.set(5, -22).ok());
  store.mirrorAll();                    // nothing to call: no crash
  FakePlc plc;
  plc.attach(store);
  int notified = 0;
  store.setChangeListener([&] { ++notified; });
  const uint64_t rev = store.revision();
  store.mirrorAll();
  ASSERT_EQ(plc.alls.size(), 1u);
  EXPECT_TRUE(plc.singles.empty());
  EXPECT_EQ(plc.mirror, store.all());
  EXPECT_EQ(plc.mirror[5], -22);
  EXPECT_EQ(notified, 0);               // nothing changed
  EXPECT_EQ(store.revision(), rev);

  VariableStore single(tmp.file("v2.json"));
  FakePlc plc2;
  plc2.attach(single, false);
  ASSERT_TRUE(single.load().ok());
  single.mirrorAll();
  EXPECT_EQ(plc2.singles.size(), 16u);
}

TEST(VariableStore, FailedMirrorIsAnEventNotAnError) {
  TempDir tmp;
  VariableStore store(tmp.file("v.json"));
  FakePlc plc;
  plc.attach(store);
  std::vector<rmc::Event> events;
  store.setEventSink([&](const rmc::Event& ev) {
    events.push_back(ev);
    (void)store.get(0);  // a sink may call the getters (no lock is held)
    (void)store.all();
  });
  ASSERT_TRUE(store.load().ok());
  plc.ok = false;

  const Result<int> r = store.set(3, 77);
  ASSERT_TRUE(r.ok()) << r.message();   // best effort: the value in the core is authoritative
  EXPECT_EQ(store.get(3), 77);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].level, rmc::Level::Warn);
  EXPECT_EQ(events[0].source, "store");
  EXPECT_EQ(events[0].code, "var_mirror_fail");
  EXPECT_EQ(events[0].text, "D3=77 -> PLC D1003: mirror write failed (the value is still correct in the core)");

  ASSERT_TRUE(store.resetAll().ok());
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[1].code, "var_mirror_fail");
  EXPECT_EQ(events[1].text,
            "D0-D15 -> PLC D1000-D1015: mirror write failed (the values are still correct in the core)");
  store.mirrorAll();
  EXPECT_EQ(events.size(), 3u);

  // a callback that throws is a failed mirror, not a crash
  store.setMirror([](int, int) -> bool { throw std::runtime_error("socket gone"); });
  ASSERT_TRUE(store.set(1, 5).ok());
  ASSERT_EQ(events.size(), 4u);
  EXPECT_NE(events[3].text.find("socket gone"), std::string::npos) << events[3].text;
  EXPECT_EQ(store.get(1), 5);

  // success again: no event
  plc.ok = true;
  plc.attach(store);
  ASSERT_TRUE(store.set(1, 6).ok());
  EXPECT_EQ(events.size(), 4u);
}

TEST(VariableStore, CorruptFileIsBackedUpAndEverythingStartsAtZero) {
  TempDir tmp;
  const std::string path = tmp.file("variables.json");
  struct Case {
    std::string content;
    std::string why;  ///< complete reason, or a prefix ending in '('
  };
  const std::vector<Case> cases = {
      {"{\"version\": 1, \"values\": [1, 2,", "not valid JSON ("},
      {"", "not valid JSON ("},
      {"{\"values\": [1, NaN]}", "not valid JSON ("},
      {"{}", "top level must be an object with a 'values' list"},
      // patched silently by old versions - a counter must never restart from a wrong value without a word:
      {"{\"values\": [9230, 18463, 40000]}", "value 2 (D2) = 40000 is not a whole number in -32768..32767"},
      {"{\"values\": [9230, 1.5]}", "value 1 (D1) = 1.5 is not a whole number in -32768..32767"},
      {"{\"values\": [9230, \"7\"]}", "value 1 (D1) = '7' is not a whole number in -32768..32767"},
      {"[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1]", "'values' has 17 entries, at most 16 (D0-D15) are allowed"},
  };
  int n = 0;
  for (const Case& c : cases) {
    ++n;
    writeFile(path, c.content);
    VariableStore store(path);
    ASSERT_TRUE(store.load().ok());
    EXPECT_EQ(store.all(), VarValues{}) << c.content;  // ALL zero - not "the good ones kept"
    const std::string backup = "variables.json.corrupt-" + std::to_string(n);
    const std::string warning = store.loadWarning();
    if (c.why.back() == '(') {
      EXPECT_EQ(warning.rfind("variables.json is not usable: " + c.why, 0), 0u) << warning;
      EXPECT_NE(warning.find("\nA copy was kept as " + backup + ".\n" + kWhatNow), std::string::npos) << warning;
    } else {
      EXPECT_EQ(warning, "variables.json is not usable: " + c.why + "\nA copy was kept as " + backup + ".\n" + kWhatNow);
    }
    EXPECT_EQ(readFile(tmp.file(backup)), c.content);
    ASSERT_TRUE(store.load().ok());  // the same bad file again: no second copy
    EXPECT_EQ(listDir(tmp.path()).size(), static_cast<size_t>(n) + 1);
  }
  // the next change overwrites the bad file
  VariableStore store(path);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.set(0, 1).ok());
  VariableStore again(path);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.loadWarning(), "");
  EXPECT_EQ(again.get(0), 1);
}

TEST(VariableStore, ReloadReplacesTheValues) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  VariableStore store(path);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.set(4, 44).ok());
  writeFile(path, "{\"version\": 1, \"values\": [1, 2, 3]}");
  const uint64_t rev = store.revision();
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.get(0), 1);
  EXPECT_EQ(store.get(4), 0);
  EXPECT_GT(store.revision(), rev);
  writeFile(path, "garbage");
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.all(), VarValues{});
  EXPECT_NE(store.loadWarning(), "");
  ASSERT_EQ(::unlink(path.c_str()), 0);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), "");  // the warning belongs to the last load
}

TEST(VariableStore, FailedSaveIsReportedAndTheValueStaysInMemory) {
  if (isRoot()) GTEST_SKIP() << "root writes everywhere";
  TempDir tmp;
  const std::string dir = tmp.file("variable");
  const std::string path = dir + "/variables.json";
  VariableStore store(path);
  FakePlc plc;
  plc.attach(store);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.set(0, 1).ok());
  const std::string on_disk = readFile(path);
  int notified = 0;
  store.setChangeListener([&] { ++notified; });
  ASSERT_EQ(::chmod(dir.c_str(), 0500), 0);

  Result<int> r = store.set(0, 2);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kIo);
  EXPECT_EQ(r.message().rfind("Variables were NOT saved (", 0), 0u) << r.message();
  EXPECT_NE(r.message().find("). File: " + path + " - the values are only in memory and will be lost on restart."),
            std::string::npos)
      << r.message();
  EXPECT_EQ(store.get(0), 2);            // correct in memory
  EXPECT_EQ(plc.mirror[0], 2);           // and on the PLC
  EXPECT_EQ(notified, 1);
  EXPECT_EQ(store.apply(0, "+=", 1).code(), err::kIo);
  EXPECT_EQ(store.get(0), 3);
  EXPECT_EQ(store.resetAll().code, err::kIo);
  EXPECT_EQ(readFile(path), on_disk);
  EXPECT_EQ(listDir(dir), std::vector<std::string>{"variables.json"});

  // the disk works again: even a set to the SAME value now writes (the file is known to be stale)
  ASSERT_EQ(::chmod(dir.c_str(), 0700), 0);
  ASSERT_TRUE(store.set(0, 0).ok());
  EXPECT_EQ(json::parse(readFile(path))["values"][0], 0);
  EXPECT_NE(readFile(path), on_disk);
}

TEST(VariableStore, GettersNeverWaitForTheMirrorOrTheDisk) {
  // the mirror callback blocks (a slow Modbus write); meanwhile get() / all()
  // from another thread and from the callback itself return at once
  TempDir tmp;
  VariableStore store(tmp.file("v.json"));
  ASSERT_TRUE(store.load().ok());
  std::atomic<bool> in_mirror{false};
  std::atomic<bool> release{false};
  int seen_in_callback = -1;
  store.setMirror([&](int index, int) {
    seen_in_callback = store.get(index);  // re-entrant getter: the new value is already visible
    in_mirror = true;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!release.load() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return true;
  });
  std::thread writer([&] { EXPECT_EQ(store.set(2, 42).value(), 42); });
  const auto t0 = std::chrono::steady_clock::now();
  while (!in_mirror.load() && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(10))
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  ASSERT_TRUE(in_mirror.load());
  const auto t1 = std::chrono::steady_clock::now();
  EXPECT_EQ(store.get(2), 42);
  EXPECT_EQ(store.all()[2], 42);
  (void)store.revision();
  (void)store.loadWarning();
  const auto waited = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t1);
  release = true;
  writer.join();
  EXPECT_LT(waited.count(), 500) << "a getter waited for the mirror callback";
  EXPECT_EQ(seen_in_callback, 42);
}

TEST(VariableStore, ConcurrentCountersLoseNothingAndThePlcSeesTheFinalValues) {
  // 4 threads do "D0 += 1" 200 times each and each owns one more variable;
  // the fake PLC applies the mirror writes in the order it receives them.
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  VariableStore store(path);
  FakePlc plc;
  plc.attach(store);
  ASSERT_TRUE(store.load().ok());
  std::atomic<int> notified{0};
  store.setChangeListener([&] { ++notified; });
  std::atomic<bool> stop{false};
  std::atomic<int> bad{0};
  const int kThreads = 4;
  const int kRounds = 200;
  std::vector<std::thread> threads;
  for (int t = 0; t < kThreads; ++t)
    threads.emplace_back([&, t] {
      for (int i = 0; i < kRounds; ++i) {
        if (!store.apply(0, "+=", 1).ok()) ++bad;
        if (!store.set(1 + t, i).ok()) ++bad;
      }
    });
  threads.emplace_back([&] {
    int last = 0;
    while (!stop.load()) {
      const int now = store.get(0);
      if (now < last) ++bad;  // a counter only goes up
      last = now;
      (void)store.all();
    }
  });
  for (int t = 0; t < kThreads; ++t) threads[static_cast<size_t>(t)].join();
  stop = true;
  threads.back().join();
  EXPECT_EQ(bad.load(), 0);
  EXPECT_EQ(store.get(0), kThreads * kRounds);  // no lost update
  for (int t = 0; t < kThreads; ++t) EXPECT_EQ(store.get(1 + t), kRounds - 1);
  EXPECT_EQ(plc.mirror, store.all()) << "the PLC mirror ended on an older value";
  EXPECT_EQ(notified.load(), kThreads * kRounds * 2);
  // and the file holds the final values
  VariableStore again(path);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.all(), store.all());
  EXPECT_EQ(listDir(tmp.path()), std::vector<std::string>{"v.json"});
}
