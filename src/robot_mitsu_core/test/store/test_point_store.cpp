// store/point_store.hpp: the global teach-point registry (GlobalPoints).
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

#include <sys/stat.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"
#include "robot_mitsu_core/store/point_store.hpp"
#include "robot_mitsu_core/store/validate.hpp"
#include "store_test_util.hpp"

using namespace rmc::store;
using rmc::Result;
using rmc::Status;
using namespace rmc::store::testutil;
using nlohmann::json;
namespace err = rmc::err;

namespace {

Point makePoint(const std::string& name, double seed = 0.1) {
  Point p;
  p.name = name;
  p.joints_rad = {seed, -seed, seed * 2, 0.0, seed * 3, 0.0};
  p.pos_m = {1.0 + seed, 2.0, 3.0};
  p.euler_rad = {0.1, 0.2, seed};
  return p;
}

const char* const kWhatNow =
    "Starting with NO global points - programs that use one will stop with 'not in the registry'. "
    "Repair the file and restart; the next Teach/Update overwrites it.";

}  // namespace

TEST(PointStore, FirstRunIsEmptyWithoutWarningAndWithoutCreatingAFile) {
  TempDir tmp;
  const std::string path = tmp.file("variable/global_points.json");
  PointStore store(path);
  EXPECT_EQ(store.path(), path);
  EXPECT_EQ(store.size(), 0u);  // the constructor does not read
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), "");
  EXPECT_EQ(store.size(), 0u);
  EXPECT_TRUE(store.names().empty());
  EXPECT_FALSE(store.get("A").has_value());
  EXPECT_FALSE(fileExists(tmp.file("variable")));
}

TEST(PointStore, SetGetRenameRemoveAndPersistence) {
  TempDir tmp;
  const std::string path = tmp.file("variable/global_points.json");
  PointStore store(path);
  ASSERT_TRUE(store.load().ok());
  const uint64_t rev0 = store.revision();

  ASSERT_TRUE(store.set(makePoint("A", 0.1)).ok());
  ASSERT_TRUE(store.set(makePoint("B", 0.2)).ok());
  Point die = makePoint("จุดดัด 1", 0.3);
  die.kind = kDieKind;
  ASSERT_TRUE(store.set(die).ok());
  EXPECT_EQ(store.revision(), rev0 + 3);
  EXPECT_EQ(store.names(), (std::vector<std::string>{"A", "B", "จุดดัด 1"}));
  EXPECT_TRUE(store.has("B"));
  EXPECT_FALSE(store.has("b"));
  ASSERT_TRUE(store.get("จุดดัด 1").has_value());
  EXPECT_EQ(store.get("จุดดัด 1")->kind, "die");

  // Update: overwrite keeps the place in the order
  // (seed 0.4: J5 = 1.2 rad, inside the limits - the reload below expects no warning)
  ASSERT_TRUE(store.set(makePoint("A", 0.4), true).ok());
  EXPECT_EQ(store.names(), (std::vector<std::string>{"A", "B", "จุดดัด 1"}));
  EXPECT_DOUBLE_EQ(store.get("A")->joints_rad[0], 0.4);
  rmc::Status st = store.set(makePoint("A", 0.5), false);
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kExists);
  EXPECT_DOUBLE_EQ(store.get("A")->joints_rad[0], 0.4);

  // rename re-keys in place
  ASSERT_TRUE(store.rename("A", "start").ok());
  EXPECT_EQ(store.names(), (std::vector<std::string>{"start", "B", "จุดดัด 1"}));
  EXPECT_EQ(store.get("start")->name, "start");
  EXPECT_EQ(store.rename("nope", "x").code, err::kNotFound);
  EXPECT_EQ(store.rename("start", "B").code, err::kExists);
  EXPECT_EQ(store.rename("start", "start").code, err::kExists);  // as the reference: the name is taken
  EXPECT_EQ(store.rename("start", "").code, err::kBadName);
  EXPECT_EQ(store.rename("start", kLastRef).code, err::kBadName);
  EXPECT_EQ(store.names(), (std::vector<std::string>{"start", "B", "จุดดัด 1"}));

  ASSERT_TRUE(store.remove("B").ok());
  EXPECT_EQ(store.remove("B").code, err::kNotFound);
  EXPECT_EQ(store.names(), (std::vector<std::string>{"start", "จุดดัด 1"}));
  EXPECT_EQ(store.size(), 2u);

  // the file is the old GUI's format and holds exactly the registry
  const json file = json::parse(readFile(path));
  EXPECT_EQ(file["version"], 1);
  ASSERT_EQ(file["points"].size(), 2u);
  EXPECT_EQ(file["points"][0]["name"], "start");
  EXPECT_EQ(file["points"][1]["kind"], "die");
  EXPECT_EQ(readFile(path).rfind("{\n \"version\": 1,\n \"points\": [\n  {\n   \"name\": \"start\",\n   \"joints\": [", 0), 0u);
  EXPECT_EQ(listDir(tmp.file("variable")), std::vector<std::string>{"global_points.json"});

  // a second store (a restart) reads the same thing back, bit for bit
  PointStore again(path);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.loadWarning(), "");
  EXPECT_EQ(again.names(), store.names());
  const std::vector<Point> a = store.all();
  const std::vector<Point> b = again.all();
  for (size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(a[i].joints_rad, b[i].joints_rad);
    EXPECT_EQ(a[i].pos_m, b[i].pos_m);
    EXPECT_EQ(a[i].euler_rad, b[i].euler_rad);
    EXPECT_EQ(a[i].kind, b[i].kind);
  }
}

TEST(PointStore, SetRefusesBadNamesAndNonFiniteValues) {
  TempDir tmp;
  PointStore store(tmp.file("p.json"));
  ASSERT_TRUE(store.load().ok());
  for (const std::string& name : {std::string(""), std::string("  "), std::string("a\nb"), std::string(kLastRef),
                                  std::string(201, 'x'), std::string("bad\xFF")}) {
    const rmc::Status st = store.set(makePoint(name));
    EXPECT_EQ(st.code, err::kBadName) << name;
  }
  Point p = makePoint("A");
  p.joints_rad[3] = std::nan("");
  EXPECT_EQ(store.set(p).code, err::kBadArgs);
  p = makePoint("A");
  p.pos_m[0] = std::numeric_limits<double>::infinity();
  EXPECT_EQ(store.set(p).code, err::kBadArgs);
  p = makePoint("A");
  p.euler_rad[2] = -std::numeric_limits<double>::infinity();
  EXPECT_EQ(store.set(p).code, err::kBadArgs);
  EXPECT_EQ(store.size(), 0u);
  EXPECT_EQ(store.revision(), 1u);                 // only the load counted
  EXPECT_FALSE(fileExists(tmp.file("p.json")));    // nothing was written
  // joints outside the limits are NOT refused (a point may be taught past a soft limit; the move is refused later)
  p = makePoint("far");
  p.joints_rad[1] = 2.0;
  EXPECT_TRUE(store.set(p).ok());
}

TEST(PointStore, CorruptFileIsBackedUpReportedAndNeverHalfLoaded) {
  TempDir tmp;
  const std::string path = tmp.file("global_points.json");
  struct Case {
    std::string content;
    std::string why_prefix;
  };
  const std::vector<Case> cases = {
      {"{\"version\": 1, \"points\": [", "not valid JSON ("},
      {"", "not valid JSON ("},
      {"{\"points\": [{\"name\": \"A\", \"joints\": [0,0,0,0,0,NaN], \"pos\": [0,0,0], \"euler\": [0,0,0]}]}",
       "not valid JSON ("},
      {"[]", "top level must be an object with a 'points' list"},
      // the first point is fine, the second is not: NOTHING loads
      {"{\"points\": [{\"name\": \"A\", \"joints\": [0,0,0,0,0,0], \"pos\": [0,0,0], \"euler\": [0,0,0]},"
       " {\"name\": \"B\", \"joints\": [0,0,0,0,0], \"pos\": [0,0,0], \"euler\": [0,0,0]}]}",
       "point 2 ('B'): field 'joints' must be 6 finite numbers"},
      {"{\"points\": [{\"name\": \"A\", \"joints\": [0,0,0,0,0,0], \"pos\": [0,0,0], \"euler\": [0,0,0]},"
       " {\"name\": \"A\", \"joints\": [0,0,0,0,0,0], \"pos\": [0,0,0], \"euler\": [0,0,0]}]}",
       "point 2 ('A'): field 'name' is used twice"},
      {"\xFF\xFE garbage", "not valid JSON ("},
  };
  int n = 0;
  for (const Case& c : cases) {
    ++n;
    writeFile(path, c.content);
    PointStore store(path);
    int notified = 0;
    store.setChangeListener([&] { ++notified; });
    ASSERT_TRUE(store.load().ok());  // the store is usable (empty) - the caller reads loadWarning()
    EXPECT_EQ(store.size(), 0u) << c.content;
    EXPECT_EQ(notified, 1);
    const std::string backup = "global_points.json.corrupt-" + std::to_string(n);
    const std::string warning = store.loadWarning();
    EXPECT_EQ(warning.rfind("global_points.json is not usable: " + c.why_prefix, 0), 0u) << warning;
    EXPECT_NE(warning.find("\nA copy was kept as " + backup + ".\n" + kWhatNow), std::string::npos) << warning;
    EXPECT_EQ(readFile(tmp.file(backup)), c.content);
    EXPECT_EQ(readFile(path), c.content);  // the bad file itself stays until the next Teach overwrites it

    // loading the same bad file again does not pile copies up
    ASSERT_TRUE(store.load().ok());
    EXPECT_EQ(listDir(tmp.path()).size(), static_cast<size_t>(n) + 1);
  }

  // the next Teach overwrites the bad file with a good one; the copies stay
  PointStore store(path);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.set(makePoint("A")).ok());
  PointStore again(path);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.loadWarning(), "");
  EXPECT_EQ(again.names(), std::vector<std::string>{"A"});
  EXPECT_EQ(listDir(tmp.path()).size(), cases.size() + 1);
}

TEST(PointStore, UnreadableFileIsReportedToo) {
  TempDir tmp;
  const std::string path = tmp.file("global_points.json");
  ASSERT_EQ(::mkdir(path.c_str(), 0700), 0);  // a directory where the file should be
  PointStore store(path);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), std::string("global_points.json is not usable: cannot read (Is a directory)\n"
                                             "A backup copy could NOT be written.\n") +
                                     kWhatNow);
  if (!isRoot()) {
    const std::string secret = tmp.file("secret.json");
    writeFile(secret, "{\"points\": []}");
    ASSERT_EQ(::chmod(secret.c_str(), 0000), 0);
    PointStore locked(secret);
    ASSERT_TRUE(locked.load().ok());
    EXPECT_EQ(locked.loadWarning().rfind("secret.json is not usable: cannot read (Permission denied)\n", 0), 0u)
        << locked.loadWarning();
  }
}

TEST(PointStore, PointsOutsideTheLimitsLoadWithAWarning) {
  TempDir tmp;
  const std::string path = tmp.file("global_points.json");
  {
    PointStore store(path);
    ASSERT_TRUE(store.load().ok());
    ASSERT_TRUE(store.set(makePoint("ok")).ok());
    Point far = makePoint("far");
    far.joints_rad[1] = 2.0;
    ASSERT_TRUE(store.set(far).ok());
    Point far2 = makePoint("far2");
    far2.joints_rad[4] = -3.0;
    ASSERT_TRUE(store.set(far2).ok());
  }
  PointStore store(path);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.size(), 3u);
  EXPECT_EQ(store.loadWarning(),
            "global_points.json: joints outside the limits (moves to these points will be refused):\n"
            "point 2 ('far'): J2 target 114.59 deg is above its limit 60.00 deg\n"
            "point 3 ('far2'): J5 target -171.89 deg is below its limit -125.00 deg");
  EXPECT_EQ(listDir(tmp.path()), std::vector<std::string>{"global_points.json"});  // no backup: the file is fine
}

TEST(PointStore, FailedSaveIsReportedAndTheChangeStaysInMemory) {
  if (isRoot()) GTEST_SKIP() << "root writes everywhere";
  TempDir tmp;
  const std::string dir = tmp.file("variable");
  const std::string path = dir + "/global_points.json";
  PointStore store(path);
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.set(makePoint("A")).ok());
  const std::string on_disk = readFile(path);
  int notified = 0;
  store.setChangeListener([&] { ++notified; });
  ASSERT_EQ(::chmod(dir.c_str(), 0500), 0);

  const uint64_t rev = store.revision();
  rmc::Status st = store.set(makePoint("B"));
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_EQ(st.message.rfind("Global points were NOT saved (", 0), 0u) << st.message;
  EXPECT_NE(st.message.find("Permission denied"), std::string::npos) << st.message;
  EXPECT_NE(st.message.find(").\nFile: " + path + "\nThe change is only in memory and will be lost on restart."),
            std::string::npos)
      << st.message;
  EXPECT_TRUE(store.has("B"));               // held in memory, as in the reference
  EXPECT_EQ(store.revision(), rev + 1);
  EXPECT_EQ(notified, 1);                    // the UI must show it
  EXPECT_EQ(store.rename("A", "A2").code, err::kIo);
  EXPECT_TRUE(store.has("A2"));
  EXPECT_EQ(store.remove("B").code, err::kIo);
  EXPECT_FALSE(store.has("B"));
  EXPECT_EQ(notified, 3);
  EXPECT_EQ(readFile(path), on_disk);        // the old file is intact
  EXPECT_EQ(listDir(dir), std::vector<std::string>{"global_points.json"});

  // once the disk works again the next change writes everything
  ASSERT_EQ(::chmod(dir.c_str(), 0700), 0);
  ASSERT_TRUE(store.set(makePoint("C")).ok());
  PointStore again(path);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.names(), (std::vector<std::string>{"A2", "C"}));
}

TEST(PointStore, ListenerRunsAfterTheLockIsReleased) {
  TempDir tmp;
  PointStore store(tmp.file("p.json"));
  std::vector<size_t> sizes;
  bool reentered = false;
  store.setChangeListener([&] {
    sizes.push_back(store.size());                 // a getter from the listener must not deadlock
    if (!reentered && store.has("A")) {
      reentered = true;
      EXPECT_TRUE(store.set(makePoint("from listener")).ok());  // even a mutation is possible
    }
  });
  ASSERT_TRUE(store.load().ok());
  ASSERT_TRUE(store.set(makePoint("A")).ok());
  EXPECT_EQ(sizes, (std::vector<size_t>{0, 1, 2}));  // load; set("A"); the set made from inside the listener
  EXPECT_EQ(store.names(), (std::vector<std::string>{"A", "from listener"}));
  // errors do not notify
  sizes.clear();
  EXPECT_FALSE(store.set(makePoint("A"), false).ok());
  EXPECT_FALSE(store.remove("zzz").ok());
  EXPECT_FALSE(store.rename("zzz", "y").ok());
  EXPECT_FALSE(store.set(makePoint("")).ok());
  EXPECT_TRUE(sizes.empty());
  // a listener that throws does not break the mutation
  store.setChangeListener([] { throw std::runtime_error("listener bug"); });
  EXPECT_TRUE(store.set(makePoint("B")).ok());
  EXPECT_TRUE(store.has("B"));
  store.setChangeListener(nullptr);
  EXPECT_TRUE(store.set(makePoint("C")).ok());
}

TEST(PointStore, ConcurrentMutationsAndReaders) {
  // 4 writers add / update / rename / remove their own points while readers
  // copy the registry: no torn point, no lost update, and the file on disk
  // equals the final registry.
  TempDir tmp;
  const std::string path = tmp.file("p.json");
  PointStore store(path);
  ASSERT_TRUE(store.load().ok());
  std::atomic<int> notified{0};
  store.setChangeListener([&] { ++notified; });
  std::atomic<bool> stop{false};
  std::atomic<int> bad{0};
  const int kWriters = 4;
  const int kRounds = 40;
  std::vector<std::thread> threads;
  for (int w = 0; w < kWriters; ++w)
    threads.emplace_back([&, w] {
      const std::string base = "w" + std::to_string(w) + "_";
      for (int i = 0; i < kRounds; ++i) {
        const std::string name = base + std::to_string(i);
        if (!store.set(makePoint(name, 0.001 * i), false).ok()) ++bad;
        if (!store.set(makePoint(name, 0.5), true).ok()) ++bad;
        if (i % 4 == 1 && !store.rename(name, name + "r").ok()) ++bad;
        if (i % 4 == 2 && !store.remove(name).ok()) ++bad;
      }
    });
  for (int r = 0; r < 3; ++r)
    threads.emplace_back([&] {
      while (!stop.load()) {
        for (const Point& p : store.all()) {
          // every point a reader sees is a complete makePoint(): joints[1] == -joints[0]
          if (p.joints_rad[1] != -p.joints_rad[0] || p.pos_m[1] != 2.0 || p.name.empty()) ++bad;
        }
        const std::vector<std::string> names = store.names();
        if (!names.empty()) (void)store.get(names.front());
        (void)store.revision();
      }
    });
  for (int w = 0; w < kWriters; ++w) threads[static_cast<size_t>(w)].join();
  stop = true;
  for (size_t i = kWriters; i < threads.size(); ++i) threads[i].join();
  EXPECT_EQ(bad.load(), 0);
  const size_t expected = static_cast<size_t>(kWriters * (kRounds - kRounds / 4));  // one in four was removed
  EXPECT_EQ(store.size(), expected);
  EXPECT_EQ(notified.load(), kWriters * (kRounds * 2 + kRounds / 4 + kRounds / 4));
  PointStore again(path);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.loadWarning(), "");
  EXPECT_EQ(again.names(), store.names());
  EXPECT_EQ(listDir(tmp.path()), std::vector<std::string>{"p.json"});
}
