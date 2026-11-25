// store/fs_util.hpp: strict reading, atomic writing (with failure
// injection), corrupt-file backup, path resolution.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <limits>
#include <thread>

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"
#include "store_test_util.hpp"

using namespace rmc::store;
using rmc::Result;
using rmc::Status;
using namespace rmc::store::testutil;
using nlohmann::json;
using nlohmann::ordered_json;
namespace err = rmc::err;

namespace {

Result<json> loadText(const TempDir& tmp, const std::string& text) {
  const std::string path = tmp.file("in.json");
  writeFile(path, text);
  return loadJsonStrict(path);
}

/// Nothing but `expected` (sorted) may be in the directory: no temp file left.
void expectDirHolds(const std::string& dir, std::vector<std::string> expected) {
  std::sort(expected.begin(), expected.end());
  EXPECT_EQ(listDir(dir), expected);
}

}  // namespace

// ---- loadJsonStrict ------------------------------------------------------------
TEST(LoadJsonStrict, ReadsADocument) {
  TempDir tmp;
  const Result<json> r = loadText(tmp, " {\"version\": 1, \"values\": [1, -2, 3.5, true, null, \"x\"]}\n");
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value()["values"][1], -2);
  EXPECT_TRUE(r.value()["values"][0].is_number_integer());
  EXPECT_TRUE(r.value()["values"][2].is_number_float());
}

TEST(LoadJsonStrict, MissingFileIsIoError) {
  TempDir tmp;
  const Result<json> r = loadJsonStrict(tmp.file("nope.json"));
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kIo);
  EXPECT_EQ(r.message(), "cannot read (No such file or directory)");  // no file name: the caller prefixes it
}

TEST(LoadJsonStrict, DirectoryIsIoError) {
  TempDir tmp;
  const Result<json> r = loadJsonStrict(tmp.path());
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kIo);
  EXPECT_EQ(r.message(), "cannot read (Is a directory)");
}

TEST(LoadJsonStrict, UnreadableFileIsIoError) {
  if (isRoot()) GTEST_SKIP() << "root reads everything";
  TempDir tmp;
  const std::string path = tmp.file("secret.json");
  writeFile(path, "{}");
  ASSERT_EQ(::chmod(path.c_str(), 0000), 0);
  const Result<json> r = loadJsonStrict(path);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kIo);
  EXPECT_EQ(r.message(), "cannot read (Permission denied)");
}

TEST(LoadJsonStrict, FifoDoesNotBlock) {
  TempDir tmp;
  const std::string path = tmp.file("pipe.json");
  ASSERT_EQ(::mkfifo(path.c_str(), 0600), 0);
  const auto t0 = std::chrono::steady_clock::now();
  const Result<json> r = loadJsonStrict(path);  // a plain open() would wait for a writer for ever
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kIo);
  EXPECT_EQ(r.message(), "cannot read (not a regular file)");
  EXPECT_LT(ms, 1000);
}

TEST(LoadJsonStrict, RefusesNonFiniteLiterals) {
  TempDir tmp;
  for (const char* text : {"NaN", "[NaN]", "{\"a\": Infinity}", "{\"a\": -Infinity}", "[nan]", "[inf]"}) {
    const Result<json> r = loadText(tmp, text);
    ASSERT_FALSE(r.ok()) << text;
    EXPECT_EQ(r.code(), err::kInvalidFile) << text;
    EXPECT_EQ(r.message().rfind("not valid JSON (", 0), 0u) << r.message();
  }
}

TEST(LoadJsonStrict, RefusesNumbersThatOverflowADouble) {
  TempDir tmp;
  std::string digits(400, '9');
  for (const std::string& text : {std::string("[1e999]"), std::string("[-1e999]"), "{\"a\": " + digits + "}"}) {
    const Result<json> r = loadText(tmp, text);
    ASSERT_FALSE(r.ok()) << text;
    EXPECT_EQ(r.code(), err::kInvalidFile);
    EXPECT_NE(r.message().find("overflow"), std::string::npos) << r.message();
  }
  // big but finite is a number
  const Result<json> ok = loadText(tmp, "[1e308, 123456789012345678901234567890]");
  ASSERT_TRUE(ok.ok()) << ok.message();
  EXPECT_TRUE(ok.value()[1].is_number_float());
}

TEST(LoadJsonStrict, RefusesWhatIsNotOneDocument) {
  TempDir tmp;
  for (const char* text : {"", "   \n", "{", "[1, 2", "{\"a\": 1,}", "[1,]", "{'a': 1}", "{\"a\": 1} x", "[1] [2]",
                           "// c\n[1]", "[1] // c", "[01]", "[+1]", "[.5]", "[1.]", "{\"a\" 1}", "tru",
                           "[\"line\nbreak\"]", "[\"\\x41\"]", "[\"\\ud800\"]"}) {
    const Result<json> r = loadText(tmp, text);
    ASSERT_FALSE(r.ok()) << "accepted: " << text;
    EXPECT_EQ(r.code(), err::kInvalidFile) << text;
    EXPECT_EQ(r.message().rfind("not valid JSON (", 0), 0u) << r.message();
    EXPECT_EQ(r.message().find("[json.exception"), std::string::npos) << r.message();  // library tag stripped
  }
}

// Regression (found by the Python cross-check): nlohmann's parser takes a NUL
// byte for the end of the input, so "{...}\0garbage" used to load.
TEST(LoadJsonStrict, RefusesANulByteAnywhere) {
  TempDir tmp;
  for (const std::string& text : {std::string("{\"steps\": []}\0", 14), std::string("{\"steps\": []}\0 x", 16),
                                  std::string("[1]\0[2]", 7), std::string("[\"a\0b\"]", 7), std::string("\0", 1)}) {
    const Result<json> r = loadText(tmp, text);
    ASSERT_FALSE(r.ok()) << "accepted a NUL byte at " << text.find('\0');
    EXPECT_EQ(r.code(), err::kInvalidFile);
    EXPECT_EQ(r.message(), "not valid JSON (NUL byte at offset " + std::to_string(text.find('\0')) + ")");
  }
}

TEST(LoadJsonStrict, RefusesByteOrderMarkAndNonUtf8) {
  TempDir tmp;
  Result<json> r = loadText(tmp, "\xEF\xBB\xBF{\"a\": 1}");
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "not valid JSON (unexpected UTF-8 byte order mark)");
  r = loadText(tmp, "{\"name\": \"caf\xE9\"}");  // Latin-1
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kInvalidFile);
  r = loadText(tmp, std::string("\xFF\xFE{\0}\0", 6));  // UTF-16
  EXPECT_FALSE(r.ok());
  r = loadText(tmp, "{\"na\xC0\xAFme\": 1}");  // overlong form in a key
  EXPECT_FALSE(r.ok());
}

TEST(LoadJsonStrict, NestingLimit) {
  TempDir tmp;
  const auto nested = [](int depth) { return std::string(static_cast<size_t>(depth), '[') + std::string(static_cast<size_t>(depth), ']'); };
  EXPECT_TRUE(loadText(tmp, nested(kJsonMaxDepth)).ok());
  Result<json> r = loadText(tmp, nested(kJsonMaxDepth + 1));
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "not valid JSON (nested deeper than 200 levels)");
  r = loadText(tmp, nested(200000));  // must be refused, not crash
  EXPECT_FALSE(r.ok());
  r = loadText(tmp, std::string(200000, '['));  // unbalanced
  EXPECT_FALSE(r.ok());
  // brackets inside a text are not nesting
  EXPECT_TRUE(loadText(tmp, "[\"" + std::string(5000, '[') + "\\\"[[\"]").ok());
}

// reviewer: the order-preserving document finds a key by a linear search - an
// object with 300 000 members took minutes to load (and held the store lock)
TEST(LoadJsonStrict, ObjectMemberLimit) {
  TempDir tmp;
  const auto object = [](int members, const std::string& value = "1") {
    std::string text = "{";
    for (int i = 0; i < members; ++i) text += (i ? ",\"k" : "\"k") + std::to_string(i) + "\":" + value;
    return text + "}";
  };
  EXPECT_TRUE(loadText(tmp, object(kJsonMaxObjectKeys)).ok());
  Result<json> r = loadText(tmp, object(kJsonMaxObjectKeys + 1));
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kInvalidFile);
  EXPECT_EQ(r.message(), "not valid JSON (an object with more than 256 members)");
  // the limit is per object: many small objects, nested objects and colons
  // inside texts or arrays do not add up
  EXPECT_TRUE(loadText(tmp, "[" + object(200) + "," + object(200) + "]").ok());
  EXPECT_TRUE(loadText(tmp, object(kJsonMaxObjectKeys, object(kJsonMaxObjectKeys))).ok());
  EXPECT_TRUE(loadText(tmp, object(kJsonMaxObjectKeys, "\"" + std::string(1000, ':') + "\"")).ok());
  EXPECT_TRUE(loadText(tmp, "{\"a\":[" + object(kJsonMaxObjectKeys) + "],\"b\":2}").ok());
  EXPECT_FALSE(loadText(tmp, "{\"a\":[" + object(kJsonMaxObjectKeys + 1) + "]}").ok());
  // repeated keys count too (the text is judged, not the result)
  std::string repeated = "{";
  for (int i = 0; i <= kJsonMaxObjectKeys; ++i) repeated += std::string(i ? "," : "") + "\"a\":1";
  EXPECT_FALSE(loadText(tmp, repeated + "}").ok());

  // refused at once, also through the order-preserving reader
  const std::string path = tmp.file("many.json");
  writeFile(path, object(300000));
  const auto t0 = std::chrono::steady_clock::now();
  const Result<nlohmann::ordered_json> ordered = loadJsonStrictOrdered(path);
  EXPECT_FALSE(ordered.ok());
  EXPECT_LT(std::chrono::steady_clock::now() - t0, std::chrono::seconds(5));
}

TEST(LoadJsonStrict, DuplicateKeysLastOneWins) {  // as json.load
  TempDir tmp;
  const Result<json> r = loadText(tmp, "{\"a\": 1, \"a\": 2}");
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value()["a"], 2);
  writeFile(tmp.file("o.json"), "{\"b\": 1, \"a\": 5, \"b\": 2}");
  const Result<ordered_json> o = loadJsonStrictOrdered(tmp.file("o.json"));
  ASSERT_TRUE(o.ok());
  EXPECT_EQ(o.value().dump(), "{\"b\":2,\"a\":5}");  // file order kept
}

TEST(LoadJsonStrict, TooLargeFileIsRefusedWithoutReadingIt) {
  TempDir tmp;
  const std::string path = tmp.file("huge.json");
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT, 0600);
  ASSERT_GE(fd, 0);
  ASSERT_EQ(::ftruncate(fd, static_cast<off_t>(kJsonMaxBytes + 1)), 0);  // sparse: no disk space used
  ::close(fd);
  const Result<json> r = loadJsonStrict(path);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kInvalidFile);
  EXPECT_EQ(r.message(), "not valid JSON (file is larger than 32 MiB)");
}

// ---- atomicWriteJson -----------------------------------------------------------
TEST(AtomicWrite, WritesIndent1AndLeavesNoTempFile) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  const json doc = {{"version", 1}, {"values", {1, 2}}};
  const rmc::Status st = atomicWriteJson(path, doc);
  ASSERT_TRUE(st.ok()) << st.message;
  EXPECT_EQ(readFile(path), "{\n \"values\": [\n  1,\n  2\n ],\n \"version\": 1\n}");  // nlohmann::json: sorted keys
  expectDirHolds(tmp.path(), {"v.json"});

  ordered_json ordered = ordered_json::object();
  ordered["version"] = 1;
  ordered["values"] = {1, 2};
  ASSERT_TRUE(atomicWriteJsonOrdered(path, ordered).ok());
  EXPECT_EQ(readFile(path), "{\n \"version\": 1,\n \"values\": [\n  1,\n  2\n ]\n}");  // the Python key order
  expectDirHolds(tmp.path(), {"v.json"});
}

TEST(AtomicWrite, CreatesMissingDirectories) {
  TempDir tmp;
  const std::string path = tmp.file("a/b/c/v.json");
  ASSERT_TRUE(atomicWriteJson(path, json::array({1})).ok());
  EXPECT_EQ(readFile(path), "[\n 1\n]");
}

TEST(AtomicWrite, KeepsThePermissionBitsOfTheOldFile) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  writeFile(path, "old");
  ASSERT_EQ(::chmod(path.c_str(), 0640), 0);
  ASSERT_TRUE(atomicWriteJson(path, json(1)).ok());
  EXPECT_EQ(modeOf(path), static_cast<mode_t>(0640));
  EXPECT_EQ(readFile(path), "1");

  // a new file gets the default of the process (umask), like open(path, 'w')
  const mode_t mask = ::umask(022);
  const std::string fresh = tmp.file("new.json");
  ASSERT_TRUE(atomicWriteJson(fresh, json(1)).ok());
  ::umask(mask);
  EXPECT_EQ(modeOf(fresh), static_cast<mode_t>(0644));
}

TEST(AtomicWrite, FollowsASymbolicLinkAndKeepsIt) {
  TempDir tmp;
  ASSERT_EQ(::mkdir(tmp.file("real").c_str(), 0700), 0);
  const std::string target = tmp.file("real/data.json");
  const std::string link = tmp.file("link.json");
  writeFile(target, "old");
  ASSERT_EQ(::symlink("real/data.json", link.c_str()), 0);
  ASSERT_TRUE(atomicWriteJson(link, json(2)).ok());
  struct stat st {};
  ASSERT_EQ(::lstat(link.c_str(), &st), 0);
  EXPECT_TRUE(S_ISLNK(st.st_mode)) << "the link itself was replaced by a file";
  EXPECT_EQ(readFile(target), "2");
  expectDirHolds(tmp.path(), {"link.json", "real"});
  expectDirHolds(tmp.file("real"), {"data.json"});

  // a dangling link: the file it points to is created
  const std::string dangling = tmp.file("dangling.json");
  ASSERT_EQ(::symlink("real/later.json", dangling.c_str()), 0);
  ASSERT_TRUE(atomicWriteJson(dangling, json(3)).ok());
  ASSERT_EQ(::lstat(dangling.c_str(), &st), 0);
  EXPECT_TRUE(S_ISLNK(st.st_mode));
  EXPECT_EQ(readFile(tmp.file("real/later.json")), "3");
}

TEST(AtomicWrite, RefusesNonFiniteBeforeAnythingIsWritten) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  writeFile(path, "old content");
  for (const double bad : {std::nan(""), std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    const rmc::Status st = atomicWriteJson(path, json{{"values", {1.0, bad}}});
    ASSERT_FALSE(st.ok());
    EXPECT_EQ(st.code, err::kInvalidFile);
  }
  EXPECT_EQ(readFile(path), "old content");
  expectDirHolds(tmp.path(), {"v.json"});
  // and no directory is created for a document that cannot be written
  EXPECT_FALSE(atomicWriteJson(tmp.file("newdir/v.json"), json(std::nan(""))).ok());
  EXPECT_FALSE(fileExists(tmp.file("newdir")));
}

// ---- failure injection: the old file survives, the temp file is gone ----------
TEST(AtomicWriteFailure, DirectoryNotWritable) {
  if (isRoot()) GTEST_SKIP() << "root writes everywhere";
  TempDir tmp;
  const std::string dir = tmp.file("ro");
  ASSERT_EQ(::mkdir(dir.c_str(), 0700), 0);
  const std::string path = dir + "/v.json";
  writeFile(path, "old content");
  ASSERT_EQ(::chmod(dir.c_str(), 0500), 0);
  const rmc::Status st = atomicWriteJson(path, json(1));
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_NE(st.message.find("Permission denied"), std::string::npos) << st.message;
  EXPECT_NE(st.message.find(".v.json.tmp-"), std::string::npos) << st.message;  // names the step and the file
  EXPECT_EQ(readFile(path), "old content");
  expectDirHolds(dir, {"v.json"});
}

TEST(AtomicWriteFailure, DirectoryCannotBeCreated) {
  TempDir tmp;
  writeFile(tmp.file("blocker"), "a file where a folder is needed");
  const rmc::Status st = atomicWriteJson(tmp.file("blocker/sub/v.json"), json(1));
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_NE(st.message.find("cannot create the directory"), std::string::npos) << st.message;
  expectDirHolds(tmp.path(), {"blocker"});
}

TEST(AtomicWriteFailure, WriteFailsHalfWay) {
  // RLIMIT_FSIZE makes write() fail with EFBIG after the first 4096 bytes -
  // the same thing a full disk does (ENOSPC) at the same place in the code.
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  writeFile(path, "old content");
  json big = json::array();
  for (int i = 0; i < 20000; ++i) big.push_back(i);

  struct rlimit old_limit {};
  ASSERT_EQ(::getrlimit(RLIMIT_FSIZE, &old_limit), 0);
  const auto old_handler = std::signal(SIGXFSZ, SIG_IGN);
  struct rlimit small = old_limit;
  small.rlim_cur = 4096;
  ASSERT_EQ(::setrlimit(RLIMIT_FSIZE, &small), 0);
  const rmc::Status st = atomicWriteJson(path, big);
  ASSERT_EQ(::setrlimit(RLIMIT_FSIZE, &old_limit), 0);
  std::signal(SIGXFSZ, old_handler);

  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_NE(st.message.find("cannot write"), std::string::npos) << st.message;
  EXPECT_NE(st.message.find("File too large"), std::string::npos) << st.message;
  EXPECT_EQ(readFile(path), "old content");   // never a truncated file
  expectDirHolds(tmp.path(), {"v.json"});     // the partial temp file was removed

  // and the same write succeeds once the limit is gone
  ASSERT_TRUE(atomicWriteJson(path, big).ok());
  EXPECT_EQ(json::parse(readFile(path)), big);
}

TEST(AtomicWriteFailure, RenameFails) {
  // the target is a non-empty directory: rename() fails after the temp file
  // was written and synced completely
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  ASSERT_EQ(::mkdir(path.c_str(), 0700), 0);
  writeFile(path + "/inside", "x");
  const rmc::Status st = atomicWriteJson(path, json(1));
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_NE(st.message.find("cannot replace"), std::string::npos) << st.message;
  expectDirHolds(tmp.path(), {"v.json"});
  EXPECT_EQ(readFile(path + "/inside"), "x");
}

TEST(AtomicWriteFailure, TempNameOccupiedByADirectory) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  writeFile(path, "old content");
  const std::string tmp_name = tmp.file(".v.json.tmp-" + std::to_string(::getpid()));
  ASSERT_EQ(::mkdir(tmp_name.c_str(), 0700), 0);
  const rmc::Status st = atomicWriteJson(path, json(1));
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kIo);
  EXPECT_EQ(readFile(path), "old content");
}

TEST(AtomicWrite, StaleTempFileOrPlantedLinkDoesNotStopASave) {
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  const std::string tmp_name = tmp.file(".v.json.tmp-" + std::to_string(::getpid()));
  writeFile(tmp_name, std::string(100000, 'x'));  // left over from a crashed run with the same pid
  ASSERT_TRUE(atomicWriteJson(path, json(1)).ok());
  EXPECT_EQ(readFile(path), "1");
  expectDirHolds(tmp.path(), {"v.json"});

  // a link planted under the temp name must not be written through
  writeFile(tmp.file("victim"), "untouched");
  ASSERT_EQ(::symlink("victim", tmp_name.c_str()), 0);
  ASSERT_TRUE(atomicWriteJson(path, json(2)).ok());
  EXPECT_EQ(readFile(path), "2");
  EXPECT_EQ(readFile(tmp.file("victim")), "untouched");
  expectDirHolds(tmp.path(), {"v.json", "victim"});
}

TEST(AtomicWrite, ReadersNeverSeeAPartialFile) {
  // one writer replaces the file 300 times with documents of very different
  // size; a reader that loads it all the time must always get a complete one
  TempDir tmp;
  const std::string path = tmp.file("v.json");
  ASSERT_TRUE(atomicWriteJson(path, json::array({0})).ok());
  std::atomic<bool> done{false};
  std::atomic<int> bad{0};
  std::atomic<int> reads{0};
  std::thread reader([&] {
    while (!done.load()) {
      const Result<json> r = loadJsonStrict(path);
      if (!r.ok() || !r.value().is_array() || r.value().empty() ||
          r.value().size() != static_cast<size_t>(r.value()[0].get<int>()) + 1)
        ++bad;
      ++reads;
    }
  });
  for (int i = 0; i < 300; ++i) {
    const int n = (i % 2 == 0) ? 5000 : 3;
    json doc = json::array({n});
    for (int k = 0; k < n; ++k) doc.push_back(k);
    ASSERT_TRUE(atomicWriteJson(path, doc).ok());
  }
  done = true;
  reader.join();
  EXPECT_EQ(bad.load(), 0);
  EXPECT_GT(reads.load(), 0);
}

// ---- resolvePath ----------------------------------------------------------------
TEST(ResolvePath, LikeOsPathRealpath) {
  TempDir tmp;
  const std::string root = resolvePath(tmp.path()).value();  // $TMPDIR itself may be a link
  ASSERT_EQ(::mkdir((root + "/d").c_str(), 0700), 0);
  writeFile(root + "/d/f.json", "1");
  ASSERT_EQ(::symlink("d", (root + "/dl").c_str()), 0);
  ASSERT_EQ(::symlink("f.json", (root + "/d/fl.json").c_str()), 0);
  ASSERT_EQ(::symlink("/etc/hostname", (root + "/out.json").c_str()), 0);
  ASSERT_EQ(::symlink("nowhere/x.json", (root + "/dangling.json").c_str()), 0);
  ASSERT_EQ(::symlink("loop2", (root + "/loop1").c_str()), 0);
  ASSERT_EQ(::symlink("loop1", (root + "/loop2").c_str()), 0);

  EXPECT_EQ(resolvePath(root + "/d/f.json").value(), root + "/d/f.json");
  EXPECT_EQ(resolvePath(root + "/dl/fl.json").value(), root + "/d/f.json");       // two links
  EXPECT_EQ(resolvePath(root + "/d/../d/./f.json").value(), root + "/d/f.json");
  EXPECT_EQ(resolvePath(root + "//d///f.json").value(), root + "/d/f.json");
  EXPECT_EQ(resolvePath(root + "/dl/..").value(), root);                            // ".." after the link target
  EXPECT_EQ(resolvePath(root + "/out.json").value(), "/etc/hostname");
  EXPECT_EQ(resolvePath(root + "/dangling.json").value(), root + "/nowhere/x.json");
  EXPECT_EQ(resolvePath(root + "/new/sub/x.json").value(), root + "/new/sub/x.json");  // nothing there yet
  EXPECT_EQ(resolvePath(root + "/new/../x.json").value(), root + "/x.json");
  EXPECT_EQ(resolvePath("/").value(), "/");
  EXPECT_EQ(resolvePath("/..").value(), "/");
  const Result<std::string> loop = resolvePath(root + "/loop1");
  ASSERT_FALSE(loop.ok());
  EXPECT_EQ(loop.code(), err::kIo);
  EXPECT_FALSE(resolvePath("").ok());
  EXPECT_FALSE(resolvePath(std::string("/a\0b", 4)).ok());

  // relative: from the current directory
  char cwd[4096];
  ASSERT_NE(::getcwd(cwd, sizeof(cwd)), nullptr);
  EXPECT_EQ(resolvePath("some/rel.json").value(), resolvePath(cwd).value() + "/some/rel.json");
}

// ---- backupCorrupt / corruptFileWarning -------------------------------------------
TEST(BackupCorrupt, NumbersCopiesAndReusesAnIdenticalOne) {
  TempDir tmp;
  const std::string path = tmp.file("variables.json");
  writeFile(path, "{broken 1");
  ASSERT_EQ(::chmod(path.c_str(), 0640), 0);
  EXPECT_EQ(backupCorrupt(path), path + ".corrupt-1");
  EXPECT_EQ(readFile(path + ".corrupt-1"), "{broken 1");
  EXPECT_EQ(modeOf(path + ".corrupt-1"), static_cast<mode_t>(0640));  // copy2: mode travels with the copy
  EXPECT_EQ(readFile(path), "{broken 1");                             // the original is not moved

  // restarting on the same bad file does not pile copies up
  EXPECT_EQ(backupCorrupt(path), path + ".corrupt-1");
  expectDirHolds(tmp.path(), {"variables.json", "variables.json.corrupt-1"});

  // a different bad content gets the next number
  writeFile(path, "{broken 2");
  EXPECT_EQ(backupCorrupt(path), path + ".corrupt-2");
  // same size, different bytes: not "identical"
  writeFile(path, "{broken 3");
  EXPECT_EQ(backupCorrupt(path), path + ".corrupt-3");
  // an older content again: its old copy is found
  writeFile(path, "{broken 1");
  EXPECT_EQ(backupCorrupt(path), path + ".corrupt-1");
  expectDirHolds(tmp.path(), {"variables.json", "variables.json.corrupt-1", "variables.json.corrupt-2",
                              "variables.json.corrupt-3"});
}

TEST(BackupCorrupt, ReturnsEmptyWhenNoCopyCanBeWritten) {
  TempDir tmp;
  EXPECT_EQ(backupCorrupt(tmp.file("missing.json")), "");
  EXPECT_EQ(backupCorrupt(tmp.path()), "");  // a directory
  expectDirHolds(tmp.path(), {});
  if (!isRoot()) {
    const std::string dir = tmp.file("ro");
    ASSERT_EQ(::mkdir(dir.c_str(), 0700), 0);
    writeFile(dir + "/v.json", "bad");
    ASSERT_EQ(::chmod(dir.c_str(), 0500), 0);
    EXPECT_EQ(backupCorrupt(dir + "/v.json"), "");
  }
}

TEST(CorruptFileWarning, OperatorText) {
  TempDir tmp;
  const std::string path = tmp.file("global_points.json");
  writeFile(path, "garbage");
  EXPECT_EQ(corruptFileWarning(path, "not valid JSON (x)", "Do this now."),
            "global_points.json is not usable: not valid JSON (x)\n"
            "A copy was kept as global_points.json.corrupt-1.\n"
            "Do this now.");
  EXPECT_EQ(corruptFileWarning(tmp.file("gone.json"), "cannot read (No such file or directory)", "Do this now."),
            "gone.json is not usable: cannot read (No such file or directory)\n"
            "A backup copy could NOT be written.\n"
            "Do this now.");
}
