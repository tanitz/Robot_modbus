// The real data files of the workspace (programs/*.json, variable/*.json,
// written by the old GUI on the machine): every one loads, survives
// load -> save -> load without loss, and the originals are never touched.
#include <gtest/gtest.h>

#include <array>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <vector>

#include <sys/stat.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/store/fs_util.hpp"
#include "robot_mitsu_core/store/json_api.hpp"
#include "robot_mitsu_core/store/json_file.hpp"
#include "robot_mitsu_core/store/point_store.hpp"
#include "robot_mitsu_core/store/program_store.hpp"
#include "robot_mitsu_core/store/py_compat.hpp"
#include "robot_mitsu_core/store/validate.hpp"
#include "robot_mitsu_core/store/variable_store.hpp"
#include "store_test_util.hpp"

using namespace rmc::store;
using rmc::Result;
using rmc::Status;
using namespace rmc::store::testutil;
using nlohmann::json;
using nlohmann::ordered_json;

namespace {

const std::string kWorkspace = RMC_WORKSPACE_DIR;
const std::string kProgramsDir = kWorkspace + "/programs";
const std::string kVariableDir = kWorkspace + "/variable";

/// Content + inode + mtime of every entry of a directory: "the originals
/// were not touched" means all three are the same afterwards and no entry
/// appeared or went away.
struct Fingerprint {
  std::string content;
  ino_t inode{0};
  long long mtime_ns{0};
  bool operator==(const Fingerprint& o) const {
    return content == o.content && inode == o.inode && mtime_ns == o.mtime_ns;
  }
};

std::map<std::string, Fingerprint> fingerprint(const std::string& dir) {
  std::map<std::string, Fingerprint> out;
  for (const std::string& name : listDir(dir)) {
    const std::string path = dir + "/" + name;
    struct stat st {};
    if (::stat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) continue;
    Fingerprint f;
    f.content = readFile(path);
    f.inode = st.st_ino;
    f.mtime_ns = static_cast<long long>(st.st_mtim.tv_sec) * 1000000000LL + st.st_mtim.tv_nsec;
    out[name] = f;
  }
  return out;
}

bool sameBits(double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; }
template <size_t N>
bool sameBits(const std::array<double, N>& a, const std::array<double, N>& b) {
  for (size_t i = 0; i < N; ++i)
    if (!sameBits(a[i], b[i])) return false;
  return true;
}

bool sameStep(const Step& a, const Step& b) {
  return a.type == b.type && a.name == b.name && sameBits(a.joints_rad, b.joints_rad) && sameBits(a.pos_m, b.pos_m) &&
         sameBits(a.euler_rad, b.euler_rad) && a.speed_pct == b.speed_pct && a.delay_ms == b.delay_ms &&
         a.target == b.target && a.io_index == b.io_index && a.io_state == b.io_state &&
         a.timeout_ms == b.timeout_ms && sameBits(a.offset_m, b.offset_m) &&
         sameBits(a.bend_angle_rad, b.bend_angle_rad) && a.point_ref == b.point_ref &&
         sameBits(a.off_pos_m, b.off_pos_m) && sameBits(a.off_rot_rad, b.off_rot_rad) && a.off_frame == b.off_frame &&
         a.repeat == b.repeat && a.var_index == b.var_index && a.var_op == b.var_op && a.var_value == b.var_value &&
         a.if_src == b.if_src && a.cmp_op == b.cmp_op && a.extra_json == b.extra_json;
}

/// Was this file written by the current old GUI (all 23 fields per step, in
/// to_dict order, version 21, nothing else)? Then a save by the core must
/// reproduce it BYTE FOR BYTE. Older files (missing fields) are brought up
/// to the current form by a save - the same thing the old GUI does.
bool isCurrentForm(const std::string& text) {
  static const std::vector<std::string> kKeys = {
      "type", "name", "joints", "pos", "euler", "speed", "delay_ms", "target", "io_index", "io_state", "timeout_ms",
      "offset", "bend_angle", "point_ref", "off_pos", "off_rot", "off_frame", "repeat", "var_index", "var_op",
      "var_value", "if_src", "cmp_op"};
  const ordered_json doc = ordered_json::parse(text);
  if (!doc.is_object() || doc.size() != 2 || !doc.contains("version") || doc["version"] != 21) return false;
  for (const auto& step : doc["steps"]) {
    std::vector<std::string> keys;
    for (auto it = step.begin(); it != step.end(); ++it) keys.push_back(it.key());
    if (keys != kKeys) return false;
    for (const char* key : {"joints", "pos", "euler", "offset", "off_pos", "off_rot"})
      for (const auto& v : step[key])
        if (!v.is_number_float()) return false;
    if (!step["bend_angle"].is_number_float()) return false;
  }
  return true;
}

}  // namespace

TEST(RealFiles, EveryProgramLoadsAndRoundTripsWithoutLoss) {
  if (!std::filesystem::is_directory(kProgramsDir)) GTEST_SKIP() << "no " << kProgramsDir;
  const auto before = fingerprint(kProgramsDir);
  ASSERT_FALSE(before.empty()) << "no program files in " << kProgramsDir;

  ProgramStore originals(kProgramsDir);  // only read from
  TempDir tmp;
  ProgramStore copies(tmp.file("programs"));
  ProgramStore copies2(tmp.file("programs2"));

  const std::vector<ProgramInfo> listed = originals.list();
  size_t json_files = 0;
  for (const auto& [file, fp] : before)
    if (file.size() > 5 && file.substr(file.size() - 5) == ".json") ++json_files;
  EXPECT_EQ(listed.size(), json_files) << "list() does not show every *.json of the directory";

  int byte_identical = 0;
  int upgraded = 0;
  size_t total_steps = 0;
  for (const ProgramInfo& info : listed) {
    SCOPED_TRACE(info.name);
    const std::string original_text = before.at(info.name + ".json").content;
    EXPECT_EQ(info.size_bytes, static_cast<int64_t>(original_text.size()));

    // 1. loads
    const Result<Program> loaded = originals.load(info.name);
    ASSERT_TRUE(loaded.ok()) << loaded.message();
    const Program& p = loaded.value();
    EXPECT_EQ(p.name, info.name);
    EXPECT_TRUE(p.warnings.empty()) << p.warnings.front();
    EXPECT_EQ(p.extra_json, "");
    ASSERT_FALSE(p.steps.empty());
    total_steps += p.steps.size();
    for (const Step& s : p.steps) {
      EXPECT_TRUE(validateStep(s).ok()) << validateStep(s).message;
      EXPECT_EQ(s.extra_json, "");
      EXPECT_FALSE(stepSummary(s).empty() && s.type != StepType::Comment);
    }
    // the same number of steps as the raw JSON has
    EXPECT_EQ(p.steps.size(), json::parse(original_text)["steps"].size());

    // 2. save to a temp directory, 3. load again: nothing lost, bit for bit
    ASSERT_TRUE(copies.save(info.name, p, false).ok());
    const Result<Program> again = copies.load(info.name);
    ASSERT_TRUE(again.ok()) << again.message();
    ASSERT_EQ(again.value().steps.size(), p.steps.size());
    for (size_t i = 0; i < p.steps.size(); ++i)
      EXPECT_TRUE(sameStep(again.value().steps[i], p.steps[i])) << "step " << i + 1;
    EXPECT_EQ(again.value().version, kProgramFileVersion);
    EXPECT_TRUE(again.value().warnings.empty());

    // every value of the original JSON is in the saved JSON (the save may only ADD defaults)
    const std::string saved_text = readFile(tmp.file("programs/" + info.name + ".json"));
    const json original_json = json::parse(original_text);
    const json saved_json = json::parse(saved_text);
    ASSERT_EQ(saved_json["steps"].size(), original_json["steps"].size());
    for (size_t i = 0; i < original_json["steps"].size(); ++i)
      for (auto it = original_json["steps"][i].begin(); it != original_json["steps"][i].end(); ++it)
        EXPECT_EQ(saved_json["steps"][i].value(it.key(), json()), it.value()) << "step " << i + 1 << " " << it.key();

    if (isCurrentForm(original_text)) {
      EXPECT_EQ(saved_text, original_text) << "a file of the current GUI did not come back byte-identical";
      ++byte_identical;
    } else {
      ++upgraded;
    }
    // a second generation is identical to the first (stable)
    ASSERT_TRUE(copies2.save(info.name, again.value(), false).ok());
    EXPECT_EQ(readFile(tmp.file("programs2/" + info.name + ".json")), saved_text);

    // 4. through the API and back: the API document is stable
    const json api = programToApiJson(p);
    const Result<Program> from_api = programFromApiJson(api);
    ASSERT_TRUE(from_api.ok()) << from_api.message();
    EXPECT_EQ(programToApiJson(from_api.value())["steps"], api["steps"]);
    for (size_t i = 0; i < p.steps.size(); ++i) {
      const Result<Step> same = stepUpdateFromApiJson(p.steps[i], api["steps"][i], false);
      ASSERT_TRUE(same.ok()) << same.message();
      EXPECT_TRUE(sameStep(same.value(), p.steps[i])) << "step " << i + 1 << " drifted through an unchanged update";
    }
    // CALL targets of the real programs resolve inside the programs directory
    for (const Step& s : p.steps)
      if (s.type == StepType::Call && !s.target.empty()) {
        const Result<std::string> path = originals.pathFor(s.target);
        ASSERT_TRUE(path.ok()) << s.target << ": " << path.message();
        EXPECT_EQ(path.value(), resolvePath(kProgramsDir).value() + "/" + s.target + ".json");
      }
  }
  std::printf("[ measure  ] real programs: %zu files, %zu steps; %d byte-identical after load+save, %d older files "
              "brought to the current form\n",
              listed.size(), total_steps, byte_identical, upgraded);
  EXPECT_TRUE(fingerprint(kProgramsDir) == before) << "the original program files were touched";
}

TEST(RealFiles, GlobalPointsLoadAndRoundTrip) {
  const std::string original = kVariableDir + "/global_points.json";
  if (!fileExists(original)) GTEST_SKIP() << "no " << original;
  const auto before = fingerprint(kVariableDir);
  const std::string original_text = before.at("global_points.json").content;

  // read-only on the original: the pure functions
  const Result<json> data = loadJsonStrict(original);
  ASSERT_TRUE(data.ok()) << data.message();
  const Result<ParsedPoints> parsed = parsePoints(data.value());
  ASSERT_TRUE(parsed.ok()) << parsed.message();
  ASSERT_FALSE(parsed.value().points.empty());
  EXPECT_EQ(parsed.value().points.size(), data.value()["points"].size());
  EXPECT_EQ(py::dumpIndent1(pointsToFileJsonOrdered(parsed.value().points)).value(), original_text)
      << "the points file is not reproduced byte for byte";

  // the store works on a copy
  TempDir tmp;
  const std::string copy = tmp.file("global_points.json");
  writeFile(copy, original_text);
  PointStore store(copy);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.size(), parsed.value().points.size());
  const std::vector<Point> points = store.all();
  ASSERT_TRUE(store.set(points.front(), true).ok());  // an "Update" with the same values rewrites the file
  EXPECT_EQ(readFile(copy), original_text);
  PointStore again(copy);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.loadWarning(), store.loadWarning());
  ASSERT_EQ(again.size(), points.size());
  const std::vector<Point> points2 = again.all();
  for (size_t i = 0; i < points.size(); ++i) {
    EXPECT_EQ(points2[i].name, points[i].name);
    EXPECT_TRUE(sameBits(points2[i].joints_rad, points[i].joints_rad));
    EXPECT_TRUE(sameBits(points2[i].pos_m, points[i].pos_m));
    EXPECT_TRUE(sameBits(points2[i].euler_rad, points[i].euler_rad));
    EXPECT_EQ(points2[i].kind, points[i].kind);
    // API and back
    const Result<Point> api = pointFromApiJson(pointToApiJson(points[i]));
    ASSERT_TRUE(api.ok()) << api.message();
    EXPECT_EQ(pointToApiJson(api.value()), pointToApiJson(points[i]));
  }
  std::printf("[ measure  ] real global_points.json: %zu points, byte-identical after load+save; warning: %s\n",
              points.size(), store.loadWarning().empty() ? "none" : store.loadWarning().c_str());
  EXPECT_TRUE(fingerprint(kVariableDir) == before) << "the original variable/ files were touched";
}

TEST(RealFiles, VariablesLoadAndRoundTrip) {
  const std::string original = kVariableDir + "/variables.json";
  if (!fileExists(original)) GTEST_SKIP() << "no " << original;
  const auto before = fingerprint(kVariableDir);
  const std::string original_text = before.at("variables.json").content;

  const Result<json> data = loadJsonStrict(original);
  ASSERT_TRUE(data.ok()) << data.message();
  const Result<VarValues> parsed = parseVariables(data.value());
  ASSERT_TRUE(parsed.ok()) << parsed.message();
  EXPECT_EQ(py::dumpIndent1(variablesToFileJsonOrdered(parsed.value())).value(), original_text);

  TempDir tmp;
  const std::string copy = tmp.file("variables.json");
  writeFile(copy, original_text);
  VariableStore store(copy);
  ASSERT_TRUE(store.load().ok());
  EXPECT_EQ(store.loadWarning(), "");
  EXPECT_EQ(store.all(), parsed.value());
  // change a value and change it back: the file is rewritten twice and ends byte-identical
  const int d15 = store.get(15);
  ASSERT_TRUE(store.set(15, d15 == 7 ? 8 : 7).ok());
  EXPECT_NE(readFile(copy), original_text);
  ASSERT_TRUE(store.set(15, d15).ok());
  EXPECT_EQ(readFile(copy), original_text);
  VariableStore again(copy);
  ASSERT_TRUE(again.load().ok());
  EXPECT_EQ(again.all(), parsed.value());
  EXPECT_TRUE(fingerprint(kVariableDir) == before) << "the original variable/ files were touched";
}
