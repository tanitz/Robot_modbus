// store/json_file.hpp (file units, Python key names / order) and
// store/json_api.hpp (API units - the ONLY unit conversion point).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/store/json_api.hpp"
#include "robot_mitsu_core/store/json_file.hpp"
#include "robot_mitsu_core/store/py_compat.hpp"
#include "robot_mitsu_core/store/validate.hpp"

using namespace rmc::store;
using rmc::Result;
using rmc::Status;
using nlohmann::json;
using nlohmann::ordered_json;
namespace err = rmc::err;

namespace {

Step sampleStep() {
  Step s;
  s.type = StepType::MoveL;
  s.name = "L003";
  s.joints_rad = {0.02199114857512855, -0.7000515629749255, 2.5600489468252827, -0.054105206811824215,
                  1.485100660521975, 0.02356194490192345};
  s.pos_m = {0.9028330463603023, -0.013182534452344444, 1.3639636434285736};
  s.euler_rad = {-0.000442846777969426, 0.004816167844123685, -0.2856323};
  s.speed_pct = 35;
  s.delay_ms = 250;
  s.target = "LOOP";
  s.io_index = 7;
  s.io_state = false;
  s.timeout_ms = 1234;
  s.offset_m = {0.01, -0.02, 0.15};
  s.bend_angle_rad = -1.5707963267948966;
  s.point_ref = "จุดหยิบ 1";
  s.off_pos_m = {0.0, 0.0, 0.05};
  s.off_rot_rad = {0.17453292519943295, 0.0, 0.0};
  s.off_frame = "tool";
  s.repeat = 3;
  s.var_index = 2;
  s.var_op = "+=";
  s.var_value = -7;
  s.if_src = "var";
  s.cmp_op = ">=";
  return s;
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

std::vector<std::string> keysOf(const ordered_json& obj) {
  std::vector<std::string> keys;
  for (auto it = obj.begin(); it != obj.end(); ++it) keys.push_back(it.key());
  return keys;
}

}  // namespace

// ---- file format ------------------------------------------------------------------------
TEST(JsonFile, StepHasThe23KeysOfToDictInThatOrder) {
  const ordered_json d = stepToFileJsonOrdered(sampleStep());
  const std::vector<std::string> expected = {
      "type", "name", "joints", "pos", "euler", "speed", "delay_ms", "target", "io_index", "io_state", "timeout_ms",
      "offset", "bend_angle", "point_ref", "off_pos", "off_rot", "off_frame", "repeat", "var_index", "var_op",
      "var_value", "if_src", "cmp_op"};
  EXPECT_EQ(keysOf(d), expected);
  EXPECT_EQ(d["type"], "MOVEL");
  EXPECT_TRUE(d["speed"].is_number_integer());
  EXPECT_TRUE(d["var_value"].is_number_integer());
  EXPECT_TRUE(d["io_state"].is_boolean());
  EXPECT_TRUE(d["bend_angle"].is_number_float());
  for (const char* key : {"joints", "pos", "euler", "offset", "off_pos", "off_rot"})
    for (const auto& v : d[key]) EXPECT_TRUE(v.is_number_float()) << key;  // 0.0, never 0
  // the plain nlohmann::json form holds the same document (its keys are sorted)
  EXPECT_EQ(stepToFileJson(sampleStep()), json(d));
}

TEST(JsonFile, DefaultStepIsWrittenExactlyLikeThePythonDataclass) {
  Step s;
  s.type = StepType::Label;
  s.name = "LBL4";
  s.target = "a";
  // the first step of programs/A3.json, byte for byte
  EXPECT_EQ(py::dumpIndent1(stepToFileJsonOrdered(s)).value(),
            "{\n \"type\": \"LABEL\",\n \"name\": \"LBL4\",\n \"joints\": [\n  0.0,\n  0.0,\n  0.0,\n  0.0,\n  0.0,\n"
            "  0.0\n ],\n \"pos\": [\n  0.0,\n  0.0,\n  0.0\n ],\n \"euler\": [\n  0.0,\n  0.0,\n  0.0\n ],\n"
            " \"speed\": 50,\n \"delay_ms\": 1000,\n \"target\": \"a\",\n \"io_index\": 0,\n \"io_state\": true,\n"
            " \"timeout_ms\": 5000,\n \"offset\": [\n  0.0,\n  0.0,\n  0.0\n ],\n \"bend_angle\": 0.0,\n"
            " \"point_ref\": \"\",\n \"off_pos\": [\n  0.0,\n  0.0,\n  0.0\n ],\n \"off_rot\": [\n  0.0,\n  0.0,\n"
            "  0.0\n ],\n \"off_frame\": \"world\",\n \"repeat\": 1,\n \"var_index\": 0,\n \"var_op\": \"=\",\n"
            " \"var_value\": 0,\n \"if_src\": \"input\",\n \"cmp_op\": \">\"\n}");
}

TEST(JsonFile, FileRoundTripIsBitExact) {
  const Step s = sampleStep();
  Program p;
  p.steps = {s, Step{}, s};
  const Result<ParsedProgram> back = parseProgramOrdered(programToFileJsonOrdered(p));
  ASSERT_TRUE(back.ok()) << back.message();
  ASSERT_EQ(back.value().steps.size(), 3u);
  EXPECT_TRUE(sameStep(back.value().steps[0], s));
  EXPECT_TRUE(sameStep(back.value().steps[1], Step{}));
  // also through the text
  const std::string text = py::dumpIndent1(programToFileJsonOrdered(p)).value();
  const Result<ParsedProgram> again = parseProgramOrdered(ordered_json::parse(text));
  ASSERT_TRUE(again.ok());
  EXPECT_TRUE(sameStep(again.value().steps[2], s));
}

TEST(JsonFile, ExtrasFollowTheKnownKeysAndAKnownFieldWins) {
  Step s = sampleStep();
  s.extra_json = R"({"zone": {"mm": 5}, "blend": 0.25, "speed": 99, "type": "HOME", "accel": [1, 2.0, null]})";
  const ordered_json d = stepToFileJsonOrdered(s);
  const std::vector<std::string> keys = keysOf(d);
  ASSERT_EQ(keys.size(), 26u);
  EXPECT_EQ(keys[22], "cmp_op");
  EXPECT_EQ(keys[23], "zone");   // stored order, after the 23 known keys
  EXPECT_EQ(keys[24], "blend");
  EXPECT_EQ(keys[25], "accel");
  EXPECT_EQ(d["speed"], 35);     // a colliding key in the extras is dropped
  EXPECT_EQ(d["type"], "MOVEL");
  EXPECT_EQ(d["accel"].dump(), "[1,2.0,null]");

  // a text that is not one JSON object is left out here (and refused by validateStep / save)
  s.extra_json = "[1, 2]";
  EXPECT_EQ(keysOf(stepToFileJsonOrdered(s)).size(), 23u);
  s.extra_json = "{broken";
  EXPECT_EQ(keysOf(stepToFileJsonOrdered(s)).size(), 23u);
}

TEST(JsonFile, ProgramVersionAndTopLevelExtras) {
  Program p;
  p.steps = {sampleStep()};
  EXPECT_EQ(keysOf(programToFileJsonOrdered(p)), (std::vector<std::string>{"version", "steps"}));
  EXPECT_EQ(programToFileJsonOrdered(p)["version"], 21);
  p.version = 3;  // an older file is brought up to ours
  EXPECT_EQ(programToFileJsonOrdered(p)["version"], 21);
  p.version = 23;  // a newer file keeps its number
  p.extra_json = R"({"meta": {"author": "x"}, "steps": "collides", "version": 1, "cycle": 12.5})";
  const ordered_json doc = programToFileJsonOrdered(p);
  EXPECT_EQ(doc["version"], 23);
  EXPECT_EQ(keysOf(doc), (std::vector<std::string>{"version", "steps", "meta", "cycle"}));
  EXPECT_TRUE(doc["steps"].is_array());
  EXPECT_EQ(programToFileJson(p), json(doc));
}

TEST(JsonFile, InvalidStepTypeIsWrittenAsSomethingTheLoaderRefuses) {
  Step s;
  s.type = static_cast<StepType>(42);
  EXPECT_EQ(stepToFileJsonOrdered(s)["type"], "INVALID(42)");
  s.type = static_cast<StepType>(-1);
  EXPECT_EQ(stepToFileJsonOrdered(s)["type"], "INVALID(-1)");
}

TEST(JsonFile, PointsAndVariables) {
  Point a;
  a.name = "A3";
  a.joints_rad = {6.300638624666665e-05, 0.07619566865874346, 1.5671059844723738, 0, 0, 0};
  a.pos_m = {0.9, -0.01, 1.36};
  a.euler_rad = {0, 0, -0.28};
  Point die = a;
  die.name = "die 1";
  die.kind = kDieKind;
  EXPECT_EQ(keysOf(pointToFileJsonOrdered(a)), (std::vector<std::string>{"name", "joints", "pos", "euler", "kind"}));
  const ordered_json doc = pointsToFileJsonOrdered({a, die});
  EXPECT_EQ(keysOf(doc), (std::vector<std::string>{"version", "points"}));
  EXPECT_EQ(doc["version"], 1);
  EXPECT_EQ(doc["points"][1]["kind"], "die");
  EXPECT_EQ(pointsToFileJson({a, die}), json(doc));
  EXPECT_EQ(pointToFileJson(a), json(pointToFileJsonOrdered(a)));
  const Result<ParsedPoints> back = parsePoints(pointsToFileJson({a, die}));
  ASSERT_TRUE(back.ok()) << back.message();
  EXPECT_TRUE(sameBits(back.value().points[0].joints_rad, a.joints_rad));
  EXPECT_EQ(back.value().points[1].name, "die 1");

  VarValues v{};
  v[0] = 9230;
  v[1] = -32768;
  v[15] = 32767;
  EXPECT_EQ(py::dumpIndent1(variablesToFileJsonOrdered(v)).value(),
            "{\n \"version\": 1,\n \"values\": [\n  9230,\n  -32768,\n  0,\n  0,\n  0,\n  0,\n  0,\n  0,\n  0,\n  0,\n"
            "  0,\n  0,\n  0,\n  0,\n  0,\n  32767\n ]\n}");
  EXPECT_EQ(parseVariables(variablesToFileJson(v)).value(), v);
}

// ---- API format ---------------------------------------------------------------------------
TEST(JsonApi, StepToApiUsesDegreesAndMillimetres) {
  const Step s = sampleStep();
  const json a = stepToApiJson(s);
  EXPECT_EQ(a.size(), 24u);  // 23 fields + extra
  EXPECT_EQ(a["type"], "MOVEL");
  EXPECT_EQ(a["name"], "L003");
  for (int i = 0; i < 6; ++i) EXPECT_EQ(a["joints_deg"][i].get<double>(), s.joints_rad[i] * (180.0 / rmc::kPi));
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(a["pos_mm"][i].get<double>(), s.pos_m[i] * 1000.0);
    EXPECT_EQ(a["rpy_deg"][i].get<double>(), s.euler_rad[i] * (180.0 / rmc::kPi));
    EXPECT_EQ(a["offset_mm"][i].get<double>(), s.offset_m[i] * 1000.0);
    EXPECT_EQ(a["off_pos_mm"][i].get<double>(), s.off_pos_m[i] * 1000.0);
    EXPECT_EQ(a["off_rot_deg"][i].get<double>(), s.off_rot_rad[i] * (180.0 / rmc::kPi));
  }
  EXPECT_DOUBLE_EQ(a["bend_angle_deg"].get<double>(), -90.0);
  EXPECT_DOUBLE_EQ(a["pos_mm"][0].get<double>(), 902.8330463603023);
  EXPECT_DOUBLE_EQ(a["off_rot_deg"][0].get<double>(), 10.0);
  EXPECT_EQ(a["speed_pct"], 35);
  EXPECT_EQ(a["delay_ms"], 250);
  EXPECT_EQ(a["target"], "LOOP");
  EXPECT_EQ(a["io_index"], 7);
  EXPECT_EQ(a["io_state"], false);
  EXPECT_EQ(a["timeout_ms"], 1234);
  EXPECT_EQ(a["point_ref"], "จุดหยิบ 1");
  EXPECT_EQ(a["off_frame"], "tool");
  EXPECT_EQ(a["repeat"], 3);
  EXPECT_EQ(a["var_index"], 2);
  EXPECT_EQ(a["var_op"], "+=");
  EXPECT_EQ(a["var_value"], -7);
  EXPECT_EQ(a["if_src"], "var");
  EXPECT_EQ(a["cmp_op"], ">=");
  EXPECT_EQ(a["extra"], json::object());
  // no file-unit key leaks into the API
  for (const char* key : {"joints", "pos", "euler", "speed", "offset", "bend_angle", "off_pos", "off_rot"})
    EXPECT_FALSE(a.contains(key)) << key;
}

TEST(JsonApi, ExtraIsShownReadOnly) {
  Step s = sampleStep();
  s.extra_json = R"({"blend": 0.25, "zone": {"mm": 5}})";
  EXPECT_EQ(stepToApiJson(s)["extra"], json::parse(s.extra_json));
  s.extra_json = "not json";
  EXPECT_EQ(stepToApiJson(s)["extra"], json::object());
}

// reviewer: a valid file may hold 1e308 (finite in m / rad); times 1000 or
// 180/pi it was sent to the clients as inf, i.e. JSON null
TEST(JsonApi, HugeFileValuesStayFiniteInTheApi) {
  Step s;
  s.type = StepType::MoveL;
  s.name = "L";
  s.point_ref = "A3";
  s.pos_m = {1e308, -1e308, 4.9e-324};
  s.euler_rad = {1e308, -1.7976931348623157e308, 0.0};
  s.joints_rad = {1e307, 0, 0, 0, 0, 0};
  ASSERT_TRUE(validateStep(s).ok());
  const json a = stepToApiJson(s);
  for (const char* key : {"pos_mm", "rpy_deg", "joints_deg"})
    for (const auto& v : a[key]) EXPECT_TRUE(std::isfinite(v.get<double>())) << key;
  EXPECT_EQ(a["pos_mm"][0].get<double>(), std::numeric_limits<double>::max());
  EXPECT_EQ(a["pos_mm"][1].get<double>(), -std::numeric_limits<double>::max());
  EXPECT_EQ(a.dump().find("null"), std::string::npos);
  // sent back unchanged, the row keeps its file values bit for bit
  const Result<Step> same = stepUpdateFromApiJson(s, a, false);
  ASSERT_TRUE(same.ok()) << same.message();
  EXPECT_EQ(same.value().pos_m, s.pos_m);
  EXPECT_EQ(same.value().euler_rad, s.euler_rad);
  EXPECT_EQ(same.value().joints_rad, s.joints_rad);
  // and the whole program goes through the API both ways
  Program p;
  p.steps.push_back(s);
  EXPECT_TRUE(programFromApiJson(programToApiJson(p)).ok());
  Point pt;
  pt.name = "far";
  pt.pos_m = {1e308, 0, 0};
  EXPECT_TRUE(std::isfinite(pointToApiJson(pt)["pos_mm"][0].get<double>()));
}

TEST(JsonApi, OnlyTypeIsRequiredEverythingElseTakesTheDefault) {
  const Result<Step> r = stepFromApiJson(json{{"type", "DELAY"}});
  ASSERT_TRUE(r.ok()) << r.message();
  Step expected;
  expected.type = StepType::Delay;
  EXPECT_TRUE(sameStep(r.value(), expected));
  EXPECT_EQ(r.value().name, "");
  EXPECT_EQ(r.value().delay_ms, 1000);
  EXPECT_EQ(r.value().speed_pct, 50);

  Result<Step> bad = stepFromApiJson(json::object());
  ASSERT_FALSE(bad.ok());
  EXPECT_EQ(bad.code(), err::kBadArgs);
  EXPECT_EQ(bad.message(), "field 'type' is missing");
  bad = stepFromApiJson(json{{"type", "MOVEC"}});
  EXPECT_EQ(bad.message(), "field 'type' = 'MOVEC' is not a known step type");
  bad = stepFromApiJson(json{{"type", 5}});
  EXPECT_EQ(bad.message(), "field 'type' = 5 is not a known step type");
  bad = stepFromApiJson(json::array());
  EXPECT_EQ(bad.code(), err::kBadArgs);
  bad = stepFromApiJson(json(nullptr));
  EXPECT_EQ(bad.code(), err::kBadArgs);
}

TEST(JsonApi, ApiStepRoundTripIsBitExact) {
  // struct -> API -> struct: what the client reads and sends back unchanged
  Step s = sampleStep();
  s.point_ref = "";  // (so that the joint limits are checked as well)
  s.type = StepType::MoveJ;
  json a = stepToApiJson(s);
  a["summary"] = stepSummary(s);  // read-only keys a client sends back are ignored
  const Result<Step> back = stepFromApiJson(a);
  ASSERT_TRUE(back.ok()) << back.message();
  // API -> struct -> API is exact for every value (the client reads back what it wrote)
  EXPECT_EQ(stepToApiJson(back.value()), stepToApiJson(s));
  // and with the row it came from at hand (program.step.update) the struct is bit-exact
  const Result<Step> updated = stepUpdateFromApiJson(s, a, false);
  ASSERT_TRUE(updated.ok()) << updated.message();
  EXPECT_TRUE(sameStep(updated.value(), s));
}

TEST(JsonApi, ConversionRoundTripsOverRandomValues) {
  std::mt19937_64 rng(20261119);
  std::uniform_real_distribution<double> angle(-6.2832, 6.2832);
  std::uniform_real_distribution<double> metre(-3.0, 3.0);
  int exact_struct = 0;
  int total = 0;
  double worst_rel = 0.0;
  for (int n = 0; n < 20000; ++n) {
    Step s;
    s.type = StepType::MoveL;
    for (double& v : s.joints_rad) v = angle(rng);
    for (double& v : s.pos_m) v = metre(rng);
    for (double& v : s.euler_rad) v = angle(rng);
    for (double& v : s.off_rot_rad) v = angle(rng);
    for (double& v : s.offset_m) v = metre(rng) * 1e-3;
    s.bend_angle_rad = angle(rng) * 0.99;
    const json a = stepToApiJson(s);
    const Result<Step> back = stepFromApiJson(a);
    ASSERT_TRUE(back.ok()) << back.message();
    // 1. the API sees exactly the same numbers again
    ASSERT_EQ(stepToApiJson(back.value()), a) << "n=" << n;
    // 2. the file value moved by at most one unit in the last place
    const auto compare = [&](double before, double after) {
      ++total;
      if (sameBits(before, after)) ++exact_struct;
      const double rel = before != 0.0 ? std::fabs(after - before) / std::fabs(before) : std::fabs(after);
      worst_rel = std::max(worst_rel, rel);
      ASSERT_LE(rel, 2.3e-16) << before << " -> " << after;
    };
    for (int i = 0; i < 6; ++i) compare(s.joints_rad[i], back.value().joints_rad[i]);
    for (int i = 0; i < 3; ++i) {
      compare(s.pos_m[i], back.value().pos_m[i]);
      compare(s.euler_rad[i], back.value().euler_rad[i]);
      compare(s.off_rot_rad[i], back.value().off_rot_rad[i]);
      compare(s.offset_m[i], back.value().offset_m[i]);
    }
    compare(s.bend_angle_rad, back.value().bend_angle_rad);
    // 3. with the base row at hand nothing moves at all
    const Result<Step> updated = stepUpdateFromApiJson(s, a, false);
    ASSERT_TRUE(updated.ok());
    ASSERT_TRUE(sameStep(updated.value(), s)) << "n=" << n;
  }
  RecordProperty("values", total);
  RecordProperty("bit_exact_without_base", exact_struct);
  std::printf("[ measure  ] rad/m -> deg/mm -> rad/m without the base row: %d of %d values bit-exact (%.1f %%), "
              "worst relative change %.3g\n",
              exact_struct, total, 100.0 * exact_struct / total, worst_rel);
  EXPECT_GT(exact_struct, total / 2);
}

TEST(JsonApi, RoundNumbersTypedByTheOperatorComeBack) {
  // A typed value is stored as the nearest radian / metre double. Reading it
  // back gives the typed number again or its direct neighbour (not every
  // degree value HAS a radian double that converts to it exactly) - never
  // more than one unit in the last place, far below what the UI shows.
  int exact = 0;
  int total = 0;
  const auto near = [&](double got, double typed) {
    ++total;
    if (got == typed) ++exact;
    EXPECT_LE(std::fabs(got - typed), std::fabs(typed) * 2.3e-16) << typed;
  };
  for (const double deg : {0.0, 1.0, -1.0, 5.0, 10.0, 30.0, 45.0, 90.0, -90.0, 120.0, 150.0, 179.9, 0.1, 0.05, 12.34,
                           -123.456}) {
    json a = {{"type", "MOVEL"}, {"rpy_deg", {deg, deg / 2, -deg}}, {"off_rot_deg", {deg, 0, 0}}};
    const Result<Step> s = stepFromApiJson(a);
    ASSERT_TRUE(s.ok()) << s.message();
    const json b = stepToApiJson(s.value());
    near(b["rpy_deg"][0].get<double>(), deg);
    near(b["rpy_deg"][2].get<double>(), -deg);
    near(b["off_rot_deg"][0].get<double>(), deg);
    EXPECT_NEAR(s.value().euler_rad[0], deg * rmc::kPi / 180.0, 1e-15);
    // stable from then on: a second trip through the API changes nothing
    EXPECT_EQ(stepToApiJson(stepFromApiJson(b).value()), b);
  }
  for (const double mm : {0.0, 0.1, 1.0, -1.0, 50.0, 123.4, 902.833, -13.18, 1363.964, 0.001}) {
    json a = {{"type", "MOVEL"}, {"pos_mm", {mm, -mm, mm}}, {"off_pos_mm", {0, 0, mm}}, {"offset_mm", {mm, 0, 0}}};
    const Result<Step> s = stepFromApiJson(a);
    ASSERT_TRUE(s.ok()) << s.message();
    const json b = stepToApiJson(s.value());
    near(b["pos_mm"][0].get<double>(), mm);
    near(b["pos_mm"][1].get<double>(), -mm);
    near(b["off_pos_mm"][2].get<double>(), mm);
    near(b["offset_mm"][0].get<double>(), mm);
    EXPECT_NEAR(s.value().pos_m[0], mm / 1000.0, 1e-18 + std::fabs(mm) * 1e-18);
    EXPECT_EQ(stepToApiJson(stepFromApiJson(b).value()), b);
  }
  std::printf("[ measure  ] typed deg / mm values read back exactly: %d of %d\n", exact, total);
  // integers are numbers too (JSON.stringify(50) is "50")
  const Result<Step> s = stepFromApiJson(json::parse(R"({"type": "MOVEJ", "joints_deg": [0, 10, -20, 30, 0, 90]})"));
  ASSERT_TRUE(s.ok()) << s.message();
  EXPECT_NEAR(s.value().joints_rad[5], rmc::kPi / 2, 1e-15);
}

TEST(JsonApi, BendAngleLimitIs360Degrees) {
  Result<Step> s = stepFromApiJson(json{{"type", "BEND"}, {"bend_angle_deg", 360.0}});
  ASSERT_TRUE(s.ok()) << s.message();
  EXPECT_LE(s.value().bend_angle_rad, kBendAngleMaxRad);
  EXPECT_NEAR(s.value().bend_angle_rad, 2 * rmc::kPi, 1e-12);
  s = stepFromApiJson(json{{"type", "BEND"}, {"bend_angle_deg", -360}});
  ASSERT_TRUE(s.ok()) << s.message();
  EXPECT_GE(s.value().bend_angle_rad, -kBendAngleMaxRad);
  s = stepFromApiJson(json{{"type", "BEND"}, {"bend_angle_deg", 360.001}});
  ASSERT_FALSE(s.ok());
  EXPECT_EQ(s.code(), err::kBadArgs);
  EXPECT_EQ(s.message(), "field 'bend_angle_deg' must be a finite number within +-360 (deg), not 360.001");
  // what the file may hold (exactly 2*pi) passes through the API both ways
  Step full;
  full.type = StepType::Bend;
  full.bend_angle_rad = kBendAngleMaxRad;
  const Result<Step> back = stepFromApiJson(stepToApiJson(full));
  ASSERT_TRUE(back.ok()) << back.message();
  EXPECT_TRUE(validateStep(back.value()).ok());
}

TEST(JsonApi, ErrorsNameTheApiKey) {
  struct Case {
    const char* key;
    const char* value_json;
    const char* message;
  };
  const Case cases[] = {
      {"name", "5", "field 'name' must be a text, not 5"},
      {"joints_deg", "[0, 0, 0, 0, 0]", "field 'joints_deg' must be 6 finite numbers (deg), not [0, 0, 0, 0, 0]"},
      {"joints_deg", "[0, 0, 0, 0, 0, \"x\"]", "field 'joints_deg' must be 6 finite numbers (deg), not [0, 0, 0, 0, 0, 'x']"},
      {"joints_deg", "[0, 0, 151, 0, 0, 0]", "field 'joints_deg': J3 target 151.00 deg is above its limit 150.00 deg"},
      {"joints_deg", "[-190, 0, 0, 0, 0, 0]", "field 'joints_deg': J1 target -190.00 deg is below its limit -185.00 deg"},
      {"pos_mm", "[0, 0]", "field 'pos_mm' must be 3 finite numbers (mm), not [0, 0]"},
      {"pos_mm", "null", "field 'pos_mm' must be 3 finite numbers (mm), not None"},
      {"rpy_deg", "[0, 0, true]", "field 'rpy_deg' must be 3 finite numbers (deg), not [0, 0, True]"},
      {"offset_mm", "\"x\"", "field 'offset_mm' must be 3 finite numbers (mm), not 'x'"},
      {"off_pos_mm", "[1, 2, 3, 4]", "field 'off_pos_mm' must be 3 finite numbers (mm), not [1, 2, 3, 4]"},
      {"off_rot_deg", "{}", "field 'off_rot_deg' must be 3 finite numbers (deg), not {}"},
      {"speed_pct", "0", "field 'speed_pct' must be a whole number 1..100, not 0"},
      {"speed_pct", "101", "field 'speed_pct' must be a whole number 1..100, not 101"},
      {"speed_pct", "50.5", "field 'speed_pct' must be a whole number 1..100, not 50.5"},
      {"speed_pct", "\"50\"", "field 'speed_pct' must be a whole number 1..100, not '50'"},
      {"delay_ms", "-1", "field 'delay_ms' must be a whole number 0..86400000, not -1"},
      {"timeout_ms", "86400001", "field 'timeout_ms' must be a whole number 0..86400000, not 86400001"},
      {"target", "[]", "field 'target' must be a text, not []"},
      {"io_index", "16", "field 'io_index' must be a whole number 0..15, not 16"},
      {"io_state", "1", "field 'io_state' must be true or false, not 1"},
      {"bend_angle_deg", "\"90\"", "field 'bend_angle_deg' must be a finite number within +-360 (deg), not '90'"},
      {"point_ref", "5", "field 'point_ref' must be a text, not 5"},
      {"off_frame", "\"base\"", "field 'off_frame' must be 'world' or 'tool', not 'base'"},
      {"repeat", "0", "field 'repeat' must be a whole number 1..9999, not 0"},
      {"var_index", "16", "field 'var_index' must be a whole number 0..15, not 16"},
      {"var_op", "\"*=\"", "field 'var_op' must be one of = += -=, not '*='"},
      {"var_value", "32768", "field 'var_value' must be a whole number -32768..32767, not 32768"},
      {"if_src", "\"plc\"", "field 'if_src' must be 'input' or 'var', not 'plc'"},
      {"cmp_op", "\"=\"", "field 'cmp_op' must be one of > < >= <= == !=, not '='"},
      {"joints", "[0, 0, 0, 0, 0, 0]", "unknown field 'joints' in a step"},  // a file key is not an API key
      {"speed", "50", "unknown field 'speed' in a step"},
      {"frobnicate", "1", "unknown field 'frobnicate' in a step"},
  };
  for (const Case& c : cases) {
    json a = {{"type", "MOVEJ"}, {"name", "P1"}};
    a[c.key] = json::parse(c.value_json);
    const Result<Step> r = stepFromApiJson(a);
    ASSERT_FALSE(r.ok()) << c.key << " = " << c.value_json;
    EXPECT_EQ(r.code(), err::kBadArgs);
    EXPECT_EQ(r.message(), c.message);
  }
  // numbers no JSON text can carry, but a json object built in code can
  json a = {{"type", "MOVEL"}, {"pos_mm", {0.0, std::nan(""), 0.0}}};
  EXPECT_EQ(stepFromApiJson(a).code(), err::kBadArgs);
  a = {{"type", "MOVEL"}, {"rpy_deg", {0.0, std::numeric_limits<double>::infinity(), 0.0}}};
  EXPECT_EQ(stepFromApiJson(a).code(), err::kBadArgs);
}

TEST(JsonApi, SameRulesAsTheFileLoader) {
  // MOVEJ bound to a point: the joints are not limit-checked (run time takes them from the registry)
  json a = {{"type", "MOVEJ"}, {"joints_deg", {0, 0, 170, 0, 0, 0}}, {"point_ref", "A3"}};
  EXPECT_TRUE(stepFromApiJson(a).ok());
  a.erase("point_ref");
  EXPECT_FALSE(stepFromApiJson(a).ok());
  // on the limit, and inside the 0.05 deg tolerance of check_target_deg
  a["joints_deg"][2] = 150.04;
  EXPECT_TRUE(stepFromApiJson(a).ok()) << stepFromApiJson(a).message();
  a["joints_deg"][2] = 150.07;
  EXPECT_FALSE(stepFromApiJson(a).ok());
  // whatever the API accepts, the file loader accepts as a file
  a["joints_deg"][2] = 150.04;
  Program p;
  p.steps = {stepFromApiJson(a).value()};
  EXPECT_TRUE(parseProgram(programToFileJson(p)).ok());
}

TEST(JsonApi, UpdateReplaceAndMerge) {
  Step base = sampleStep();
  base.extra_json = R"({"blend": 0.25})";

  // merge: only the keys that are present change
  Result<Step> r = stepUpdateFromApiJson(base, json{{"speed_pct", 80}, {"name", "renamed"}}, true);
  ASSERT_TRUE(r.ok()) << r.message();
  Step expected = base;
  expected.speed_pct = 80;
  expected.name = "renamed";
  EXPECT_TRUE(sameStep(r.value(), expected));

  // merge may change the type; nothing is reset
  r = stepUpdateFromApiJson(base, json{{"type", "DELAY"}}, true);
  ASSERT_TRUE(r.ok()) << r.message();
  expected = base;
  expected.type = StepType::Delay;
  EXPECT_TRUE(sameStep(r.value(), expected));

  // merge with a new value for one element list
  r = stepUpdateFromApiJson(base, json{{"off_pos_mm", {0, 0, 80}}}, true);
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_DOUBLE_EQ(r.value().off_pos_m[2], 0.08);
  EXPECT_TRUE(sameBits(r.value().pos_m, base.pos_m));

  // replace: a missing key takes the DEFAULT, not the previous value - but the extras stay with the row
  r = stepUpdateFromApiJson(base, json{{"type", "DELAY"}, {"delay_ms", 20}}, false);
  ASSERT_TRUE(r.ok()) << r.message();
  expected = Step{};
  expected.type = StepType::Delay;
  expected.delay_ms = 20;
  expected.extra_json = base.extra_json;
  EXPECT_TRUE(sameStep(r.value(), expected));

  // replace needs the type
  r = stepUpdateFromApiJson(base, json{{"delay_ms", 20}}, false);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.message(), "field 'type' is missing");

  // a client cannot write the extras
  r = stepUpdateFromApiJson(base, json{{"extra", {{"blend", 0.9}, {"evil", true}}}}, true);
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().extra_json, base.extra_json);
  EXPECT_EQ(stepFromApiJson(json{{"type", "DELAY"}, {"extra", {{"x", 1}}}}).value().extra_json, "");

  // the result is validated as a whole: merging a MOVEJ type onto out-of-limit joints is refused
  Step far = base;
  far.type = StepType::MoveL;
  far.point_ref = "";
  far.joints_rad[2] = 3.0;
  r = stepUpdateFromApiJson(far, json{{"type", "MOVEJ"}}, true);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kBadArgs);
  EXPECT_NE(r.message().find("field 'joints_deg': J3 target"), std::string::npos) << r.message();
  // bad input never changes anything half-way: errors are all-or-nothing by construction (a new Step is returned)
  r = stepUpdateFromApiJson(base, json{{"name", "ok"}, {"speed_pct", 0}}, true);
  EXPECT_FALSE(r.ok());
}

TEST(JsonApi, ProgramToAndFromApi) {
  Program p;
  p.name = "งานพับ 1";
  p.steps = {sampleStep(), Step{}};
  p.steps[1].extra_json = R"({"future": 1})";
  p.warnings = {"file version 22 is newer than 21 - unknown fields are kept but not understood"};
  const json a = programToApiJson(p);
  EXPECT_EQ(a["name"], "งานพับ 1");
  ASSERT_EQ(a["steps"].size(), 2u);
  EXPECT_EQ(a["steps"][0]["summary"], stepSummary(p.steps[0]));
  EXPECT_EQ(a["steps"][1]["extra"], json::parse(R"({"future": 1})"));
  EXPECT_EQ(a["warnings"], json::array({p.warnings[0]}));

  // what program.get sends can be sent back
  json sent = a;
  sent["rev"] = 12;
  sent["dirty"] = true;
  const Result<Program> back = programFromApiJson(sent);
  ASSERT_TRUE(back.ok()) << back.message();
  EXPECT_EQ(back.value().name, p.name);
  ASSERT_EQ(back.value().steps.size(), 2u);
  EXPECT_EQ(stepToApiJson(back.value().steps[0]), stepToApiJson(p.steps[0]));
  EXPECT_EQ(back.value().steps[1].extra_json, "");  // read-only: a client cannot create extras
  EXPECT_EQ(back.value().version, kProgramFileVersion);
  EXPECT_TRUE(back.value().warnings.empty());

  EXPECT_TRUE(programFromApiJson(json{{"steps", json::array()}}).ok());  // name optional
  Result<Program> bad = programFromApiJson(json::array());
  EXPECT_EQ(bad.code(), err::kBadArgs);
  bad = programFromApiJson(json{{"name", "x"}});
  EXPECT_EQ(bad.code(), err::kBadArgs);
  bad = programFromApiJson(json{{"steps", json::array()}, {"surprise", 1}});
  EXPECT_EQ(bad.message(), "unknown field 'surprise' in a program");
  bad = programFromApiJson(json{{"steps", json::array()}, {"name", "../evil"}});
  EXPECT_EQ(bad.code(), err::kBadName);
  bad = programFromApiJson(json{{"steps", json::array()}, {"name", 5}});
  EXPECT_EQ(bad.code(), err::kBadArgs);
  // all-or-nothing, the message names the step
  bad = programFromApiJson(json{{"steps", json::array({json{{"type", "DELAY"}, {"name", "D1"}},
                                                        json{{"type", "DELAY"}, {"name", "D2"}, {"delay_ms", -5}}})}});
  ASSERT_FALSE(bad.ok());
  EXPECT_EQ(bad.code(), err::kBadArgs);
  EXPECT_EQ(bad.message(), "step 2 (DELAY 'D2'): field 'delay_ms' must be a whole number 0..86400000, not -5");
  bad = programFromApiJson(json{{"steps", json::array({5})}});
  EXPECT_EQ(bad.message(), "step 1: a step must be an object, not 5");
}

TEST(JsonApi, Points) {
  Point p;
  p.name = "A3";
  p.joints_rad = {6.300638624666665e-05, 0.07619566865874346, 1.5671059844723738, -0.0021017255105099902,
                  -1.638723313032621, 0.2855522880091343};
  p.pos_m = {0.9028330463603023, -0.013182534452344444, 1.3639636434285736};
  p.euler_rad = {-0.000442846777969426, 0.004816167844123685, -0.28563};
  p.kind = kDieKind;
  const json a = pointToApiJson(p);
  EXPECT_EQ(a.size(), 5u);
  EXPECT_EQ(a["name"], "A3");
  EXPECT_EQ(a["kind"], "die");
  EXPECT_EQ(a["joints_deg"][2].get<double>(), p.joints_rad[2] * (180.0 / rmc::kPi));
  EXPECT_EQ(a["pos_mm"][0].get<double>(), p.pos_m[0] * 1000.0);
  EXPECT_EQ(a["rpy_deg"][2].get<double>(), p.euler_rad[2] * (180.0 / rmc::kPi));

  const Result<Point> back = pointFromApiJson(a);
  ASSERT_TRUE(back.ok()) << back.message();
  EXPECT_EQ(pointToApiJson(back.value()), a);
  EXPECT_EQ(back.value().kind, "die");
  for (int i = 0; i < 6; ++i) EXPECT_NEAR(back.value().joints_rad[i], p.joints_rad[i], 1e-15);

  json b = a;
  b.erase("kind");
  EXPECT_EQ(pointFromApiJson(b).value().kind, "");
  for (const char* key : {"name", "joints_deg", "pos_mm", "rpy_deg"}) {
    b = a;
    b.erase(key);
    const Result<Point> r = pointFromApiJson(b);
    ASSERT_FALSE(r.ok()) << key;
    EXPECT_EQ(r.code(), err::kBadArgs);
    EXPECT_EQ(r.message(), std::string("field '") + key + "' is missing");
  }
  b = a;
  b["joints_deg"] = json::array({1, 2, 3});
  EXPECT_EQ(pointFromApiJson(b).code(), err::kBadArgs);
  b = a;
  b["kind"] = "weird";
  EXPECT_EQ(pointFromApiJson(b).code(), err::kBadArgs);
  b = a;
  b["name"] = "   ";
  EXPECT_EQ(pointFromApiJson(b).code(), err::kBadName);
  b = a;
  b["name"] = kLastRef;
  EXPECT_EQ(pointFromApiJson(b).code(), err::kBadName);
  b = a;
  b["joints"] = 1;
  EXPECT_EQ(pointFromApiJson(b).message(), "unknown field 'joints' in a point");
  EXPECT_EQ(pointFromApiJson(json(5)).code(), err::kBadArgs);
}

// ---- summary (the old table's "Data" column) ----------------------------------------------
TEST(StepSummary, EveryStepType) {
  Step s;
  s.type = StepType::MoveJ;
  s.joints_rad = {0.1, -0.2, 0.3, 0.0, 1.5, -3.0};
  EXPECT_EQ(stepSummary(s), "J1:+5.7  J2:-11.5  J3:+17.2  J4:+0.0  J5:+85.9  J6:-171.9");
  s.type = StepType::Home;
  s.point_ref = "homeBend";
  EXPECT_EQ(stepSummary(s), "→ homeBend");

  s = Step{};
  s.type = StepType::MoveL;
  s.pos_m = {0.9028330463603023, -0.013182534452344444, 1.3639636434285736};
  s.euler_rad = {0.0071994166315109175, 0.0023880840904820177, 0.6400907838564327};
  EXPECT_EQ(stepSummary(s), "X:902.8 Y:-13.2 Z:1364.0 mm  Rx:0.4° Ry:0.1° Rz:36.7°");
  s.point_ref = "A3";
  EXPECT_EQ(stepSummary(s), "→ A3");
  s.off_pos_m = {0.0, 0.0, 0.05};
  s.off_rot_rad = {0.17453292519943295, 0.0, 0.0};
  s.off_frame = "tool";
  EXPECT_EQ(stepSummary(s), "→ A3  +off[tool] Z+50 Rx+10°");
  s.point_ref = kLastRef;
  s.off_pos_m = {-0.03, 0.0, 0.0};
  s.off_rot_rad = {0, 0, 0};
  s.off_frame = "world";
  EXPECT_EQ(stepSummary(s), "→ <last point>  +off[world] X-30");

  s = Step{};
  s.type = StepType::Bend;
  s.offset_m = {0.0, 0.012, 0.15};
  s.bend_angle_rad = -1.5707963267948966;
  EXPECT_EQ(stepSummary(s), "die off X:0 Y:12 Z:150 mm  ∠-90.0°");
  s.point_ref = "die 1";
  s.bend_angle_rad = 0.5235987755982988;
  EXPECT_EQ(stepSummary(s), "⌖ die 1  ∠+30.0°");

  s = Step{};
  s.type = StepType::Delay;
  s.delay_ms = 250;
  EXPECT_EQ(stepSummary(s), "250 ms");
  s.type = StepType::Comment;
  s.name = "open the clamp";
  EXPECT_EQ(stepSummary(s), "// open the clamp");
  s.type = StepType::Label;
  s.target = "LOOP";
  EXPECT_EQ(stepSummary(s), "label: LOOP");
  s.type = StepType::Jump;
  EXPECT_EQ(stepSummary(s), "jump → LOOP");
  s.type = StepType::If;
  s.io_index = 3;
  s.io_state = false;
  EXPECT_EQ(stepSummary(s), "IF X3=OFF → jump LOOP");
  s.if_src = "var";
  s.var_index = 2;
  s.cmp_op = ">=";
  s.var_value = 10;
  EXPECT_EQ(stepSummary(s), "IF D2 >= 10 → jump LOOP");
  s.type = StepType::SetVar;
  s.var_op = "+=";
  s.var_value = -1;
  EXPECT_EQ(stepSummary(s), "D2 += -1");
  s.var_index = 99;  // a hand-edited index must never break a table
  EXPECT_EQ(stepSummary(s), "D?99 += -1");
  s.type = StepType::SetOut;
  s.io_index = 5;
  s.io_state = true;
  EXPECT_EQ(stepSummary(s), "SET Y5 = ON");
  s.type = StepType::WaitIn;
  s.timeout_ms = 5000;
  EXPECT_EQ(stepSummary(s), "WAIT X5=ON (≤5000 ms)");
  s.type = StepType::Call;
  s.target = "";
  EXPECT_EQ(stepSummary(s), "call → (no program selected)");
  s.target = "bendtest";
  EXPECT_EQ(stepSummary(s), "call → bendtest");
  s.repeat = 3;
  EXPECT_EQ(stepSummary(s), "call → bendtest  ×3");
  s.type = static_cast<StepType>(77);
  EXPECT_EQ(stepSummary(s), "");
}
