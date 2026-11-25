// store/validate.hpp: name rules, parse_program / parse_points /
// parse_variables. The messages asserted here are the texts the Python
// reference produces (cross-checked against the real interpreter in
// test_crosscheck.cpp).
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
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

/// A complete MOVEJ step as the old GUI writes it.
json fullStep(const char* type = "MOVEJ") {
  Step s;
  s.type = *stepTypeFromName(type);
  s.name = "P001";
  return stepToFileJson(s);
}

std::string errorOf(const json& data) {
  const Result<ParsedProgram> r = parseProgram(data);
  if (r.ok()) return "";
  EXPECT_EQ(r.code(), err::kInvalidFile);
  return r.message();
}

std::string stepError(const json& step) { return errorOf(json{{"version", 21}, {"steps", json::array({step})}}); }

json with(json step, const char* key, json value) {
  step[key] = std::move(value);
  return step;
}

json without(json step, const char* key) {
  step.erase(key);
  return step;
}

}  // namespace

// ---- program names ------------------------------------------------------------------
TEST(ProgramName, OrdinaryNamesAreFine) {
  for (const char* name : {"A3", "A1-6", "bendtest", "TestRunB1F3", "x", "a b", "a.b", "a..b", "x.json", "v1,2+3",
                           "[draft] (old) #2", "~", "$HOME", "a:b", "*", "CON", "100%", "trailing ", " leading",
                           "โปรแกรมดัด", "งานพับ แผ่น 2", "ปิ๊กอัพ-01", "名前", "программа", "café", "é", "😀"}) {
    EXPECT_TRUE(checkProgramName(name).ok()) << name << ": " << checkProgramName(name).message;
  }
}

TEST(ProgramName, RefusedNames) {
  const std::string tail =
      " is not allowed - it must not be empty, start with '.', or contain '/', '\\' or control characters";
  const auto refused = [&](const std::string& name, const std::string& shown) {
    const rmc::Status st = checkProgramName(name);
    EXPECT_FALSE(st.ok()) << shown;
    EXPECT_EQ(st.code, err::kBadName) << shown;
    EXPECT_EQ(st.message, "program name " + shown + tail);
  };
  refused("", "''");
  refused(".", "'.'");
  refused("..", "'..'");
  refused(".hidden", "'.hidden'");
  refused("../x", "'../x'");
  refused("../../etc/passwd", "'../../etc/passwd'");
  refused("/etc/passwd", "'/etc/passwd'");
  refused("a/b", "'a/b'");
  refused("a/", "'a/'");
  refused("a\\b", "'a\\\\b'");
  refused("..\\x", "'..\\\\x'");
  refused("tab\tname", "'tab\\tname'");
  refused("line\nbreak", "'line\\nbreak'");
  refused(std::string("nul\0byte", 8), "'nul\\x00byte'");
  refused("del\x7f", "'del\\x7f'");
  refused("esc\x1b[0m", "'esc\\x1b[0m'");
  refused("c1\u0085", "'c1\\x85'");
  refused("nbsp x", "'nbsp\\xa0x'");              // str.isprintable() is False: the old GUI refuses it too
  refused("zw​x", "'zw\\u200bx'");
  refused("rtl‮x", "'rtl\\u202ex'");
  refused("wide　space", "'wide\\u3000space'");
  refused("line sep", "'line\\u2028sep'");
  refused("﻿bom", "'\\ufeffbom'");
  refused("pua", "'pua\\ue000'");
  refused("bad\xFF" "utf8", "'bad\\xffutf8'");        // not UTF-8 at all
  refused("\xC0\xAF", "'\\xc0\\xaf'");                // overlong '/'
}

TEST(ProgramName, LengthLimitIs200Bytes) {
  EXPECT_TRUE(checkProgramName(std::string(200, 'x')).ok());
  rmc::Status st = checkProgramName(std::string(201, 'x'));
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.code, err::kBadName);
  EXPECT_NE(st.message.find("longer than 200 bytes"), std::string::npos) << st.message;
  // bytes, not characters: a Thai letter is 3 bytes
  std::string thai66, thai67;
  for (int i = 0; i < 66; ++i) thai66 += "ก";
  thai67 = thai66 + "ก";
  EXPECT_TRUE(checkProgramName(thai66).ok());
  EXPECT_FALSE(checkProgramName(thai67).ok());
  // a huge bad name gives a message of bounded size
  st = checkProgramName(std::string(100000, '/'));
  EXPECT_FALSE(st.ok());
  EXPECT_LT(st.message.size(), 2000u);
}

TEST(PointName, Rule) {
  for (const char* name : {"A3", "homeBend", "pick 01", "จุดหยิบ 1", "die-centre", "<last", "a/b", ".x"})
    EXPECT_TRUE(checkPointName(name).ok()) << name;
  for (const std::string& name :
       {std::string(""), std::string("   "), std::string("\t"), std::string("　"), std::string("a\nb"),
        std::string("a\0b", 3), std::string("a\x7f"), std::string("a\u0085"), std::string("bad\xFF"),
        std::string(201, 'x'), std::string(kLastRef)}) {
    const rmc::Status st = checkPointName(name);
    EXPECT_FALSE(st.ok()) << name;
    EXPECT_EQ(st.code, err::kBadName);
    EXPECT_FALSE(st.message.empty());
  }
  EXPECT_TRUE(checkPointName(std::string(200, 'x')).ok());
}

// ---- parse_program: shape ---------------------------------------------------------
TEST(ParseProgram, TopLevelShape) {
  const char* const kMsg = "top level must be an object with a 'steps' list";
  EXPECT_EQ(errorOf(json::object()), kMsg);
  EXPECT_EQ(errorOf(json(nullptr)), kMsg);
  EXPECT_EQ(errorOf(json(5)), kMsg);
  EXPECT_EQ(errorOf(json("steps")), kMsg);
  EXPECT_EQ(errorOf(json{{"steps", json::object()}}), kMsg);
  EXPECT_EQ(errorOf(json{{"steps", nullptr}}), kMsg);
  EXPECT_EQ(errorOf(json{{"version", 21}}), kMsg);

  Result<ParsedProgram> r = parseProgram(json{{"version", 21}, {"steps", json::array()}});
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.value().steps.empty());
  EXPECT_EQ(r.value().version, 21);
  EXPECT_TRUE(r.value().warnings.empty());
  EXPECT_EQ(r.value().extra_json, "");

  r = parseProgram(json::array({fullStep()}));  // the bare step list of very old files
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().steps.size(), 1u);
  EXPECT_EQ(r.value().version, kProgramFileVersion);
}

TEST(ParseProgram, StepShapeAndType) {
  EXPECT_EQ(errorOf(json::array({1})), "step 1: not an object");
  EXPECT_EQ(errorOf(json::array({fullStep(), "x"})), "step 2: not an object");
  EXPECT_EQ(errorOf(json::array({fullStep(), fullStep(), nullptr})), "step 3: not an object");
  EXPECT_EQ(stepError(without(fullStep(), "type")), "step 1: field 'type' = None is not a known step type");
  EXPECT_EQ(stepError(with(fullStep(), "type", "MOVEC")), "step 1: field 'type' = 'MOVEC' is not a known step type");
  EXPECT_EQ(stepError(with(fullStep(), "type", "movej")), "step 1: field 'type' = 'movej' is not a known step type");
  EXPECT_EQ(stepError(with(fullStep(), "type", 5)), "step 1: field 'type' = 5 is not a known step type");
  EXPECT_EQ(stepError(with(fullStep(), "type", json::array({"MOVEJ"}))),
            "step 1: field 'type' = ['MOVEJ'] is not a known step type");
  EXPECT_EQ(stepError(with(fullStep(), "type", nullptr)), "step 1: field 'type' = None is not a known step type");
}

TEST(ParseProgram, RequiredFields) {
  EXPECT_EQ(stepError(without(fullStep("COMMENT"), "name")), "step 1 (COMMENT None): field 'name' is missing");
  EXPECT_EQ(stepError(without(fullStep("MOVEJ"), "joints")), "step 1 (MOVEJ 'P001'): field 'joints' is missing");
  EXPECT_EQ(stepError(without(fullStep("HOME"), "joints")), "step 1 (HOME 'P001'): field 'joints' is missing");
  EXPECT_EQ(stepError(without(fullStep("MOVEL"), "pos")), "step 1 (MOVEL 'P001'): field 'pos' is missing");
  EXPECT_EQ(stepError(without(fullStep("MOVEL"), "euler")), "step 1 (MOVEL 'P001'): field 'euler' is missing");
  // other types do not need them
  EXPECT_EQ(stepError(without(without(without(fullStep("DELAY"), "joints"), "pos"), "euler")), "");
  EXPECT_EQ(stepError(without(fullStep("MOVEL"), "joints")), "");
}

TEST(ParseProgram, OldFileWithMissingFieldsTakesTheDefaults) {
  // what a v2.x GUI wrote: no offset / point_ref / off_* / repeat / var_* / if_src / cmp_op
  const json old = json::parse(R"({"steps": [
      {"type": "MOVEJ", "name": "P1", "joints": [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], "speed": 30},
      {"type": "DELAY", "name": "D1", "delay_ms": 250},
      {"type": "COMMENT", "name": "note"}]})");
  const Result<ParsedProgram> r = parseProgram(old);
  ASSERT_TRUE(r.ok()) << r.message();
  ASSERT_EQ(r.value().steps.size(), 3u);
  const Step& s = r.value().steps[0];
  const Step defaults;
  EXPECT_EQ(s.type, StepType::MoveJ);
  EXPECT_EQ(s.name, "P1");
  EXPECT_DOUBLE_EQ(s.joints_rad[5], 0.6);
  EXPECT_EQ(s.speed_pct, 30);
  EXPECT_EQ(s.delay_ms, defaults.delay_ms);
  EXPECT_EQ(s.timeout_ms, 5000);
  EXPECT_EQ(s.io_state, true);
  EXPECT_EQ(s.off_frame, "world");
  EXPECT_EQ(s.repeat, 1);
  EXPECT_EQ(s.var_op, "=");
  EXPECT_EQ(s.if_src, "input");
  EXPECT_EQ(s.cmp_op, ">");
  EXPECT_EQ(s.point_ref, "");
  EXPECT_EQ(s.extra_json, "");
  EXPECT_EQ(r.value().steps[1].delay_ms, 250);
  EXPECT_EQ(r.value().steps[1].speed_pct, 50);
  EXPECT_EQ(r.value().version, kProgramFileVersion);  // no 'version' in the file
  EXPECT_TRUE(r.value().warnings.empty());
}

// ---- parse_program: every field, whatever the step type ---------------------------
struct BadField {
  const char* key;
  const char* value_json;
  const char* message_tail;  ///< after "step 1 (COMMENT 'P001'): field '<key>' must be "
};

TEST(ParseProgram, FieldRulesAndMessages) {
  const BadField cases[] = {
      {"name", "5", "a text, not 5"},
      {"name", "null", "a text, not None"},
      {"name", "[\"x\"]", "a text, not ['x']"},
      {"joints", "[0, 0, 0, 0, 0]", "6 finite numbers (rad), not [0, 0, 0, 0, 0]"},
      {"joints", "[0, 0, 0, 0, 0, 0, 0]", "6 finite numbers (rad), not [0, 0, 0, 0, 0, 0, 0]"},
      {"joints", "[0, 0, 0, 0, 0, \"0\"]", "6 finite numbers (rad), not [0, 0, 0, 0, 0, '0']"},
      {"joints", "[0, 0, 0, 0, 0, true]", "6 finite numbers (rad), not [0, 0, 0, 0, 0, True]"},
      {"joints", "[0, 0, 0, 0, 0, null]", "6 finite numbers (rad), not [0, 0, 0, 0, 0, None]"},
      {"joints", "[0, 0, 0, 0, 0, [0]]", "6 finite numbers (rad), not [0, 0, 0, 0, 0, [0]]"},
      {"joints", "\"0 0 0 0 0 0\"", "6 finite numbers (rad), not '0 0 0 0 0 0'"},
      {"joints", "{}", "6 finite numbers (rad), not {}"},
      {"pos", "[0.0, 0.0]", "3 finite numbers (m), not [0.0, 0.0]"},
      {"euler", "[0, 0, 0, 0]", "3 finite numbers (rad), not [0, 0, 0, 0]"},
      {"offset", "null", "3 finite numbers (m), not None"},
      {"off_pos", "[1, 2, \"3\"]", "3 finite numbers (m), not [1, 2, '3']"},
      {"off_rot", "0.5", "3 finite numbers (rad), not 0.5"},
      {"speed", "0", "a whole number 1..100, not 0"},
      {"speed", "101", "a whole number 1..100, not 101"},
      {"speed", "50.0", "a whole number 1..100, not 50.0"},
      {"speed", "5e1", "a whole number 1..100, not 50.0"},
      {"speed", "\"50\"", "a whole number 1..100, not '50'"},
      {"speed", "true", "a whole number 1..100, not True"},
      {"speed", "-1", "a whole number 1..100, not -1"},
      {"speed", "18446744073709551615", "a whole number 1..100, not 18446744073709551615"},
      {"delay_ms", "-1", "a whole number 0..86400000, not -1"},
      {"delay_ms", "86400001", "a whole number 0..86400000, not 86400001"},
      {"delay_ms", "1.5", "a whole number 0..86400000, not 1.5"},
      {"timeout_ms", "86400001", "a whole number 0..86400000, not 86400001"},
      {"timeout_ms", "null", "a whole number 0..86400000, not None"},
      {"target", "7", "a text, not 7"},
      {"io_index", "16", "a whole number 0..15, not 16"},
      {"io_index", "-1", "a whole number 0..15, not -1"},
      {"io_state", "1", "true or false, not 1"},
      {"io_state", "\"true\"", "true or false, not 'true'"},
      {"io_state", "null", "true or false, not None"},
      {"bend_angle", "6.3", "a finite number within +-2*pi (rad), not 6.3"},
      {"bend_angle", "-7", "a finite number within +-2*pi (rad), not -7"},
      {"bend_angle", "\"1\"", "a finite number within +-2*pi (rad), not '1'"},
      {"bend_angle", "true", "a finite number within +-2*pi (rad), not True"},
      {"point_ref", "0", "a text, not 0"},
      {"off_frame", "\"base\"", "'world' or 'tool', not 'base'"},
      {"off_frame", "\"World\"", "'world' or 'tool', not 'World'"},
      {"off_frame", "null", "'world' or 'tool', not None"},
      {"repeat", "0", "a whole number 1..9999, not 0"},
      {"repeat", "10000", "a whole number 1..9999, not 10000"},
      {"var_index", "16", "a whole number 0..15, not 16"},
      {"var_op", "\"*=\"", "one of = += -=, not '*='"},
      {"var_op", "5", "one of = += -=, not 5"},
      {"var_value", "32768", "a whole number -32768..32767, not 32768"},
      {"var_value", "-32769", "a whole number -32768..32767, not -32769"},
      {"var_value", "1.0", "a whole number -32768..32767, not 1.0"},
      {"if_src", "\"plc\"", "'input' or 'var', not 'plc'"},
      {"cmp_op", "\"=\"", "one of > < >= <= == !=, not '='"},
      {"cmp_op", "\"<>\"", "one of > < >= <= == !=, not '<>'"},
  };
  for (const BadField& c : cases) {
    // a COMMENT step: the field is checked although that type never uses it
    const json step = with(fullStep("COMMENT"), c.key, json::parse(c.value_json));
    // the step label is repr(d.get('name')) - for a bad 'name' that is the bad value itself
    const std::string label = std::string(c.key) == "name" ? rmc::store::py::repr(json::parse(c.value_json)) : "'P001'";
    EXPECT_EQ(stepError(step), "step 1 (COMMENT " + label + "): field '" + c.key + "' must be " + c.message_tail)
        << c.key << " = " << c.value_json;
  }
}

TEST(ParseProgram, BoundaryValuesAreAccepted) {
  json s = fullStep("COMMENT");
  s["speed"] = 1;
  s["delay_ms"] = 0;
  s["timeout_ms"] = 86400000;
  s["io_index"] = 15;
  s["repeat"] = 9999;
  s["var_index"] = 15;
  s["var_value"] = -32768;
  s["bend_angle"] = 2.0 * rmc::kPi;
  s["var_op"] = "-=";
  s["cmp_op"] = "!=";
  s["if_src"] = "var";
  s["off_frame"] = "tool";
  s["joints"] = json::array({0, 1, -1, 2, 0, 3});  // whole numbers are numbers
  s["pos"] = json::array({1e30, -1e30, 123456789012345678901234567890.0});
  ASSERT_EQ(stepError(s), "");
  s["speed"] = 100;
  s["var_value"] = 32767;
  s["bend_angle"] = -6;  // an int is a number
  ASSERT_EQ(stepError(s), "");
  s["bend_angle"] = std::nextafter(2.0 * rmc::kPi, 10.0);
  EXPECT_NE(stepError(s), "");
}

TEST(ParseProgram, NonFiniteNumbersBuiltInMemoryAreRefused) {
  // a file cannot carry them (loadJsonStrict), but JSON built by code can
  json s = fullStep("MOVEL");
  s["pos"] = json::array({0.0, std::nan(""), 0.0});
  EXPECT_EQ(stepError(s), "step 1 (MOVEL 'P001'): field 'pos' must be 3 finite numbers (m), not [0.0, nan, 0.0]");
  s = fullStep("MOVEJ");
  s["joints"][2] = std::numeric_limits<double>::infinity();
  EXPECT_EQ(stepError(s),
            "step 1 (MOVEJ 'P001'): field 'joints' must be 6 finite numbers (rad), not [0.0, 0.0, inf, 0.0, 0.0, 0.0]");
  s = fullStep("BEND");
  s["bend_angle"] = -std::numeric_limits<double>::infinity();
  EXPECT_EQ(stepError(s),
            "step 1 (BEND 'P001'): field 'bend_angle' must be a finite number within +-2*pi (rad), not -inf");
}

TEST(ParseProgram, FirstProblemWinsInFieldOrder) {
  json s = fullStep("COMMENT");
  s["cmp_op"] = "x";
  s["speed"] = 0;
  s["joints"] = 1;
  EXPECT_EQ(stepError(s), "step 1 (COMMENT 'P001'): field 'joints' must be 6 finite numbers (rad), not 1");
  // and the first bad STEP wins
  json bad2 = with(fullStep(), "speed", 0);
  json bad3 = with(fullStep(), "type", "X");
  EXPECT_EQ(errorOf(json{{"steps", json::array({fullStep(), bad2, bad3})}}),
            "step 2 (MOVEJ 'P001'): field 'speed' must be a whole number 1..100, not 0");
}

TEST(ParseProgram, StepNameIsShownAsPythonRepr) {
  EXPECT_EQ(stepError(with(with(fullStep("DELAY"), "name", "it's"), "speed", 0)),
            "step 1 (DELAY \"it's\"): field 'speed' must be a whole number 1..100, not 0");
  EXPECT_EQ(stepError(with(with(fullStep("DELAY"), "name", "หยิบ"), "speed", 0)),
            "step 1 (DELAY 'หยิบ'): field 'speed' must be a whole number 1..100, not 0");
  EXPECT_EQ(stepError(with(with(fullStep("DELAY"), "name", 12), "speed", 0)),
            "step 1 (DELAY 12): field 'name' must be a text, not 12");
}

// ---- parse_program: joint limits -------------------------------------------------------
TEST(ParseProgram, JointLimitsOfMoveJAndHome) {
  for (int j = 0; j < rmc::kNumJoints; ++j) {
    for (const bool upper : {false, true}) {
      const double limit = upper ? rmc::kJointLimitsRad[j].hi : rmc::kJointLimitsRad[j].lo;
      const double sign = upper ? 1.0 : -1.0;
      json s = fullStep(j % 2 == 0 ? "MOVEJ" : "HOME");
      s["joints"][j] = limit;  // exactly on the limit
      EXPECT_EQ(stepError(s), "") << "J" << j + 1;
      s["joints"][j] = limit + sign * 0.04 * rmc::kDegToRad;  // inside the 0.05 deg tolerance
      EXPECT_EQ(stepError(s), "") << "J" << j + 1;
      s["joints"][j] = limit + sign * 0.06 * rmc::kDegToRad;  // outside
      const std::string msg = stepError(s);
      const std::string label = std::string("J") + std::to_string(j + 1);
      EXPECT_NE(msg.find("field 'joints': " + label + " target "), std::string::npos) << msg;
      EXPECT_NE(msg.find(upper ? " is above its limit " : " is below its limit "), std::string::npos) << msg;
    }
  }
  json s = fullStep("MOVEJ");
  s["joints"][2] = 151.0 * rmc::kDegToRad;
  EXPECT_EQ(stepError(s), "step 1 (MOVEJ 'P001'): field 'joints': J3 target 151.00 deg is above its limit 150.00 deg");

  // bound to a global point: the joints come from the registry at run time
  s["point_ref"] = "A3";
  EXPECT_EQ(stepError(s), "");
  // MOVEL keeps the joints of the teach moment for information only
  json l = fullStep("MOVEL");
  l["joints"][0] = 99.0;
  EXPECT_EQ(stepError(l), "");
  // a number so large that the degrees overflow
  json huge = fullStep("HOME");
  huge["joints"][3] = 1e307;
  EXPECT_EQ(stepError(huge), "step 1 (HOME 'P001'): field 'joints': J4 target is not a finite number (inf)");
}

// ---- parse_program: unknown fields, versions (OPEN_ISSUES B17) --------------------------
TEST(ParseProgram, UnknownFieldsAreKeptWithAWarning) {
  const ordered_json file = ordered_json::parse(R"({
      "version": 22, "steps": [
        {"type": "MOVEL", "name": "L003", "pos": [0.5, 0, 0.5], "euler": [0, 0, 0],
         "zone": {"mm": 5, "blend": [1.5, null, "x"]}, "blend": 0.25, "accel": 80},
        {"type": "DELAY", "name": "D"}],
      "meta": {"author": "สมชาย"}, "cycle_time": 12.5})");
  const Result<ParsedProgram> r = parseProgramOrdered(file);
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().version, 22);
  EXPECT_EQ(r.value().steps[0].extra_json, R"({"zone":{"mm":5,"blend":[1.5,null,"x"]},"blend":0.25,"accel":80})");
  EXPECT_EQ(r.value().steps[1].extra_json, "");
  EXPECT_EQ(r.value().extra_json, R"({"meta":{"author":"สมชาย"},"cycle_time":12.5})");
  const std::vector<std::string> expected = {
      "file version 22 is newer than 21 - unknown fields are kept but not understood",
      "unknown top-level field 'meta' kept",
      "unknown top-level field 'cycle_time' kept",
      "step 1 (MOVEL 'L003'): unknown field 'zone' kept",
      "step 1 (MOVEL 'L003'): unknown field 'blend' kept",
      "step 1 (MOVEL 'L003'): unknown field 'accel' kept",
  };
  EXPECT_EQ(r.value().warnings, expected);

  // the sorted container gives the same content, keys in its own order
  const Result<ParsedProgram> sorted = parseProgram(json(file));
  ASSERT_TRUE(sorted.ok());
  EXPECT_EQ(json::parse(sorted.value().steps[0].extra_json), json::parse(r.value().steps[0].extra_json));
  EXPECT_EQ(sorted.value().warnings.size(), expected.size());
}

TEST(ParseProgram, WarningsAreCapped) {
  json steps = json::array();
  for (int i = 0; i < 200; ++i) steps.push_back(with(fullStep("DELAY"), "future", i));
  const Result<ParsedProgram> r = parseProgram(json{{"steps", steps}});
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().steps.size(), 200u);
  EXPECT_EQ(r.value().steps[199].extra_json, "{\"future\":199}");  // every extra is kept
  ASSERT_EQ(r.value().warnings.size(), 51u);
  EXPECT_EQ(r.value().warnings.back(), "... and 150 more unknown fields kept");
}

TEST(ParseProgram, Version) {
  const auto versionError = [](json version) {
    return errorOf(json{{"version", std::move(version)}, {"steps", json::array()}});
  };
  EXPECT_EQ(versionError(1), "");
  EXPECT_EQ(versionError(21), "");
  EXPECT_EQ(versionError(2147483647), "");
  EXPECT_EQ(versionError(0), "field 'version' must be a whole number 1..2147483647, not 0");
  EXPECT_EQ(versionError(-3), "field 'version' must be a whole number 1..2147483647, not -3");
  EXPECT_EQ(versionError(21.0), "field 'version' must be a whole number 1..2147483647, not 21.0");
  EXPECT_EQ(versionError("21"), "field 'version' must be a whole number 1..2147483647, not '21'");
  EXPECT_EQ(versionError(true), "field 'version' must be a whole number 1..2147483647, not True");
  EXPECT_EQ(versionError(nullptr), "field 'version' must be a whole number 1..2147483647, not None");
  EXPECT_EQ(versionError(2147483648LL), "field 'version' must be a whole number 1..2147483647, not 2147483648");

  Result<ParsedProgram> r = parseProgram(json{{"version", 7}, {"steps", json::array()}});
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().version, 7);  // an older file: saved as 21 (programToFileJson)
  EXPECT_TRUE(r.value().warnings.empty());

  // a bad step is reported before a bad version (the Python loader never looks at the version)
  EXPECT_EQ(errorOf(json{{"version", "x"}, {"steps", json::array({1})}}), "step 1: not an object");
}

TEST(ParseProgram, DuplicateLabelsAreAFileTheLoaderAccepts) {
  // labels are resolved at run time (the last one wins there), not by the loader
  json a = fullStep("LABEL");
  a["target"] = "LOOP";
  EXPECT_EQ(errorOf(json{{"steps", json::array({a, a, a})}}), "");
}

TEST(ParseProgram, ManyStepsAndDeepExtras) {
  json steps = json::array();
  for (int i = 0; i < 5000; ++i) steps.push_back(fullStep(i % 2 ? "MOVEL" : "DELAY"));
  const Result<ParsedProgram> r = parseProgram(json{{"steps", steps}});
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().steps.size(), 5000u);

  json deep = 1;
  for (int i = 0; i < 250; ++i) deep = json::array({deep});
  const std::string msg = stepError(with(fullStep("DELAY"), "future", deep));
  EXPECT_EQ(msg, "step 1 (DELAY 'P001'): field 'future' is nested deeper than 200 levels");
}

TEST(ParseProgram, TextBuiltInMemoryMustBeUtf8) {
  EXPECT_NE(stepError(with(fullStep("DELAY"), "target", "bad\xFF")), "");
  json s = fullStep("DELAY");
  s["future"] = "bad\xFF";  // an unknown field with a broken text: reported, no exception
  const Result<ParsedProgram> r = parseProgram(json{{"steps", json::array({s})}});
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.code(), err::kInvalidFile);
}

// ---- validateStep -------------------------------------------------------------------
TEST(ValidateStep, AcceptsDefaultsAndEveryType) {
  for (const char* name : kStepTypeNames) {
    Step s;
    s.type = *stepTypeFromName(name);
    EXPECT_TRUE(validateStep(s).ok()) << name << ": " << validateStep(s).message;
  }
}

TEST(ValidateStep, SameRulesAndMessagesAsTheFileLoader) {
  const auto check = [](const std::function<void(Step&)>& breakIt, const std::string& expected) {
    Step s;
    s.type = StepType::MoveL;
    s.name = "L004";
    breakIt(s);
    const rmc::Status st = validateStep(s, "step 4 (MOVEL 'L004')");
    EXPECT_FALSE(st.ok()) << expected;
    EXPECT_EQ(st.code, err::kInvalidFile);
    EXPECT_EQ(st.message, "step 4 (MOVEL 'L004'): " + expected);
    // and the file loader says the same about the same step
    const Result<ParsedProgram> r = parseProgram(json{{"steps", json::array({stepToFileJson(s)})}});
    ASSERT_FALSE(r.ok()) << expected;
    const std::string file_msg = r.message();
    const size_t colon = file_msg.find("): ");
    ASSERT_NE(colon, std::string::npos) << file_msg;
    EXPECT_EQ(file_msg.substr(colon + 3), expected);
  };
  check([](Step& s) { s.speed_pct = 0; }, "field 'speed' must be a whole number 1..100, not 0");
  check([](Step& s) { s.speed_pct = 101; }, "field 'speed' must be a whole number 1..100, not 101");
  check([](Step& s) { s.delay_ms = -1; }, "field 'delay_ms' must be a whole number 0..86400000, not -1");
  check([](Step& s) { s.timeout_ms = kMaxMs + 1; }, "field 'timeout_ms' must be a whole number 0..86400000, not 86400001");
  check([](Step& s) { s.io_index = 16; }, "field 'io_index' must be a whole number 0..15, not 16");
  check([](Step& s) { s.repeat = 0; }, "field 'repeat' must be a whole number 1..9999, not 0");
  check([](Step& s) { s.var_index = -1; }, "field 'var_index' must be a whole number 0..15, not -1");
  check([](Step& s) { s.var_value = 40000; }, "field 'var_value' must be a whole number -32768..32767, not 40000");
  check([](Step& s) { s.var_op = "*="; }, "field 'var_op' must be one of = += -=, not '*='");
  check([](Step& s) { s.cmp_op = "="; }, "field 'cmp_op' must be one of > < >= <= == !=, not '='");
  check([](Step& s) { s.if_src = ""; }, "field 'if_src' must be 'input' or 'var', not ''");
  check([](Step& s) { s.off_frame = "base"; }, "field 'off_frame' must be 'world' or 'tool', not 'base'");
  check([](Step& s) { s.bend_angle_rad = 7.0; }, "field 'bend_angle' must be a finite number within +-2*pi (rad), not 7.0");
  check([](Step& s) { s.pos_m[1] = std::nan(""); }, "field 'pos' must be 3 finite numbers (m), not [0.0, nan, 0.0]");
  check([](Step& s) { s.off_rot_rad[2] = std::numeric_limits<double>::infinity(); },
        "field 'off_rot' must be 3 finite numbers (rad), not [0.0, 0.0, inf]");
  check([](Step& s) {
          s.type = StepType::MoveJ;
          s.joints_rad[1] = 2.0;
        },
        "field 'joints': J2 target 114.59 deg is above its limit 60.00 deg");
}

TEST(ValidateStep, ThingsOnlyAStructCanGetWrong) {
  Step s;
  s.type = static_cast<StepType>(99);
  rmc::Status st = validateStep(s);
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.message, "step: field 'type' = 99 is not a known step type");
  // ... and such a step cannot be written to a file either
  EXPECT_FALSE(parseProgram(json{{"steps", json::array({stepToFileJson(s)})}}).ok());

  s = Step{};
  s.name = "bad\xFF";
  st = validateStep(s);
  ASSERT_FALSE(st.ok());
  EXPECT_EQ(st.message, "step: field 'name' must be a text, not 'bad\\xff'");

  for (const char* extra : {"[1, 2]", "{\"a\": 1", "5", "{\"a\": NaN}", "\"text\"", "{} {}"}) {
    s = Step{};
    s.extra_json = extra;
    st = validateStep(s);
    EXPECT_FALSE(st.ok()) << extra;
    EXPECT_EQ(st.code, err::kInvalidFile);
  }
  s = Step{};
  s.extra_json = "{\"blend\": 0.5}";
  EXPECT_TRUE(validateStep(s).ok());
  EXPECT_EQ(checkExtraJson(""), "");
  EXPECT_EQ(checkExtraJson("{}"), "");
  EXPECT_NE(checkExtraJson("{\"a\":" + std::string(300, '[') + std::string(300, ']') + "}"), "");
  EXPECT_NE(checkExtraJson(std::string(100000, '{')), "");  // refused without deep recursion
}

// ---- parse_points ---------------------------------------------------------------------
namespace {
json pointJson(const char* name) {
  return json{{"name", name},
              {"joints", json::array({0.0, 0.1, 0.2, 0.3, 0.4, 0.5})},
              {"pos", json::array({1.0, 2.0, 3.0})},
              {"euler", json::array({0.1, 0.2, 0.3})},
              {"kind", ""}};
}
std::string pointsError(const json& data) {
  const Result<ParsedPoints> r = parsePoints(data);
  if (r.ok()) return "";
  EXPECT_EQ(r.code(), err::kInvalidFile);
  return r.message();
}
std::string onePointError(const json& p) { return pointsError(json{{"version", 1}, {"points", json::array({p})}}); }
}  // namespace

TEST(ParsePoints, AcceptsWhatTheGuiWrites) {
  json die = pointJson("die-1");
  die["kind"] = "die";
  json no_kind = pointJson("จุดหยิบ 1");
  no_kind.erase("kind");
  json extra = pointJson("with extra");
  extra["note"] = "dropped, as GlobalPoint.from_dict does";
  const Result<ParsedPoints> r =
      parsePoints(json{{"version", 1}, {"points", json::array({pointJson("A3"), die, no_kind, extra})}});
  ASSERT_TRUE(r.ok()) << r.message();
  ASSERT_EQ(r.value().points.size(), 4u);
  EXPECT_TRUE(r.value().notes.empty());
  EXPECT_EQ(r.value().points[0].name, "A3");
  EXPECT_DOUBLE_EQ(r.value().points[0].joints_rad[5], 0.5);
  EXPECT_DOUBLE_EQ(r.value().points[0].pos_m[2], 3.0);
  EXPECT_DOUBLE_EQ(r.value().points[0].euler_rad[0], 0.1);
  EXPECT_EQ(r.value().points[1].kind, kDieKind);
  EXPECT_EQ(r.value().points[2].name, "จุดหยิบ 1");
  EXPECT_EQ(r.value().points[2].kind, "");
  EXPECT_TRUE(parsePoints(json{{"points", json::array()}}).ok());
}

TEST(ParsePoints, RulesAndMessages) {
  const char* const kTop = "top level must be an object with a 'points' list";
  EXPECT_EQ(pointsError(json::array()), kTop);  // unlike programs, a bare list is not a points file
  EXPECT_EQ(pointsError(json::object()), kTop);
  EXPECT_EQ(pointsError(json{{"points", json::object()}}), kTop);
  EXPECT_EQ(pointsError(json(nullptr)), kTop);
  EXPECT_EQ(onePointError(json(5)), "point 1: not an object");
  for (const json& bad_name : {json(nullptr), json(5), json(""), json("   "), json("\t\n"), json("　")}) {
    json p = pointJson("x");
    p["name"] = bad_name;
    EXPECT_EQ(onePointError(p), "point 1: field 'name' must be a non-empty text") << bad_name;
  }
  json p = pointJson("x");
  p.erase("name");
  EXPECT_EQ(onePointError(p), "point 1: field 'name' must be a non-empty text");

  EXPECT_EQ(pointsError(json{{"points", json::array({pointJson("A"), pointJson("B"), pointJson("A")})}}),
            "point 3 ('A'): field 'name' is used twice");

  p = pointJson("it's");
  p["joints"] = json::array({0, 0, 0, 0, 0});
  EXPECT_EQ(onePointError(p), "point 1 ('it's'): field 'joints' must be 6 finite numbers");
  p = pointJson("A3");
  p.erase("joints");
  EXPECT_EQ(onePointError(p), "point 1 ('A3'): field 'joints' must be 6 finite numbers");
  p = pointJson("A3");
  p["pos"] = json::array({0, 0});
  EXPECT_EQ(onePointError(p), "point 1 ('A3'): field 'pos' must be 3 finite numbers");
  p = pointJson("A3");
  p["euler"] = json::array({0, 0, "0"});
  EXPECT_EQ(onePointError(p), "point 1 ('A3'): field 'euler' must be 3 finite numbers");
  p = pointJson("A3");
  p["euler"][1] = std::nan("");
  EXPECT_EQ(onePointError(p), "point 1 ('A3'): field 'euler' must be 3 finite numbers");
  p = pointJson("A3");
  p["kind"] = 5;
  EXPECT_EQ(onePointError(p), "point 1 ('A3'): field 'kind' must be a text");
  p["kind"] = nullptr;
  EXPECT_EQ(onePointError(p), "point 1 ('A3'): field 'kind' must be a text");
}

TEST(ParsePoints, JointsOutsideTheLimitsAreANoteNotAnError) {
  json far = pointJson("far");
  far["joints"][1] = 2.0;
  const Result<ParsedPoints> r = parsePoints(json{{"points", json::array({pointJson("ok"), far})}});
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value().points.size(), 2u);
  ASSERT_EQ(r.value().notes.size(), 1u);
  EXPECT_EQ(r.value().notes[0], "point 2 ('far'): J2 target 114.59 deg is above its limit 60.00 deg");
}

// ---- parse_variables -------------------------------------------------------------------
TEST(ParseVariables, AcceptsObjectAndBareListAndPads) {
  Result<VarValues> r = parseVariables(json::parse(R"({"version": 1, "values": [9230, 18463, -5]})"));
  ASSERT_TRUE(r.ok()) << r.message();
  EXPECT_EQ(r.value()[0], 9230);
  EXPECT_EQ(r.value()[2], -5);
  EXPECT_EQ(r.value()[3], 0);
  EXPECT_EQ(r.value()[15], 0);
  r = parseVariables(json::array({-32768, 32767}));
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value()[0], -32768);
  EXPECT_EQ(r.value()[1], 32767);
  EXPECT_TRUE(parseVariables(json::array()).ok());
  EXPECT_TRUE(parseVariables(json{{"values", json::array()}}).ok());
  json full = json::array();
  for (int i = 0; i < 16; ++i) full.push_back(i);
  r = parseVariables(full);
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value()[15], 15);
}

TEST(ParseVariables, RulesAndMessages) {
  const auto errorOfVars = [](const json& data) {
    const Result<VarValues> r = parseVariables(data);
    if (r.ok()) return std::string();
    EXPECT_EQ(r.code(), err::kInvalidFile);
    return r.message();
  };
  const char* const kTop = "top level must be an object with a 'values' list";
  EXPECT_EQ(errorOfVars(json::object()), kTop);
  EXPECT_EQ(errorOfVars(json(nullptr)), kTop);
  EXPECT_EQ(errorOfVars(json(3)), kTop);
  EXPECT_EQ(errorOfVars(json{{"values", json::object()}}), kTop);
  json many = json::array();
  for (int i = 0; i < 17; ++i) many.push_back(0);
  EXPECT_EQ(errorOfVars(many), "'values' has 17 entries, at most 16 (D0-D15) are allowed");
  EXPECT_EQ(errorOfVars(json::array({0, 32768})), "value 1 (D1) = 32768 is not a whole number in -32768..32767");
  EXPECT_EQ(errorOfVars(json::array({-32769})), "value 0 (D0) = -32769 is not a whole number in -32768..32767");
  EXPECT_EQ(errorOfVars(json::array({0, 0, 1.0})), "value 2 (D2) = 1.0 is not a whole number in -32768..32767");
  EXPECT_EQ(errorOfVars(json::array({"1"})), "value 0 (D0) = '1' is not a whole number in -32768..32767");
  EXPECT_EQ(errorOfVars(json::array({true})), "value 0 (D0) = True is not a whole number in -32768..32767");
  EXPECT_EQ(errorOfVars(json::array({nullptr})), "value 0 (D0) = None is not a whole number in -32768..32767");
  EXPECT_EQ(errorOfVars(json::array({json::array({1})})), "value 0 (D0) = [1] is not a whole number in -32768..32767");
}
