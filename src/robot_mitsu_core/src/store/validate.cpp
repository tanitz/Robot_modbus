// store/validate.hpp - THE validators. Ports gui/program_ui.py program_path
// (name rule), _STEP_FIELDS, _STEP_REQUIRED, parse_program, gui/points.py
// parse_points and gui/variables.py parse_variables: the same rules in the
// same order with the same messages.
#include "robot_mitsu_core/store/validate.hpp"

#include <climits>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <string_view>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/limits.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"
#include "robot_mitsu_core/store/py_compat.hpp"

namespace rmc::store {

namespace {

constexpr size_t kNameMaxBytes = 200;
constexpr size_t kMaxWarnings = 50;  // a file with thousands of unknown fields must not flood the UI

Status invalid(std::string message) { return Status::Error(err::kInvalidFile, std::move(message)); }

// ---- the step field table (_STEP_FIELDS, same order) --------------------------
enum class Kind { Text, Numbers, Int, Bool, BendAngle, Choice };

struct FieldRule {
  const char* key;
  Kind kind;
  long long lo;      ///< Int: range; Numbers: lo = count
  long long hi;
  const char* want;  ///< "what a valid value is"
};

constexpr FieldRule kFieldRules[] = {
    {"name", Kind::Text, 0, 0, "a text"},
    {"joints", Kind::Numbers, kNumJoints, 0, "6 finite numbers (rad)"},
    {"pos", Kind::Numbers, 3, 0, "3 finite numbers (m)"},
    {"euler", Kind::Numbers, 3, 0, "3 finite numbers (rad)"},
    {"offset", Kind::Numbers, 3, 0, "3 finite numbers (m)"},
    {"off_pos", Kind::Numbers, 3, 0, "3 finite numbers (m)"},
    {"off_rot", Kind::Numbers, 3, 0, "3 finite numbers (rad)"},
    {"speed", Kind::Int, 1, 100, "a whole number 1..100"},
    {"delay_ms", Kind::Int, 0, kMaxMs, "a whole number 0..86400000"},
    {"timeout_ms", Kind::Int, 0, kMaxMs, "a whole number 0..86400000"},
    {"target", Kind::Text, 0, 0, "a text"},
    {"io_index", Kind::Int, 0, 15, "a whole number 0..15"},
    {"io_state", Kind::Bool, 0, 0, "true or false"},
    {"bend_angle", Kind::BendAngle, 0, 0, "a finite number within +-2*pi (rad)"},
    {"point_ref", Kind::Text, 0, 0, "a text"},
    {"off_frame", Kind::Choice, 0, 0, "'world' or 'tool'"},
    {"repeat", Kind::Int, 1, kRepeatMax, "a whole number 1..9999"},
    {"var_index", Kind::Int, 0, kVarCount - 1, "a whole number 0..15"},
    {"var_op", Kind::Choice, 0, 0, "one of = += -="},
    {"var_value", Kind::Int, kVarMin, kVarMax, "a whole number -32768..32767"},
    {"if_src", Kind::Choice, 0, 0, "'input' or 'var'"},
    {"cmp_op", Kind::Choice, 0, 0, "one of > < >= <= == !="},
};
static_assert(kMaxMs == 86400000, "the messages above spell the limit out");
static_assert(kRepeatMax == 9999 && kVarCount == 16 && kVarMin == -32768 && kVarMax == 32767,
              "the messages above spell the limits out");

bool isKnownStepKey(std::string_view key) {
  if (key == "type") return true;
  for (const FieldRule& rule : kFieldRules)
    if (key == rule.key) return true;
  return false;
}

bool choiceOk(std::string_view key, std::string_view value) {
  if (key == "off_frame") return value == "world" || value == "tool";
  if (key == "if_src") return value == "input" || value == "var";
  if (key == "var_op") {
    for (const char* op : kVarOps)
      if (value == op) return true;
    return false;
  }
  if (key == "cmp_op") {
    for (const char* op : kCmpOps)
      if (value == op) return true;
    return false;
  }
  return false;
}

// ---- JSON value checks (points.py is_num / num_list / int_in) -----------------
template <class J>
bool isNum(const J& v) {
  if (v.is_number_float()) return std::isfinite(v.template get<double>());
  return v.is_number_integer();  // true for signed and unsigned; a bool is not a number here
}

template <class J>
bool numList(const J& v, size_t n) {
  if (!v.is_array() || v.size() != n) return false;
  for (const auto& x : v)
    if (!isNum(x)) return false;
  return true;
}

template <class J>
bool intIn(const J& v, long long lo, long long hi) {
  if (v.is_number_unsigned()) {
    const uint64_t u = v.template get<uint64_t>();
    return hi >= 0 && u <= static_cast<uint64_t>(hi) && (lo <= 0 || u >= static_cast<uint64_t>(lo));
  }
  if (v.is_number_integer()) {
    const int64_t i = v.template get<int64_t>();
    return lo <= i && i <= hi;
  }
  return false;  // floats (also 1.0 and 1e2), bools, everything else
}

template <class J>
bool textOk(const J& v) {
  return v.is_string() && py::isValidUtf8(v.template get_ref<const std::string&>());
}

template <class J>
bool fieldOk(const FieldRule& rule, const J& v) {
  switch (rule.kind) {
    case Kind::Text:
      return textOk(v);
    case Kind::Numbers:
      return numList(v, static_cast<size_t>(rule.lo));
    case Kind::Int:
      return intIn(v, rule.lo, rule.hi);
    case Kind::Bool:
      return v.is_boolean();
    case Kind::BendAngle:
      return isNum(v) && std::fabs(v.template get<double>()) <= kBendAngleMaxRad;
    case Kind::Choice:
      return v.is_string() && choiceOk(rule.key, v.template get_ref<const std::string&>());
  }
  return false;
}

/// true when `v` holds containers nested deeper than `limit` levels (the
/// recursion itself stops there).
template <class J>
bool nestedDeeperThan(const J& v, int limit) {
  if (!v.is_structured()) return false;
  if (limit <= 0) return true;
  for (const auto& item : v)
    if (nestedDeeperThan(item, limit - 1)) return true;
  return false;
}

template <class J, size_t N>
void readNumbers(const J& v, std::array<double, N>& out) {
  for (size_t i = 0; i < N; ++i) out[i] = v[i].template get<double>();
}

/// The limit check of parse_program for MOVEJ / HOME that are not bound to a
/// point: "" or the reason (check_target_deg).
std::string jointLimitProblem(const Joints6& joints_rad) {
  const Result<Joints6> checked = checkTargetDeg(radToDeg(joints_rad));
  return checked.ok() ? std::string() : checked.message();
}

void addWarning(std::vector<std::string>& warnings, size_t& dropped, std::string text) {
  if (warnings.size() < kMaxWarnings)
    warnings.push_back(std::move(text));
  else
    ++dropped;
}

template <class J>
Result<ParsedProgram> parseProgramImpl(const J& data) {
  const J* raw = nullptr;
  if (data.is_object()) {
    const auto it = data.find("steps");
    if (it != data.end()) raw = &*it;
  } else {
    raw = &data;
  }
  if (raw == nullptr || !raw->is_array()) return invalid("top level must be an object with a 'steps' list");

  ParsedProgram out;
  std::vector<std::string> step_warnings;
  size_t dropped = 0;
  out.steps.reserve(raw->size());
  size_t n = 0;
  for (const auto& d : *raw) {
    ++n;
    const std::string num = std::to_string(n);
    if (!d.is_object()) return invalid("step " + num + ": not an object");
    const auto type_it = d.find("type");
    std::optional<StepType> type;
    if (type_it != d.end() && type_it->is_string())
      type = stepTypeFromName(type_it->template get_ref<const std::string&>());
    if (!type)
      return invalid("step " + num + ": field 'type' = " +
                     (type_it != d.end() ? py::repr(*type_it) : std::string("None")) + " is not a known step type");
    const auto name_it = d.find("name");
    const std::string where = "step " + num + " (" + stepTypeName(*type) + " " +
                              (name_it != d.end() ? py::repr(*name_it) : std::string("None")) + ")";

    // fields a step of that type cannot run without (_STEP_REQUIRED)
    if (name_it == d.end()) return invalid(where + ": field 'name' is missing");
    if (*type == StepType::MoveJ || *type == StepType::Home) {
      if (!d.contains("joints")) return invalid(where + ": field 'joints' is missing");
    } else if (*type == StepType::MoveL) {
      if (!d.contains("pos")) return invalid(where + ": field 'pos' is missing");
      if (!d.contains("euler")) return invalid(where + ": field 'euler' is missing");
    }
    // every field that is present is checked, whatever the step type
    for (const FieldRule& rule : kFieldRules) {
      const auto it = d.find(rule.key);
      if (it != d.end() && !fieldOk(rule, *it))
        return invalid(where + ": field '" + rule.key + "' must be " + rule.want + ", not " + py::repr(*it));
    }

    Step s;
    s.type = *type;
    for (auto it = d.begin(); it != d.end(); ++it) {
      const std::string& key = it.key();
      const auto& v = it.value();
      if (key == "type") continue;
      if (key == "name") s.name = v.template get<std::string>();
      else if (key == "joints") readNumbers(v, s.joints_rad);
      else if (key == "pos") readNumbers(v, s.pos_m);
      else if (key == "euler") readNumbers(v, s.euler_rad);
      else if (key == "speed") s.speed_pct = v.template get<int>();
      else if (key == "delay_ms") s.delay_ms = v.template get<int>();
      else if (key == "target") s.target = v.template get<std::string>();
      else if (key == "io_index") s.io_index = v.template get<int>();
      else if (key == "io_state") s.io_state = v.template get<bool>();
      else if (key == "timeout_ms") s.timeout_ms = v.template get<int>();
      else if (key == "offset") readNumbers(v, s.offset_m);
      else if (key == "bend_angle") s.bend_angle_rad = v.template get<double>();
      else if (key == "point_ref") s.point_ref = v.template get<std::string>();
      else if (key == "off_pos") readNumbers(v, s.off_pos_m);
      else if (key == "off_rot") readNumbers(v, s.off_rot_rad);
      else if (key == "off_frame") s.off_frame = v.template get<std::string>();
      else if (key == "repeat") s.repeat = v.template get<int>();
      else if (key == "var_index") s.var_index = v.template get<int>();
      else if (key == "var_op") s.var_op = v.template get<std::string>();
      else if (key == "var_value") s.var_value = v.template get<int>();
      else if (key == "if_src") s.if_src = v.template get<std::string>();
      else if (key == "cmp_op") s.cmp_op = v.template get<std::string>();
    }

    if ((*type == StepType::MoveJ || *type == StepType::Home) && s.point_ref.empty()) {
      const std::string why = jointLimitProblem(s.joints_rad);
      if (!why.empty()) return invalid(where + ": field 'joints': " + why);
    }

    // unknown keys are kept verbatim (a file of a newer GUI), never interpreted
    nlohmann::ordered_json extra = nlohmann::ordered_json::object();
    for (auto it = d.begin(); it != d.end(); ++it) {
      if (isKnownStepKey(it.key())) continue;
      if (!py::isValidUtf8(it.key()))
        return invalid(where + ": a field name is not valid UTF-8 (" + py::reprStr(it.key()) + ")");
      if (nestedDeeperThan(it.value(), kJsonMaxDepth))
        return invalid(where + ": field '" + it.key() + "' is nested deeper than " +
                       std::to_string(kJsonMaxDepth) + " levels");
      extra[it.key()] = nlohmann::ordered_json(it.value());
      addWarning(step_warnings, dropped, where + ": unknown field '" + it.key() + "' kept");
    }
    if (!extra.empty()) s.extra_json = extra.dump();
    out.steps.push_back(std::move(s));
  }

  if (data.is_object()) {
    nlohmann::ordered_json extra = nlohmann::ordered_json::object();
    for (auto it = data.begin(); it != data.end(); ++it) {
      const std::string& key = it.key();
      if (key == "steps") continue;
      if (key == "version") {
        if (!intIn(it.value(), 1, INT_MAX))
          return invalid("field 'version' must be a whole number 1..2147483647, not " + py::repr(it.value()));
        out.version = it.value().template get<int>();
        continue;
      }
      if (!py::isValidUtf8(key))
        return invalid("a top-level field name is not valid UTF-8 (" + py::reprStr(key) + ")");
      if (nestedDeeperThan(it.value(), kJsonMaxDepth))
        return invalid("top-level field '" + key + "' is nested deeper than " + std::to_string(kJsonMaxDepth) +
                       " levels");
      extra[key] = nlohmann::ordered_json(it.value());
    }
    if (out.version > kProgramFileVersion)
      out.warnings.push_back("file version " + std::to_string(out.version) + " is newer than " +
                             std::to_string(kProgramFileVersion) +
                             " - unknown fields are kept but not understood");
    if (!extra.empty()) {
      out.extra_json = extra.dump();
      for (auto it = extra.begin(); it != extra.end(); ++it)
        addWarning(out.warnings, dropped, "unknown top-level field '" + it.key() + "' kept");
    }
  }
  for (std::string& w : step_warnings) addWarning(out.warnings, dropped, std::move(w));
  if (dropped > 0) out.warnings.push_back("... and " + std::to_string(dropped) + " more unknown fields kept");
  return out;
}

template <class J>
Result<ParsedProgram> parseProgramGuarded(const J& data) {
  try {
    return parseProgramImpl(data);
  } catch (const std::exception& ex) {  // nlohmann type_error on data built in memory, std::bad_alloc
    return invalid(std::string("program data cannot be read (") + ex.what() + ")");
  }
}

template <size_t N>
std::string reprNumbers(const std::array<double, N>& values) {
  std::string out = "[";
  for (size_t i = 0; i < N; ++i) {
    if (i != 0) out += ", ";
    out += py::reprFloat(values[i]);
  }
  out += "]";
  return out;
}

template <size_t N>
bool allFinite(const std::array<double, N>& values) {
  for (double v : values)
    if (!std::isfinite(v)) return false;
  return true;
}

const FieldRule& ruleOf(std::string_view key) {
  for (const FieldRule& rule : kFieldRules)
    if (key == rule.key) return rule;
  return kFieldRules[0];  // not reached: every caller passes a key of the table
}

std::string mustBe(const std::string& where, std::string_view key, const std::string& got) {
  const FieldRule& rule = ruleOf(key);
  return where + ": field '" + rule.key + "' must be " + rule.want + ", not " + got;
}

bool hasControlCharacter(std::string_view s) {  // valid UTF-8 expected
  size_t pos = 0;
  char32_t cp = 0;
  while (pos < s.size()) {
    if (!py::decodeUtf8(s, pos, cp)) return true;
    if (cp < 0x20 || (cp >= 0x7F && cp <= 0x9F)) return true;
  }
  return false;
}

}  // namespace

Status checkProgramName(const std::string& name) {
  bool ok = !name.empty() && name.front() != '.';
  if (ok) {
    size_t pos = 0;
    char32_t cp = 0;
    while (pos < name.size()) {
      if (!py::decodeUtf8(name, pos, cp) || cp == U'/' || cp == U'\\' || !py::isPrintable(cp)) {
        ok = false;
        break;
      }
    }
  }
  if (!ok)
    return Status::Error(err::kBadName,
                         "program name " + py::reprStr(std::string_view(name).substr(0, 4 * kNameMaxBytes)) +
                             " is not allowed - it must not be empty, start with '.', or contain '/', '\\' "
                             "or control characters");
  if (name.size() > kNameMaxBytes)
    return Status::Error(err::kBadName, "program name " + py::reprStr(name) + " is not allowed - it is longer than " +
                                            std::to_string(kNameMaxBytes) + " bytes");
  return Status::Ok();
}

Status checkPointName(const std::string& name) {
  if (!py::isValidUtf8(name) || hasControlCharacter(name))
    return Status::Error(err::kBadName,
                         "point name " + py::reprStr(std::string_view(name).substr(0, 4 * kNameMaxBytes)) +
                             " is not allowed - it must not contain control characters");
  if (py::strip(name).empty()) return Status::Error(err::kBadName, "point name must not be empty");
  if (name.size() > kNameMaxBytes)
    return Status::Error(err::kBadName, "point name " + py::reprStr(name) + " is not allowed - it is longer than " +
                                            std::to_string(kNameMaxBytes) + " bytes");
  if (name == kLastRef)
    return Status::Error(err::kBadName, "point name " + py::reprStr(name) +
                                            " is reserved (it stands for the pose the robot is at)");
  return Status::Ok();
}

Result<ParsedProgram> parseProgram(const nlohmann::json& data) { return parseProgramGuarded(data); }

Result<ParsedProgram> parseProgramOrdered(const nlohmann::ordered_json& data) { return parseProgramGuarded(data); }

std::string checkExtraJson(const std::string& extra_json) {
  if (extra_json.empty()) return "";
  if (!py::isValidUtf8(extra_json)) return "is not valid UTF-8";
  {  // nesting, counted on the text (brackets inside strings do not count)
    int depth = 0;
    bool in_string = false;
    bool escaped = false;
    for (const char c : extra_json) {
      if (in_string) {
        if (escaped) escaped = false;
        else if (c == '\\') escaped = true;
        else if (c == '"') in_string = false;
      } else if (c == '"') {
        in_string = true;
      } else if (c == '[' || c == '{') {
        if (++depth > kJsonMaxDepth) return "is nested deeper than " + std::to_string(kJsonMaxDepth) + " levels";
      } else if (c == ']' || c == '}') {
        --depth;
      }
    }
  }
  try {
    const nlohmann::ordered_json doc = nlohmann::ordered_json::parse(extra_json);
    if (!doc.is_object()) return "must be the text of one JSON object";
  } catch (const std::exception&) {
    return "must be the text of one JSON object";
  }
  return "";
}

Status validateStep(const Step& s, const std::string& where) {
  const int type_index = static_cast<int>(s.type);
  if (type_index < 0 || type_index >= static_cast<int>(kStepTypeNames.size()))
    return invalid(where + ": field 'type' = " + std::to_string(type_index) + " is not a known step type");

  // the order of _STEP_FIELDS
  if (!py::isValidUtf8(s.name)) return invalid(mustBe(where, "name", py::reprStr(s.name)));
  if (!allFinite(s.joints_rad)) return invalid(mustBe(where, "joints", reprNumbers(s.joints_rad)));
  if (!allFinite(s.pos_m)) return invalid(mustBe(where, "pos", reprNumbers(s.pos_m)));
  if (!allFinite(s.euler_rad)) return invalid(mustBe(where, "euler", reprNumbers(s.euler_rad)));
  if (!allFinite(s.offset_m)) return invalid(mustBe(where, "offset", reprNumbers(s.offset_m)));
  if (!allFinite(s.off_pos_m)) return invalid(mustBe(where, "off_pos", reprNumbers(s.off_pos_m)));
  if (!allFinite(s.off_rot_rad)) return invalid(mustBe(where, "off_rot", reprNumbers(s.off_rot_rad)));
  const auto intBad = [&](std::string_view key, int v) {
    const FieldRule& rule = ruleOf(key);
    return v < rule.lo || v > rule.hi;
  };
  if (intBad("speed", s.speed_pct)) return invalid(mustBe(where, "speed", std::to_string(s.speed_pct)));
  if (intBad("delay_ms", s.delay_ms)) return invalid(mustBe(where, "delay_ms", std::to_string(s.delay_ms)));
  if (intBad("timeout_ms", s.timeout_ms)) return invalid(mustBe(where, "timeout_ms", std::to_string(s.timeout_ms)));
  if (!py::isValidUtf8(s.target)) return invalid(mustBe(where, "target", py::reprStr(s.target)));
  if (intBad("io_index", s.io_index)) return invalid(mustBe(where, "io_index", std::to_string(s.io_index)));
  if (!std::isfinite(s.bend_angle_rad) || std::fabs(s.bend_angle_rad) > kBendAngleMaxRad)
    return invalid(mustBe(where, "bend_angle", py::reprFloat(s.bend_angle_rad)));
  if (!py::isValidUtf8(s.point_ref)) return invalid(mustBe(where, "point_ref", py::reprStr(s.point_ref)));
  if (!choiceOk("off_frame", s.off_frame)) return invalid(mustBe(where, "off_frame", py::reprStr(s.off_frame)));
  if (intBad("repeat", s.repeat)) return invalid(mustBe(where, "repeat", std::to_string(s.repeat)));
  if (intBad("var_index", s.var_index)) return invalid(mustBe(where, "var_index", std::to_string(s.var_index)));
  if (!choiceOk("var_op", s.var_op)) return invalid(mustBe(where, "var_op", py::reprStr(s.var_op)));
  if (intBad("var_value", s.var_value)) return invalid(mustBe(where, "var_value", std::to_string(s.var_value)));
  if (!choiceOk("if_src", s.if_src)) return invalid(mustBe(where, "if_src", py::reprStr(s.if_src)));
  if (!choiceOk("cmp_op", s.cmp_op)) return invalid(mustBe(where, "cmp_op", py::reprStr(s.cmp_op)));

  if (const std::string why = checkExtraJson(s.extra_json); !why.empty())
    return invalid(where + ": the unknown fields kept with this step (extra) " + why);

  if ((s.type == StepType::MoveJ || s.type == StepType::Home) && s.point_ref.empty()) {
    const std::string why = jointLimitProblem(s.joints_rad);
    if (!why.empty()) return invalid(where + ": field 'joints': " + why);
  }
  return Status::Ok();
}

Result<ParsedPoints> parsePoints(const nlohmann::json& data) {
  try {
    const auto list = data.is_object() ? data.find("points") : data.end();
    if (!data.is_object() || list == data.end() || !list->is_array())
      return invalid("top level must be an object with a 'points' list");
    ParsedPoints out;
    out.points.reserve(list->size());
    std::set<std::string> seen;
    size_t n = 0;
    for (const auto& d : *list) {
      ++n;
      const std::string num = std::to_string(n);
      if (!d.is_object()) return invalid("point " + num + ": not an object");
      const auto name_it = d.find("name");
      if (name_it == d.end() || !textOk(*name_it) ||
          py::strip(name_it->get_ref<const std::string&>()).empty())
        return invalid("point " + num + ": field 'name' must be a non-empty text");
      const std::string& name = name_it->get_ref<const std::string&>();
      const std::string where = "point " + num + " ('" + name + "')";
      if (!seen.insert(name).second) return invalid(where + ": field 'name' is used twice");
      struct Wanted {
        const char* key;
        size_t count;
      };
      for (const Wanted& w : {Wanted{"joints", kNumJoints}, Wanted{"pos", 3}, Wanted{"euler", 3}}) {
        const auto it = d.find(w.key);
        if (it == d.end() || !numList(*it, w.count))
          return invalid(where + ": field '" + w.key + "' must be " + std::to_string(w.count) + " finite numbers");
      }
      const auto kind_it = d.find("kind");
      if (kind_it != d.end() && !textOk(*kind_it)) return invalid(where + ": field 'kind' must be a text");

      Point p;
      p.name = name;
      readNumbers(d["joints"], p.joints_rad);
      readNumbers(d["pos"], p.pos_m);
      readNumbers(d["euler"], p.euler_rad);
      if (kind_it != d.end()) p.kind = kind_it->get<std::string>();
      // outside the limits is not an error: the point may have been taught
      // past a soft limit - a move to it is refused when it is requested
      const std::string why = jointLimitProblem(p.joints_rad);
      if (!why.empty()) out.notes.push_back(where + ": " + why);
      out.points.push_back(std::move(p));
    }
    return out;
  } catch (const std::exception& ex) {
    return invalid(std::string("points data cannot be read (") + ex.what() + ")");
  }
}

Result<VarValues> parseVariables(const nlohmann::json& data) {
  try {
    const nlohmann::json* vals = nullptr;
    if (data.is_object()) {
      const auto it = data.find("values");
      if (it != data.end()) vals = &*it;
    } else {
      vals = &data;
    }
    if (vals == nullptr || !vals->is_array()) return invalid("top level must be an object with a 'values' list");
    if (vals->size() > static_cast<size_t>(kVarCount))
      return invalid("'values' has " + std::to_string(vals->size()) + " entries, at most " +
                     std::to_string(kVarCount) + " (D0-D" + std::to_string(kVarCount - 1) + ") are allowed");
    VarValues out{};
    size_t i = 0;
    for (const auto& v : *vals) {
      if (!intIn(v, kVarMin, kVarMax))
        return invalid("value " + std::to_string(i) + " (D" + std::to_string(i) + ") = " + py::repr(v) +
                       " is not a whole number in " + std::to_string(kVarMin) + ".." + std::to_string(kVarMax));
      out[i] = v.get<int>();
      ++i;
    }
    return out;
  } catch (const std::exception& ex) {
    return invalid(std::string("variables data cannot be read (") + ex.what() + ")");
  }
}

}  // namespace rmc::store
