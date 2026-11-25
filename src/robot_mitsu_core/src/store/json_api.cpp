// store/json_api.hpp - struct <-> API-format JSON. THE ONLY PLACE where
// program / point data changes units between the files (rad, m) and the
// network API (deg, mm). Also the step summary (ProgramPanel._data_str).
#include "robot_mitsu_core/store/json_api.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <string_view>
#include <utility>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/store/py_compat.hpp"
#include "robot_mitsu_core/store/validate.hpp"

namespace rmc::store {

namespace {

using nlohmann::json;

constexpr double kDegPerRad = kRadToDeg;  // API angle = file angle * kDegPerRad
constexpr double kMmPerM = 1000.0;        // API length = file length * kMmPerM

Status badArgs(std::string message) { return Status::Error(err::kBadArgs, std::move(message)); }

// ---- unit conversion ------------------------------------------------------------
/// A file may hold any finite number (the old GUI accepts 1e308 m as a
/// position); times 1000 or 180/pi that leaves the range of a double. The
/// API never carries a non-finite number (it would go out as JSON null): such
/// a value is sent as the largest finite one. fromApi() gives the field its
/// file value back when the client returns it unchanged.
double toApi(double file_value, double factor) {
  const double v = file_value * factor;
  if (std::isfinite(v) || !std::isfinite(file_value)) return v;
  return std::copysign(std::numeric_limits<double>::max(), v);
}

/// The file value for an API value: the exact inverse of toApi where one
/// exists. `base` is the value the field had before (nullptr = none): when
/// the client sends back exactly what toApi(*base) gave, the field keeps its
/// bits - an untouched field never drifts through an update.
double fromApi(double api_value, double factor, const double* base) {
  if (base != nullptr && toApi(*base, factor) == api_value) return *base;
  const double r = api_value / factor;
  if (toApi(r, factor) == api_value) return r;
  // division and multiplication each round once: look one step to either side
  // for the value that converts back exactly, so that the client reads back
  // what it wrote
  const double up = std::nextafter(r, std::numeric_limits<double>::infinity());
  if (toApi(up, factor) == api_value) return up;
  const double down = std::nextafter(r, -std::numeric_limits<double>::infinity());
  if (toApi(down, factor) == api_value) return down;
  return r;
}

template <size_t N>
json listToApi(const std::array<double, N>& values, double factor) {
  json out = json::array();
  for (double v : values) out.push_back(toApi(v, factor));
  return out;
}

// ---- reading API values ---------------------------------------------------------
bool isFiniteNumber(const json& v) {
  if (v.is_number_float()) return std::isfinite(v.get<double>());
  return v.is_number_integer();
}

bool isWholeIn(const json& v, long long lo, long long hi) {
  if (v.is_number_unsigned()) {
    const uint64_t u = v.get<uint64_t>();
    return hi >= 0 && u <= static_cast<uint64_t>(hi) && (lo <= 0 || u >= static_cast<uint64_t>(lo));
  }
  if (v.is_number_integer()) {
    const int64_t i = v.get<int64_t>();
    return lo <= i && i <= hi;
  }
  return false;
}

std::string mustBe(const char* key, const std::string& want, const json& got) {
  return std::string("field '") + key + "' must be " + want + ", not " + py::repr(got);
}

template <size_t N>
Status readList(const json& a, const char* key, const char* unit, double factor, std::array<double, N>& field,
                const std::array<double, N>* base) {
  const auto it = a.find(key);
  if (it == a.end()) return Status::Ok();
  bool ok = it->is_array() && it->size() == N;
  if (ok)
    for (const auto& x : *it) ok = ok && isFiniteNumber(x);
  if (!ok) return badArgs(mustBe(key, std::to_string(N) + " finite numbers (" + unit + ")", *it));
  for (size_t i = 0; i < N; ++i) {
    const double v = fromApi((*it)[i].get<double>(), factor, base != nullptr ? &(*base)[i] : nullptr);
    if (!std::isfinite(v)) return badArgs(mustBe(key, std::to_string(N) + " finite numbers (" + unit + ")", *it));
    field[i] = v;
  }
  return Status::Ok();
}

Status readInt(const json& a, const char* key, long long lo, long long hi, int& field) {
  const auto it = a.find(key);
  if (it == a.end()) return Status::Ok();
  if (!isWholeIn(*it, lo, hi))
    return badArgs(mustBe(key, "a whole number " + std::to_string(lo) + ".." + std::to_string(hi), *it));
  field = it->get<int>();
  return Status::Ok();
}

Status readText(const json& a, const char* key, std::string& field) {
  const auto it = a.find(key);
  if (it == a.end()) return Status::Ok();
  if (!it->is_string() || !py::isValidUtf8(it->get_ref<const std::string&>()))
    return badArgs(mustBe(key, "a text", *it));
  field = it->get<std::string>();
  return Status::Ok();
}

template <size_t N>
Status readChoice(const json& a, const char* key, const std::array<const char*, N>& choices, const char* want,
                  std::string& field) {
  const auto it = a.find(key);
  if (it == a.end()) return Status::Ok();
  bool ok = false;
  if (it->is_string())
    for (const char* c : choices) ok = ok || it->get_ref<const std::string&>() == c;
  if (!ok) return badArgs(mustBe(key, want, *it));
  field = it->get<std::string>();
  return Status::Ok();
}

constexpr std::array<const char*, 2> kOffFrames{"world", "tool"};
constexpr std::array<const char*, 2> kIfSources{"input", "var"};

/// Every key a client may send in a step object. `summary` and `extra` are
/// read-only: accepted and ignored.
constexpr std::array<const char*, 25> kApiStepKeys{
    "type", "name", "joints_deg", "pos_mm", "rpy_deg", "speed_pct", "delay_ms", "target", "io_index",
    "io_state", "timeout_ms", "offset_mm", "bend_angle_deg", "point_ref", "off_pos_mm", "off_rot_deg",
    "off_frame", "repeat", "var_index", "var_op", "var_value", "if_src", "cmp_op", "summary", "extra"};

/// File key -> API key, for a message of validateStep.
constexpr std::array<std::pair<const char*, const char*>, 8> kFileToApiKey{{
    {"joints", "joints_deg"},
    {"pos", "pos_mm"},
    {"euler", "rpy_deg"},
    {"speed", "speed_pct"},
    {"offset", "offset_mm"},
    {"bend_angle", "bend_angle_deg"},
    {"off_pos", "off_pos_mm"},
    {"off_rot", "off_rot_deg"},
}};

/// "step: field 'joints': J3 target ..." -> "field 'joints_deg': J3 target ..."
std::string toApiMessage(std::string message) {
  constexpr std::string_view kPrefix = "step: ";
  if (message.compare(0, kPrefix.size(), kPrefix) == 0) message.erase(0, kPrefix.size());
  for (const auto& [file_key, api_key] : kFileToApiKey) {
    const std::string needle = std::string("field '") + file_key + "'";
    const size_t at = message.find(needle);
    if (at != std::string::npos) {
      message.replace(at, needle.size(), std::string("field '") + api_key + "'");
      break;
    }
  }
  return message;
}

/// Apply the keys of `a` to `s`. `base` (may be null) is the row the values
/// are compared with for the bit-exact echo (see fromApi).
Status applyApiStep(const json& a, bool type_required, const Step* base, Step& s) {
  if (!a.is_object()) return badArgs("a step must be an object, not " + py::repr(a));
  for (auto it = a.begin(); it != a.end(); ++it) {
    bool known = false;
    for (const char* key : kApiStepKeys) known = known || it.key() == key;
    if (!known) return badArgs("unknown field " + py::reprStr(it.key()) + " in a step");
  }
  const auto type_it = a.find("type");
  if (type_it == a.end()) {
    if (type_required) return badArgs("field 'type' is missing");
  } else {
    std::optional<StepType> type;
    if (type_it->is_string()) type = stepTypeFromName(type_it->get_ref<const std::string&>());
    if (!type) return badArgs("field 'type' = " + py::repr(*type_it) + " is not a known step type");
    s.type = *type;
  }
  Status st = readText(a, "name", s.name);
  if (st.ok()) st = readList(a, "joints_deg", "deg", kDegPerRad, s.joints_rad, base ? &base->joints_rad : nullptr);
  if (st.ok()) st = readList(a, "pos_mm", "mm", kMmPerM, s.pos_m, base ? &base->pos_m : nullptr);
  if (st.ok()) st = readList(a, "rpy_deg", "deg", kDegPerRad, s.euler_rad, base ? &base->euler_rad : nullptr);
  if (st.ok()) st = readInt(a, "speed_pct", 1, 100, s.speed_pct);
  if (st.ok()) st = readInt(a, "delay_ms", 0, kMaxMs, s.delay_ms);
  if (st.ok()) st = readText(a, "target", s.target);
  if (st.ok()) st = readInt(a, "io_index", 0, 15, s.io_index);
  if (st.ok()) {
    const auto it = a.find("io_state");
    if (it != a.end()) {
      if (!it->is_boolean()) return badArgs(mustBe("io_state", "true or false", *it));
      s.io_state = it->get<bool>();
    }
  }
  if (st.ok()) st = readInt(a, "timeout_ms", 0, kMaxMs, s.timeout_ms);
  if (st.ok()) st = readList(a, "offset_mm", "mm", kMmPerM, s.offset_m, base ? &base->offset_m : nullptr);
  if (st.ok()) {
    const auto it = a.find("bend_angle_deg");
    if (it != a.end()) {
      if (!isFiniteNumber(*it) || std::fabs(it->get<double>()) > 360.0)
        return badArgs(mustBe("bend_angle_deg", "a finite number within +-360 (deg)", *it));
      double v = fromApi(it->get<double>(), kDegPerRad, base ? &base->bend_angle_rad : nullptr);
      // +-360 deg is +-2*pi: never let the last bit of the division push it over
      if (v > kBendAngleMaxRad) v = kBendAngleMaxRad;
      if (v < -kBendAngleMaxRad) v = -kBendAngleMaxRad;
      s.bend_angle_rad = v;
    }
  }
  if (st.ok()) st = readText(a, "point_ref", s.point_ref);
  if (st.ok()) st = readList(a, "off_pos_mm", "mm", kMmPerM, s.off_pos_m, base ? &base->off_pos_m : nullptr);
  if (st.ok()) st = readList(a, "off_rot_deg", "deg", kDegPerRad, s.off_rot_rad, base ? &base->off_rot_rad : nullptr);
  if (st.ok()) st = readChoice(a, "off_frame", kOffFrames, "'world' or 'tool'", s.off_frame);
  if (st.ok()) st = readInt(a, "repeat", 1, kRepeatMax, s.repeat);
  if (st.ok()) st = readInt(a, "var_index", 0, kVarCount - 1, s.var_index);
  if (st.ok()) st = readChoice(a, "var_op", kVarOps, "one of = += -=", s.var_op);
  if (st.ok()) st = readInt(a, "var_value", kVarMin, kVarMax, s.var_value);
  if (st.ok()) st = readChoice(a, "if_src", kIfSources, "'input' or 'var'", s.if_src);
  if (st.ok()) st = readChoice(a, "cmp_op", kCmpOps, "one of > < >= <= == !=", s.cmp_op);
  return st;
}

/// The whole-step validation of the file loader, reported with API key names.
Status validateForApi(const Step& s) {
  const Status st = validateStep(s, "step");
  if (st.ok()) return st;
  return badArgs(toApiMessage(st.message));
}

std::string stepWhere(size_t number, const json& api_step) {
  std::string where = "step " + std::to_string(number);
  if (api_step.is_object()) {
    const auto type_it = api_step.find("type");
    const auto name_it = api_step.find("name");
    if (type_it != api_step.end() && type_it->is_string())
      where += " (" + type_it->get_ref<const std::string&>() + " " +
               (name_it != api_step.end() ? py::repr(*name_it, 80) : std::string("''")) + ")";
  }
  return where;
}

// ---- summary ------------------------------------------------------------------------
#if defined(__GNUC__)
__attribute__((format(printf, 1, 2)))
#endif
std::string fmt(const char* format, ...) {
  char buf[256];
  va_list args;
  va_start(args, format);
  const int n = std::vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);
  if (n < 0) return "";
  return std::string(buf, std::min(static_cast<size_t>(n), sizeof(buf) - 1));
}

std::string varName(int index) {  // ProgramPanel._var_name
  return (index >= 0 && index < kVarCount) ? "D" + std::to_string(index) : "D?" + std::to_string(index);
}

std::string offsetSummary(const Step& s) {  // ProgramPanel._off_str
  bool any = false;
  for (double v : s.off_pos_m) any = any || v != 0.0;
  for (double v : s.off_rot_rad) any = any || v != 0.0;
  if (!any) return "";
  static const char* const kPos[3] = {"X", "Y", "Z"};
  static const char* const kRot[3] = {"Rx", "Ry", "Rz"};
  std::string parts;
  for (int i = 0; i < 3; ++i)
    if (std::fabs(s.off_pos_m[i]) > 1e-9) {
      if (!parts.empty()) parts += " ";
      parts += kPos[i] + fmt("%+.0f", s.off_pos_m[i] * kMmPerM);
    }
  for (int i = 0; i < 3; ++i)
    if (std::fabs(s.off_rot_rad[i]) > 1e-9) {
      if (!parts.empty()) parts += " ";
      parts += kRot[i] + fmt("%+.0f", s.off_rot_rad[i] * kDegPerRad) + "°";
    }
  return "  +off[" + s.off_frame + "] " + parts;
}

const char* onOff(bool state) { return state ? "ON" : "OFF"; }

}  // namespace

nlohmann::json stepToApiJson(const Step& s) {
  json a = json::object();
  const int type_index = static_cast<int>(s.type);
  a["type"] = (type_index >= 0 && type_index < static_cast<int>(kStepTypeNames.size()))
                  ? std::string(kStepTypeNames[static_cast<size_t>(type_index)])
                  : "INVALID(" + std::to_string(type_index) + ")";
  a["name"] = s.name;
  a["joints_deg"] = listToApi(s.joints_rad, kDegPerRad);
  a["pos_mm"] = listToApi(s.pos_m, kMmPerM);
  a["rpy_deg"] = listToApi(s.euler_rad, kDegPerRad);
  a["speed_pct"] = s.speed_pct;
  a["delay_ms"] = s.delay_ms;
  a["target"] = s.target;
  a["io_index"] = s.io_index;
  a["io_state"] = s.io_state;
  a["timeout_ms"] = s.timeout_ms;
  a["offset_mm"] = listToApi(s.offset_m, kMmPerM);
  a["bend_angle_deg"] = toApi(s.bend_angle_rad, kDegPerRad);
  a["point_ref"] = s.point_ref;
  a["off_pos_mm"] = listToApi(s.off_pos_m, kMmPerM);
  a["off_rot_deg"] = listToApi(s.off_rot_rad, kDegPerRad);
  a["off_frame"] = s.off_frame;
  a["repeat"] = s.repeat;
  a["var_index"] = s.var_index;
  a["var_op"] = s.var_op;
  a["var_value"] = s.var_value;
  a["if_src"] = s.if_src;
  a["cmp_op"] = s.cmp_op;
  json extra = json::object();
  if (!s.extra_json.empty() && checkExtraJson(s.extra_json).empty()) {
    try {
      extra = json::parse(s.extra_json);
    } catch (const std::exception&) {
      extra = json::object();  // checkExtraJson accepted it: std::bad_alloc only
    }
  }
  a["extra"] = std::move(extra);
  return a;
}

Result<Step> stepFromApiJson(const nlohmann::json& api_step) {
  try {
    Step s;
    if (Status st = applyApiStep(api_step, true, nullptr, s); !st.ok()) return st;
    if (Status st = validateForApi(s); !st.ok()) return st;
    return s;
  } catch (const std::exception& ex) {
    return badArgs(std::string("the step cannot be read (") + ex.what() + ")");
  }
}

Result<Step> stepUpdateFromApiJson(const Step& base, const nlohmann::json& api_step, bool merge) {
  try {
    Step s;
    if (merge) s = base;  // only the keys that are present change
    s.extra_json.clear();
    if (Status st = applyApiStep(api_step, !merge, &base, s); !st.ok()) return st;
    s.extra_json = base.extra_json;  // unknown file fields stay with their row
    if (Status st = validateForApi(s); !st.ok()) return st;
    return s;
  } catch (const std::exception& ex) {
    return badArgs(std::string("the step cannot be read (") + ex.what() + ")");
  }
}

nlohmann::json programToApiJson(const Program& program) {
  json out = json::object();
  out["name"] = program.name;
  json steps = json::array();
  for (const Step& s : program.steps) {
    json a = stepToApiJson(s);
    a["summary"] = stepSummary(s);
    steps.push_back(std::move(a));
  }
  out["steps"] = std::move(steps);
  json warnings = json::array();
  for (const std::string& w : program.warnings) warnings.push_back(w);
  out["warnings"] = std::move(warnings);
  return out;
}

Result<Program> programFromApiJson(const nlohmann::json& api_program) {
  try {
    if (!api_program.is_object()) return badArgs("a program must be an object with a 'steps' list");
    for (auto it = api_program.begin(); it != api_program.end(); ++it) {
      const std::string& key = it.key();
      // rev / dirty / warnings: what program.get sends, read-only
      if (key != "name" && key != "steps" && key != "warnings" && key != "rev" && key != "dirty")
        return badArgs("unknown field " + py::reprStr(key) + " in a program");
    }
    const auto steps_it = api_program.find("steps");
    if (steps_it == api_program.end() || !steps_it->is_array())
      return badArgs("a program must be an object with a 'steps' list");
    Program program;
    const auto name_it = api_program.find("name");
    if (name_it != api_program.end()) {
      if (!name_it->is_string()) return badArgs(mustBe("name", "a text", *name_it));
      program.name = name_it->get<std::string>();
      if (!program.name.empty())
        if (Status st = checkProgramName(program.name); !st.ok()) return st;
    }
    program.steps.reserve(steps_it->size());
    size_t n = 0;
    for (const auto& api_step : *steps_it) {
      ++n;
      Result<Step> step = stepFromApiJson(api_step);
      if (!step.ok()) return badArgs(stepWhere(n, api_step) + ": " + step.message());
      program.steps.push_back(std::move(step).value());
    }
    return program;
  } catch (const std::exception& ex) {
    return badArgs(std::string("the program cannot be read (") + ex.what() + ")");
  }
}

nlohmann::json pointToApiJson(const Point& p) {
  json a = json::object();
  a["name"] = p.name;
  a["joints_deg"] = listToApi(p.joints_rad, kDegPerRad);
  a["pos_mm"] = listToApi(p.pos_m, kMmPerM);
  a["rpy_deg"] = listToApi(p.euler_rad, kDegPerRad);
  a["kind"] = p.kind;
  return a;
}

Result<Point> pointFromApiJson(const nlohmann::json& a) {
  try {
    if (!a.is_object()) return badArgs("a point must be an object, not " + py::repr(a));
    for (auto it = a.begin(); it != a.end(); ++it) {
      const std::string& key = it.key();
      if (key != "name" && key != "joints_deg" && key != "pos_mm" && key != "rpy_deg" && key != "kind")
        return badArgs("unknown field " + py::reprStr(key) + " in a point");
    }
    for (const char* key : {"name", "joints_deg", "pos_mm", "rpy_deg"})
      if (!a.contains(key)) return badArgs(std::string("field '") + key + "' is missing");
    Point p;
    if (Status st = readText(a, "name", p.name); !st.ok()) return st;
    if (Status st = checkPointName(p.name); !st.ok()) return st;
    if (Status st = readList<kNumJoints>(a, "joints_deg", "deg", kDegPerRad, p.joints_rad, nullptr); !st.ok())
      return st;
    if (Status st = readList<3>(a, "pos_mm", "mm", kMmPerM, p.pos_m, nullptr); !st.ok()) return st;
    if (Status st = readList<3>(a, "rpy_deg", "deg", kDegPerRad, p.euler_rad, nullptr); !st.ok()) return st;
    const auto kind_it = a.find("kind");
    if (kind_it != a.end()) {
      const bool known_kind = kind_it->is_string() && (kind_it->get_ref<const std::string&>().empty() ||
                                                        kind_it->get_ref<const std::string&>() == kDieKind);
      if (!known_kind)
        return badArgs(mustBe("kind", "\"\" or \"die\"", *kind_it));
      p.kind = kind_it->get<std::string>();
    }
    return p;
  } catch (const std::exception& ex) {
    return badArgs(std::string("the point cannot be read (") + ex.what() + ")");
  }
}

std::string stepSummary(const Step& s) {
  switch (s.type) {
    case StepType::MoveJ:
    case StepType::Home: {
      if (!s.point_ref.empty()) return "→ " + s.point_ref;
      std::string out;
      for (int i = 0; i < kNumJoints; ++i) {
        if (i != 0) out += "  ";
        out += fmt("J%d:%+.1f", i + 1, s.joints_rad[i] * kDegPerRad);
      }
      return out;
    }
    case StepType::MoveL: {
      const std::string base =
          !s.point_ref.empty()
              ? "→ " + s.point_ref
              : fmt("X:%.1f Y:%.1f Z:%.1f mm  Rx:%.1f° Ry:%.1f° Rz:%.1f°", s.pos_m[0] * kMmPerM,
                    s.pos_m[1] * kMmPerM, s.pos_m[2] * kMmPerM, s.euler_rad[0] * kDegPerRad,
                    s.euler_rad[1] * kDegPerRad, s.euler_rad[2] * kDegPerRad);
      return base + offsetSummary(s);
    }
    case StepType::Bend:
      if (!s.point_ref.empty()) return "⌖ " + s.point_ref + fmt("  ∠%+.1f°", s.bend_angle_rad * kDegPerRad);
      return fmt("die off X:%.0f Y:%.0f Z:%.0f mm  ∠%+.1f°", s.offset_m[0] * kMmPerM, s.offset_m[1] * kMmPerM,
                 s.offset_m[2] * kMmPerM, s.bend_angle_rad * kDegPerRad);
    case StepType::Delay:
      return std::to_string(s.delay_ms) + " ms";
    case StepType::Comment:
      return "// " + s.name;
    case StepType::Label:
      return "label: " + s.target;
    case StepType::Jump:
      return "jump → " + s.target;
    case StepType::If:
      if (s.if_src == "var")
        return "IF " + varName(s.var_index) + " " + s.cmp_op + " " + std::to_string(s.var_value) + " → jump " +
               s.target;
      return "IF X" + std::to_string(s.io_index) + "=" + onOff(s.io_state) + " → jump " + s.target;
    case StepType::SetVar:
      return varName(s.var_index) + " " + s.var_op + " " + std::to_string(s.var_value);
    case StepType::SetOut:
      return "SET Y" + std::to_string(s.io_index) + " = " + onOff(s.io_state);
    case StepType::WaitIn:
      return "WAIT X" + std::to_string(s.io_index) + "=" + onOff(s.io_state) + " (≤" +
             std::to_string(s.timeout_ms) + " ms)";
    case StepType::Call: {
      if (s.target.empty()) return "call → (no program selected)";
      return "call → " + s.target + (s.repeat > 1 ? "  ×" + std::to_string(s.repeat) : std::string());
    }
  }
  return "";
}

}  // namespace rmc::store
