// store/json_file.hpp - struct -> FILE-format JSON (file units, Python key
// names and key order). Ports ProgramStep.to_dict, GlobalPoint.to_dict and
// the save() bodies of the reference.
#include "robot_mitsu_core/store/json_file.hpp"

#include <algorithm>
#include <string>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/store/validate.hpp"

namespace rmc::store {

namespace {

using OJson = nlohmann::ordered_json;

template <size_t N>
OJson numbers(const std::array<double, N>& values) {
  OJson list = OJson::array();
  for (double v : values) list.push_back(v);  // number_float: written with a fraction or an exponent
  return list;
}

std::string typeNameSafe(StepType type) {
  const int index = static_cast<int>(type);
  if (index < 0 || index >= static_cast<int>(kStepTypeNames.size()))
    return "INVALID(" + std::to_string(index) + ")";  // refused by the validator, never written
  return kStepTypeNames[static_cast<size_t>(index)];
}

/// Append the keys of `extra_json` that `doc` does not have yet, in their
/// stored order. A text that is not ONE JSON object is left out (see the
/// header: validateStep / ProgramStore::save refuse it).
void appendExtras(OJson& doc, const std::string& extra_json) {
  if (extra_json.empty() || !checkExtraJson(extra_json).empty()) return;
  try {
    OJson extra = OJson::parse(extra_json);
    for (auto it = extra.begin(); it != extra.end(); ++it)
      if (!doc.contains(it.key())) doc[it.key()] = std::move(it.value());  // a known field wins
  } catch (const std::exception&) {
    // checkExtraJson accepted the text, so this is std::bad_alloc only; the
    // extras are then missing from `doc` and the save validation notices
    // nothing - but there is no memory left to write a file with either.
  }
}

}  // namespace

nlohmann::ordered_json stepToFileJsonOrdered(const Step& s) {
  OJson d = OJson::object();
  d["type"] = typeNameSafe(s.type);
  d["name"] = s.name;
  d["joints"] = numbers(s.joints_rad);
  d["pos"] = numbers(s.pos_m);
  d["euler"] = numbers(s.euler_rad);
  d["speed"] = s.speed_pct;
  d["delay_ms"] = s.delay_ms;
  d["target"] = s.target;
  d["io_index"] = s.io_index;
  d["io_state"] = s.io_state;
  d["timeout_ms"] = s.timeout_ms;
  d["offset"] = numbers(s.offset_m);
  d["bend_angle"] = s.bend_angle_rad;
  d["point_ref"] = s.point_ref;
  d["off_pos"] = numbers(s.off_pos_m);
  d["off_rot"] = numbers(s.off_rot_rad);
  d["off_frame"] = s.off_frame;
  d["repeat"] = s.repeat;
  d["var_index"] = s.var_index;
  d["var_op"] = s.var_op;
  d["var_value"] = s.var_value;
  d["if_src"] = s.if_src;
  d["cmp_op"] = s.cmp_op;
  appendExtras(d, s.extra_json);
  return d;
}

nlohmann::ordered_json programToFileJsonOrdered(const Program& program) {
  OJson doc = OJson::object();
  doc["version"] = std::max(program.version, kProgramFileVersion);
  OJson steps = OJson::array();
  for (const Step& s : program.steps) steps.push_back(stepToFileJsonOrdered(s));
  doc["steps"] = std::move(steps);
  appendExtras(doc, program.extra_json);
  return doc;
}

nlohmann::ordered_json pointToFileJsonOrdered(const Point& p) {
  OJson d = OJson::object();
  d["name"] = p.name;
  d["joints"] = numbers(p.joints_rad);
  d["pos"] = numbers(p.pos_m);
  d["euler"] = numbers(p.euler_rad);
  d["kind"] = p.kind;
  return d;
}

nlohmann::ordered_json pointsToFileJsonOrdered(const std::vector<Point>& points) {
  OJson doc = OJson::object();
  doc["version"] = kPointsFileVersion;
  OJson list = OJson::array();
  for (const Point& p : points) list.push_back(pointToFileJsonOrdered(p));
  doc["points"] = std::move(list);
  return doc;
}

nlohmann::ordered_json variablesToFileJsonOrdered(const VarValues& values) {
  OJson doc = OJson::object();
  doc["version"] = kVariablesFileVersion;
  OJson list = OJson::array();
  for (int v : values) list.push_back(v);
  doc["values"] = std::move(list);
  return doc;
}

// The nlohmann::json forms: the same documents, keys sorted by the container.
nlohmann::json stepToFileJson(const Step& step) { return nlohmann::json(stepToFileJsonOrdered(step)); }
nlohmann::json programToFileJson(const Program& program) { return nlohmann::json(programToFileJsonOrdered(program)); }
nlohmann::json pointToFileJson(const Point& point) { return nlohmann::json(pointToFileJsonOrdered(point)); }
nlohmann::json pointsToFileJson(const std::vector<Point>& points) {
  return nlohmann::json(pointsToFileJsonOrdered(points));
}
nlohmann::json variablesToFileJson(const VarValues& values) {
  return nlohmann::json(variablesToFileJsonOrdered(values));
}

}  // namespace rmc::store
