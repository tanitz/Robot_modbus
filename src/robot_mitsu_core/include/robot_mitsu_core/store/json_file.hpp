// robot_mitsu_core/store/json_file.hpp
//
// Struct -> FILE-format JSON (file units, Python key names). The inverse
// direction is the validators in validate.hpp. Pure functions.
// Ports ProgramStep.to_dict, GlobalPoint.to_dict and the save() bodies.
#pragma once

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/store/types.hpp"

namespace rmc::store {

/// All 23 keys of ProgramStep.to_dict, in that order; ints as JSON integers,
/// floats as JSON numbers with a fraction or exponent ("0.0"). The keys of
/// Step::extra_json follow, in their stored order (a key that collides with a
/// known one is dropped - the known field wins).
nlohmann::json stepToFileJson(const Step& step);
/// {"version": max(program.version, 21), "steps": [...]} followed by the keys
/// of Program::extra_json.
nlohmann::json programToFileJson(const Program& program);
/// {"name","joints","pos","euler","kind"}.
nlohmann::json pointToFileJson(const Point& point);
/// {"version": 1, "points": [...]}.
nlohmann::json pointsToFileJson(const std::vector<Point>& points);
/// {"version": 1, "values": [16 ints]}.
nlohmann::json variablesToFileJson(const VarValues& values);

// ---- additions of the store implementer (nothing above was changed) -----------
//
// KEY ORDER. nlohmann::json keeps object keys SORTED, so the functions above
// cannot deliver "in that order": their result holds the right keys and
// values, alphabetically. The *Ordered variants below return the same
// documents in the Python key order (ProgramStep.to_dict / GlobalPoint
// .to_dict / the save() bodies; extras after the known keys in their stored
// order). The stores write these with atomicWriteJsonOrdered, which makes a
// file saved by the core byte-identical to the one the old GUI would write.
//
// A Step::extra_json / Program::extra_json that is not the text of ONE JSON
// object is left out here (these functions cannot fail); validateStep() and
// ProgramStore::save() refuse such a step before anything is written. A
// StepType outside the enum is written as "INVALID(<n>)", which the
// validator refuses as well.
nlohmann::ordered_json stepToFileJsonOrdered(const Step& step);
nlohmann::ordered_json programToFileJsonOrdered(const Program& program);
nlohmann::ordered_json pointToFileJsonOrdered(const Point& point);
nlohmann::ordered_json pointsToFileJsonOrdered(const std::vector<Point>& points);
nlohmann::ordered_json variablesToFileJsonOrdered(const VarValues& values);

}  // namespace rmc::store
