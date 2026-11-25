// FROZEN SKELETON STUB of store/json_file.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_store_stub, which is linked AFTER the
// real library rmc_store: the linker takes this file only while NOTHING in
// src/store/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/store/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/store/json_file.hpp"

namespace rmc::store {

nlohmann::json stepToFileJson(const Step&) { return nlohmann::json::object(); }
nlohmann::json programToFileJson(const Program&) { return nlohmann::json::object(); }
nlohmann::json pointToFileJson(const Point&) { return nlohmann::json::object(); }
nlohmann::json pointsToFileJson(const std::vector<Point>&) { return nlohmann::json::object(); }
nlohmann::json variablesToFileJson(const VarValues&) { return nlohmann::json::object(); }

}  // namespace rmc::store
