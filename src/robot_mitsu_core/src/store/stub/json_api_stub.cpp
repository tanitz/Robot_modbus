// FROZEN SKELETON STUB of store/json_api.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_store_stub, which is linked AFTER the
// real library rmc_store: the linker takes this file only while NOTHING in
// src/store/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/store/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/json_api.hpp"

namespace rmc::store {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("store::") + what + ": not implemented"); }
}  // namespace

nlohmann::json stepToApiJson(const Step&) { return nlohmann::json::object(); }
Result<Step> stepFromApiJson(const nlohmann::json&) { return ni("stepFromApiJson"); }
Result<Step> stepUpdateFromApiJson(const Step&, const nlohmann::json&, bool) { return ni("stepUpdateFromApiJson"); }
nlohmann::json programToApiJson(const Program&) { return nlohmann::json::object(); }
Result<Program> programFromApiJson(const nlohmann::json&) { return ni("programFromApiJson"); }
nlohmann::json pointToApiJson(const Point&) { return nlohmann::json::object(); }
Result<Point> pointFromApiJson(const nlohmann::json&) { return ni("pointFromApiJson"); }
std::string stepSummary(const Step&) { return ""; }

}  // namespace rmc::store
