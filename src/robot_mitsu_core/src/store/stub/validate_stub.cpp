// FROZEN SKELETON STUB of store/validate.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_store_stub, which is linked AFTER the
// real library rmc_store: the linker takes this file only while NOTHING in
// src/store/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/store/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/validate.hpp"

namespace rmc::store {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("store::") + what + ": not implemented"); }
}  // namespace

Status checkProgramName(const std::string&) { return ni("checkProgramName"); }
Status checkPointName(const std::string&) { return ni("checkPointName"); }
Result<ParsedProgram> parseProgram(const nlohmann::json&) { return ni("parseProgram"); }
Status validateStep(const Step&, const std::string&) { return ni("validateStep"); }
Result<ParsedPoints> parsePoints(const nlohmann::json&) { return ni("parsePoints"); }
Result<VarValues> parseVariables(const nlohmann::json&) { return ni("parseVariables"); }

}  // namespace rmc::store
