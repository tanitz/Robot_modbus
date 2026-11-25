// FROZEN SKELETON STUB of store/fs_util.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_store_stub, which is linked AFTER the
// real library rmc_store: the linker takes this file only while NOTHING in
// src/store/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/store/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"

namespace rmc::store {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("store::") + what + ": not implemented"); }
}  // namespace

Result<nlohmann::json> loadJsonStrict(const std::string&) { return ni("loadJsonStrict"); }
Status atomicWriteJson(const std::string&, const nlohmann::json&) { return ni("atomicWriteJson"); }
std::string backupCorrupt(const std::string&) { return ""; }
std::string corruptFileWarning(const std::string&, const std::string& why, const std::string& what_now) {
  return why + "\n" + what_now;
}

}  // namespace rmc::store
