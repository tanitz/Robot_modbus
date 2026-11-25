// FROZEN SKELETON STUB of app/config.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_app_stub, which is linked AFTER the
// real library rmc_app: the linker takes this file only while NOTHING in
// src/app/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/app/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/command_table.hpp"
#include "robot_mitsu_core/app/config.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::app {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("app::") + what + ": not implemented"); }
}  // namespace

CoreConfig defaultConfig() { return CoreConfig{}; }
Result<CoreConfig> loadConfigFile(const std::string&) { return ni("loadConfigFile"); }
Result<CoreConfig> parseConfig(const std::string&) { return ni("parseConfig"); }
nlohmann::json configToJson(const CoreConfig&) { return nlohmann::json::object(); }
Status resolveConfig(CoreConfig&) { return ni("resolveConfig"); }
Result<CliOptions> parseCli(const std::vector<std::string>&) { return ni("parseCli"); }
Status applyCli(CoreConfig&, const CliOptions&) { return ni("applyCli"); }
RuntimeSettings runtimeSettingsOf(const CoreConfig&) { return {}; }
void applyRuntimeSettings(CoreConfig&, const RuntimeSettings&) {}
Status loadRuntimeSettings(CoreConfig&) { return ni("loadRuntimeSettings"); }
Status saveRuntimeSettings(const CoreConfig&) { return ni("saveRuntimeSettings"); }
Status patchRuntimeSettings(RuntimeSettings&, const nlohmann::json&) { return ni("patchRuntimeSettings"); }
nlohmann::json runtimeSettingsToJson(const RuntimeSettings&) { return nlohmann::json::object(); }
plc::PlcConfig plcConfigOf(const CoreConfig&) { return {}; }
motion::JogOptions jogOptionsOf(const CoreConfig&) { return {}; }
motion::LadderOptions ladderOptionsOf(const CoreConfig&) { return {}; }
motion::PlannerTimeouts plannerTimeoutsOf(const CoreConfig&) { return {}; }
server::SessionConfig sessionConfigOf(const CoreConfig&) { return {}; }
server::ServerConfig serverConfigOf(const CoreConfig&) { return {}; }
std::string uiBuildId(const std::string&) { return ""; }

}  // namespace rmc::app
