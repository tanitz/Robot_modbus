// FROZEN SKELETON STUB of app/state_frame.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_app_stub, which is linked AFTER the
// real library rmc_app: the linker takes this file only while NOTHING in
// src/app/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/app/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/state_frame.hpp"

namespace rmc::app {

nlohmann::json buildStateFrame(const StateFrameInput&) { return nlohmann::json::object(); }
nlohmann::json buildEventFrame(uint64_t, double, const Event&, const nlohmann::json*) {
  return nlohmann::json::object();
}
std::vector<std::string> faultReasonNames(uint32_t) { return {}; }

}  // namespace rmc::app
