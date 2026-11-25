// FROZEN SKELETON STUB of app/core_state.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_app_stub, which is linked AFTER the
// real library rmc_app: the linker takes this file only while NOTHING in
// src/app/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/app/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/app/core_state.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::app {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("app::") + what + ": not implemented"); }
}  // namespace

PlcView plcViewOf(const plc::StatusSnapshot&) { return {}; }
struct CoreStateMachine::Impl {};
CoreStateMachine::CoreStateMachine() : impl_(new Impl) {}
CoreStateMachine::~CoreStateMachine() = default;
CoreState CoreStateMachine::state() const { return CoreState::Disconnected; }
Activity CoreStateMachine::activity() const { return Activity::None; }
uint32_t CoreStateMachine::faultReasons() const { return 0; }
std::string CoreStateMachine::faultText() const { return ""; }
int32_t CoreStateMachine::faultAlarmCode() const { return 0; }
void CoreStateMachine::noteConnectRequested(double) {}
Transition CoreStateMachine::update(const PlcView&, double) { return {}; }
Status CoreStateMachine::begin(Activity) { return ni("CoreStateMachine::begin"); }
void CoreStateMachine::end(Activity) {}
void CoreStateMachine::setPaused(bool) {}
void CoreStateMachine::raiseInternalFault(const std::string&) {}
Status CoreStateMachine::reset(const PlcView&) { return ni("CoreStateMachine::reset"); }

}  // namespace rmc::app
