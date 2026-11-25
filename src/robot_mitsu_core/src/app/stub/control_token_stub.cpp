// FROZEN SKELETON STUB of app/control_token.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_app_stub, which is linked AFTER the
// real library rmc_app: the linker takes this file only while NOTHING in
// src/app/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/app/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/app/control_token.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::app {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("app::") + what + ": not implemented"); }
}  // namespace

struct ControlToken::Impl {};
ControlToken::ControlToken() : impl_(new Impl) {}
ControlToken::~ControlToken() = default;
TakeResult ControlToken::take(const server::ClientInfo&, bool) { return {ni("ControlToken::take"), std::nullopt}; }
Status ControlToken::release(const server::ClientInfo&) { return ni("ControlToken::release"); }
bool ControlToken::drop(uint64_t) { return false; }
bool ControlToken::heldBy(uint64_t) const { return false; }
std::optional<ControlHolder> ControlToken::holder() const { return std::nullopt; }

}  // namespace rmc::app
