// FROZEN SKELETON STUB of motion/jog_controller.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_motion_stub, which is linked AFTER the
// real library rmc_motion: the linker takes this file only while NOTHING in
// src/motion/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/motion/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/jog_controller.hpp"

namespace rmc::motion {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("motion::") + what + ": not implemented"); }
}  // namespace

struct JogController::Impl {};
JogController::JogController(JogDeps) : impl_(new Impl) {}
JogController::~JogController() = default;
Result<uint64_t> JogController::startJoint(int, int, int, uint64_t) { return ni("JogController::startJoint"); }
Result<uint64_t> JogController::startCartStep(CartAxis, int, Frame, double, double, uint64_t) {
  return ni("JogController::startCartStep");
}
Result<uint64_t> JogController::startCartHold(CartAxis, int, Frame, double, uint64_t) {
  return ni("JogController::startCartHold");
}
bool JogController::keepalive(uint64_t, double) { return false; }
Status JogController::stop(const std::string&, uint64_t) { return Status::Ok(); }
void JogController::abortAll() {}
void JogController::tick(const plc::StatusSnapshot&) {}
bool JogController::active() const { return false; }
JogStatus JogController::status() const { return {}; }
void JogController::setDoneCallback(std::function<void(uint64_t, bool, const std::string&)>) {}

}  // namespace rmc::motion
