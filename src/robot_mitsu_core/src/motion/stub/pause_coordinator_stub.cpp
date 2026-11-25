// FROZEN SKELETON STUB of motion/pause_coordinator.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_motion_stub, which is linked AFTER the
// real library rmc_motion: the linker takes this file only while NOTHING in
// src/motion/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/motion/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/motion/pause_coordinator.hpp"

namespace rmc::motion {

struct PauseCoordinator::Impl {};
PauseCoordinator::PauseCoordinator(plc::Plc&, EventSink) : impl_(new Impl) {}
PauseCoordinator::~PauseCoordinator() = default;
void PauseCoordinator::requestPause(const std::string&) {}
void PauseCoordinator::requestResume() {}
void PauseCoordinator::reset() {}
PauseView PauseCoordinator::view() const { return {}; }
bool PauseCoordinator::pauseRequested() const { return false; }
StallResult PauseCoordinator::stall(StallKind, const AbortFlag&, const char*) { return {}; }
Status PauseCoordinator::lastFailure() const { return Status::Ok(); }

}  // namespace rmc::motion
