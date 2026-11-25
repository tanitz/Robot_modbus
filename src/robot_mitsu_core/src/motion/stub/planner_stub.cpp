// FROZEN SKELETON STUB of motion/planner.hpp (the pure helpers) (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_motion_stub, which is linked AFTER the
// real library rmc_motion: the linker takes this file only while NOTHING in
// src/motion/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/motion/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/planner.hpp"

namespace rmc::motion {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("motion::") + what + ": not implemented"); }
}  // namespace

Result<CartesianPath> applyFlipGuard(std::vector<Joints6>, double) { return ni("applyFlipGuard"); }
std::vector<Pose> lineWaypoints(const Pose&, CartAxis, int, Frame, double, double, double) { return {}; }
std::vector<Pose> pivotWaypoints(const Pose&, const Vec3&, double, double) { return {}; }

}  // namespace rmc::motion
