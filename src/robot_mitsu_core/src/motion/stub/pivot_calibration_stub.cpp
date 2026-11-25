// FROZEN SKELETON STUB of motion/pivot_calibration.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_motion_stub, which is linked AFTER the
// real library rmc_motion: the linker takes this file only while NOTHING in
// src/motion/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/motion/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/pivot_calibration.hpp"

namespace rmc::motion {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("motion::") + what + ": not implemented"); }
}  // namespace

double pairwiseMaxAngleDeg(const std::vector<PivotSample>&) { return 0.0; }
Result<PivotSolution> solvePivot(const std::vector<PivotSample>&) { return ni("solvePivot"); }

}  // namespace rmc::motion
