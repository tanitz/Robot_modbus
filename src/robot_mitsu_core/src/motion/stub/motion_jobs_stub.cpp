// FROZEN SKELETON STUB of motion/motion_jobs.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_motion_stub, which is linked AFTER the
// real library rmc_motion: the linker takes this file only while NOTHING in
// src/motion/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/motion/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"

namespace rmc::motion {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("motion::") + what + ": not implemented"); }
}  // namespace

namespace {
MotionResult niMotion(const char* what) {
  return {MotionOutcome::Failed, err::kNotImplemented, std::string("motion::") + what + ": not implemented"};
}
}  // namespace

Result<Pose> verifiedTipPose(const plc::Plc&, Planner&, const PoseSource&, const AbortFlag*) {
  return ni("verifiedTipPose");
}
MotionResult moveJoints(MotionContext&, const Joints6&, int, const MoveJointsOptions&) { return niMotion("moveJoints"); }
MotionResult runCtPath(MotionContext&, const std::vector<Joints6>&, const Pacing&, const CtPathOptions&) {
  return niMotion("runCtPath");
}
MotionResult runWithRetryLadder(MotionContext&, const PlanFn&, int, const char*, const LadderOptions&) {
  return niMotion("runWithRetryLadder");
}
MotionResult moveLinear(MotionContext&, const Pose&, int, const LadderOptions&) { return niMotion("moveLinear"); }
MotionResult bendProgram(MotionContext&, const BendRequest&, int, const LadderOptions&) { return niMotion("bendProgram"); }
MotionResult bendManual(MotionContext&, const BendRequest&, double) { return niMotion("bendManual"); }
MotionResult goToPose(MotionContext&, const Pose&, int, bool) { return niMotion("goToPose"); }
Result<Joints6> currentJointsRad(const plc::Plc&) { return ni("currentJointsRad"); }

}  // namespace rmc::motion
