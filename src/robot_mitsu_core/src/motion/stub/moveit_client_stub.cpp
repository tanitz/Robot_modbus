// FROZEN SKELETON STUB of motion/moveit_client.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_motion_stub, which is linked AFTER the
// real library rmc_motion: the linker takes this file only while NOTHING in
// src/motion/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/motion/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/moveit_client.hpp"

namespace rmc::motion {

namespace {
Status ni(const char* what) { return Status::Error(err::kNotImplemented, std::string("motion::") + what + ": not implemented"); }
}  // namespace

struct MoveItClient::Impl {
  rclcpp::Node::SharedPtr node;
  PlannerTimeouts timeouts;
};
MoveItClient::MoveItClient(rclcpp::Node::SharedPtr node, PlannerTimeouts timeouts)
    : impl_(new Impl{std::move(node), timeouts}) {}
MoveItClient::~MoveItClient() = default;
bool MoveItClient::ready() const { return false; }
Result<CartesianPath> MoveItClient::computeCartesianPath(const Joints6&, const std::vector<Pose>&, double, int) {
  return ni("MoveItClient::computeCartesianPath");
}
Result<Joints6> MoveItClient::computeIk(const Pose&, const Joints6&, bool, int) { return ni("MoveItClient::computeIk"); }
Result<Pose> MoveItClient::computeFk(const Joints6&, int) { return ni("MoveItClient::computeFk"); }

}  // namespace rmc::motion
