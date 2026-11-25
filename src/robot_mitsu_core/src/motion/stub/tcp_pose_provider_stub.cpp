// FROZEN SKELETON STUB of motion/tcp_pose_provider.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_motion_stub, which is linked AFTER the
// real library rmc_motion: the linker takes this file only while NOTHING in
// src/motion/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/motion/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/motion/tcp_pose_provider.hpp"

namespace rmc::motion {

struct TcpPoseProvider::Impl {
  rclcpp::Node::SharedPtr node;
};
TcpPoseProvider::TcpPoseProvider(rclcpp::Node::SharedPtr node) : impl_(new Impl{std::move(node)}) {}
TcpPoseProvider::~TcpPoseProvider() = default;
std::optional<Pose> TcpPoseProvider::tipPose(double) const { return std::nullopt; }

}  // namespace rmc::motion
