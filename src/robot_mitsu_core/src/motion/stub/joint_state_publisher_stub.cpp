// FROZEN SKELETON STUB of motion/joint_state_publisher.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_motion_stub, which is linked AFTER the
// real library rmc_motion: the linker takes this file only while NOTHING in
// src/motion/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/motion/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/motion/joint_state_publisher.hpp"

namespace rmc::motion {

struct JointStatePublisher::Impl {
  rclcpp::Node::SharedPtr node;
};
JointStatePublisher::JointStatePublisher(rclcpp::Node::SharedPtr node, Source, double, EventSink)
    : impl_(new Impl{std::move(node)}) {}
JointStatePublisher::~JointStatePublisher() = default;
uint64_t JointStatePublisher::published() const { return 0; }
bool JointStatePublisher::conflict() const { return false; }

}  // namespace rmc::motion
