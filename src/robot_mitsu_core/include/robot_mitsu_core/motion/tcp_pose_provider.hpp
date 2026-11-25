// robot_mitsu_core/motion/tcp_pose_provider.hpp
//
// TcpPoseProvider - `PoseSource` from TF: the transform world -> link6 that
// robot_state_publisher computes from the /joint_states the core itself
// publishes (PLC actuals). Port of GuiNode.current_tip_pose.
//
// THREADING: the tf2 buffer + listener are fed by the node's executor
// thread; tipPose() only reads the buffer (lookupTransform at time 0, no
// waiting) and is callable from any thread.
#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "robot_mitsu_core/motion/planner.hpp"

namespace rmc::motion {

class TcpPoseProvider final : public PoseSource {
 public:
  explicit TcpPoseProvider(rclcpp::Node::SharedPtr node);
  ~TcpPoseProvider() override;

  /// nullopt when TF has no world -> link6 yet, or its stamp is older than
  /// max_age_ms (the publisher stopped).
  std::optional<Pose> tipPose(double max_age_ms = 500.0) const override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::motion
