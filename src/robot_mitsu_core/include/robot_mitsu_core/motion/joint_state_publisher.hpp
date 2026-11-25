// robot_mitsu_core/motion/joint_state_publisher.hpp
//
// Publishes sensor_msgs/JointState on /joint_states from the PLC actuals
// (the simulator's actuals in SIM). The core is the ONLY publisher of
// /joint_states (ARCHITECTURE 2.4); robot_state_publisher (TF) and
// move_group's current-state monitor follow it. Port of
// GuiNode.publish_real_joints (the "mux" in real mode).
//
// BEHAVIOUR (binding):
//   * a wall timer on the node (executor thread) publishes at `rate_hz`
//     (default 50) with stamp = now, names joint1..joint6, positions in rad;
//   * the source callback returns the newest actual joints in RADIANS
//     (model frame) or nullopt;
//   * nothing is published before the first value; after that, while the
//     source returns nullopt (PLC lost) the LAST value keeps being published
//     - the arm is where it was;
//   * at start-up AND once a second it counts the publishers of
//     /joint_states: more than this one -> conflict() becomes true and ONE
//     error event "joint_states_conflict" is emitted per appearance (text
//     names the other nodes); it clears when the other publisher is gone.
//     While conflict() is true TF cannot be trusted: app/ refuses every
//     command that needs the tool pose (no_pose) and shows it
//     (state frame `moveit.conflict`).
// THREADING: the source callback is called on the executor thread; it must
// be non-blocking (copy from the PLC snapshot).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

#include <rclcpp/rclcpp.hpp>

#include "robot_mitsu_core/common/events.hpp"
#include "robot_mitsu_core/common/types.hpp"

namespace rmc::motion {

class JointStatePublisher {
 public:
  using Source = std::function<std::optional<Joints6>()>;

  JointStatePublisher(rclcpp::Node::SharedPtr node, Source joints_rad, double rate_hz = 50.0,
                      EventSink events = {});
  ~JointStatePublisher();
  JointStatePublisher(const JointStatePublisher&) = delete;
  JointStatePublisher& operator=(const JointStatePublisher&) = delete;

  /// Number of messages published so far.
  uint64_t published() const;
  /// true while another node also publishes /joint_states. Non-blocking, any thread.
  bool conflict() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::motion
