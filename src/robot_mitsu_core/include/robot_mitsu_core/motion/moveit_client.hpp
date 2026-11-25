// robot_mitsu_core/motion/moveit_client.hpp
//
// MoveItClient - `Planner` on top of the move_group services
// /compute_cartesian_path, /compute_ik, /compute_fk (moveit_msgs). MoveIt is a
// planning service only (ARCHITECTURE 2.4): no action client, no trajectory
// execution, nothing subscribed that could move the robot.
//
// THREADING (binding): the node passed in is spun by the core's executor
// thread. Each call sends the request with async_send_request and then waits
// on the std::future with wait_for(timeout) ON THE CALLING THREAD - it never
// calls spin_some / spin_until_future_complete. Therefore: callable from the
// motion worker and from server threads, NEVER from the executor thread
// (it would wait for itself). The three clients live in their own callback
// group. A timed-out request is abandoned (its late response is dropped).
// Several threads may call concurrently.
//
// Request details are fixed by the reference (gui/gui_main.py
// _call_cartesian, _solve_ik_and_move): group "arm_group", link "link6",
// frame "world", jump_threshold 0.0, avoid_collisions true, start state =
// the six arm joints by name.
#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "robot_mitsu_core/motion/planner.hpp"

namespace rmc::motion {

class MoveItClient final : public Planner {
 public:
  /// `timeouts` = what a call with timeout_ms == 0 uses (app/ passes the
  /// config values ros.cartesian_timeout_ms / ik_timeout_ms / fk_timeout_ms).
  explicit MoveItClient(rclcpp::Node::SharedPtr node, PlannerTimeouts timeouts = {});
  ~MoveItClient() override;

  bool ready() const override;
  Result<CartesianPath> computeCartesianPath(const Joints6& start_rad, const std::vector<Pose>& waypoints,
                                             double max_step_m, int timeout_ms = 0) override;
  Result<Joints6> computeIk(const Pose& tip, const Joints6& seed_rad, bool avoid_collisions = true,
                            int timeout_ms = 0) override;
  Result<Pose> computeFk(const Joints6& joints_rad, int timeout_ms = 0) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::motion
