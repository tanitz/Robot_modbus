// motion/moveit_client.hpp - MoveItClient: `Planner` on top of the move_group
// services compute_cartesian_path / compute_ik / compute_fk.
//
// Port of gui/gui_main.py _call_cartesian + _on_cart_path_result and
// _solve_ik_and_move + _on_ik_result (request contents, error texts); FK is
// new (verifiedTipPose).
//
// THREADING: the node is spun by the core's executor thread. A call sends the
// request with async_send_request and waits on the future ON THE CALLING
// THREAD; it never spins. The three clients live in their own (reentrant)
// callback group, so a response is never queued behind a timer or a
// subscription of the node. A timed-out request is removed from the client's
// pending list - its late response is dropped by rclcpp.
#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/srv/get_cartesian_path.hpp>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>

#include "robot_mitsu_core/common/cancel.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/motion/moveit_client.hpp"

namespace rmc::motion {

namespace {

using GetCartesianPath = moveit_msgs::srv::GetCartesianPath;
using GetPositionIK = moveit_msgs::srv::GetPositionIK;
using GetPositionFK = moveit_msgs::srv::GetPositionFK;

constexpr double kReadyCacheS = 0.25;  ///< ready() asks the ROS graph at most this often
constexpr int32_t kIkRequestTimeoutNs = 200'000'000;  ///< the IK request itself asks for 0.2 s

bool finiteJoints(const Joints6& j) {
  for (double v : j)
    if (!std::isfinite(v)) return false;
  return true;
}

bool finitePose(const Pose& p) {
  return std::isfinite(p.pos_m[0]) && std::isfinite(p.pos_m[1]) && std::isfinite(p.pos_m[2]) &&
         std::isfinite(p.q.w) && std::isfinite(p.q.x) && std::isfinite(p.q.y) && std::isfinite(p.q.z);
}

geometry_msgs::msg::Pose toMsg(const Pose& p) {
  const Quat q = quatNormalized(p.q);
  geometry_msgs::msg::Pose m;
  m.position.x = p.pos_m[0];
  m.position.y = p.pos_m[1];
  m.position.z = p.pos_m[2];
  m.orientation.w = q.w;
  m.orientation.x = q.x;
  m.orientation.y = q.y;
  m.orientation.z = q.z;
  return m;
}

/// The six arm joints by name - the explicit start / seed state.
moveit_msgs::msg::RobotState robotState(const Joints6& joints_rad) {
  moveit_msgs::msg::RobotState rs;
  rs.joint_state.name.assign(kJointNames.begin(), kJointNames.end());
  rs.joint_state.position.assign(joints_rad.begin(), joints_rad.end());
  return rs;
}

/// Pick the six arm joints out of a (name, position) list, in model order.
bool armJoints(const std::vector<std::string>& names, const std::vector<double>& positions, Joints6* out) {
  for (int j = 0; j < kNumJoints; ++j) {
    bool found = false;
    for (size_t i = 0; i < names.size() && i < positions.size(); ++i) {
      if (names[i] == kJointNames[static_cast<size_t>(j)]) {
        (*out)[static_cast<size_t>(j)] = positions[i];
        found = true;
        break;
      }
    }
    if (!found) return false;
  }
  return true;
}

}  // namespace

struct MoveItClient::Impl {
  rclcpp::Node::SharedPtr node;
  PlannerTimeouts timeouts;
  rclcpp::CallbackGroup::SharedPtr group;
  rclcpp::Client<GetCartesianPath>::SharedPtr cartesian;
  rclcpp::Client<GetPositionIK>::SharedPtr ik;
  rclcpp::Client<GetPositionFK>::SharedPtr fk;

  mutable std::mutex ready_mutex;
  mutable double ready_checked_s{-1.0};
  mutable bool ready_cached{false};

  /// Send `request` and wait for the response on the calling thread.
  template <class Service>
  Result<typename Service::Response::SharedPtr> call(const typename rclcpp::Client<Service>::SharedPtr& client,
                                                     typename Service::Request::SharedPtr request,
                                                     const char* name, int timeout_ms) {
    try {
      if (!client->service_is_ready() && !client->wait_for_service(std::chrono::milliseconds(kServiceWaitMs))) {
        return Status::Error(err::kPlannerUnavailable, std::string(name) + " service not available");
      }
      auto pending = client->async_send_request(std::move(request));
      if (pending.wait_for(std::chrono::milliseconds(timeout_ms)) != std::future_status::ready) {
        client->remove_pending_request(pending);  // abandon it: a late response is dropped
        return Status::Error(err::kTimeout,
                             std::string(name) + " did not answer within " + std::to_string(timeout_ms) + " ms");
      }
      typename Service::Response::SharedPtr response = pending.get();
      if (!response) return Status::Error(err::kPlanFailed, std::string(name) + " call failed: empty response");
      return response;
    } catch (const std::exception& e) {
      return Status::Error(err::kPlannerUnavailable, std::string(name) + " call failed: " + e.what());
    } catch (...) {
      return Status::Error(err::kPlannerUnavailable, std::string(name) + " call failed");
    }
  }
};

MoveItClient::MoveItClient(rclcpp::Node::SharedPtr node, PlannerTimeouts timeouts) : impl_(new Impl) {
  impl_->node = std::move(node);
  impl_->timeouts = timeouts;
  if (impl_->timeouts.cartesian_ms <= 0) impl_->timeouts.cartesian_ms = kCartesianTimeoutMs;
  if (impl_->timeouts.ik_ms <= 0) impl_->timeouts.ik_ms = kIkTimeoutMs;
  if (impl_->timeouts.fk_ms <= 0) impl_->timeouts.fk_ms = kFkTimeoutMs;
  impl_->group = impl_->node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  impl_->cartesian = impl_->node->create_client<GetCartesianPath>("compute_cartesian_path",
                                                                  rmw_qos_profile_services_default, impl_->group);
  impl_->ik = impl_->node->create_client<GetPositionIK>("compute_ik", rmw_qos_profile_services_default, impl_->group);
  impl_->fk = impl_->node->create_client<GetPositionFK>("compute_fk", rmw_qos_profile_services_default, impl_->group);
}

MoveItClient::~MoveItClient() = default;

bool MoveItClient::ready() const {
  const double now = steadyNowS();
  {
    std::lock_guard<std::mutex> lock(impl_->ready_mutex);
    if (impl_->ready_checked_s >= 0.0 && now - impl_->ready_checked_s < kReadyCacheS) return impl_->ready_cached;
  }
  bool ready = false;
  try {
    ready = impl_->cartesian->service_is_ready() && impl_->ik->service_is_ready() && impl_->fk->service_is_ready();
  } catch (...) {
    ready = false;  // node / context is shutting down
  }
  std::lock_guard<std::mutex> lock(impl_->ready_mutex);
  impl_->ready_cached = ready;
  impl_->ready_checked_s = now;
  return ready;
}

Result<CartesianPath> MoveItClient::computeCartesianPath(const Joints6& start_rad, const std::vector<Pose>& waypoints,
                                                         double max_step_m, int timeout_ms) {
  if (!finiteJoints(start_rad)) return Status::Error(err::kPlanFailed, "cartesian path: start state is not finite");
  if (waypoints.empty()) return Status::Error(err::kPlanFailed, "cartesian path: no waypoints");
  if (!std::isfinite(max_step_m) || !(max_step_m > 0.0))
    return Status::Error(err::kPlanFailed, "cartesian path: max_step must be > 0");
  for (const Pose& p : waypoints)
    if (!finitePose(p)) return Status::Error(err::kPlanFailed, "cartesian path: a waypoint is not finite");

  auto request = std::make_shared<GetCartesianPath::Request>();
  request->header.frame_id = kBaseFrame;
  request->group_name = kGroupName;
  request->link_name = kTipLink;
  request->waypoints.reserve(waypoints.size());
  for (const Pose& p : waypoints) request->waypoints.push_back(toMsg(p));
  request->max_step = max_step_m;
  // MUST stay 0.0: the service-side guard is RELATIVE (step > 1.5x the
  // path-wide mean joint distance) and false-trips on rotation paths. Wrist
  // flips are caught by the ABSOLUTE per-joint check in applyFlipGuard().
  request->jump_threshold = 0.0;
  request->avoid_collisions = true;
  request->start_state = robotState(start_rad);  // explicit: the PLC actuals, not move_group's monitor

  auto response = impl_->call<GetCartesianPath>(impl_->cartesian, std::move(request), "compute_cartesian_path",
                                                timeout_ms > 0 ? timeout_ms : impl_->timeouts.cartesian_ms);
  if (!response.ok()) return response.status();
  const GetCartesianPath::Response& res = *response.value();
  if (res.error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    return Status::Error(err::kPlanFailed,
                         "cartesian path failed (code " + std::to_string(res.error_code.val) + ")");
  }
  const auto& trajectory = res.solution.joint_trajectory;
  // FW2: a line shorter than the IK tolerance of move_group (pick_ik: ~1 mm)
  // comes back "complete" (fraction 1) with ONE point - the start: its IK
  // found the start good enough for the goal. That is not a workspace edge;
  // the end point is computed below.
  const bool complete = std::isfinite(res.fraction) && res.fraction >= kFullPathFraction;
  const bool only_start = trajectory.points.size() < 2;
  if (only_start && !complete)
    return Status::Error(err::kPlanFailed, "workspace edge/obstacle - path too short");
  std::vector<Joints6> points;
  points.reserve(trajectory.points.size() + 1);
  for (const auto& point : trajectory.points) {
    Joints6 p{};
    if (!armJoints(trajectory.joint_names, point.positions, &p))
      return Status::Error(err::kPlanFailed, "cartesian path missing arm joints");
    points.push_back(p);
  }
  // 1. the wrist-flip guard on the points as move_group sent them
  CartesianPath out;
  if (only_start) {
    out.points_rad = {start_rad};
    out.fraction = res.fraction;
    out.message = "fraction 100%";
  } else {
    Result<CartesianPath> guarded = applyFlipGuard(std::move(points), res.fraction);
    if (!guarded.ok()) return guarded;
    out = std::move(guarded.value());
  }
  // 2. move_group RESAMPLES the path in time (TOTG, 0.1 s - see
  //    resampleByTipProgress in planner.hpp): bring it back to what this
  //    interface promises, a tip step of max_step_m (rotation: kCartStepRad)
  //    per point. Needs FK of every point (compute_fk, ~1.5 ms each).
  std::vector<Pose> tips;
  tips.reserve(out.points_rad.size() + 1);
  for (const Joints6& q : out.points_rad) {
    const Result<Pose> tip = computeFk(q);
    if (!tip.ok()) return Status::Error(tip.code(), "cartesian path: FK of a planned point failed: " + tip.message());
    tips.push_back(tip.value());
  }
  // 2a. THE EXACT END (FW2): only for a path that was planned completely and
  //     not cut by the flip guard. The last point is moved onto the last
  //     waypoint; what move_group scattered around the end is merged into it.
  if (complete && out.fraction >= kFullPathFraction) {
    Pose goal = waypoints.back();
    goal.q = quatNormalized(goal.q);
    const Result<Joints6> exact =
        refineToPose([this](const Joints6& q) { return computeFk(q); }, out.points_rad.back(), goal);
    if (exact.ok()) {
      out.points_rad = withExactEnd(std::move(out.points_rad), tips, exact.value(), goal, 0.25 * max_step_m,
                                    0.25 * kCartStepRad);
      tips.resize(out.points_rad.size() - 1);
      tips.push_back(goal);
    } else if (only_start) {
      return Status::Error(exact.code() == err::kPlanFailed ? std::string(err::kPlanFailed) : exact.code(),
                           "cartesian path: the end point could not be computed (" + exact.message() + ")");
    }
    // else: move_group's own end point stands (within its IK tolerance)
  }
  if (out.points_rad.size() < 2)
    return Status::Error(err::kPlanFailed, "workspace edge/obstacle - path too short");
  std::vector<Joints6> even = resampleByTipProgress(out.points_rad, tips, max_step_m, kCartStepRad);
  const size_t even_size = even.size();
  // 3. the guard again on the even path: a joint jump that move_group spread
  //    over several time samples with little tip progress lands between two
  //    points of it now
  Result<CartesianPath> again = applyFlipGuard(std::move(even), out.fraction);
  if (!again.ok()) return again;
  if (again.value().points_rad.size() < even_size) return again;  // cut here: its fraction / message
  out.points_rad = std::move(again.value().points_rad);           // else keep the first guard's text
  return out;
}

Result<Joints6> MoveItClient::computeIk(const Pose& tip, const Joints6& seed_rad, bool avoid_collisions,
                                        int timeout_ms) {
  if (!finitePose(tip)) return Status::Error(err::kPlanFailed, "IK: the target pose is not finite");
  if (!finiteJoints(seed_rad)) return Status::Error(err::kPlanFailed, "IK: the seed state is not finite");

  auto request = std::make_shared<GetPositionIK::Request>();
  request->ik_request.group_name = kGroupName;
  request->ik_request.ik_link_name = kTipLink;
  request->ik_request.pose_stamped.header.frame_id = kBaseFrame;
  request->ik_request.pose_stamped.pose = toMsg(tip);
  request->ik_request.timeout.sec = 0;
  request->ik_request.timeout.nanosec = kIkRequestTimeoutNs;
  request->ik_request.avoid_collisions = avoid_collisions;
  request->ik_request.robot_state = robotState(seed_rad);

  auto response = impl_->call<GetPositionIK>(impl_->ik, std::move(request), "compute_ik",
                                             timeout_ms > 0 ? timeout_ms : impl_->timeouts.ik_ms);
  if (!response.ok()) return response.status();
  const GetPositionIK::Response& res = *response.value();
  if (res.error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    return Status::Error(err::kPlanFailed,
                         "IK failed (code " + std::to_string(res.error_code.val) + ") - target unreachable");
  }
  Joints6 solution{};
  if (!armJoints(res.solution.joint_state.name, res.solution.joint_state.position, &solution))
    return Status::Error(err::kPlanFailed, "IK solution missing arm joints");
  if (!finiteJoints(solution)) return Status::Error(err::kPlanFailed, "IK solution is not finite");
  return solution;
}

Result<Pose> MoveItClient::computeFk(const Joints6& joints_rad, int timeout_ms) {
  if (!finiteJoints(joints_rad)) return Status::Error(err::kPlanFailed, "FK: the joint state is not finite");

  auto request = std::make_shared<GetPositionFK::Request>();
  request->header.frame_id = kBaseFrame;
  request->fk_link_names.push_back(kTipLink);
  request->robot_state = robotState(joints_rad);

  auto response = impl_->call<GetPositionFK>(impl_->fk, std::move(request), "compute_fk",
                                             timeout_ms > 0 ? timeout_ms : impl_->timeouts.fk_ms);
  if (!response.ok()) return response.status();
  const GetPositionFK::Response& res = *response.value();
  if (res.error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    return Status::Error(err::kPlanFailed, "FK failed (code " + std::to_string(res.error_code.val) + ")");
  }
  if (res.pose_stamped.empty()) return Status::Error(err::kPlanFailed, "FK returned no pose");
  const auto& stamped = res.pose_stamped.front();
  if (!stamped.header.frame_id.empty() && stamped.header.frame_id != kBaseFrame &&
      stamped.header.frame_id != std::string("/") + kBaseFrame) {
    return Status::Error(err::kPlanFailed, "FK answered in frame '" + stamped.header.frame_id + "', not 'world'");
  }
  Pose out;
  out.pos_m = {stamped.pose.position.x, stamped.pose.position.y, stamped.pose.position.z};
  out.q = quatNormalized(Quat{stamped.pose.orientation.w, stamped.pose.orientation.x, stamped.pose.orientation.y,
                              stamped.pose.orientation.z});
  if (!finitePose(out)) return Status::Error(err::kPlanFailed, "FK pose is not finite");
  return out;
}

}  // namespace rmc::motion
