// robot_mitsu_core/motion/planner.hpp
//
// `Planner` - the abstract planning service (MoveIt behind it), `PoseSource`
// - where the tool tip is, and the pure waypoint builders. motion/ jobs, the
// jog controller and the sequencer use ONLY these interfaces, so they can be
// unit-tested with fakes. Production: MoveItClient (moveit_client.hpp) and
// TcpPoseProvider (tcp_pose_provider.hpp).
//
// UNITS: joints in RADIANS (MoveIt), positions in METRES.
//
// TIMEOUTS: every call takes `timeout_ms`; 0 (the default) means "the
// implementation's configured time-out" - for MoveItClient the
// PlannerTimeouts it was constructed with (config ros.cartesian_timeout_ms /
// ik_timeout_ms / fk_timeout_ms). Callers in motion/ and seq/ pass 0, so the
// configuration reaches every call site without being threaded through.
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/common/types.hpp"

namespace rmc::motion {

/// Time-outs of the planning services, milliseconds (config section `ros`).
struct PlannerTimeouts {
  int cartesian_ms{10000};
  int ik_ms{2000};  ///< call time-out; the IK request itself asks for 0.2 s
  int fk_ms{1000};
};

/// A joint-space path produced by compute_cartesian_path, AFTER the
/// wrist-flip guard.
struct CartesianPath {
  std::vector<Joints6> points_rad;  ///< first point = the start state; >= 2 points
  double fraction{0.0};             ///< 0..1 of the requested Cartesian path that is covered
  std::string message;              ///< "fraction 97%" / "fraction 62% (flip-guard cut 12/40)"
};

class Planner {
 public:
  virtual ~Planner() = default;

  /// true when the MoveIt services are discovered (state frame `moveit.ready`).
  virtual bool ready() const = 0;

  /// Straight tool-tip path through `waypoints` (base frame `world`, link
  /// `link6`) starting at joint state `start_rad`, interpolated every
  /// `max_step_m`, collision-checked, jump_threshold 0 (see the reference
  /// _call_cartesian for why). The result has passed applyFlipGuard() and -
  /// in MoveItClient - resampleByTipProgress() (move_group itself answers
  /// with time samples, not max_step samples; see there). Final round: when
  /// the whole path was planned (fraction 1) the LAST point is refined so that
  /// the tip ends exactly on the last waypoint (refineToPose / withExactEnd
  /// below; move_group's own end is off by its IK tolerance, and a line
  /// shorter than that tolerance comes back without any motion at all).
  /// BLOCKING up to timeout_ms (0 = configured); callable from the worker thread while the
  /// rclcpp executor spins on its own thread - NEVER from the executor
  /// thread. Errors: planner_unavailable ("compute_cartesian_path service
  /// not available"), plan_failed ("cartesian path failed (code N)",
  /// "workspace edge/obstacle - path too short", "joint jump (wrist flip) at
  /// path start", "cartesian path missing arm joints"), timeout.
  virtual Result<CartesianPath> computeCartesianPath(const Joints6& start_rad, const std::vector<Pose>& waypoints,
                                                     double max_step_m, int timeout_ms = 0) = 0;

  /// IK for the tip pose, seeded at `seed_rad`, request timeout 0.2 s
  /// (reference _solve_ik_and_move). Errors: planner_unavailable,
  /// plan_failed ("IK failed (code N) - target unreachable"), timeout.
  virtual Result<Joints6> computeIk(const Pose& tip, const Joints6& seed_rad, bool avoid_collisions = true,
                                    int timeout_ms = 0) = 0;

  /// FK: pose of link6 in `world` for a joint state. Errors:
  /// planner_unavailable, plan_failed, timeout.
  virtual Result<Pose> computeFk(const Joints6& joints_rad, int timeout_ms = 0) = 0;
};

/// Where the tool tip (link6 in `world`) is right now. Production: TF
/// (TcpPoseProvider). The raw value is for DISPLAY (state frame `tcp`);
/// anything that is stored (teach, record, calibration) or moved to (jog
/// line, bend pivot, "<last point>") uses motion::verifiedTipPose()
/// (motion_jobs.hpp), which cross-checks it against FK of the PLC joints.
class PoseSource {
 public:
  virtual ~PoseSource() = default;
  /// nullopt when no pose is known or the newest one is older than
  /// max_age_ms. Non-blocking, any thread.
  virtual std::optional<Pose> tipPose(double max_age_ms = 500.0) const = 0;
};

// ---- pure helpers (implemented in src/motion/path_planning.cpp) -----------------

/// Wrist-flip guard (port of the tail of _on_cart_path_result): cut the path
/// at the first point where any SINGLE joint jumps more than kCartJumpAbsRad
/// from the previous point; fraction *= (i-1)/(n-1); message
/// "fraction NN%[ (flip-guard cut k/n)]". Error plan_failed when fewer than 2
/// points remain ("joint jump (wrist flip) at path start") or the input has
/// fewer than 2 ("workspace edge/obstacle - path too short").
Result<CartesianPath> applyFlipGuard(std::vector<Joints6> points_rad, double fraction);

/// ADDED in the integration round (additive). move_group (MoveIt 2.5,
/// Humble) does NOT return the path "interpolated every max_step": the
/// compute_cartesian_path capability time-parameterises it (TOTG) and
/// RESAMPLES it every 0.1 s, so the points come back with accel / decel
/// ramps - a 300 mm line was 17 points with tip steps of 0.8 .. 36 mm. Every
/// caller paces "one nominal time per waypoint" (Cartesian jog, manual bend)
/// and ran the tip at up to ~4x the commanded speed in the middle of a line.
/// This re-samples a planned joint path to EVEN tip progress again: progress
/// of a segment = max(translation / max_step_m, rotation / max_step_rad),
/// tip_poses[i] = FK of points_rad[i]; N = ceil(total progress) segments,
/// joints interpolated linearly inside the original segments; the first and
/// the last point are kept exactly. A path without tip progress (or fewer
/// than 2 points, or tip_poses of another size) is returned unchanged.
std::vector<Joints6> resampleByTipProgress(const std::vector<Joints6>& points_rad, const std::vector<Pose>& tip_poses,
                                           double max_step_m, double max_step_rad);

/// ADDED in the final round (FW2, additive). EXACT END POINT of a planned
/// line. move_group solves every point of a Cartesian path with the IK
/// plugin's own tolerance (pick_ik here: about 1 mm) and then drops points
/// that hardly differ in joint space. Measured on this cell: a 0.1 mm or 1 mm
/// line comes back as ONE point (the start - "path too short", nothing
/// moved), a 5 mm line ends after 4.6 mm, a 10 mm line after 9.5 mm.
/// refineToPose() moves `seed_rad` so that fk(joints) IS `goal`: damped
/// Newton steps with a numeric Jacobian taken through `fk` (7 FK calls per
/// step, typically 2 steps). -> the refined joints. Errors: plan_failed when
/// it does not converge to pos_tol_m / rot_tol_rad within max_iter steps, or
/// would move any joint more than max_joint_change_rad away from the seed
/// (it corrects a tolerance, it never searches another arm configuration);
/// the errors of `fk` pass through. Pure apart from `fk`; no state.
Result<Joints6> refineToPose(const std::function<Result<Pose>(const Joints6& joints_rad)>& fk,
                             const Joints6& seed_rad, const Pose& goal, double pos_tol_m = 1e-5,
                             double rot_tol_rad = 2e-5, int max_iter = 8, double max_joint_change_rad = 0.2);

/// ADDED in the final round (FW2, additive). Give a planned path the exact end
/// `goal_joints_rad` (refineToPose of its last point, pose `goal_tip`):
/// trailing points whose tip lies within merge_m AND merge_rad of the goal are
/// dropped (move_group's last points scatter around the end by its IK
/// tolerance - keeping them would make the tool creep back and forth there),
/// the first point is always kept, then the goal is appended. tip_poses[i] =
/// FK of points_rad[i]; a size mismatch leaves the points untouched apart
/// from the appended goal.
std::vector<Joints6> withExactEnd(std::vector<Joints6> points_rad, const std::vector<Pose>& tip_poses,
                                  const Joints6& goal_joints_rad, const Pose& goal_tip, double merge_m,
                                  double merge_rad);

enum class CartAxis { X, Y, Z, Rx, Ry, Rz };
inline bool isRotation(CartAxis a) { return a == CartAxis::Rx || a == CartAxis::Ry || a == CartAxis::Rz; }
/// "x" "y" "z" "rx" "ry" "rz" (header-only, complete).
inline const char* cartAxisName(CartAxis a) {
  constexpr const char* names[] = {"x", "y", "z", "rx", "ry", "rz"};
  return names[static_cast<int>(a)];
}
inline std::optional<CartAxis> cartAxisFromName(const std::string& name) {
  for (int i = 0; i < 6; ++i)
    if (name == cartAxisName(static_cast<CartAxis>(i))) return static_cast<CartAxis>(i);
  return std::nullopt;
}

/// Waypoints of a jog line from `tip` (port of plan_cartesian_line):
///   translation axis: ONE waypoint at tip + sign * max_dist_m * axis
///     (World: base axes; Tool: the tool's axes as they are now);
///   rotation axis: waypoints every step_rad up to max_rot_rad about the axis
///     THROUGH the tip (position pinned); World = dq pre-multiplied, Tool =
///     dq post-multiplied. The caller chooses step_rad = max_rot / ceil(max_rot
///     / kCartStepRad) so a tap lands exactly on its size.
std::vector<Pose> lineWaypoints(const Pose& tip, CartAxis axis, int sign, Frame frame, double max_dist_m,
                                double step_rad, double max_rot_rad);

/// Waypoints of a bend: orbit `tip` about World-Y through `pivot_world_m` by
/// `angle_rad` (sign = direction), one waypoint every |angle| / ceil(|angle| /
/// step_rad) so the last one lands exactly on the angle (port of
/// plan_cartesian_pivot): pos' = P + Rdq (tip - P), q' = dq * q.
std::vector<Pose> pivotWaypoints(const Pose& tip, const Vec3& pivot_world_m, double angle_rad, double step_rad);

}  // namespace rmc::motion
