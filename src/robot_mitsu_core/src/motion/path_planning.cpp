// motion/planner.hpp - the pure helpers: wrist-flip guard and the waypoint
// builders of the Cartesian jog and the bend.
//
// Ports (gui/gui_main.py): the tail of _on_cart_path_result (flip guard),
// plan_cartesian_line (lineWaypoints) and plan_cartesian_pivot
// (pivotWaypoints). No ROS, no PLC, no state: thread-safe.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/motion_constants.hpp"
#include "robot_mitsu_core/motion/planner.hpp"

namespace rmc::motion {

namespace {

/// A rotation path is waypointed by us; this bounds the list when a caller
/// hands in a nonsensical step (the CT table holds 98 points anyway).
constexpr int kMaxRotationWaypoints = 4096;

bool finitePose(const Pose& p) {
  return std::isfinite(p.pos_m[0]) && std::isfinite(p.pos_m[1]) && std::isfinite(p.pos_m[2]) &&
         std::isfinite(p.q.w) && std::isfinite(p.q.x) && std::isfinite(p.q.y) && std::isfinite(p.q.z);
}

}  // namespace

Result<CartesianPath> applyFlipGuard(std::vector<Joints6> points_rad, double fraction) {
  const size_t n = points_rad.size();
  if (n < 2) return Status::Error(err::kPlanFailed, "workspace edge/obstacle - path too short");
  // NaN compares false with everything and would sail through the jump
  // check below (and every later tolerance check): refuse it here.
  for (size_t i = 0; i < n; ++i) {
    for (int j = 0; j < kNumJoints; ++j) {
      if (!std::isfinite(points_rad[i][static_cast<size_t>(j)])) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "cartesian path point %zu holds a non-finite value (NaN/Inf)", i + 1);
        return Status::Error(err::kPlanFailed, buf);
      }
    }
  }
  if (!std::isfinite(fraction)) return Status::Error(err::kPlanFailed, "cartesian path fraction is not a number");

  for (size_t i = 1; i < n; ++i) {
    bool jump = false;
    for (int j = 0; j < kNumJoints; ++j) {
      const auto k = static_cast<size_t>(j);
      if (std::fabs(points_rad[i][k] - points_rad[i - 1][k]) > kCartJumpAbsRad) {
        jump = true;
        break;
      }
    }
    if (jump) {
      points_rad.resize(i);
      fraction *= static_cast<double>(i - 1) / static_cast<double>(n - 1);
      break;
    }
  }
  if (points_rad.size() < 2) return Status::Error(err::kPlanFailed, "joint jump (wrist flip) at path start");

  CartesianPath out;
  char buf[96];
  if (points_rad.size() == n) {
    std::snprintf(buf, sizeof(buf), "fraction %.0f%%", fraction * 100.0);
  } else {
    std::snprintf(buf, sizeof(buf), "fraction %.0f%% (flip-guard cut %zu/%zu)", fraction * 100.0, points_rad.size(),
                  n);
  }
  out.message = buf;
  out.fraction = fraction;
  out.points_rad = std::move(points_rad);
  return out;
}

std::vector<Joints6> resampleByTipProgress(const std::vector<Joints6>& points_rad, const std::vector<Pose>& tip_poses,
                                           double max_step_m, double max_step_rad) {
  const size_t n = points_rad.size();
  if (n < 2 || tip_poses.size() != n || !(max_step_m > 0.0) || !(max_step_rad > 0.0)) return points_rad;
  // cumulative progress, one unit = one waypoint step
  std::vector<double> prog(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    const Pose& a = tip_poses[i - 1];
    const Pose& b = tip_poses[i];
    const double dx = b.pos_m[0] - a.pos_m[0];
    const double dy = b.pos_m[1] - a.pos_m[1];
    const double dz = b.pos_m[2] - a.pos_m[2];
    const double trans = std::sqrt(dx * dx + dy * dy + dz * dz);
    const Quat qa = quatNormalized(a.q);
    const Quat qb = quatNormalized(b.q);
    const double dot = std::fabs(qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z);
    const double rot = 2.0 * std::acos(std::min(1.0, dot));
    double step = std::max(trans / max_step_m, rot / max_step_rad);
    if (!std::isfinite(step)) return points_rad;
    prog[i] = prog[i - 1] + step;
  }
  const double total = prog.back();
  if (!(total > 1e-9)) return points_rad;
  const int segments = std::max(1, static_cast<int>(std::ceil(total - 1e-6)));
  std::vector<Joints6> out;
  out.reserve(static_cast<size_t>(segments) + 1);
  out.push_back(points_rad.front());
  size_t i = 1;
  for (int k = 1; k < segments; ++k) {
    const double u = total * static_cast<double>(k) / static_cast<double>(segments);
    while (i < n - 1 && prog[i] < u) ++i;
    const double span = prog[i] - prog[i - 1];
    const double f = span > 0.0 ? (u - prog[i - 1]) / span : 1.0;
    Joints6 j{};
    for (int a = 0; a < kNumJoints; ++a) {
      const auto ax = static_cast<size_t>(a);
      j[ax] = points_rad[i - 1][ax] + f * (points_rad[i][ax] - points_rad[i - 1][ax]);
    }
    out.push_back(j);
  }
  out.push_back(points_rad.back());
  return out;
}

namespace {

/// 6-D difference "b minus a": translation (m) and rotation vector (rad, world frame).
std::array<double, 6> poseDelta(const Pose& a, const Pose& b) {
  Quat d = quatMul(quatNormalized(b.q), quatConj(quatNormalized(a.q)));
  if (d.w < 0.0) d = Quat{-d.w, -d.x, -d.y, -d.z};  // the short way round
  const double s = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
  double k = 2.0;  // small angle: rotation vector = 2 * vector part
  if (s > 1e-12) k = 2.0 * std::atan2(s, d.w) / s;
  return {b.pos_m[0] - a.pos_m[0], b.pos_m[1] - a.pos_m[1], b.pos_m[2] - a.pos_m[2], k * d.x, k * d.y, k * d.z};
}

}  // namespace

Result<Joints6> refineToPose(const std::function<Result<Pose>(const Joints6& joints_rad)>& fk,
                             const Joints6& seed_rad, const Pose& goal, double pos_tol_m, double rot_tol_rad,
                             int max_iter, double max_joint_change_rad) {
  if (!fk) return Status::Error(err::kInternal, "refineToPose: no FK function");
  if (!finitePose(goal)) return Status::Error(err::kPlanFailed, "end-point refinement: the goal pose is not finite");
  for (double v : seed_rad)
    if (!std::isfinite(v)) return Status::Error(err::kPlanFailed, "end-point refinement: the seed is not finite");
  constexpr double kH = 1e-4;        // rad, joint perturbation of the numeric Jacobian
  constexpr double kMaxStep = 0.05;  // rad per Newton step and joint
  Joints6 q = seed_rad;
  double pos_err = 0.0, rot_err = 0.0;
  for (int iter = 0; iter <= max_iter; ++iter) {
    const Result<Pose> here = fk(q);
    if (!here.ok()) return here.status();
    const std::array<double, 6> e = poseDelta(here.value(), goal);
    pos_err = std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
    rot_err = std::sqrt(e[3] * e[3] + e[4] * e[4] + e[5] * e[5]);
    if (!std::isfinite(pos_err) || !std::isfinite(rot_err))
      return Status::Error(err::kPlanFailed, "end-point refinement: FK is not finite");
    if (pos_err <= pos_tol_m && rot_err <= rot_tol_rad) return q;
    if (iter == max_iter) break;

    // numeric Jacobian, one FK per joint
    double jac[6][6];
    for (int j = 0; j < kNumJoints; ++j) {
      Joints6 qj = q;
      qj[static_cast<size_t>(j)] += kH;
      const Result<Pose> moved = fk(qj);
      if (!moved.ok()) return moved.status();
      const std::array<double, 6> d = poseDelta(here.value(), moved.value());
      for (int r = 0; r < 6; ++r) jac[r][j] = d[static_cast<size_t>(r)] / kH;
    }
    // damped least squares: (J^T J + l I) dq = J^T e, Gauss elimination with pivoting
    double a[6][7];
    for (int r = 0; r < 6; ++r) {
      for (int c = 0; c < 6; ++c) {
        double sum = 0.0;
        for (int k = 0; k < 6; ++k) sum += jac[k][r] * jac[k][c];
        a[r][c] = sum + (r == c ? 1e-10 : 0.0);
      }
      double rhs = 0.0;
      for (int k = 0; k < 6; ++k) rhs += jac[k][r] * e[static_cast<size_t>(k)];
      a[r][6] = rhs;
    }
    for (int col = 0; col < 6; ++col) {
      int pivot = col;
      for (int r = col + 1; r < 6; ++r)
        if (std::fabs(a[r][col]) > std::fabs(a[pivot][col])) pivot = r;
      if (!(std::fabs(a[pivot][col]) > 1e-18))
        return Status::Error(err::kPlanFailed, "end-point refinement: singular arm position");
      if (pivot != col)
        for (int c = 0; c < 7; ++c) std::swap(a[col][c], a[pivot][c]);
      for (int r = 0; r < 6; ++r) {
        if (r == col) continue;
        const double f = a[r][col] / a[col][col];
        for (int c = col; c < 7; ++c) a[r][c] -= f * a[col][c];
      }
    }
    double largest = 0.0;
    Joints6 dq{};
    for (int j = 0; j < 6; ++j) {
      dq[static_cast<size_t>(j)] = a[j][6] / a[j][j];
      if (!std::isfinite(dq[static_cast<size_t>(j)]))
        return Status::Error(err::kPlanFailed, "end-point refinement: singular arm position");
      largest = std::max(largest, std::fabs(dq[static_cast<size_t>(j)]));
    }
    const double scale = largest > kMaxStep ? kMaxStep / largest : 1.0;
    for (int j = 0; j < 6; ++j) {
      const auto k = static_cast<size_t>(j);
      q[k] += scale * dq[k];
      if (!(std::fabs(q[k] - seed_rad[k]) <= max_joint_change_rad))
        return Status::Error(err::kPlanFailed,
                             "end-point refinement: the end point is too far from the planned one (another arm "
                             "configuration?)");
    }
  }
  char buf[128];
  std::snprintf(buf, sizeof(buf), "end-point refinement did not converge (%.3f mm / %.4f deg left)", pos_err * 1000.0,
                rot_err * kRadToDeg);
  return Status::Error(err::kPlanFailed, buf);
}

std::vector<Joints6> withExactEnd(std::vector<Joints6> points_rad, const std::vector<Pose>& tip_poses,
                                  const Joints6& goal_joints_rad, const Pose& goal_tip, double merge_m,
                                  double merge_rad) {
  if (tip_poses.size() == points_rad.size()) {
    while (points_rad.size() > 1) {
      const std::array<double, 6> d = poseDelta(tip_poses[points_rad.size() - 1], goal_tip);
      const double trans = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
      const double rot = std::sqrt(d[3] * d[3] + d[4] * d[4] + d[5] * d[5]);
      if (!(trans <= merge_m && rot <= merge_rad)) break;
      points_rad.pop_back();
    }
  }
  points_rad.push_back(goal_joints_rad);
  return points_rad;
}

std::vector<Pose> lineWaypoints(const Pose& tip, CartAxis axis, int sign, Frame frame, double max_dist_m,
                                double step_rad, double max_rot_rad) {
  std::vector<Pose> waypoints;
  if (!finitePose(tip) || (sign != 1 && sign != -1)) return waypoints;
  const double s = static_cast<double>(sign);

  if (!isRotation(axis)) {
    if (!(max_dist_m > 0.0) || !std::isfinite(max_dist_m)) return waypoints;
    Vec3 d{0.0, 0.0, 0.0};
    d[static_cast<size_t>(axis)] = 1.0;  // X = 0, Y = 1, Z = 2
    if (frame == Frame::Tool) d = rotateVector(d, tip.q);  // the tool axis, in world coordinates
    Pose p = tip;
    for (size_t i = 0; i < 3; ++i) p.pos_m[i] = tip.pos_m[i] + s * max_dist_m * d[i];
    waypoints.push_back(p);
    return waypoints;
  }

  if (!(step_rad > 0.0) || !std::isfinite(step_rad) || !(max_rot_rad > 0.0) || !std::isfinite(max_rot_rad))
    return waypoints;
  if (max_rot_rad / step_rad > static_cast<double>(kMaxRotationWaypoints)) return waypoints;
  Vec3 ax{0.0, 0.0, 0.0};
  ax[static_cast<size_t>(axis) - 3] = 1.0;  // Rx = 3, Ry = 4, Rz = 5
  for (int k = 1; static_cast<double>(k) * step_rad <= max_rot_rad + 1e-9; ++k) {
    const Quat dq = axisAngleToQuat(ax, s * static_cast<double>(k) * step_rad);
    Pose p;
    p.pos_m = tip.pos_m;  // position pinned: rotation about the axis THROUGH the tip
    p.q = frame == Frame::Tool ? quatMul(tip.q, dq) : quatMul(dq, tip.q);
    waypoints.push_back(p);
  }
  return waypoints;
}

std::vector<Pose> pivotWaypoints(const Pose& tip, const Vec3& pivot_world_m, double angle_rad, double step_rad) {
  std::vector<Pose> waypoints;
  const double total = std::fabs(angle_rad);
  if (!finitePose(tip) || !std::isfinite(angle_rad) || total < 1e-6) return waypoints;
  if (!(step_rad > 0.0) || !std::isfinite(step_rad)) return waypoints;
  if (!std::isfinite(pivot_world_m[0]) || !std::isfinite(pivot_world_m[1]) || !std::isfinite(pivot_world_m[2]))
    return waypoints;
  if (total / step_rad > static_cast<double>(kMaxRotationWaypoints)) return waypoints;

  const Vec3 rel0{tip.pos_m[0] - pivot_world_m[0], tip.pos_m[1] - pivot_world_m[1],
                  tip.pos_m[2] - pivot_world_m[2]};  // flange arm from the pivot
  const double sign = angle_rad >= 0.0 ? 1.0 : -1.0;
  const int n = std::max(1, static_cast<int>(std::ceil(total / step_rad - 1e-9)));
  const double dstep = total / static_cast<double>(n);  // land EXACTLY on the angle
  const Vec3 world_y{0.0, 1.0, 0.0};
  waypoints.reserve(static_cast<size_t>(n));
  for (int k = 1; k <= n; ++k) {
    const Quat dq = axisAngleToQuat(world_y, sign * static_cast<double>(k) * dstep);
    const Vec3 rel = rotateVector(rel0, dq);
    Pose p;
    p.pos_m = {pivot_world_m[0] + rel[0], pivot_world_m[1] + rel[1], pivot_world_m[2] + rel[2]};
    p.q = quatMul(dq, tip.q);  // world pre-multiply
    waypoints.push_back(p);
  }
  return waypoints;
}

}  // namespace rmc::motion
