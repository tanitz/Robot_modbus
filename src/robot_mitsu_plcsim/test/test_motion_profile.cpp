// Motion as the operator sees it in SIM mode: recorded position / speed
// traces (one sample per module cycle) of JOG at several speeds, classic
// moves and CT blocks with many short segments. What is pinned:
//   * ramps: the speed never changes by more than accel * dt per cycle
//     (the cycle an axis ARRIVES reports speed 0 at once - up to two steps);
//   * cruise at exactly the commanded speed;
//   * no stall and no dip at a slot boundary of a continuous-path table;
//   * the block ends exactly on its last point, in about the planned time;
//   * a JOG into a stroke limit decelerates onto the limit.
// The CT blocks are built the way a PC builds them from a path and segment
// times: every axis gets speed = |travel| / segment time, pattern 3, the
// last point pattern 0, plus a guard point behind it.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "rig.hpp"

using plcsim::AxState;
using plcsim::PlcConfig;
using plcsim_test::Joints;
using plcsim_test::Rig;
namespace bm = plcsim::bm;

namespace {

constexpr double kDt = 0.004;
constexpr double kPi = 3.14159265358979323846;

struct Trace {
  std::vector<std::array<double, 6>> pos, vel;
  std::vector<std::array<int, 6>> slot;
  std::vector<uint16_t> busy;
  size_t size() const { return pos.size(); }
  void sample(const Rig& rig) {
    std::array<double, 6> p{}, v{};
    std::array<int, 6> s{};
    for (int n = 0; n < 6; ++n) {
      const plcsim::Axis& ax = rig.plc.module().axis(n);
      p[static_cast<size_t>(n)] = ax.pos_deg;
      v[static_cast<size_t>(n)] = ax.vel_dps;
      s[static_cast<size_t>(n)] = ax.slot;
    }
    pos.push_back(p);
    vel.push_back(v);
    slot.push_back(s);
    busy.push_back(rig.plc.module().busyMask());
  }
  /// Index of the first / last sample with this axis moving (-1 = never).
  int first(int axis) const {
    for (size_t i = 0; i < vel.size(); ++i) {
      if (vel[i][static_cast<size_t>(axis)] != 0.0) return static_cast<int>(i);
    }
    return -1;
  }
  int last(int axis) const {
    for (size_t i = vel.size(); i-- > 0;) {
      if (vel[i][static_cast<size_t>(axis)] != 0.0) return static_cast<int>(i);
    }
    return -1;
  }
  /// Largest |speed change| between two consecutive samples, in units of
  /// accel * dt. `skip_to_zero`: leave out the samples where the speed goes
  /// to exactly 0 (arrival on a point / reversal point).
  double maxStep(int axis, double accel, bool skip_to_zero) const {
    double m = 0.0;
    for (size_t i = 1; i < vel.size(); ++i) {
      const double v0 = vel[i - 1][static_cast<size_t>(axis)];
      const double v1 = vel[i][static_cast<size_t>(axis)];
      if (skip_to_zero && v1 == 0.0) continue;
      m = std::max(m, std::fabs(v1 - v0) / (accel * kDt));
    }
    return m;
  }
};

void scanRec(Rig& rig, Trace& tr, int n = 1) {
  for (int i = 0; i < n; ++i) {
    rig.scan();
    tr.sample(rig);
  }
}

bool runToRest(Rig& rig, Trace& tr, int max_scans = 20000) {
  scanRec(rig, tr, 2);
  for (int i = 0; i < max_scans && (rig.busy() != 0 || !rig.atRest()); ++i) scanRec(rig, tr);
  scanRec(rig, tr, 3);
  return rig.busy() == 0 && rig.atRest();
}

struct Block {
  Joints start{};
  std::vector<Joints> pts;
  std::vector<double> seg_s;
  double planS() const {
    double t = 0.0;
    for (double s : seg_s) t += s;
    return t;
  }
};

std::array<int32_t, 6> segSpeeds(const Joints& from, const Joints& to, double seg_s) {
  std::array<int32_t, 6> out{};
  for (size_t n = 0; n < 6; ++n) {
    const double dps = std::fabs(static_cast<double>(to[n]) - static_cast<double>(from[n])) / seg_s;
    out[n] = static_cast<int32_t>(std::max(1L, std::lround(dps * 60000.0)));
  }
  return out;
}

/// Load point k (0-based) of the block into slot k + 1.
::testing::AssertionResult loadPoint(Rig& rig, const Block& b, size_t k) {
  const Joints& from = k == 0 ? b.start : b.pts[k - 1];
  const int32_t p = (k + 1 == b.pts.size()) ? 0 : 3;
  rig.setTargets(b.pts[k]);
  if (!rig.ctCommandEx(1, static_cast<int32_t>(k) + 1, {{p, p, p, p, p, p}}, segSpeeds(from, b.pts[k], b.seg_s[k]))) {
    return ::testing::AssertionFailure() << "no Ct_Ack for point " << k;
  }
  if (rig.lastReject() != 0) return ::testing::AssertionFailure() << "point " << k << " rejected " << rig.lastReject();
  return ::testing::AssertionSuccess();
}

::testing::AssertionResult loadGuard(Rig& rig, const Block& b) {
  const size_t n = b.pts.size();
  const Joints& from = n >= 2 ? b.pts[n - 2] : b.start;
  rig.setTargets(b.pts.back());
  if (!rig.ctCommandEx(1, static_cast<int32_t>(n) + 1, {{0, 0, 0, 0, 0, 0}}, segSpeeds(from, b.pts.back(), b.seg_s.back()))) {
    return ::testing::AssertionFailure() << "no Ct_Ack for the guard point";
  }
  if (rig.lastReject() != 0) return ::testing::AssertionFailure() << "guard rejected " << rig.lastReject();
  return ::testing::AssertionSuccess();
}

PlcConfig cfgAt(const Joints& start, double accel) {
  PlcConfig cfg;
  cfg.module.accel_deg_s2 = accel;
  for (size_t n = 0; n < 6; ++n) cfg.start_deg[n] = static_cast<double>(start[n]);
  return cfg;
}

/// Whole block loaded, then armed (the MOVEL way).
void runBlock(Rig& rig, const Block& b, Trace& tr) {
  rig.cmdBit(6, true);
  rig.scan();
  for (size_t k = 0; k < b.pts.size(); ++k) ASSERT_TRUE(loadPoint(rig, b, k));
  ASSERT_TRUE(loadGuard(rig, b));
  ASSERT_EQ(1, rig.ctArm());
  tr.sample(rig);
  ASSERT_TRUE(runToRest(rig, tr));
}

/// Position of the time plan (linear between the points) at time t.
double planAt(const Block& b, int axis, double t) {
  double t0 = 0.0;
  double from = static_cast<double>(b.start[static_cast<size_t>(axis)]);
  for (size_t k = 0; k < b.pts.size(); ++k) {
    const double to = static_cast<double>(b.pts[k][static_cast<size_t>(axis)]);
    if (t <= t0 + b.seg_s[k]) return from + (to - from) * std::max(0.0, t - t0) / b.seg_s[k];
    t0 += b.seg_s[k];
    from = to;
  }
  return from;
}

/// Largest distance between the trace and the time plan, the plan clock
/// starting at the axes' first moving sample.
double maxLag(const Block& b, const Trace& tr, int axis) {
  int i0 = -1;
  for (int n = 0; n < 6; ++n) {
    const int f = tr.first(n);
    if (f >= 0 && (i0 < 0 || f < i0)) i0 = f;
  }
  double m = 0.0;
  for (size_t i = static_cast<size_t>(std::max(i0, 0)); i < tr.size(); ++i) {
    const double t = (static_cast<double>(i) - static_cast<double>(i0) + 1.0) * kDt;
    m = std::max(m, std::fabs(tr.pos[i][static_cast<size_t>(axis)] - planAt(b, axis, t)));
  }
  return m;
}

double motionS(const Trace& tr) {
  int i0 = -1, i1 = -1;
  for (int n = 0; n < 6; ++n) {
    const int f = tr.first(n), l = tr.last(n);
    if (f >= 0 && (i0 < 0 || f < i0)) i0 = f;
    if (l > i1) i1 = l;
  }
  return i0 < 0 ? 0.0 : static_cast<double>(i1 - i0 + 2) * kDt;  // + the arrival cycle
}

Block lineBlock(int n_pts, double seg_s) {
  Block b;
  for (int k = 1; k <= n_pts; ++k) {
    b.pts.push_back(Joints{{static_cast<float>(k * 1.5), static_cast<float>(-k * 0.75), static_cast<float>(k * 0.3), 0.0f,
                            static_cast<float>(k * 0.02), 0.0f}});
    b.seg_s.push_back(seg_s);
  }
  return b;
}

/// Joint profiles as a Cartesian line gives them: one axis at a constant
/// rate, one that turns round in the middle, eased ones, a slow one and a
/// small oscillation that reverses six times.
Block curveBlock(int n_pts, double seg_s) {
  Block b;
  b.start = Joints{{10, 5, -20, 0, 30, 0}};
  for (int k = 1; k <= n_pts; ++k) {
    const double u = static_cast<double>(k) / n_pts;
    b.pts.push_back(Joints{{static_cast<float>(10 + 40 * u), static_cast<float>(5 + 12 * std::sin(kPi * u)),
                            static_cast<float>(-20 + 25 * u * u), static_cast<float>(9 * u * u * (3 - 2 * u)),
                            static_cast<float>(30 - 8 * (1 - std::cos(kPi * u)) / 2),
                            static_cast<float>(0.05 * std::sin(6 * kPi * u))}});
    b.seg_s.push_back(seg_s);
  }
  return b;
}

}  // namespace

// ---------------------------------------------------------------------------
// JOG
// ---------------------------------------------------------------------------

class JogProfile : public ::testing::TestWithParam<int> {};

TEST_P(JogProfile, RampCruiseAtTheSpeedPercentAndRampDown) {
  const int pct = GetParam();
  const double accel = 400.0;
  const double v_cmd = pct * 20000.0 / 60000.0;  // deg/s: pct % of 2,000,000 units
  Rig rig;
  rig.bringUp();
  rig.w32(112, pct);
  rig.scan();
  Trace tr;
  rig.w(126, 0x0001);  // J1+
  const int hold = 250;  // 1 s
  scanRec(rig, tr, hold);
  rig.w(126, 0);
  ASSERT_TRUE(runToRest(rig, tr, 500));

  const int i0 = tr.first(0), i1 = tr.last(0);
  ASSERT_GE(i0, 0);
  const int ramp = static_cast<int>(std::ceil(v_cmd / (accel * kDt)));  // cycles from 0 to cruise
  // Ramp up: one step of accel * dt per cycle, never more, never backwards.
  for (int i = i0; i < i0 + ramp; ++i) {
    const double expect = std::min(v_cmd, (i - i0 + 1) * accel * kDt);
    EXPECT_NEAR(expect, tr.vel[static_cast<size_t>(i)][0], 1e-9) << "cycle " << i - i0;
  }
  // Cruise: exactly the commanded speed for as long as the signal is held.
  for (int i = i0 + ramp; i < hold; ++i) {
    ASSERT_NEAR(v_cmd, tr.vel[static_cast<size_t>(i)][0], 1e-9) << "cycle " << i;
  }
  EXPECT_EQ(pct * 20000, std::lround(tr.vel[static_cast<size_t>(hold - 1)][0] * 60000.0));
  // Ramp down after the release: monotonic, at the same rate, to exactly 0.
  for (int i = hold + 1; i <= i1 + 1; ++i) {
    const double dv = tr.vel[static_cast<size_t>(i)][0] - tr.vel[static_cast<size_t>(i - 1)][0];
    EXPECT_LE(dv, 1e-9) << "cycle " << i;
    EXPECT_GE(dv, -accel * kDt - 1e-9) << "cycle " << i;
  }
  EXPECT_LE(i1 + 1 - hold, ramp + 2) << "stops within the ramp time";
  EXPECT_LE(tr.maxStep(0, accel, false), 1.0 + 1e-6);
  // Distance: the two ramps cancel, so it is the speed times the hold time.
  const double moved = tr.pos.back()[0];
  EXPECT_NEAR(v_cmd * hold * kDt, moved, v_cmd * 3 * kDt + 1e-9);
  // The trace is a real integral: position step = speed * dt in every cycle.
  for (size_t i = 1; i < tr.size(); ++i) {
    ASSERT_NEAR(tr.vel[i][0] * kDt, tr.pos[i][0] - tr.pos[i - 1][0], 1e-12) << "cycle " << i;
  }
  for (int n = 1; n < 6; ++n) EXPECT_EQ(0.0, tr.pos.back()[static_cast<size_t>(n)]);
}

INSTANTIATE_TEST_SUITE_P(SpeedPercent, JogProfile, ::testing::Values(1, 10, 25, 50, 100));

TEST(JogProfile, SpeedChangeWhileHeldRampsToTheNewSpeed) {
  Rig rig;
  rig.bringUp();
  rig.w32(112, 20);
  rig.w(126, 0x0002);  // J1-
  Trace tr;
  scanRec(rig, tr, 100);
  EXPECT_NEAR(-20 * 20000.0 / 60000.0, tr.vel.back()[0], 1e-9);
  rig.w32(112, 80);
  scanRec(rig, tr, 100);
  EXPECT_NEAR(-80 * 20000.0 / 60000.0, tr.vel.back()[0], 1e-9);
  rig.w32(112, 30);
  scanRec(rig, tr, 100);
  EXPECT_NEAR(-30 * 20000.0 / 60000.0, tr.vel.back()[0], 1e-9);
  rig.w(126, 0);
  ASSERT_TRUE(runToRest(rig, tr, 500));
  EXPECT_LE(tr.maxStep(0, 400.0, false), 1.0 + 1e-6) << "every change is a ramp";
  for (size_t i = 1; i < tr.size(); ++i) ASSERT_LE(tr.vel[i][0], 0.0) << "never the other way";
}

TEST(JogProfile, IntoTheStrokeLimitDeceleratesOntoIt) {
  const double accel = 400.0;
  PlcConfig cfg;
  cfg.start_deg = {{0, 70, 0, 0, 0, 0}};  // J2: limit +77
  Rig rig(cfg);
  rig.bringUp();
  rig.w32(112, 100);
  rig.w(126, 0x0004);  // J2+
  Trace tr;
  scanRec(rig, tr, 200);
  const int i1 = tr.last(1);
  ASSERT_GE(i1, 0);
  EXPECT_DOUBLE_EQ(77.0, tr.pos.back()[1]) << "exactly on the limit";
  double vmax = 0.0;
  for (const auto& v : tr.vel) vmax = std::max(vmax, v[1]);
  EXPECT_NEAR(100 * 20000.0 / 60000.0, vmax, 1e-9) << "it did reach full speed before the limit";
  // It slowed down before the limit instead of running into it at speed:
  // every step is a ramp step, the arrival cycle at most two.
  EXPECT_LE(tr.maxStep(1, accel, true), 1.0 + 1e-6);
  EXPECT_LE(tr.maxStep(1, accel, false), 2.0 + 1e-6);
  EXPECT_LT(tr.vel[static_cast<size_t>(i1)][1], 2 * accel * kDt + 1e-9) << "last moving cycle is slow";
  for (size_t i = 1; i < tr.size(); ++i) {
    ASSERT_GE(tr.pos[i][1], tr.pos[i - 1][1]) << "no overshoot, no pull-back";
    ASSERT_LE(tr.pos[i][1], 77.0);
  }
  EXPECT_EQ(0, rig.busy()) << "not BUSY at the limit";
  EXPECT_EQ(0, rig.r32(214)) << "no axis error";
  EXPECT_TRUE(rig.saw("stroke_limit axis=2"));
  EXPECT_EQ(0x0004, rig.r(126)) << "the ladder still holds the JOG bit";

  // Pressed again towards the limit: nothing moves. Away from it: at once.
  rig.w(126, 0);
  rig.scan(3);
  rig.w(126, 0x0004);
  rig.scan(30);
  EXPECT_DOUBLE_EQ(77.0, rig.plc.module().axis(1).pos_deg);
  EXPECT_EQ(0, rig.busy());
  rig.w(126, 0x0008);  // J2-
  rig.scan(30);
  EXPECT_LT(rig.plc.module().axis(1).pos_deg, 76.9);
  rig.w(126, 0);
  ASSERT_TRUE(rig.until([&] { return rig.atRest() && rig.busy() == 0; }, 200));
}

TEST(JogProfile, ReleasedJustBeforeTheLimitStopsBeforeIt) {
  PlcConfig cfg;
  cfg.start_deg = {{0, 70, 0, 0, 0, 0}};
  Rig rig(cfg);
  rig.bringUp();
  rig.w32(112, 100);
  rig.w(126, 0x0004);
  ASSERT_TRUE(rig.until([&] { return rig.plc.module().axis(1).pos_deg > 74.0; }, 500));
  rig.w(126, 0);
  ASSERT_TRUE(rig.until([&] { return rig.atRest() && rig.busy() == 0; }, 200));
  EXPECT_LT(rig.plc.module().axis(1).pos_deg, 77.0);
  EXPECT_FALSE(rig.saw("stroke_limit"));
}

TEST(JogProfile, AnAxisBeyondALimitIsNotPulledBackAndJogsHome) {
  Rig rig;
  rig.bringUp();
  ASSERT_EQ("OK", rig.plc.command("pos 0,80,0,0,0,0"));  // J2 beyond +77
  rig.w32(112, 50);
  rig.w(126, 0x0004);  // further out
  rig.scan(30);
  EXPECT_DOUBLE_EQ(80.0, rig.plc.module().axis(1).pos_deg) << "neither moved outwards nor snapped to the limit";
  EXPECT_EQ(0, rig.busy());
  EXPECT_TRUE(rig.saw("stroke_limit axis=2"));
  rig.w(126, 0x0008);  // back inside
  rig.scan(100);
  EXPECT_LT(rig.plc.module().axis(1).pos_deg, 79.0);
  rig.w(126, 0);
  ASSERT_TRUE(rig.until([&] { return rig.atRest() && rig.busy() == 0; }, 200));
}

// ---------------------------------------------------------------------------
// Classic point_move
// ---------------------------------------------------------------------------

struct MoveCase {
  const char* name;
  float deg;
  int pct;
  double accel;
};

class MoveProfile : public ::testing::TestWithParam<MoveCase> {};

TEST_P(MoveProfile, TrapezoidOrTriangleEndingOnTheTarget) {
  const MoveCase c = GetParam();
  const double v_cmd = c.pct * 20000.0 / 60000.0;
  PlcConfig cfg;
  cfg.module.accel_deg_s2 = c.accel;
  Rig rig(cfg);
  rig.bringUp();
  Trace tr;
  rig.pointMove(Rig::j(c.deg), c.pct);
  ASSERT_TRUE(runToRest(rig, tr));
  const int i0 = tr.first(0), i1 = tr.last(0);
  ASSERT_GE(i0, 0);

  EXPECT_DOUBLE_EQ(static_cast<double>(c.deg), tr.pos.back()[0]) << "exactly on the target";
  double vmax = 0.0;
  for (size_t i = 1; i < tr.size(); ++i) {
    ASSERT_GE(tr.pos[i][0], tr.pos[i - 1][0]) << "never backwards, cycle " << i;
    ASSERT_LE(tr.pos[i][0], static_cast<double>(c.deg)) << "no overshoot, cycle " << i;
    vmax = std::max(vmax, tr.vel[i][0]);
  }
  EXPECT_LE(tr.maxStep(0, c.accel, true), 1.0 + 1e-6) << "ramps at the configured acceleration";
  EXPECT_LE(tr.maxStep(0, c.accel, false), 2.0 + 1e-6) << "the arrival cycle reports 0 at once";
  // One hump: up, (flat), down.
  bool falling = false;
  for (int i = i0 + 1; i <= i1; ++i) {
    const double dv = tr.vel[static_cast<size_t>(i)][0] - tr.vel[static_cast<size_t>(i - 1)][0];
    if (dv < -1e-9) falling = true;
    if (falling) {
      ASSERT_LE(dv, 1e-9) << "speed rises again at cycle " << i;
    }
  }
  const double d = static_cast<double>(c.deg);
  const double t_move = (i1 - i0 + 2) * kDt;
  if (d > v_cmd * v_cmd / c.accel + 4 * v_cmd * kDt) {
    EXPECT_NEAR(v_cmd, vmax, 1e-9) << "cruise at the commanded speed";
    EXPECT_NEAR(d / v_cmd + v_cmd / c.accel, t_move, 4 * kDt);
  } else {
    EXPECT_LT(vmax, v_cmd + 1e-9);
    EXPECT_NEAR(std::sqrt(c.accel * d), vmax, 2 * c.accel * kDt) << "triangular: peak = sqrt(a d)";
    EXPECT_NEAR(2 * std::sqrt(d / c.accel), t_move, 4 * kDt);
  }
}

INSTANTIATE_TEST_SUITE_P(
    Moves, MoveProfile,
    ::testing::Values(MoveCase{"long_100", 60.0f, 100, 400.0}, MoveCase{"long_10", 20.0f, 10, 400.0},
                      MoveCase{"mid_30", 40.0f, 30, 400.0}, MoveCase{"short_100", 5.0f, 100, 400.0},
                      MoveCase{"tiny_50", 0.5f, 50, 400.0}, MoveCase{"long_100_soft", 60.0f, 100, 100.0},
                      MoveCase{"short_100_soft", 5.0f, 100, 100.0}, MoveCase{"long_100_stiff", 60.0f, 100, 2000.0}),
    [](const ::testing::TestParamInfo<MoveCase>& info) { return std::string(info.param.name); });

// ---------------------------------------------------------------------------
// CT blocks with many short segments
// ---------------------------------------------------------------------------

class CtProfile : public ::testing::TestWithParam<double> {};

// 40 segments of 150 ms on a straight joint line: every segment asks for
// the same speed, so apart from one ramp at each end the speed must not
// move at all - any dip would be a stall at a slot boundary.
TEST_P(CtProfile, StraightLineOfFortyShortSegmentsFlowsAtConstantSpeed) {
  const double accel = GetParam();
  const Block b = lineBlock(40, 0.15);
  Rig rig(cfgAt(b.start, accel));
  rig.bringUp();
  Trace tr;
  ASSERT_NO_FATAL_FAILURE(runBlock(rig, b, tr));

  const double v_cmd[6] = {10.0, 5.0, 2.0, 0.0, 0.02 / 0.15, 0.0};
  int max_slot = 0;
  for (int n : {0, 1, 2, 4}) {
    const int i0 = tr.first(n), i1 = tr.last(n);
    ASSERT_GE(i0, 0) << "J" << n + 1;
    const int ramp = static_cast<int>(std::ceil(v_cmd[n] / (accel * kDt))) + 1;
    int cruise = 0;
    for (int i = i0 + ramp; i <= i1 - ramp - 1; ++i) {
      ASSERT_NEAR(v_cmd[n], std::fabs(tr.vel[static_cast<size_t>(i)][static_cast<size_t>(n)]), 1e-4)
          << "J" << n + 1 << " cycle " << i << " slot " << tr.slot[static_cast<size_t>(i)][static_cast<size_t>(n)];
      ++cruise;
    }
    EXPECT_GT(cruise, 1300) << "J" << n + 1 << ": nearly the whole 6 s is cruise";
    EXPECT_LE(tr.maxStep(n, accel, true), 1.0 + 1e-6) << "J" << n + 1;
    EXPECT_LE(tr.maxStep(n, accel, false), 2.0 + 1e-6) << "J" << n + 1;
    // The slot number counts up one by one: no slot skipped, none repeated.
    int last_slot = 1;
    for (int i = i0; i <= i1; ++i) {
      const int s = tr.slot[static_cast<size_t>(i)][static_cast<size_t>(n)];
      ASSERT_TRUE(s == last_slot || s == last_slot + 1) << "J" << n + 1 << " cycle " << i << ": " << last_slot << " -> " << s;
      last_slot = s;
    }
    EXPECT_EQ(40, last_slot) << "J" << n + 1;
    max_slot = std::max(max_slot, last_slot);
    // (1e-5 deg is the module's position unit; the target itself is a float32.)
    EXPECT_NEAR(static_cast<double>(b.pts.back()[static_cast<size_t>(n)]), tr.pos.back()[static_cast<size_t>(n)], 1e-5);
  }
  EXPECT_EQ(40, max_slot) << "the guard point behind the last one is not entered";
  EXPECT_DOUBLE_EQ(0.0, tr.pos.back()[3]);
  // 6 s of plan plus half a ramp at each end.
  EXPECT_NEAR(b.planS() + 10.0 / accel, motionS(tr), 0.03);
  EXPECT_LT(maxLag(b, tr, 0), 10.0 * 10.0 / accel / 2 + 0.2) << "behind the time plan by the ramp only";
  rig.scan();
  for (int n = 0; n < 6; ++n) EXPECT_NEAR(b.pts.back()[static_cast<size_t>(n)], rig.actual(n), 1e-4f);
}

// 60 segments of 100 ms on a curved joint path (speeds change at every
// point, one axis turns round, one oscillates).
TEST_P(CtProfile, CurvedPathOfSixtySegmentsHasNoStallAndNoSpeedJump) {
  const double accel = GetParam();
  const Block b = curveBlock(60, 0.1);
  Rig rig(cfgAt(b.start, accel));
  rig.bringUp();
  Trace tr;
  ASSERT_NO_FATAL_FAILURE(runBlock(rig, b, tr));

  for (int n = 0; n < 6; ++n) {
    EXPECT_NEAR(static_cast<double>(b.pts.back()[static_cast<size_t>(n)]), tr.pos.back()[static_cast<size_t>(n)], 1e-9)
        << "J" << n + 1 << " ends on the last point";
    // A reversal point is a stop at the point (assumption M13): the speed
    // may go to 0 there in one cycle. Everywhere else it is a ramp.
    EXPECT_LE(tr.maxStep(n, accel, true), 1.0 + 1e-6) << "J" << n + 1;
    EXPECT_LE(tr.maxStep(n, accel, false), 2.0 + 1e-6) << "J" << n + 1;
  }
  // J1 runs at a constant rate (40 deg in 6 s): between its two ramps it
  // never slows down, whatever the other axes do at their slot boundaries.
  {
    const int i0 = tr.first(0), i1 = tr.last(0);
    const double v = 40.0 / 6.0;
    const int ramp = static_cast<int>(std::ceil(v / (accel * kDt))) + 1;
    for (int i = i0 + ramp; i <= i1 - ramp - 1; ++i) {
      ASSERT_NEAR(v, tr.vel[static_cast<size_t>(i)][0], 1e-4) << "cycle " << i;
    }
  }
  // No axis ever rests inside the block except where its own path turns.
  for (int n : {0, 2, 3, 4}) {
    const int i0 = tr.first(n), i1 = tr.last(n);
    for (int i = i0; i <= i1; ++i) ASSERT_NE(0.0, tr.vel[static_cast<size_t>(i)][static_cast<size_t>(n)]) << "J" << n + 1 << " cycle " << i;
  }
  EXPECT_NEAR(b.planS(), motionS(tr), 0.06 + 15.0 / accel);
  // Close to the time plan all the way (the faster the ramps the closer).
  const double tol = 0.05 + 30.0 / accel;
  for (int n = 0; n < 6; ++n) EXPECT_LT(maxLag(b, tr, n), tol) << "J" << n + 1;
}

// The densest block the table takes: 99 points of 20 ms.
TEST_P(CtProfile, NinetyNinePointsOfTwentyMilliseconds) {
  const double accel = GetParam();
  Block b;
  for (int k = 1; k <= 99; ++k) {
    const double u = k / 99.0;
    b.pts.push_back(Joints{{static_cast<float>(33 * u), static_cast<float>(10 * std::sin(2 * kPi * u)), 0, 0, 0, 0}});
    b.seg_s.push_back(0.02);
  }
  Rig rig(cfgAt(b.start, accel));
  rig.bringUp();
  Trace tr;
  ASSERT_NO_FATAL_FAILURE(runBlock(rig, b, tr));
  EXPECT_NEAR(33.0, tr.pos.back()[0], 1e-6);
  EXPECT_NEAR(0.0, tr.pos.back()[1], 1e-6);
  for (int n : {0, 1}) {
    EXPECT_LE(tr.maxStep(n, accel, true), 1.0 + 1e-6) << "J" << n + 1;
    EXPECT_LE(tr.maxStep(n, accel, false), 2.0 + 1e-6) << "J" << n + 1;
  }
  // J1 (constant 16.67 deg/s): no stall anywhere between its ramps.
  const int i0 = tr.first(0), i1 = tr.last(0);
  const double v = 33.0 / 1.98;
  const int ramp = static_cast<int>(std::ceil(v / (accel * kDt))) + 1;
  for (int i = i0 + ramp; i <= i1 - ramp - 1; ++i) {
    ASSERT_NEAR(v, tr.vel[static_cast<size_t>(i)][0], 2e-3) << "cycle " << i;
  }
  for (size_t i = 1; i < tr.size(); ++i) ASSERT_GE(tr.pos[i][0], tr.pos[i - 1][0]);
  // J2 swings +-10 deg at up to 32 deg/s: it needs its ramps, so it trails
  // the plan - the softer the ramps the more - but it gets there.
  EXPECT_LT(motionS(tr), b.planS() + 0.05 + 50.0 / accel);
}

INSTANTIATE_TEST_SUITE_P(Accel, CtProfile, ::testing::Values(100.0, 400.0, 2000.0));

// Speeds that differ from point to point: slower before a slower point,
// faster after the switch - continuous, never to rest in between.
TEST(CtProfile, FastSlowFastSegmentsBlendWithoutStopping) {
  const double accel = 400.0;
  Block b;
  double x = 0.0;
  for (int k = 1; k <= 20; ++k) {
    x += ((k % 4 < 2) ? 30.0 : 6.0) * 0.2;
    b.pts.push_back(Rig::j(static_cast<float>(x)));
    b.seg_s.push_back(0.2);
  }
  Rig rig(cfgAt(b.start, accel));
  rig.bringUp();
  Trace tr;
  ASSERT_NO_FATAL_FAILURE(runBlock(rig, b, tr));
  const int i0 = tr.first(0), i1 = tr.last(0);
  double vmin = 1e9, vmax = 0.0;
  for (int i = i0 + 20; i <= i1 - 20; ++i) {
    vmin = std::min(vmin, tr.vel[static_cast<size_t>(i)][0]);
    vmax = std::max(vmax, tr.vel[static_cast<size_t>(i)][0]);
  }
  // (1e-3: the segment speeds are rounded to the module's speed unit.)
  EXPECT_NEAR(6.0, vmin, 1e-3) << "never below the slow segments' speed";
  EXPECT_NEAR(30.0, vmax, 1e-3);
  EXPECT_LE(tr.maxStep(0, accel, true), 1.0 + 1e-6);
  EXPECT_NEAR(72.0, tr.pos.back()[0], 1e-6);
  // Every change costs ramp time: later than the plan, but bounded.
  EXPECT_GT(motionS(tr), b.planS());
  EXPECT_LT(motionS(tr), b.planS() + 0.5);
}

// The reference PC's "drip feed": six points before the arm, the rest
// written while the block already flows (one handshake about every 40 ms).
TEST(CtProfile, DripFedBlockFlowsLikeAPreloadedOne) {
  const double accel = 400.0;
  const Block b = curveBlock(40, 0.1);
  Rig rig(cfgAt(b.start, accel));
  rig.bringUp();
  rig.cmdBit(6, true);
  rig.scan();
  const size_t prefill = 6;
  for (size_t k = 0; k < prefill; ++k) ASSERT_TRUE(loadPoint(rig, b, k));
  ASSERT_TRUE(loadGuard(rig, b));
  ASSERT_EQ(1, rig.ctArm());
  const int log_at_arm = static_cast<int>(rig.log.size());
  Trace tr;
  tr.sample(rig);
  for (size_t k = prefill; k < b.pts.size(); ++k) {
    // loadPoint scans once for the handshake; record around it.
    const Joints& from = b.pts[k - 1];
    const int32_t p = (k + 1 == b.pts.size()) ? 0 : 3;
    rig.setTargets(b.pts[k]);
    uint16_t regs[30];
    auto put = [&regs](int idx, int32_t v) {
      regs[idx] = static_cast<uint16_t>(static_cast<uint32_t>(v) & 0xFFFF);
      regs[idx + 1] = static_cast<uint16_t>(static_cast<uint32_t>(v) >> 16);
    };
    const std::array<int32_t, 6> spd = segSpeeds(from, b.pts[k], b.seg_s[k]);
    put(0, 1);
    put(2, ++rig.ct_seq);
    put(4, static_cast<int32_t>(k) + 1);
    for (int n = 0; n < 6; ++n) {
      put(6 + 2 * n, p);
      put(18 + 2 * n, spd[static_cast<size_t>(n)]);
    }
    ASSERT_EQ(0, rig.plc.writeHolding(150, 30, regs));
    scanRec(rig, tr);
    ASSERT_EQ(rig.ct_seq, rig.r32(180));
    ASSERT_EQ(0, rig.lastReject()) << "point " << k;
    scanRec(rig, tr, 9);
  }
  ASSERT_TRUE(runToRest(rig, tr));
  EXPECT_LT(rig.eventIndex("axis_error", log_at_arm), 0) << "no stale slot was run into";
  EXPECT_LT(rig.eventIndex("stop_latch", log_at_arm), 0);
  for (int n = 0; n < 6; ++n) {
    EXPECT_NEAR(static_cast<double>(b.pts.back()[static_cast<size_t>(n)]), tr.pos.back()[static_cast<size_t>(n)], 1e-9) << "J" << n + 1;
    EXPECT_LE(tr.maxStep(n, accel, true), 1.0 + 1e-6) << "J" << n + 1;
    EXPECT_LT(maxLag(b, tr, n), 0.25) << "J" << n + 1;
  }
  const int i0 = tr.first(0), i1 = tr.last(0);
  for (int i = i0 + 8; i <= i1 - 8; ++i) ASSERT_NEAR(10.0, tr.vel[static_cast<size_t>(i)][0], 1e-4) << "cycle " << i;
  EXPECT_NEAR(b.planS(), motionS(tr), 0.06);
}

// Model trait (assumption M16, nothing synchronises the axes): a table
// point with ZERO travel for an axis takes that axis no time. An axis that
// rests for some segments in the middle of a block therefore runs AHEAD of
// the others: it starts its next move as soon as it reaches the rest
// position. The block still ends on the right point, but the joint path
// between differs from the plan. (Whether the real module does the same is
// one of the things to verify on the machine.)
TEST(CtProfile, ModelTraitAxisWithZeroTravelSegmentsRunsAhead) {
  Block b;
  // J1 moves all the time. J2: 2 deg, then rests for three segments, then 2 deg more.
  const float j2[6] = {1, 2, 2, 2, 2, 4};
  for (int k = 1; k <= 6; ++k) {
    b.pts.push_back(Rig::j(static_cast<float>(3 * k), j2[k - 1]));
    b.seg_s.push_back(0.3);
  }
  Rig rig(cfgAt(b.start, 400.0));
  rig.bringUp();
  Trace tr;
  ASSERT_NO_FATAL_FAILURE(runBlock(rig, b, tr));
  EXPECT_NEAR(18.0, tr.pos.back()[0], 1e-9);
  EXPECT_NEAR(4.0, tr.pos.back()[1], 1e-9);
  // When J2 enters slot 6, J1 is only at the end of slot 2 / the start of
  // slot 3 (the plan says: both enter slot 6 together).
  int j1_slot_when_j2_in_6 = 0;
  for (size_t i = 0; i < tr.size(); ++i) {
    if (tr.slot[i][1] == 6 && tr.vel[i][1] != 0.0) {
      j1_slot_when_j2_in_6 = tr.slot[i][0];
      break;
    }
  }
  EXPECT_GE(j1_slot_when_j2_in_6, 2);
  EXPECT_LE(j1_slot_when_j2_in_6, 3);
  const int j2_done = tr.last(1), j1_done = tr.last(0);
  EXPECT_LT((j2_done + 1) * kDt, (j1_done + 1) * kDt - 0.8) << "J2 arrives about 0.9 s (three segments) early";
}

// Model trait (M16) seen from a streaming PC (found with a real-time wire
// trace, 2026-11-19): an axis whose travel is ZERO in every point fed so
// far runs through all of them in ONE module cycle and stands on whatever
// the table holds behind them. A rolling terminator written AFTER the point
// that replaces the old terminator leaves one handshake in which the table
// reads "point (pattern 3), then the slot behind it" - that axis flows into
// that slot: an empty one gives axis error 1B24 (alarm stop), a slot left
// from an earlier block moves the axis to that block's old target. Writing
// the new terminator FIRST and then overwriting the old one is safe.
// (The real module processes positioning data per operation cycle, 0.888 /
// 1.777 ms on the FX5-80SSC-G, so it would outrun the feed as well -
// OPEN_ISSUES "plcsim (follow-up)" PF7.)
namespace {
struct RollingCase {
  bool terminator_first;
  bool stale_slot;
};
void rollingTerminator(const RollingCase& c, Rig& rig) {
  rig.bringUp();
  rig.cmdBit(6, true);
  rig.scan();
  const int32_t v10 = 600000;  // 10 deg/s for J1's 1 deg per point, 1 unit for the resting axes
  const std::array<int32_t, 6> spd{{v10, 1, 1, 1, 1, 1}};
  auto point = [&](int32_t slot, float j1, float j2, int32_t pat, const std::array<int32_t, 6>& sp) {
    rig.setTargets(Rig::j(j1, j2));
    ASSERT_TRUE(rig.ctCommandEx(1, slot, {{pat, pat, pat, pat, pat, pat}}, sp));
    ASSERT_EQ(0, rig.lastReject());
  };
  if (c.stale_slot) point(5, 0.0f, 5.0f, 0, {{v10, v10, v10, v10, v10, v10}});  // left over from an earlier block: J2 -> 5 deg
  for (int k = 1; k <= 3; ++k) point(k, static_cast<float>(k), 0.0f, 3, spd);
  point(4, 3.0f, 0.0f, 0, spd);  // terminator behind the preloaded points
  ASSERT_EQ(1, rig.ctArm());
  if (c.terminator_first) {
    point(5, 4.0f, 0.0f, 0, spd);
    point(4, 4.0f, 0.0f, 3, spd);
  } else {
    point(4, 4.0f, 0.0f, 3, spd);
    point(5, 4.0f, 0.0f, 0, spd);
  }
  rig.motionDone();
}
}  // namespace

TEST(CtProfile, ModelTraitRestingAxisOutrunsARollingTerminatorWrittenAfterThePoint) {
  {
    Rig rig;
    ASSERT_NO_FATAL_FAILURE(rollingTerminator({false, false}, rig));
    EXPECT_TRUE(rig.saw("axis_error axis=2 code=0x1B24")) << "empty slot behind the point";
    EXPECT_TRUE(rig.saw("stop_latch on trig=alarm"));
  }
  {
    Rig rig;
    ASSERT_NO_FATAL_FAILURE(rollingTerminator({false, true}, rig));
    EXPECT_FALSE(rig.saw("axis_error"));
    EXPECT_NEAR(5.0, rig.plc.module().axis(1).pos_deg, 1e-9) << "J2 ran to the OLD block's target";
    EXPECT_NEAR(4.0, rig.plc.module().axis(0).pos_deg, 1e-9);
  }
}

TEST(CtProfile, RollingTerminatorWrittenFirstIsSafeForARestingAxis) {
  for (const bool stale : {false, true}) {
    Rig rig;
    ASSERT_NO_FATAL_FAILURE(rollingTerminator({true, stale}, rig));
    EXPECT_FALSE(rig.saw("axis_error")) << "stale=" << stale;
    EXPECT_FALSE(rig.saw("stop_latch on trig=alarm")) << "stale=" << stale;
    EXPECT_NEAR(4.0, rig.plc.module().axis(0).pos_deg, 1e-9) << "stale=" << stale;
    for (int n = 1; n < 6; ++n) EXPECT_EQ(0.0, rig.plc.module().axis(n).pos_deg) << "J" << n + 1 << " stale=" << stale;
  }
}

// Same family: a terminator (pattern 0) ENDS the operation of an axis that
// reaches it. An axis that rests through the preloaded part of a drip-fed
// block reaches the first terminator at once and is finished: a later point
// that moves it is never executed on that axis (no error, the block simply
// ends with that axis short of its target).
TEST(CtProfile, ModelTraitRestingAxisEndsOnTheFirstTerminatorAndMissesLaterPoints) {
  Rig rig;
  rig.bringUp();
  rig.cmdBit(6, true);
  rig.scan();
  const std::array<int32_t, 6> spd{{600000, 600000, 1, 1, 1, 1}};
  auto point = [&](int32_t slot, float j1, float j2, int32_t pat) {
    rig.setTargets(Rig::j(j1, j2));
    ASSERT_TRUE(rig.ctCommandEx(1, slot, {{pat, pat, pat, pat, pat, pat}}, spd));
    ASSERT_EQ(0, rig.lastReject());
  };
  for (int k = 1; k <= 3; ++k) point(k, static_cast<float>(k), 0.0f, 3);
  point(4, 3.0f, 0.0f, 0);
  ASSERT_EQ(1, rig.ctArm());
  point(5, 4.0f, 1.0f, 0);  // terminator first (the safe order), J2 moves in point 4
  point(4, 4.0f, 1.0f, 3);
  ASSERT_TRUE(rig.motionDone());
  EXPECT_NEAR(4.0, rig.plc.module().axis(0).pos_deg, 1e-9);
  EXPECT_EQ(0.0, rig.plc.module().axis(1).pos_deg) << "J2 had already completed on the old terminator";
  EXPECT_FALSE(rig.saw("axis_error"));
}

// FC-SIM: a point whose travel is an exact multiple of speed x cycle time
// could end ~1e-19 deg short of its target through rounding; limitSpeed()
// answers 0 for such a remainder, so the axis never arrived and stayed BUSY
// for ever (the PC then reports a CT timeout with every axis on its target).
// A remainder below one command unit (1e-5 deg) is "arrived". The table is
// the PC's dither of a resting axis (out by a nudge in point 1, pattern 3;
// back and stop in point 2), at speeds that divide the nudge into whole
// cycles, from many start positions (which one hits the rounding is chance).
TEST(CtProfile, DitherThatDividesEvenlyIntoCyclesArrivesAndDropsBusy) {
  int moves = 0, stuck = 0;
  std::string first_stuck;
  for (double start : {0.0, 35.0, -20.5, 16.0, 12.345, -0.731, 43.2, 59.99999, -50.5, 7.77777}) {
    PlcConfig cfg;
    for (int n = 0; n < 6; ++n) cfg.start_deg[static_cast<size_t>(n)] = start + 0.37 * n;
    Rig rig(cfg);
    rig.bringUp();
    rig.cmdBit(6, true);
    rig.scan();
    bool rig_stuck = false;
    for (double nudge : {0.001, 0.002, 0.01}) {
      for (int cycles : {1, 2, 3, 4, 5, 6, 8, 10, 20, 25}) {
        if (rig_stuck) break;  // this rig is stuck for good: next start position
        const double dps = nudge / (kDt * cycles);
        const auto speed = static_cast<int32_t>(std::lround(dps * 60000.0));
        Joints out, back;
        for (int n = 0; n < 6; ++n) {
          const double p = rig.plc.module().axis(n).pos_deg;
          out[static_cast<size_t>(n)] = static_cast<float>(p + nudge);
          back[static_cast<size_t>(n)] = static_cast<float>(p);
        }
        ASSERT_EQ(0, rig.ctPoint(1, out, 3, speed));
        ASSERT_EQ(0, rig.ctPoint(2, back, 0, speed));
        ASSERT_EQ(0, rig.ctPoint(3, back, 0, speed));  // guard
        ASSERT_EQ(1, rig.ctArm()) << "reject " << rig.lastReject() << " after " << moves << " blocks, start " << start;
        ++moves;
        ASSERT_TRUE(rig.until([&] { return rig.busy() == 0x3F; }, 20)) << "block " << moves << " never started";
        // The move itself is at most 50 cycles; 3000 scans = 12 s.
        if (!rig.motionDone(3000)) {
          ++stuck;
          if (first_stuck.empty()) {
            char buf[200];
            const plcsim::Axis& ax = rig.plc.module().axis(0);
            std::snprintf(buf, sizeof(buf), "start %.5f nudge %.3f in %d cycles: busy mask 0x%02x, J1 slot %d short by %.3g deg",
                          start, nudge, cycles, rig.busy(), ax.slot, ax.cur.target_deg - ax.pos_deg);
            first_stuck = buf;
          }
          rig_stuck = true;
          continue;
        }
        for (int n = 0; n < 6; ++n) {
          const plcsim::Axis& ax = rig.plc.module().axis(n);
          ASSERT_EQ(ax.cur.target_deg, ax.pos_deg) << "exactly on the point, J" << n + 1;
        }
      }
    }
  }
  EXPECT_EQ(0, stuck) << "an axis stayed BUSY for ever, first: " << first_stuck << " (" << moves << " blocks run)";
  EXPECT_EQ(300, moves);
}
