// robot_mitsu_plcsim/src/module.cpp - simple-motion module model.
//
// plc_v3_4.st only shows which buffer memory words the ladder reads and
// writes. Everything the module does with them is an assumption of this
// model. The same list is in README.md, section "Model assumptions".
//
// M1  Profile. Every axis has one constant acceleration = deceleration
//     (ModuleConfig::accel_deg_s2, default 400 deg/s^2; the executable takes
//     it from --accel or, without the option, from PLCSIM_ACCEL_DEG_S2 in
//     the environment). Trapezoid in speed, sampled once per cycle: the
//     speed changes by at most accel * dt per cycle and the last cycle lands
//     exactly on the target - that arrival cycle reports speed 0 at once
//     (feedrate "exactly 0 at rest", M15), which reads as up to two ramp
//     steps. The acceleration / deceleration time No. of the identifier
//     ([Da.3], [Da.4]) and D114-D117 are ignored. JOG uses the same ramps.
// M2  Operation cycle. The module runs one cycle per ladder scan, right
//     after the scan. A control word written in scan N is acted on in cycle
//     N; monitor data the ladder reads in scan N+1 is what cycle N left.
//     (The real module is not synchronised with the scan.)
// M3  BUSY turns ON in the cycle the start is accepted (the ladder sees it
//     one scan after its start pulse) and OFF in the cycle the last point is
//     reached. The axis starts to move one cycle after the start.
// M4  A start with zero travel shows BUSY for exactly one cycle
//     (ModuleConfig::zero_travel_busy = true). With false it completes in the
//     start cycle and BUSY is never seen (the manual: "the ON time is short,
//     it may not be detected") - the ladder's set C4 note.
// M5  An axis stopped by [Cd.180] inside a continuous-path table (the
//     interrupted point has pattern 3) keeps BUSY ON while it sits stopped
//     AND the stop signal is ON (v3.2 field note of the ladder); BUSY drops
//     when the stop signal goes OFF. ModuleConfig::ct_stop_busy selects the
//     two other readings: UntilAbort (BUSY stays ON until the table has been
//     restarted and completed, or a new start / JOG replaced it) and
//     DropAtRest. Stopped inside a pattern-0 point: BUSY drops at rest.
// M6  [Cd.180] axis stop. Level. A positioning axis decelerates to rest and
//     becomes "Stopped": its table position is kept and [Cd.6] restarts it.
//     Once begun the deceleration runs to rest even when the signal drops
//     earlier. A JOG decelerates to rest and ends (not restartable). No
//     effect on an idle axis; asserting it again on a Stopped axis keeps the
//     restartable state. While it is ON a positioning or JOG start is
//     refused silently - no axis error (ladder, section 23: "acknowledged
//     but refused by the module").
// M7  [Cd.6] restart. Value 1 is sampled every cycle. A Stopped axis with
//     the stop signal OFF, servo ON and PLC READY resumes the interrupted
//     point from where it stands and runs the rest of the table. In every
//     other case it is ignored (warning only, no axis error - VERIFY 8). The
//     module writes the word back to 0 in every case (VERIFY 7).
// M8  Starts. The positioning start signal acts on its rising edge and uses
//     [Cd.3] of that moment (1..100). A start on an axis that is operating
//     is ignored (warning). JOG starts on the rising edge of one direction
//     signal, runs while it stays ON at the JOG speed word (read every
//     cycle) and decelerates when it drops; a JOG signal that is still ON
//     when a stop ends does not start again without a new edge. A new start
//     or JOG on a Stopped axis discards the restartable state.
// M9  Software stroke limits = Tgt_Min/Max of the ladder
//     (ModuleConfig::stroke_*). A JOG towards a limit slows down with the
//     normal ramp so that it comes to rest exactly ON the limit and ends
//     there (not BUSY, no axis error, event "stroke_limit"); it does not run
//     into it at speed. A JOG started on (or beyond) a limit towards the
//     outside ends in its first cycle without moving; an axis that stands
//     beyond a limit (teleported there) is not pulled back. Positioning
//     targets are validated by the ladder before they reach the module; a
//     positioning that crosses a limit all the same (table data written
//     past the ladder) is clamped there and stops at once.
// M10 Axis errors raised by the model: 1B24H when a table enters a point
//     whose control method is not 01H or whose pattern is 2, or runs past
//     No.100 (the axis first decelerates to rest on the last good point);
//     1A40H (simulator's own number) for a command / JOG speed below 1. An
//     INJECTED error (test hook) does not stop the axis by itself - the
//     ladder's stop latch does. [Cd.5] is accepted while [Cd.180] is ON
//     (VERIFY 4). An error does not block a start.
// M11 PLC READY (5950.0) OFF: READY (31500.0) follows it one cycle later;
//     moving axes decelerate exactly as for [Cd.180]; starts are refused;
//     no axis error is raised.
// M12 Servo. "Servo really on" = 5951.0 AND forced stop released; it does
//     not depend on PLC READY (the ladder keeps 5951.0 ON during the
//     E-stop deceleration on purpose). Servo OFF while an axis moves: the
//     axis stands still at once, its operation and any restartable state
//     are discarded, no axis error. Forced stop status 4231 reads 1 when
//     the ladder has written 35 = 1 (input invalid), else 0.
// M13 Continuous path (pattern 3). The axis looks ahead: before the
//     switching point it slows to what the next point allows (its speed,
//     and being able to stop where the table stops), after it accelerates
//     to the new speed (it may pass the switching point up to one ramp
//     step above the next speed). A reversal of direction between two points is a
//     stop at the point, then the next point. Pattern 1 (continuous
//     positioning): stop at the point, then the next point, BUSY stays ON.
// M14 A point's data (identifier, speed, target) is taken when the point
//     becomes the current one; later points are read from the table live,
//     so a slot written while the block runs is effective, and a slot that
//     was NOT rewritten still holds its old data.
// M15 No servo lag: current feed value (2400+100n) = commanded position.
//     [Md.22] feedrate = |speed| in 1e-3 deg/min, exactly 0 at rest.
// M16 Every axis runs its own table (control method 01H = 1-axis linear).
//     Nothing synchronises the six axes. A point with zero travel takes an
//     axis no time: it goes straight on to the next point, ahead of axes
//     that are still travelling in that segment.
// M17 The speed hook (speed <pct>, D9110) is a time dilation of the axes:
//     speeds x k, accelerations x k^2.
#include "module.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace plcsim {

namespace {
constexpr double kUnitsPerDeg = 100000.0;      // 1 deg = 100000 command units
constexpr double kSpeedUnitsPerDps = 60000.0;  // 1e-3 deg/min per deg/s
// A remainder this small is "on the point" (FC-SIM). Targets are whole
// command units (1e-5 deg), so anything below 1e-9 deg is rounding of the
// position sum, not travel: without this an axis whose travel is an exact
// multiple of speed x cycle time could stay ~1e-19 deg short, limitSpeed()
// answers 0 for such a remainder and the axis would be BUSY for ever.
constexpr double kArrivedDeg = 1e-9;

// Highest speed for this cycle from which an axis that slows down by
// accel * dt per cycle covers `dist` and reaches its end at speed `v_end`
// (the sampled form of v^2 = v_end^2 + 2 a s; it makes the trapezoid end on
// the target without a jump in speed).
double limitSpeed(double dist, double v_end, double accel, double dt) {
  const double q = accel * dt * dt;
  const double b = v_end * dt + q / 2.0;
  const double c = v_end * dt - dist;
  if (c >= 0.0 || q <= 0.0) return v_end;
  const double m = (-b + std::sqrt(b * b - 2.0 * q * c)) / q;
  return v_end + accel * dt * m;
}

std::string maskEvent(const char* name, uint8_t mask) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%s axes=0x%02x", name, mask);
  return buf;
}
}  // namespace

MotionModule::MotionModule(const ModuleConfig& cfg) : cfg_(cfg) { writeMonitors(); }

SlotData MotionModule::readSlot(int n, int no) const {
  SlotData s;
  if (no < 1 || no > 100) return s;
  const int base = bm::posData(n, no);
  const uint16_t ident = g(base);
  const int32_t speed = g32(base + 4);
  s.pattern = ident & 3;
  s.target_deg = static_cast<double>(g32(base + 6)) / kUnitsPerDeg;
  s.speed_dps = static_cast<double>(speed) / kSpeedUnitsPerDps;
  s.valid = ((ident >> 8) == 0x01) && (s.pattern != 2) && (speed >= 1);
  return s;
}

void MotionModule::raiseError(int n, uint16_t code) {
  Axis& ax = axes_[static_cast<size_t>(n)];
  if (ax.error == 0) ax.error = code;
  char buf[64];
  std::snprintf(buf, sizeof(buf), "axis_error axis=%d code=0x%04X", n + 1, code);
  events_.emplace_back(buf);
}

void MotionModule::injectError(int axis, uint16_t code) { axes_[static_cast<size_t>(axis)].error = code; }

uint8_t MotionModule::takeResetCleared() {
  const uint8_t m = reset_cleared_;
  reset_cleared_ = 0;
  return m;
}

std::vector<std::string> MotionModule::takeEvents() {
  std::vector<std::string> out;
  out.swap(events_);
  return out;
}

void MotionModule::finish(Axis& ax) {
  ax.vel_dps = 0.0;
  ax.st = AxState::Idle;
  ax.busy = false;
  ax.hold_busy = false;
  ax.just_started = false;
}

void MotionModule::setPosition(int axis, double deg) {
  Axis& ax = axes_[static_cast<size_t>(axis)];
  ax.pos_deg = deg;
  finish(ax);
  writeMonitors();
}

void MotionModule::powerCycle() {
  bm_.fill(0);
  for (Axis& ax : axes_) {
    const double pos = ax.pos_deg;
    ax = Axis{};
    ax.pos_deg = pos;
  }
  servo_ = false;
  ready_ = false;
  drop_start_ = false;
  reset_cleared_ = 0;
  writeMonitors();
}

bool MotionModule::allAtRest() const {
  for (const Axis& ax : axes_) {
    if (ax.vel_dps != 0.0 || ax.st == AxState::Positioning || ax.st == AxState::StopDecel ||
        ax.st == AxState::Jog || ax.st == AxState::JogDecel) {
      return false;
    }
  }
  return true;
}

uint16_t MotionModule::busyMask() const {
  uint16_t m = 0;
  for (int n = 0; n < 6; ++n) {
    if (axes_[static_cast<size_t>(n)].busy) m = static_cast<uint16_t>(m | (1u << n));
  }
  return m;
}

void MotionModule::beginPositioning(int n) {
  Axis& ax = axes_[static_cast<size_t>(n)];
  const int no = g(bm::startNo(n));
  if (no < 1 || no > 100) return;  // start No. outside the table: refused
  const SlotData s = readSlot(n, no);
  if (!s.valid) {
    const int32_t speed = g32(bm::posData(n, no) + 4);
    const uint16_t ident = g(bm::posData(n, no));
    raiseError(n, ((ident >> 8) == 0x01 && (ident & 3) != 2 && speed < 1) ? kErrSpeedRange : kErrControlMethod);
    return;
  }
  ax.st = AxState::Positioning;
  ax.busy = true;
  ax.hold_busy = false;
  ax.start_no = no;
  ax.slot = no;
  ax.cur = s;
  ax.just_started = cfg_.zero_travel_busy;  // M3 / M4
}

// Highest speed the axis may still have when it reaches the end of `cur`
// (M13): 0 where the table stops or turns round, otherwise limited by the
// next point's speed and by being able to brake inside the points ahead.
double MotionModule::exitSpeed(int n, int slot, const SlotData& cur, int dir, double accel, double dt,
                               int depth) const {
  if (cur.pattern != 3 || depth > 100) return 0.0;
  const double from = cur.target_deg;
  for (int k = slot + 1; k <= 100; ++k) {
    const SlotData nx = readSlot(n, k);
    if (!nx.valid) return 0.0;
    const double d2 = nx.target_deg - from;
    if (d2 == 0.0) {
      if (nx.pattern != 3) return 0.0;
      continue;  // zero-length point: look through it
    }
    const int dir2 = d2 > 0.0 ? 1 : -1;
    if (dir != 0 && dir2 != dir) return 0.0;
    const double v2 = nx.speed_dps * scale_;
    if (limitSpeed(std::fabs(d2), 0.0, accel, dt) >= v2) return v2;  // can always brake inside the next point
    const double ve = exitSpeed(n, k, nx, dir2, accel, dt, depth + 1);
    return std::min(v2, limitSpeed(std::fabs(d2), ve, accel, dt));
  }
  return 0.0;
}

void MotionModule::stepPositioning(int n, double dt, bool stop_signal) {
  Axis& ax = axes_[static_cast<size_t>(n)];
  const double accel = cfg_.accel_deg_s2 * scale_ * scale_;
  const bool stopping = ax.st == AxState::StopDecel;

  double d = ax.cur.target_deg - ax.pos_deg;
  int dir = d > 0.0 ? 1 : (d < 0.0 ? -1 : 0);
  double dist = std::fabs(d);
  double u = std::fabs(ax.vel_dps);
  if (dir != 0 && ax.vel_dps * dir < 0.0) u = 0.0;  // never happens with latched points

  double v_lim = 0.0;
  if (!stopping) {
    const double ve = exitSpeed(n, ax.slot, ax.cur, dir, accel, dt, 0);
    v_lim = std::min(ax.cur.speed_dps * scale_, limitSpeed(dist, ve, accel, dt));
  }
  if (u < v_lim) {
    u = std::min(u + accel * dt, v_lim);
  } else {
    u = std::max(u - accel * dt, v_lim);
  }

  if (stopping && u <= 0.0) {
    // At rest after [Cd.180] / PLC READY OFF: "Stopped", restartable (M6).
    ax.vel_dps = 0.0;
    ax.st = AxState::Stopped;
    ax.hold_busy = (ax.cur.pattern == 3) &&
                   (cfg_.ct_stop_busy == ModuleConfig::CtStopBusy::UntilAbort ||
                    (cfg_.ct_stop_busy == ModuleConfig::CtStopBusy::WhileStopSignal && stop_signal));
    ax.busy = ax.hold_busy;
    return;
  }

  double step = u * dt;
  for (int guard = 0; guard < 128 && step >= dist - kArrivedDeg; ++guard) {
    // The end of the current point is reached within this cycle (a
    // remainder below kArrivedDeg counts as reached).
    ax.pos_deg = ax.cur.target_deg;
    step = std::max(0.0, step - dist);
    if (ax.cur.pattern == 0) {
      finish(ax);  // positioning complete
      return;
    }
    const SlotData nx = readSlot(n, ax.slot + 1);
    if (!nx.valid) {
      finish(ax);
      raiseError(n, kErrControlMethod);  // M10
      return;
    }
    const bool halt = ax.cur.pattern == 1;  // continuous positioning: stop, then go on
    ax.slot += 1;
    ax.cur = nx;
    d = ax.cur.target_deg - ax.pos_deg;
    const int dir2 = d > 0.0 ? 1 : (d < 0.0 ? -1 : 0);
    dist = std::fabs(d);
    if (halt || (dir != 0 && dir2 != 0 && dir2 != dir)) {
      u = 0.0;
      step = 0.0;
    }
    if (dir2 != 0) dir = dir2;
    if (halt) break;
  }
  ax.pos_deg += dir * step;
  ax.vel_dps = dir * u;
}

void MotionModule::stepJog(int n, double dt) {
  Axis& ax = axes_[static_cast<size_t>(n)];
  const double accel = cfg_.accel_deg_s2 * scale_ * scale_;
  double v_t = 0.0;
  if (ax.st == AxState::Jog) {
    const int32_t raw = g32(bm::jogSpeed(n));
    v_t = raw > 0 ? static_cast<double>(raw) / kSpeedUnitsPerDps * scale_ : 0.0;
  }
  // Stroke limit ahead (M9): never faster than what still stops ON the limit.
  const double limit = ax.jog_dir > 0 ? cfg_.stroke_max_deg[static_cast<size_t>(n)]
                                      : cfg_.stroke_min_deg[static_cast<size_t>(n)];
  const double room = (limit - ax.pos_deg) * ax.jog_dir;
  auto atLimit = [&] {
    finish(ax);
    char buf[48];
    std::snprintf(buf, sizeof(buf), "stroke_limit axis=%d", n + 1);
    events_.emplace_back(buf);
  };
  if (room <= 0.0) {  // on or beyond the limit, asked to go further out
    atLimit();
    return;
  }
  v_t = std::min(v_t, limitSpeed(room, 0.0, accel, dt));

  double u = std::fabs(ax.vel_dps);
  if (u < v_t) {
    u = std::min(u + accel * dt, v_t);
  } else {
    u = std::max(u - accel * dt, v_t);
  }
  if (u * dt >= room) {  // the last cycle lands exactly on the limit
    ax.pos_deg = limit;
    atLimit();
    return;
  }
  ax.pos_deg += ax.jog_dir * u * dt;
  ax.vel_dps = ax.jog_dir * u;
  if (ax.st == AxState::JogDecel && u <= 0.0) finish(ax);
}

void MotionModule::step(double dt) {
  const bool plc_ready = gbit(bm::kPlcReady, 0);
  const bool forced_stop = g(bm::kForcedStopValid) != 1;
  setG(bm::kForcedStopStatus, forced_stop ? 0 : 1);
  const bool servo = gbit(bm::kServoOn, 0) && !forced_stop;
  if (servo_ && !servo) {
    for (Axis& ax : axes_) finish(ax);  // M12
  }
  servo_ = servo;
  ready_ = plc_ready;
  setGbit(bm::kModuleStatus, 0, ready_);

  bool any_start_high = false;
  uint8_t ign_drop = 0, ign_busy = 0, ign_stop = 0, ign_servo = 0;
  std::array<bool, 6> stop_sig{};
  for (int n = 0; n < 6; ++n) {
    Axis& ax = axes_[static_cast<size_t>(n)];
    const auto bit = static_cast<uint8_t>(1u << n);
    const bool stop = gbit(bm::axisStop(n), 0);
    const bool jf = gbit(bm::jogFwd(n), 0);
    const bool jr = gbit(bm::jogRev(n), 0);
    const bool start = gbit(bm::posStart(n), 0);
    stop_sig[static_cast<size_t>(n)] = stop;
    any_start_high = any_start_high || start;

    // [Cd.5] axis error reset
    if (g(bm::errorReset(n)) == 1) {
      if (ax.error != 0 && !error_held_[static_cast<size_t>(n)]) {
        ax.error = 0;
        reset_cleared_ = static_cast<uint8_t>(reset_cleared_ | bit);
      }
      setG(bm::errorReset(n), 0);
    }

    // [Cd.180] axis stop / PLC READY OFF
    const bool stop_req = stop || !plc_ready;
    if (stop_req) {
      if (ax.st == AxState::Positioning) {
        ax.st = AxState::StopDecel;
        ax.just_started = false;
      } else if (ax.st == AxState::Jog) {
        ax.st = AxState::JogDecel;
      }
    }

    // [Cd.6] restart
    if (g(bm::restart(n)) == 1) {
      if (ax.st == AxState::Stopped && !stop_req && servo) {
        ax.st = AxState::Positioning;
        ax.busy = true;
        ax.hold_busy = false;
        ax.just_started = true;
      }
      setG(bm::restart(n), 0);  // M7
    }

    // [Cd.184] positioning start, rising edge
    if (start && !ax.prev_start) {
      if (drop_start_) {
        ign_drop = static_cast<uint8_t>(ign_drop | bit);
      } else if (ax.st != AxState::Idle && ax.st != AxState::Stopped) {
        ign_busy = static_cast<uint8_t>(ign_busy | bit);
      } else if (stop) {
        ign_stop = static_cast<uint8_t>(ign_stop | bit);
      } else if (!plc_ready || !servo) {
        ign_servo = static_cast<uint8_t>(ign_servo | bit);
      } else {
        beginPositioning(n);
      }
    }
    ax.prev_start = start;

    // JOG start signals
    const int want = (jf && !jr) ? 1 : ((jr && !jf) ? -1 : 0);
    const bool edge = (jf && !ax.prev_jf) || (jr && !ax.prev_jr);
    if (ax.st == AxState::Jog) {
      if (want != ax.jog_dir) ax.st = AxState::JogDecel;
    } else if (ax.st == AxState::JogDecel) {
      if (edge && want == ax.jog_dir && !stop_req && servo) ax.st = AxState::Jog;
    } else if (edge && want != 0) {
      if (ax.st != AxState::Idle && ax.st != AxState::Stopped) {
        ign_busy = static_cast<uint8_t>(ign_busy | bit);
      } else if (stop_req) {
        ign_stop = static_cast<uint8_t>(ign_stop | bit);
      } else if (!servo) {
        ign_servo = static_cast<uint8_t>(ign_servo | bit);
      } else if (g32(bm::jogSpeed(n)) < 1) {
        raiseError(n, kErrSpeedRange);
      } else {
        ax.st = AxState::Jog;
        ax.jog_dir = want;
        ax.busy = true;
        ax.hold_busy = false;
      }
    }
    ax.prev_jf = jf;
    ax.prev_jr = jr;
  }
  if (drop_start_ && !any_start_high) drop_start_ = false;
  if (ign_drop != 0) events_.push_back(maskEvent("start_ignored reason=hook", ign_drop));
  if (ign_busy != 0) events_.push_back(maskEvent("start_ignored reason=operating", ign_busy));
  if (ign_stop != 0) events_.push_back(maskEvent("start_ignored reason=stop_signal", ign_stop));
  if (ign_servo != 0) events_.push_back(maskEvent("start_ignored reason=not_ready", ign_servo));

  // Move the axes.
  for (int n = 0; n < 6; ++n) {
    Axis& ax = axes_[static_cast<size_t>(n)];
    if (ax.just_started) {
      ax.just_started = false;  // BUSY first, motion from the next cycle (M3)
      continue;
    }
    switch (ax.st) {
      case AxState::Positioning:
      case AxState::StopDecel:
        stepPositioning(n, dt, stop_sig[static_cast<size_t>(n)]);
        break;
      case AxState::Jog:
      case AxState::JogDecel:
        stepJog(n, dt);
        break;
      case AxState::Stopped:
        if (cfg_.ct_stop_busy == ModuleConfig::CtStopBusy::WhileStopSignal && !stop_sig[static_cast<size_t>(n)]) {
          ax.hold_busy = false;  // M5
        }
        ax.busy = ax.hold_busy;
        break;
      case AxState::Idle:
        break;
    }
    // Software stroke limit: clamp and stop (M9).
    const double lo = cfg_.stroke_min_deg[static_cast<size_t>(n)];
    const double hi = cfg_.stroke_max_deg[static_cast<size_t>(n)];
    if ((ax.pos_deg > hi && ax.vel_dps > 0.0) || (ax.pos_deg < lo && ax.vel_dps < 0.0)) {
      ax.pos_deg = ax.pos_deg > hi ? hi : lo;
      finish(ax);
      char buf[48];
      std::snprintf(buf, sizeof(buf), "stroke_limit axis=%d", n + 1);
      events_.emplace_back(buf);
    }
  }
  writeMonitors();
}

void MotionModule::writeMonitors() {
  uint16_t busy = 0;
  for (int n = 0; n < 6; ++n) {
    const Axis& ax = axes_[static_cast<size_t>(n)];
    setG32(bm::feedValue(n), static_cast<int32_t>(std::lround(ax.pos_deg * kUnitsPerDeg)));
    // [Md.22] is a DINT: a speed beyond it (speed hook D9110 far above 100 %)
    // saturates instead of wrapping - a wrapped value could read 0 or
    // negative while the axis moves, and "feedrate = 0" means "at rest".
    const double fr_units = std::min(std::fabs(ax.vel_dps) * kSpeedUnitsPerDps, 2147483647.0);
    auto fr = static_cast<int32_t>(std::lround(fr_units));
    if (ax.vel_dps != 0.0 && fr == 0) fr = 1;
    setG32(bm::feedrate(n), fr);
    setG(bm::errorNo(n), ax.error);
    if (ax.busy) busy = static_cast<uint16_t>(busy | (1u << n));
  }
  setG(bm::kBusy, busy);
}

}  // namespace plcsim
