// robot_mitsu_core/src/plc/driver_ct.cpp
//
// PlcDriver: the Continuous-Trajectory engine (ladder sections 22-24) and the
// pause / resume requests of the v3.4 protocol.
// Ports of gui/PLC.py: ct_owner, cleanse_slot2, _ct_seed, _ct_handshake,
// _ct_rejected, ct_point, ct_arm, ct_run_trajectory, ct_jog_stream, ct_done,
// ct_stop, pause_hold (marker protocol), resume_move.
//
// Every loop here runs on the CALLING (worker) thread and posts short queue
// items to the I/O thread, so a STOP can always overtake it. No lock is held
// while a CtStreamHooks hook or the event sink is called.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include "driver_impl.hpp"
#include "robot_mitsu_core/plc/ct_math.hpp"

namespace rmc::plc {

namespace {

constexpr uint16_t kBitCt = reg::bit(reg::cmd::kCtOwner);
constexpr uint16_t kBitPause = reg::bit(reg::cmd::kPauseReq);
constexpr uint16_t kBitResume = reg::bit(reg::cmd::kResumeReq);

std::string rejectMessage(const std::string& what, int32_t code) {
  char buf[200];
  std::snprintf(buf, sizeof(buf), "PLC rejected %s: %s (Last_Reject %d)", what.c_str(), reg::rejectText(code), code);
  return buf;
}

std::string joinMissing(const std::vector<std::string>& missing) {
  std::string out;
  for (const auto& m : missing) out += (out.empty() ? "" : ", ") + m;
  return out;
}

const char* outcomeName(CtStreamOutcome o) {
  switch (o) {
    case CtStreamOutcome::Done: return "done";
    case CtStreamOutcome::Timeout: return "timeout";
    case CtStreamOutcome::Aborted: return "aborted";
    case CtStreamOutcome::Stopped: return "stopped";
    case CtStreamOutcome::Refused: return "refused";
  }
  return "?";
}

double maxAbsDelta(const Joints6& a, const Joints6& b) { return maxJointDelta(a, b); }

/// Travel at or below this counts as "zero" for the block shaping.
constexpr double kZeroTravelDeg = 1.0e-4;
constexpr double kNudgeMinDeg = 0.001;
constexpr double kNudgeMaxDeg = 0.01;

/// What is written per slot: targets, patterns and segment speeds of points
/// 1..n (index 0..n-1), plus the speeds of the guard slot n+1.
struct CtShape {
  std::vector<Joints6> target;
  std::vector<std::array<int, kNumJoints>> pattern;
  std::vector<Joints6> speed;
  Joints6 guard_speed{};
  int axes_shaped{0};  ///< axes whose pattern / targets differ from the reference shape
};

/// Dither for a zero-travel point: at least the floor speed for the segment
/// time (so the point takes about its time), 0.001..0.01 deg.
double nudgeDeg(double dt_s) {
  return std::max(kNudgeMinDeg, std::min(kNudgeMaxDeg, reg::kCtMinSpeedDps * std::max(1e-3, dt_s)));
}

/// `base` moved by `nudge` in `direction` (+1 / -1) - but never out of the
/// joint range: a base at or beyond an end (it passed the target check with
/// its tolerance, or is the actual position after a jog) always moves INWARD,
/// so a dither can never push a target past the tolerance of the check.
double nudged(int joint, double base, double nudge, double direction) {
  const JointLimit l = jointLimitDeg(joint);
  if (base >= l.hi) return base - nudge;
  if (base <= l.lo) return base + nudge;
  const double v = base + direction * nudge;
  if (v > l.hi || v < l.lo) return base - direction * nudge;
  return v;
}

/// Port of the slot loop of ct_run_trajectory / ct_jog_stream (pattern 3
/// up to the last point, 0 there, speed = travel / segment time), plus the
/// zero-travel shaping of PlcConfig::ct_shape_zero_travel.
CtShape shapeCtBlock(const std::vector<Joints6>& pts, const std::vector<double>& times, const Joints6& start,
                     bool shape_zero_travel) {
  const int n = static_cast<int>(pts.size());
  CtShape out;
  out.target = pts;
  out.pattern.assign(static_cast<size_t>(n), std::array<int, kNumJoints>{});
  for (int k = 0; k < n; ++k)
    out.pattern[static_cast<size_t>(k)].fill(k == n - 1 ? reg::kCtPatternStop : reg::kCtPatternContinuous);

  if (shape_zero_travel && n >= 1) {
    for (int j = 0; j < kNumJoints; ++j) {
      const size_t jj = static_cast<size_t>(j);
      // t(0) = start, t(k) = point k (1-based)
      auto t = [&](int k) { return k == 0 ? start[jj] : pts[static_cast<size_t>(k - 1)][jj]; };
      int last = 0;
      for (int k = 1; k <= n; ++k)
        if (std::fabs(t(k) - t(k - 1)) > kZeroTravelDeg) last = k;
      bool changed = false;
      if (last == 0) {
        // never moves: a dither out in point 1, back and STOP in point 2 (or
        // in the guard slot of a one-point block, which holds the final target)
        out.target[0][jj] = nudged(j, start[jj], nudgeDeg(times[0]), 1.0);
        out.pattern[0][jj] = reg::kCtPatternContinuous;
        for (int k = 2; k <= n; ++k) {
          out.pattern[static_cast<size_t>(k - 1)][jj] = reg::kCtPatternStop;
          // the stop point IS the end of this axis: it carries the true final
          // target (the sub-threshold creep of the later points is not lost)
          out.target[static_cast<size_t>(k - 1)][jj] = t(n);
        }
        changed = true;
      } else {
        double sent_prev = start[jj];
        for (int k = 1; k <= n; ++k) {
          const size_t kk = static_cast<size_t>(k - 1);
          if (k < last) {
            if (std::fabs(t(k) - sent_prev) <= kZeroTravelDeg) {
              // a dwell inside the moving range: dither AWAY from the next
              // point, so that the way back is never a zero-travel point
              const double away = t(k + 1) >= sent_prev ? -1.0 : 1.0;
              out.target[kk][jj] = nudged(j, sent_prev, nudgeDeg(times[kk]), away);
              changed = true;
            }
          } else {
            if (k < n && out.pattern[kk][jj] != reg::kCtPatternStop) changed = true;
            out.pattern[kk][jj] = reg::kCtPatternStop;  // stop at its own last moving point
            // ... which is where this axis ENDS: the points after it differ by
            // less than the zero-travel threshold each, but the stop point
            // must be the true final target, not up to n x threshold short
            out.target[kk][jj] = t(n);
          }
          sent_prev = out.target[kk][jj];
        }
      }
      if (changed) ++out.axes_shaped;
    }
  }

  out.speed.resize(static_cast<size_t>(n));
  Joints6 prev = start;
  for (int k = 0; k < n; ++k) {
    const size_t kk = static_cast<size_t>(k);
    const double dt = std::max(1e-3, times[kk]);
    for (size_t j = 0; j < static_cast<size_t>(kNumJoints); ++j)
      out.speed[kk][j] = std::fabs(out.target[kk][j] - prev[j]) / dt;
    prev = out.target[kk];
  }
  // guard slot n+1 = the final target, approached from what slot n holds
  const double gdt = std::max(1e-3, times[static_cast<size_t>(n - 1)]);
  for (size_t j = 0; j < static_cast<size_t>(kNumJoints); ++j) {
    const double from = n >= 2 ? out.target[static_cast<size_t>(n - 2)][j] : start[j];
    const double d = std::fabs(pts.back()[j] - out.target[static_cast<size_t>(n - 1)][j]);
    // an axis that flows into the guard (dither of a one-point block) comes
    // back at its own speed; every other axis keeps the reference's value
    out.guard_speed[j] = d > 0.0 ? d / gdt : std::fabs(pts.back()[j] - from) / gdt;
  }
  return out;
}

}  // namespace

// ============================ handshake ======================================
Status PlcDriver::Impl::ctHandshake(const std::function<Status(Impl&, int32_t)>& write_fn, uint64_t start_gen,
                                    CtReply& reply, const char* what, int timeout_ms) {
  // Written by the queue items on the I/O thread, read here. Atomics: an
  // item that post() gave up waiting for (I/O thread stalled) may still be
  // running when this function reads the fields. `regs` is published by
  // `acked` (written before the store, read only after a load saw true).
  struct Shared {
    std::atomic<int32_t> seq{0};
    std::atomic<double> t0{0.0};
    std::atomic<double> t_ack{0.0};
    std::atomic<bool> written{false};
    std::atomic<bool> acked{false};
    std::array<uint16_t, reg::kCtReadCount> regs{};
  };
  auto sh = std::make_shared<Shared>();

  auto poll = [sh](Impl& io) -> Status {
    std::vector<uint16_t> r;
    const Status p = io.ioRead(reg::kCtReadBase, reg::kCtReadCount, r, "CT handshake poll D180-D185");
    if (!p.ok()) return p;
    if (!sh->acked.load() && decDint(r[0], r[1]) == sh->seq.load()) {
      // Ct_Start_OK and Last_Reject of the SAME read that saw the ack: the
      // ladder writes both before Ct_Ack moves.
      for (size_t i = 0; i < sh->regs.size(); ++i) sh->regs[i] = r[i];
      sh->t_ack.store(steadyNowS());
      sh->acked.store(true);
    }
    return Status::Ok();
  };

  const double t_call = steadyNowS();
  sh->t0.store(t_call);
  Status st = post(
      [sh, write_fn, poll](Impl& io) -> Status {
        if (!io.ct_seeded) {
          // Continue the CT sequence where the PLC stands (it keeps Ct_Seq /
          // Ct_Ack across PC sessions): a number EQUAL to the one in D152 is
          // no new command, and the first poll would read the old answer.
          std::vector<uint16_t> r;
          const int count = reg::kCtAck + 2 - reg::kCtSeq;  // D152..D181
          const Status s = io.ioRead(reg::kCtSeq, count, r, "CT sequence seed D152-D181");
          if (!s.ok()) return s;
          const int32_t plc_seq = decDint(r[0], r[1]);
          const int32_t plc_ack = decDint(r[static_cast<size_t>(count - 2)], r[static_cast<size_t>(count - 1)]);
          io.ct_seq = std::max(std::max(plc_seq, plc_ack), io.ct_seq) & 0x7FFFFFFF;
          io.ct_seeded = true;
        }
        io.ct_seq = (io.ct_seq + 1) & 0x7FFFFFFF;
        sh->seq.store(io.ct_seq);
        const Status w = write_fn(io, io.ct_seq);
        sh->t0.store(steadyNowS());
        if (!w.ok()) return w;
        sh->written.store(true);
        return poll(io);  // first poll in the same queue item
      },
      false, start_gen);

  while (st.ok() && !sh->acked.load()) {
    if ((steadyNowS() - sh->t0.load()) * 1000.0 >= timeout_ms) break;
    // ARCHITECTURE 2.2: no sleep longer than 1 ms inside a handshake
    std::this_thread::sleep_for(std::chrono::microseconds(500));
    st = post(poll);
  }

  reply = CtReply{};
  reply.seq = sh->seq.load();
  if (!st.ok()) {
    reply.ack_ms = sh->written.load() ? (steadyNowS() - sh->t0.load()) * 1000.0 : (steadyNowS() - t_call) * 1000.0;
    std::lock_guard<std::mutex> lk(s_mu);
    snap.last_ack_ms = reply.ack_ms;
    return st;
  }
  if (!sh->acked.load()) {
    reply.ack_ms = (steadyNowS() - sh->t0.load()) * 1000.0;
    {
      std::lock_guard<std::mutex> lk(s_mu);
      snap.last_ack_ms = reply.ack_ms;
    }
    return Status::Error(err::kPlcTimeout, std::string(what) + ": no Ct_Ack from the PLC");
  }
  reply.start_ok = decDint(sh->regs[2], sh->regs[3]);
  reply.reject = decDint(sh->regs[4], sh->regs[5]);
  reply.ack_ms = (sh->t_ack.load() - sh->t0.load()) * 1000.0;
  std::lock_guard<std::mutex> lk(s_mu);
  snap.last_ack_ms = reply.ack_ms;
  snap.last_reject = reply.reject;
  return Status::Ok();
}

// ============================ one point ======================================
Status PlcDriver::Impl::ctPointImpl(int slot, const std::array<int, kNumJoints>& pattern,
                                    const Joints6& target_model_deg, const Joints6& speed_dps, bool limits) {
  if (Status g = linkGate(true); !g.ok()) return g;
  char where[48];
  std::snprintf(where, sizeof(where), "CT slot %d", slot);
  if (slot < 1 || slot > reg::kCtMaxSlots) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "ct_point: slot %d outside 1..%d", slot, reg::kCtMaxSlots);
    emit(Level::Warn, "target_refused", buf);
    return Status::Error(err::kBadArgs, buf);
  }
  const auto checked = checkTargetDeg(target_model_deg, limits);
  if (!checked.ok()) {
    const std::string text = std::string(where) + ": " + checked.message();
    emit(Level::Warn, "target_refused", text);
    return Status::Error(err::kTargetLimit, text);
  }
  double spd_max = 0.0;
  for (double v : speed_dps) {
    if (!std::isfinite(v)) {
      const std::string text = std::string(where) + ": segment speed is not 6 finite numbers";
      emit(Level::Warn, "target_refused", text);
      return Status::Error(err::kBadArgs, text);
    }
    spd_max = std::max(spd_max, v);
  }

  const PlcConfig c = configCopy();
  Joints6 wire{};
  for (size_t i = 0; i < static_cast<size_t>(kNumJoints); ++i)
    wire[i] = (c.invert[i] ? -1.0 : 1.0) * checked.value()[i] + c.offset_deg[i];
  const std::array<uint16_t, reg::kTargetJointsCount> target_words = targetRegs(wire);

  // D150-D179: Ct_Cmd, Ct_Seq (filled in on the I/O thread), Ct_Slot, 6 patterns, 6 speeds
  std::array<uint16_t, reg::kCtWriteCount> ct{};
  auto put = [&ct](int address, int32_t value) {
    const auto w = encDint(value);
    ct[static_cast<size_t>(address - reg::kCtWriteBase)] = w[0];
    ct[static_cast<size_t>(address - reg::kCtWriteBase + 1)] = w[1];
  };
  put(reg::kCtCmd, reg::kCtCmdWriteSlot);
  put(reg::kCtSlot, slot);
  for (int j = 0; j < kNumJoints; ++j) {
    put(reg::kCtPattern + 2 * j,
        pattern[static_cast<size_t>(j)] != 0 ? reg::kCtPatternContinuous : reg::kCtPatternStop);
    put(reg::kCtSpeed + 2 * j, ctSpeedReg(speed_dps[static_cast<size_t>(j)]));
  }
  const bool single = c.ct_single_write;

  auto write_fn = [target_words, ct, single](Impl& io, int32_t seq) mutable -> Status {
    const auto sw = encDint(seq);
    ct[static_cast<size_t>(reg::kCtSeq - reg::kCtWriteBase)] = sw[0];
    ct[static_cast<size_t>(reg::kCtSeq - reg::kCtWriteBase + 1)] = sw[1];
    Status st = io.ioWrite(reg::kTargetBase, target_words.data(), reg::kTargetJointsCount, "CT target D100-D111");
    if (!st.ok()) return st;
    if (single)  // ARCHITECTURE 2.2: Cmd, Seq, Slot, patterns, speeds in ONE FC16
      return io.ioWrite(reg::kCtWriteBase, ct.data(), reg::kCtWriteCount, "CT point D150-D179");
    // fallback (OPEN_ISSUES A10): the reference's order, Ct_Seq last in its own write
    st = io.ioWrite(reg::kCtCmd, ct.data(), 2, "Ct_Cmd D150");
    if (!st.ok()) return st;
    st = io.ioWrite(reg::kCtSlot, ct.data() + (reg::kCtSlot - reg::kCtWriteBase),
                    reg::kCtWriteBase + reg::kCtWriteCount - reg::kCtSlot, "CT point D154-D179");
    if (!st.ok()) return st;
    return io.ioWrite(reg::kCtSeq, ct.data() + (reg::kCtSeq - reg::kCtWriteBase), 2, "Ct_Seq D152");
  };

  CtReply reply;
  Status st = ctHandshake(write_fn, 0, reply, where);
  const bool wr_ok = st.ok() || st.code == err::kPlcTimeout;
  if (st.ok() && reply.reject != 0) st = Status::Error(err::kPlcRejected, rejectMessage(where, reply.reject));
  if (st.code == err::kPlcIo) st.message = std::string(where) + ": register write failed (" + st.message + ")";

  char buf[200];
  std::snprintf(buf, sizeof(buf), "slot=%d pat=%d wr_ok=%d ack_ok=%d ack_ms=%.1f spd_max_dps=%.2f", slot,
                pattern[0] != 0 ? 3 : 0, wr_ok ? 1 : 0, st.ok() ? 1 : 0, reply.ack_ms, spd_max);
  std::string text = buf;
  if (reply.reject != 0) text += " reject=" + std::to_string(reply.reject);
  emit(st.ok() ? Level::Debug : Level::Warn, "ct_point", text);
  return st;
}

// ============================ arm ============================================
Status PlcDriver::Impl::ctArmImpl(uint64_t start_gen) {
  if (Status g = linkGate(true); !g.ok()) return g;
  if (Status b = refuseStart("ct_arm"); !b.ok()) return b;  // alarm / E-stop / latch / CT release / pause

  // ARM ONLY FROM REST (OPEN_ISSUES "From plcsim" P2.1): section 24 takes
  // "BUSY" for "my start was accepted". An arm while an axis is still
  // finishing the previous motion is acknowledged (Ct_Start_OK = 1) and then
  // runs on some axes only, or not at all.
  if (restMs() < kArmRestMs) {
    const double t0 = steadyNowS();
    while (restMs() < kArmRestMs) {
      if ((steadyNowS() - t0) * 1000.0 >= kArmRestWaitMs) {
        const char* text =
            "CT arm refused: the axes are still moving or BUSY - the ladder would lose or split the start (arm only "
            "from rest)";
        emit(Level::Warn, "ct_arm", "refused not_at_rest");
        return Status::Error(err::kBusy, text);
      }
      const auto r = waitStatus(statusSeq(), 20);
      if (!r.ok() && r.code() != err::kTimeout) return r.status();
    }
  }

  const bool single = configCopy().ct_single_write;
  auto write_fn = [single](Impl& io, int32_t seq) -> Status {
    std::array<uint16_t, 4> w{};
    const auto cw = encDint(reg::kCtCmdArm);
    const auto sw = encDint(seq);
    w[0] = cw[0];
    w[1] = cw[1];
    w[2] = sw[0];
    w[3] = sw[1];
    if (single) return io.ioWrite(reg::kCtCmd, w.data(), 4, "CT arm D150-D153");
    // Without the command write the handshake would re-run the previous
    // Ct_Cmd, and a Ct_Start_OK left at 1 by an earlier block would read as
    // "started": the sequence is written only after the command is confirmed.
    const Status st = io.ioWrite(reg::kCtCmd, w.data(), 2, "Ct_Cmd D150");
    if (!st.ok()) return st;
    return io.ioWrite(reg::kCtSeq, w.data() + 2, 2, "Ct_Seq D152");
  };

  CtReply reply;
  Status st = ctHandshake(write_fn, start_gen, reply, "CT arm");
  char buf[240];
  if (st.code == err::kAborted) {
    emit(Level::Info, "ct_arm", "not sent: a STOP came first");
    return Status::Error(err::kAborted, "stopped before the CT block started");
  }
  if (st.code == err::kPlcTimeout) {
    // The start command may have reached the ladder although no ack was read
    // back: the block may be flowing with nobody feeding or watching it.
    const Status stop = stopImpl(false, nullptr);
    std::snprintf(buf, sizeof(buf), "ack_ok=0 ack_ms=%.0f stop_sent=%d", reply.ack_ms, stop.ok() ? 1 : 0);
    emit(Level::Error, "ct_arm", buf);
    return Status::Error(err::kPlcTimeout, stop.ok() ? "CT arm: no Ct_Ack from the PLC (STOP sent)"
                                                     : "CT arm: no Ct_Ack from the PLC (STOP could not be sent)");
  }
  if (!st.ok()) {
    if (st.code == err::kPlcIo) st.message = "CT arm: command write failed (" + st.message + ")";
    emit(Level::Error, "ct_arm", "wr_ok=0 " + st.message);
    return st;
  }

  // the gate bits the ladder checked, so that a refused start is attributable
  const StatusSnapshot s = snapshotCopy();
  std::vector<std::string> missing;
  if (!s.flags.module_ready) missing.push_back("Module Ready");
  if (!s.flags.servo_on) missing.push_back("Servo ON");
  if (!s.flags.forced_stop_released) missing.push_back("Forced Stop Released");
  if (!s.flags.manual_mode) missing.push_back("Manual Mode");
  if (s.flags.jog_active) missing.push_back("JOG Active");
  if (!s.ct_owner) missing.push_back("CT owner (D124.6)");
  if (s.flags.estop) missing.push_back("E-STOP active");
  if (s.flags.stopping) missing.push_back("STOP latch active (still stopping)");
  if (s.flags.hb_trip) missing.push_back("PLC watchdog tripped (press STOP or Reset)");
  if (s.alarm_code != 0) missing.push_back("Alarm " + std::to_string(s.alarm_code));
  // final round (FL4): the ladder refuses an arm (code 5) while any axis is BUSY
  if (s.flags.any_busy) missing.push_back("an axis is still BUSY (D212.D)");
  if (s.flags.pause_latched) missing.push_back("Pause latched (D212.8)");
  const std::string miss = joinMissing(missing);

  std::snprintf(buf, sizeof(buf), "ack_ok=1 ack_ms=%.1f start_ok=%d gate_ok=%d", reply.ack_ms, reply.start_ok,
                missing.empty() ? 1 : 0);
  std::string text = buf;
  if (!miss.empty()) text += " missing=" + miss;
  if (reply.reject != 0) text += " reject=" + std::to_string(reply.reject);
  const bool ok = reply.start_ok == 1 && reply.reject == 0;
  emit(ok ? Level::Info : Level::Warn, "ct_arm", text);
  if (reply.reject != 0)
    return Status::Error(err::kPlcRejected,
                         rejectMessage("the CT start", reply.reject) + (miss.empty() ? "" : ": " + miss));
  if (reply.start_ok != 1)
    return Status::Error(err::kPlcRejected,
                         "CT start refused by the PLC gate" + (miss.empty() ? std::string() : ": " + miss));
  return Status::Ok();
}

// ============================ ownership ======================================
void PlcDriver::Impl::setCtFinal(const std::optional<Joints6>& wire_deg,
                                 const std::optional<Joints6>& goal_model_deg) {
  std::lock_guard<std::mutex> lk(s_mu);
  ct_final_wire = wire_deg;
  ct_max_dist_deg = 0.0;
  if (!wire_deg) {
    snap.ct_active = false;
    snap.goal_model_deg.reset();
  } else {
    bool active = false;
    double dist = 0.0;
    for (size_t i = 0; i < static_cast<size_t>(kNumJoints); ++i)
      dist = std::max(dist, std::fabs(snap.actual_wire_deg[i] - (*wire_deg)[i]));
    if (snap.valid) {
      active = dist > kGoalTolDeg;
      ct_max_dist_deg = dist;
    }
    snap.ct_active = active;
    if (goal_model_deg) snap.goal_model_deg = goal_model_deg;
  }
}

Status PlcDriver::Impl::ctOwnerImpl(bool on) {
  if (Status g = linkGate(true); !g.ok()) return g;
  if (on) {
    return post([](Impl& io) -> Status {
      io.mode.store(static_cast<int>(ArmedMode::Ct));  // the next armPosition() re-sends the gate
      io.d124 = static_cast<uint16_t>(io.d124 | kBitCt);
      const Status st = io.ioWriteD124("CT owner ON (D124.6)");
      if (st.ok()) {
        // re-claiming cancels the release hold in the ladder (section 23)
        std::lock_guard<std::mutex> lk(io.s_mu);
        io.ct_release_t_s = kNever;
      }
      return st;
    });
  }
  // Releasing FIRST resets positioning data No.2 to "not continuous": the
  // classic point_move shares that slot with Ct_Slot = 2 (see cleanseSlot2).
  // A failed cleanse is reported by its own event; the release is sent anyway.
  (void)cleanseSlot2Impl();
  return post([](Impl& io) -> Status {
    const bool was_owner = (io.d124 & kBitCt) != 0;
    io.d124 = static_cast<uint16_t>(io.d124 & ~kBitCt);
    const Status st = io.ioWriteD124("CT owner OFF (D124.6)");
    if (was_owner) {
      // D124.6 falling: the ladder holds [Cd.180] for 20 scans without a
      // status bit; startBlocked() reports `stopping` meanwhile.
      std::lock_guard<std::mutex> lk(io.s_mu);
      io.ct_release_t_s = steadyNowS();
    }
    return st;
  });
}

// ============================ public CT API ==================================
Status PlcDriver::ctOwner(bool on) { return impl_->ctOwnerImpl(on); }

/// Rewrite positioning data No.2 as pattern 0 (stop) at the ACTUAL position.
/// Root cause it fixes (gui/PLC.py ct_owner): the classic point_move and
/// Ct_Slot = 2 are the SAME module registers; a CT block with two or more
/// waypoints leaves the identifier of No.2 at "continuous", and the next
/// classic move would flow on into the stale No.3.
Status PlcDriver::Impl::cleanseSlot2Impl() {
  if (Status g = linkGate(true); !g.ok()) return g;
  const auto fresh = waitStatus(statusSeq(), std::max(50, configCopy().response_timeout_ms));
  if (!fresh.ok()) {
    // never fall back to an all-zero target: that is a real pose
    const std::string text = "cleanse_slot2 skipped: cannot read the actual position";
    emit(Level::Warn, "cleanse_skip", text);
    return Status::Error(fresh.code(), text);
  }
  std::array<int, kNumJoints> stop_pattern{};
  Joints6 speed{};
  speed.fill(1.0);
  // the ACTUAL position is only checked for finite values: the arm may have
  // been jogged past a soft limit and this must still work
  return ctPointImpl(reg::kCtClassicSlot, stop_pattern, fresh.value().actual_model_deg, speed, false);
}

Status PlcDriver::cleanseSlot2() { return impl_->cleanseSlot2Impl(); }

Status PlcDriver::ctPoint(int slot, const std::array<int, kNumJoints>& pattern, const Joints6& target_model_deg,
                          const Joints6& speed_dps, bool limits) {
  return impl_->ctPointImpl(slot, pattern, target_model_deg, speed_dps, limits);
}

Status PlcDriver::ctArm() { return impl_->ctArmImpl(impl_->stop_gen.load()); }

Result<Joints6> PlcDriver::ctRunTrajectory(const std::vector<Joints6>& waypoints_model_deg,
                                           const std::vector<double>& seg_times_s, const Joints6& start_model_deg,
                                           const AbortFlag& abort) {
  Impl& d = *impl_;
  const uint64_t gen = d.stop_gen.load();
  const uint64_t epoch = d.link_epoch.load();
  if (Status g = d.linkGate(true); !g.ok()) return g;
  if (waypoints_model_deg.empty()) return Status::Error(err::kBadArgs, "CT block refused: empty path");
  if (Status b = d.refuseStart("ct_run_trajectory"); !b.ok()) return b;
  const int n = static_cast<int>(waypoints_model_deg.size());
  char buf[200];
  if (n > reg::kCtMaxPoints || static_cast<int>(seg_times_s.size()) < n) {  // slot n+1 = guard terminator
    std::snprintf(buf, sizeof(buf),
                  "CT block refused: %d waypoints / %zu segment times (max %d waypoints, one time each)", n,
                  seg_times_s.size(), reg::kCtMaxPoints);
    d.emit(Level::Warn, "ct_block_refused", buf);
    return Status::Error(err::kBadArgs, buf);
  }
  double plan_s = 0.0;
  for (int k = 0; k < n; ++k) {
    // ALL waypoints are checked before the first one is sent
    const auto checked = checkTargetDeg(waypoints_model_deg[static_cast<size_t>(k)]);
    if (!checked.ok()) {
      std::snprintf(buf, sizeof(buf), "CT block point %d/%d: ", k + 1, n);
      const std::string text = buf + checked.message();
      d.emit(Level::Warn, "target_refused", text);
      return Status::Error(err::kTargetLimit, text);
    }
    if (!std::isfinite(seg_times_s[static_cast<size_t>(k)]))
      return Status::Error(err::kBadArgs, "CT block refused: a segment time is not a finite number");
    plan_s += seg_times_s[static_cast<size_t>(k)];
  }
  std::snprintf(buf, sizeof(buf), "n=%d plan_s=%.2f", n, plan_s);
  d.emit(Level::Info, "ct_block_start", buf);
  if (Status o = d.ctOwnerImpl(true); !o.ok()) return o;

  const CtShape shape = shapeCtBlock(waypoints_model_deg, seg_times_s, start_model_deg, d.configCopy().ct_shape_zero_travel);
  const std::array<int, kNumJoints> stop{0, 0, 0, 0, 0, 0};
  // A link that was lost and came back while this block was being loaded:
  // the slots of the old connection are no basis for a start on the new one.
  auto relinked = [&]() { return d.link_epoch.load() != epoch; };
  const char* relinked_text = "PLC link lost while the CT block was being loaded";
  for (int k = 0; k < n; ++k) {
    if (relinked()) return Status::Error(err::kPlcLost, relinked_text);
    if (abort.isSet() || d.stop_gen.load() != gen)
      return Status::Error(err::kAborted, "stopped before the CT block started");
    const size_t kk = static_cast<size_t>(k);
    const Status st = d.ctPointImpl(k + 1, shape.pattern[kk], shape.target[kk], shape.speed[kk], true);
    if (!st.ok()) {
      // a point that did not load leaves an OLD point in that slot - never start over it
      d.emit(Level::Warn, "ct_block_refused", "k=" + std::to_string(k) + " " + st.message);
      return st;
    }
    d.setLastTarget(waypoints_model_deg[kk]);
  }
  // guard slot: second terminator at the same final target (see ctStream)
  if (const Status st = d.ctPointImpl(n + 1, stop, waypoints_model_deg.back(), shape.guard_speed, true); !st.ok()) {
    d.emit(Level::Warn, "ct_block_refused", "guard " + st.message);
    return st;
  }
  if (relinked()) return Status::Error(err::kPlcLost, relinked_text);
  if (abort.isSet() || d.stop_gen.load() != gen)
    return Status::Error(err::kAborted, "stopped before the CT block started");
  const Joints6 final_wire = modelToWire(waypoints_model_deg.back());
  d.setCtFinal(final_wire, std::nullopt);
  if (const Status st = d.ctArmImpl(gen); !st.ok()) {
    d.setCtFinal(std::nullopt, std::nullopt);  // ctDone() must not wait for a move that never began
    return st;
  }
  d.setCtFinal(final_wire, waypoints_model_deg.back());
  return final_wire;
}

CtStreamResult PlcDriver::ctStream(const std::vector<Joints6>& waypoints_model_deg,
                                   const std::vector<double>& seg_times_s, const Joints6& start_model_deg,
                                   const CtStreamHooks& hooks, const CtStreamOptions& options) {
  Impl& d = *impl_;
  const double t_start = steadyNowS();
  const uint64_t gen = d.stop_gen.load();
  // The connection this stream belongs to. A stall hook may block across a
  // link loss AND the background re-connect: the stream then finds the link
  // Online again, but its block died with the old connection - that is a link
  // loss (plc_lost), never a Timeout and never "carry on feeding".
  const uint64_t epoch = d.link_epoch.load();
  auto relinked = [&]() { return d.link_epoch.load() != epoch; };
  char buf[320];

  auto finish = [&](CtStreamOutcome outcome, const std::string& code, const std::string& message,
                    const std::string& extra, double gap_deg = 0.0) {
    CtStreamResult r;
    r.outcome = outcome;
    r.code = code;
    r.message = message;
    r.elapsed_s = steadyNowS() - t_start;
    r.gap_deg = gap_deg;
    char head[96];
    std::snprintf(head, sizeof(head), "res=%s elapsed_s=%.2f", outcomeName(outcome), r.elapsed_s);
    std::string text = head;
    if (!extra.empty()) text += " " + extra;
    if (!message.empty()) text += " " + message;
    d.emit(outcome == CtStreamOutcome::Done || outcome == CtStreamOutcome::Aborted ? Level::Info : Level::Warn,
           "ct_stream_result", text);
    return r;
  };
  auto aborted = [&]() { return hooks.abort.isSet() || d.stop_gen.load() != gen; };
  auto abortedResult = [&](const std::string& extra) {
    return finish(CtStreamOutcome::Aborted, err::kAborted, "stopped", extra);
  };

  // ---- refusals: nothing is written ----------------------------------------
  if (Status g = d.linkGate(true); !g.ok()) return finish(CtStreamOutcome::Refused, g.code, g.message, "phase=check");
  if (waypoints_model_deg.empty())
    return finish(CtStreamOutcome::Refused, err::kBadArgs, "CT stream refused: empty path", "phase=check");
  if (hooks.abort.isSet()) return abortedResult("phase=check");
  if (Status b = d.refuseStart("ct_jog_stream"); !b.ok())
    return finish(CtStreamOutcome::Refused, b.code, b.message, "phase=check");
  const int n = static_cast<int>(waypoints_model_deg.size());
  if (n > reg::kCtMaxPoints || static_cast<int>(seg_times_s.size()) < n) {  // slot n+1 = guard
    std::snprintf(buf, sizeof(buf),
                  "CT stream refused: %d waypoints / %zu segment times (max %d waypoints, one time each)", n,
                  seg_times_s.size(), reg::kCtMaxPoints);
    d.emit(Level::Warn, "ct_stream_refused", buf);
    return finish(CtStreamOutcome::Refused, err::kBadArgs, buf, "phase=check");
  }
  double plan_s = 0.0;
  for (int k = 0; k < n; ++k) {
    // every waypoint is checked before the first one is sent, so the target
    // check can never fail in the middle of a running block
    const auto checked = checkTargetDeg(waypoints_model_deg[static_cast<size_t>(k)]);
    if (!checked.ok()) {
      std::snprintf(buf, sizeof(buf), "CT stream point %d/%d: ", k + 1, n);
      const std::string text = buf + checked.message();
      d.emit(Level::Warn, "target_refused", text);
      return finish(CtStreamOutcome::Refused, err::kTargetLimit, text, "phase=check");
    }
    if (!std::isfinite(seg_times_s[static_cast<size_t>(k)]))
      return finish(CtStreamOutcome::Refused, err::kBadArgs,
                    "CT stream refused: a segment time is not a finite number", "phase=check");
    plan_s += seg_times_s[static_cast<size_t>(k)];
  }
  const std::vector<Joints6>& pts = waypoints_model_deg;
  const std::vector<double>& times = seg_times_s;
  std::snprintf(buf, sizeof(buf), "n=%d plan_s=%.2f j1=%.2f->%.2f", n, plan_s, start_model_deg[0], pts.back()[0]);
  d.emit(Level::Info, "ct_stream_start", buf);

  if (Status o = d.ctOwnerImpl(true); !o.ok()) return finish(CtStreamOutcome::Refused, o.code, o.message, "phase=owner");

  const CtShape shape = shapeCtBlock(pts, times, start_model_deg, d.configCopy().ct_shape_zero_travel);
  if (shape.axes_shaped > 0) {
    std::snprintf(buf, sizeof(buf), "axes_shaped=%d (zero-travel points dithered / early stop)", shape.axes_shaped);
    d.emit(Level::Debug, "ct_stream_shape", buf);
  }
  const std::array<int, kNumJoints> stop{0, 0, 0, 0, 0, 0};
  auto load = [&](int k) -> Status {
    const size_t kk = static_cast<size_t>(k);
    const Status st = d.ctPointImpl(k + 1, shape.pattern[kk], shape.target[kk], shape.speed[kk], true);
    d.setLastTarget(pts[kk]);
    return st;
  };
  auto stall = [&](CtPhase phase, bool armed, const std::string& where) -> double {
    if (!hooks.pause_stall) return 0.0;
    const double s = hooks.pause_stall(phase, armed);  // may block; no lock is held
    if (s > 0.0) {
      char b2[160];
      std::snprintf(b2, sizeof(b2), "phase=%s began_s_ago=%.1f", where.c_str(), s);
      d.emit(Level::Info, "ct_stream_pause", b2);
      std::snprintf(b2, sizeof(b2), "phase=%s paused_s=%.1f", where.c_str(), s);
      d.emit(Level::Info, "ct_stream_resume", b2);
    }
    return s > 0.0 ? s : 0.0;
  };

  // ---- prefill: nothing is moving, a pause is a purely local stall ----------
  const int prefill = std::min(std::max(1, options.prefill), n);
  for (int k = 0; k < prefill; ++k) {
    stall(CtPhase::Prefill, false, "prefill k=" + std::to_string(k));
    if (aborted()) return abortedResult("phase=prefill k=" + std::to_string(k));
    if (relinked())
      return finish(CtStreamOutcome::Refused, err::kPlcLost, "PLC link lost before the CT block started",
                    "phase=prefill k=" + std::to_string(k));
    if (const Status st = load(k); !st.ok())
      return finish(CtStreamOutcome::Refused, st.code, st.message, "phase=prefill k=" + std::to_string(k));
  }
  // Guard slot: a SECOND terminator at slot n+1 - same final target, pattern
  // 0. If an axis's prefetch beats a drip-fed write and it flows past slot n
  // on a stale "continuous" identifier left by an earlier longer block, it
  // lands here and stops AT the commanded final target.
  {
    if (aborted()) return abortedResult("phase=guard");
    if (const Status st = d.ctPointImpl(n + 1, stop, pts.back(), shape.guard_speed, true); !st.ok())
      return finish(CtStreamOutcome::Refused, st.code, st.message, "phase=guard");
  }
  // last chance to pause WITHOUT hardware: once armed, the axes move
  stall(CtPhase::PreArm, false, "pre-arm");
  if (aborted()) return abortedResult("phase=pre-arm");
  if (relinked())
    return finish(CtStreamOutcome::Refused, err::kPlcLost, "PLC link lost before the CT block started", "phase=pre-arm");

  const Joints6 final_wire = modelToWire(pts.back());
  d.setCtFinal(final_wire, std::nullopt);
  const StatusSnapshot at_arm = d.snapshotCopy();
  if (const Status st = d.ctArmImpl(gen); !st.ok()) {
    d.setCtFinal(std::nullopt, std::nullopt);
    if (st.code == err::kAborted) return abortedResult("phase=arm");
    return finish(CtStreamOutcome::Refused, st.code, st.message, "phase=arm");
  }
  d.setCtFinal(final_wire, pts.back());
  const uint64_t seq_arm = at_arm.seq;
  const double t_arm = steadyNowS();
  // "Done" = at the final target AND at rest AND not before the block can
  // have run: the caller releases CT ownership next, and the ladder's release
  // hold ([Cd.180], section 23) would cut a block short that is still
  // decelerating into - or has not yet left - the tolerance band.
  const double min_run_s = std::min(plan_s, 1.0) + kDoneMinRunS;
  if (hooks.on_started) hooks.on_started();  // motion is live - a pause now needs the hardware protocol

  // A path that comes back to where it started is "at the final target"
  // before it has moved at all: such a block is done only after it has been
  // seen AWAY from the final target (the reference reported it done at once).
  const double tol = options.done_tol_deg > 0.0 ? options.done_tol_deg : 0.1;
  double excursion = maxAbsDelta(start_model_deg, pts.back());
  for (const auto& p : pts) excursion = std::max(excursion, maxAbsDelta(p, pts.back()));
  const bool need_depart = excursion > std::max(1.0, 4.0 * tol);

  // What the newest status read (taken after the arm) says about the block.
  struct Watch {
    bool fresh{false};
    bool lost{false};
    bool done{false};
    bool stop_latch{false};
    std::string fault_code;
    std::string fault_text;
    double gap{0.0};
  };
  auto watch = [&](const StatusSnapshot& s) {
    Watch w;
    if (s.link != LinkState::Online || relinked()) {
      w.lost = true;
      return w;
    }
    if (!s.valid || s.seq <= seq_arm) return w;
    w.fresh = true;
    for (size_t i = 0; i < static_cast<size_t>(kNumJoints); ++i)
      w.gap = std::max(w.gap, std::fabs(s.actual_wire_deg[i] - final_wire[i]));
    double max_dist = 0.0;
    {
      std::lock_guard<std::mutex> lk(d.s_mu);
      max_dist = d.ct_max_dist_deg;
    }
    w.done = w.gap <= tol && (!need_depart || max_dist > tol) && d.restMs() >= kDoneRestMs &&
             steadyNowS() - t_arm >= min_run_s;
    if (s.flags.estop) {
      w.fault_code = err::kEstop;
      w.fault_text = estopText();
    } else if (s.alarm_code != 0) {
      w.fault_code = err::kAlarm;
      w.fault_text = alarmText(s.alarm_code);
    } else if (s.flags.hb_trip) {
      w.fault_code = err::kWatchdog;
      w.fault_text = watchdogText();
    }
    w.stop_latch = s.flags.stopping;
    return w;
  };
  auto lostResult = [&](const std::string& extra) {
    d.setCtFinal(std::nullopt, std::nullopt);
    return finish(CtStreamOutcome::Stopped, err::kPlcLost, "PLC link lost while the CT block was running", extra);
  };

  // Field test 2026-11-23 (ladder v3.4): a block that was running and then has
  // NO axis BUSY for kStalledS while short of the target is dead (stopped
  // mid-line, e.g. by a pause the ladder did not latch). Waiting out the whole
  // budget only delayed the operator's Resume by seconds. D212.D is believed
  // only with the protocol marker. Watched while slots are drip-fed too: on a
  // long block most of the motion happens then.
  constexpr double kStalledS = 0.5;
  bool seen_busy = false;
  double idle_since = -1.0;
  bool stalled_out = false;
  double drip_gap = std::nan("");
  // -> true when the block has been idle (no BUSY after a BUSY) for kStalledS
  auto idleTooLong = [&](const StatusSnapshot& s) {
    if (!s.flags.proto34) return false;
    if (s.flags.any_busy) {
      seen_busy = true;
      idle_since = -1.0;
    } else if (seen_busy) {
      if (idle_since < 0.0) idle_since = steadyNowS();
      if (steadyNowS() - idle_since >= kStalledS) return true;
    }
    return false;
  };

  // ---- drip-feed the rest while the block flows ------------------------------
  for (int k = prefill; k < n && !stalled_out; ++k) {
    const std::string where = "phase=drip k=" + std::to_string(k);
    // paused = axes frozen by the ladder; stop feeding until the resume (the
    // module is not consuming slots, so the feed's lead is preserved)
    if (stall(CtPhase::Drip, true, "drip k=" + std::to_string(k)) > 0.0) idle_since = -1.0;
    if (aborted()) {
      d.setCtFinal(std::nullopt, std::nullopt);
      return abortedResult(where);
    }
    const StatusSnapshot drip_snap = d.snapshotCopy();
    const Watch w = watch(drip_snap);
    if (w.lost) return lostResult(where);
    if (!w.fault_code.empty()) {
      d.setCtFinal(std::nullopt, std::nullopt);
      return finish(CtStreamOutcome::Refused, w.fault_code, w.fault_text, where);
    }
    if (w.stop_latch) {
      d.setCtFinal(std::nullopt, std::nullopt);
      return finish(CtStreamOutcome::Stopped, err::kStopping,
                    "the PLC stop latch came on while the CT block was running", where);
    }
    if (w.fresh && idleTooLong(drip_snap)) {
      // the axes stopped before the block was fully fed: nothing consumes
      // the slots any more - stop feeding, report it like the wait phase does
      stalled_out = true;
      drip_gap = w.gap;
      break;
    }
    if (const Status st = load(k); !st.ok()) {
      // Slot k+1 still holds an OLD point and the block is flowing towards
      // it - stop the axes. (For a point it rejected the ladder has already
      // latched the stop; this covers a lost write / missing ack.)
      d.setCtFinal(std::nullopt, std::nullopt);
      if (st.code == err::kPlcLost || st.code == err::kNotConnected) return lostResult(where);
      const Status stop_st = d.stopImpl(false, nullptr);
      return finish(CtStreamOutcome::Stopped, st.code, st.message,
                    where + (stop_st.ok() ? " stop sent" : " STOP FAILED: " + stop_st.message));
    }
  }

  // ---- wait for the final target -------------------------------------------
  double t0 = steadyNowS();
  const double budget_s = plan_s + std::max(0.0, options.timeout_extra_s);
  double gap = drip_gap;
  while (!stalled_out) {
    if (aborted()) {
      d.setCtFinal(std::nullopt, std::nullopt);
      return abortedResult("phase=wait");
    }
    // a pause freezes the axes - freeze the timeout clock with them
    const double paused_s = stall(CtPhase::Wait, true, "wait");
    t0 += paused_s;
    if (paused_s > 0.0) idle_since = -1.0;   // a restarted block needs a moment to show BUSY again
    if (aborted()) {
      d.setCtFinal(std::nullopt, std::nullopt);
      return abortedResult("phase=wait");
    }
    const auto r = d.waitStatus(d.statusSeq(), 50);
    if ((!r.ok() && r.code() != err::kTimeout) || relinked()) return lostResult("phase=wait");
    if (r.ok()) {
      const Watch w = watch(r.value());
      if (w.fresh) {
        gap = w.gap;
        if (w.done) {
          d.setCtFinal(std::nullopt, std::nullopt);
          if (aborted()) return abortedResult("phase=wait");
          return finish(CtStreamOutcome::Done, "", "", "");
        }
        // An alarm, the E-stop or a watchdog trip means this block is dead
        // (the ladder cancelled it): quit now instead of idling to the
        // timeout and tripping the caller's retry ladder.
        if (!w.fault_code.empty()) {
          d.setCtFinal(std::nullopt, std::nullopt);
          return finish(CtStreamOutcome::Refused, w.fault_code, w.fault_text, "phase=wait");
        }
        if (w.stop_latch) {
          d.setCtFinal(std::nullopt, std::nullopt);
          if (aborted()) return abortedResult("phase=wait");
          return finish(CtStreamOutcome::Stopped, err::kStopping,
                        "the PLC stop latch came on while the CT block was running", "phase=wait");
        }
        if (idleTooLong(r.value())) { stalled_out = true; break; }
      }
    }
    if (steadyNowS() - t0 >= budget_s) break;
  }
  // Timeout: how far off is the servo, and did it move at all? ("acked but
  // nothing moves" is a known ladder outcome - OPEN_ISSUES P2.1 / P3.)
  const StatusSnapshot end = d.snapshotCopy();
  const bool never_moved = end.valid && maxAbsDelta(end.actual_wire_deg, at_arm.actual_wire_deg) < 0.01;
  d.setCtFinal(std::nullopt, std::nullopt);
  if (stalled_out) {
    std::snprintf(buf, sizeof(buf), "CT block stopped short of the target (no axis BUSY for %.1f s, gap %.2f deg)",
                  kStalledS, gap);
  } else {
    std::snprintf(buf, sizeof(buf), "CT block timeout: the final target was not reached within %.2f s (gap %.2f deg)%s",
                  budget_s, gap, never_moved ? " - no axis moved after the start was acknowledged" : "");
  }
  char extra[96];
  std::snprintf(extra, sizeof(extra), "budget_s=%.2f gap_deg=%.2f moved=%d stalled=%d", budget_s, gap, never_moved ? 0 : 1,
                stalled_out ? 1 : 0);
  return finish(CtStreamOutcome::Timeout, err::kMotionTimeout, buf, extra, std::isfinite(gap) ? gap : 0.0);
}

Status PlcDriver::ctStop() {
  Impl& d = *impl_;
  const Status a = d.stopImpl(false, nullptr);
  d.setCtFinal(std::nullopt, std::nullopt);
  const Status b = d.ctOwnerImpl(false);
  return a.ok() ? b : a;
}

// ============================ pause / resume =================================
Status PlcDriver::pauseRequest() {
  Impl& d = *impl_;
  if (Status g = d.linkGate(true); !g.ok()) return g;
  return d.post([](Impl& io) -> Status {
    // A pause taken on a JOG latches and its Resume writes [Cd.6] although
    // nothing is restartable (OPEN_ISSUES P2.9): a jog is ended by releasing
    // its bit, never by a pause.
    if (io.d126 != 0)
      return Status::Error(err::kBadState, "pause refused: a joint JOG is active - release the jog instead");
    // ONE write; the ladder CONSUMES the request (also when it ignores it),
    // so the shadow must not keep the bit - a later D124 write would pause again.
    io.d124 = static_cast<uint16_t>(io.d124 | kBitPause);
    const Status st = io.ioWriteD124("Pause request (D124.7)");
    io.d124 = static_cast<uint16_t>(io.d124 & ~kBitPause);
    return st;
  });
}

Status PlcDriver::resumeRequest() {
  Impl& d = *impl_;
  const uint64_t gen = d.stop_gen.load();
  if (Status g = d.linkGate(true); !g.ok()) return g;
  return d.post(
      [](Impl& io) -> Status {
        io.d124 = static_cast<uint16_t>(io.d124 | kBitResume);
        const Status st = io.ioWriteD124("Resume request (D124.8)");
        io.d124 = static_cast<uint16_t>(io.d124 & ~(kBitPause | kBitResume));
        return st;
      },
      false, gen);
}

}  // namespace rmc::plc
