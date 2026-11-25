// robot_mitsu_core/src/plc/driver_io.cpp
//
// The PLC I/O thread of PlcDriver (plc/plc_driver.hpp "I/O THREAD DESIGN"):
// the only code that touches the socket. Priority STOP lane, cyclic status
// read D200-D221, heartbeat gated by notifyAlive(), FIFO command queue, slow
// polls (X / Y, register monitor), link loss and background re-connect.
//
// Ports of gui/PLC.py: connect() (D124 / Cmd_Seq seeding), _hb_loop,
// _hb_ack_connect, read_status() (shadow corrections).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "driver_impl.hpp"

namespace rmc::plc {

namespace {

using std::chrono::duration;

std::chrono::steady_clock::time_point toTimePoint(double steady_s) {
  return std::chrono::steady_clock::time_point(
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(duration<double>(steady_s)));
}

constexpr uint16_t kStartPauseResume = static_cast<uint16_t>(
    reg::bit(reg::cmd::kStartMove) | reg::bit(reg::cmd::kPauseReq) | reg::bit(reg::cmd::kResumeReq));

}  // namespace

// ============================ construction ===================================
PlcDriver::Impl::Impl() {
  snap.link = LinkState::Disconnected;
  thread = std::thread([this] { run(); });
}

PlcDriver::Impl::~Impl() {
  {
    std::lock_guard<std::mutex> lk(q_mu);
    quit = true;
  }
  abort_connect.store(true);
  q_cv.notify_all();
  if (thread.joinable()) thread.join();
}

// ============================ Modbus helpers =================================
Status PlcDriver::Impl::mapError(const ModbusError& e, const char* what) {
  if (e.ok()) return Status::Ok();
  {
    std::lock_guard<std::mutex> lk(s_mu);
    ++stats.errors;
  }
  if (!client.isOpen()) {
    // Timeout / closed / framing error: the socket is gone and with it the
    // link (the stream cannot be resynchronised - modbus_client.hpp).
    if (!want_lost) {
      want_lost = true;
      lost_reason = std::string(what) + ": " + e.message;
    }
    return Status::Error(err::kPlcLost, std::string("PLC link lost (") + what + ": " + e.message + ")");
  }
  return Status::Error(err::kPlcIo, std::string(what) + ": " + e.message);
}

Status PlcDriver::Impl::ioRead(int address, int count, std::vector<uint16_t>& out, const char* what) {
  const ModbusError e =
      client.readHoldingRegisters(static_cast<uint16_t>(address), static_cast<uint16_t>(count), out);
  {
    std::lock_guard<std::mutex> lk(s_mu);
    ++stats.transactions;
  }
  return mapError(e, what);
}

Status PlcDriver::Impl::ioWrite(int address, const uint16_t* values, int count, const char* what) {
  const ModbusError e =
      client.writeMultipleRegisters(static_cast<uint16_t>(address), values, static_cast<uint16_t>(count));
  {
    std::lock_guard<std::mutex> lk(s_mu);
    ++stats.transactions;
  }
  return mapError(e, what);
}

Status PlcDriver::Impl::ioWriteOne(int address, uint16_t value, const char* what) {
  const ModbusError e = client.writeSingleRegister(static_cast<uint16_t>(address), value);
  {
    std::lock_guard<std::mutex> lk(s_mu);
    ++stats.transactions;
  }
  return mapError(e, what);
}

Status PlcDriver::Impl::ioStop() {
  // PlcServo.stop(): the ladder clears D124.2 itself (section 3.5) and, with
  // the stop latch, D124.1 / .7 / .8 and D126 (section 13) - so do the shadows.
  d124 = static_cast<uint16_t>(d124 | reg::bit(reg::cmd::kStop));
  const Status st = ioWriteD124("STOP (D124.2)");
  d124 = static_cast<uint16_t>(d124 & ~(reg::bit(reg::cmd::kStop) | kStartPauseResume));
  const double now = steadyNowS();
  {
    std::lock_guard<std::mutex> lk(s_mu);
    stop_t_s = now;
    if (pending.active) pending.stopped = true;  // its acknowledge, whenever it is read, is a drop
    snap.goal_model_deg.reset();
    ++snap.stop_count;
    snap.last_stop_s = now;
  }
  if (st.ok()) d126 = 0;  // the stop latch zeroes D126 on the PLC
  return st;
}

void PlcDriver::Impl::syncBook() {
  std::lock_guard<std::mutex> lk(s_mu);
  snap.d124_shadow = d124;
  snap.d126_shadow = d126;
  snap.ct_owner = (d124 & reg::bit(reg::cmd::kCtOwner)) != 0;
  snap.heartbeat_ok = hb_ok && !hb_withheld;
}

// ============================ thread main ====================================
void PlcDriver::Impl::run() {
  io_thread_id.store(std::this_thread::get_id());
  for (;;) {
    std::shared_ptr<Ctl> ctl;
    {
      std::unique_lock<std::mutex> lk(q_mu);
      if (quit) break;
      if (!ctl_q.empty()) {
        ctl = ctl_q.front();
        ctl_q.pop_front();
      } else {
        const LinkState ls = link.load();
        if (ls == LinkState::Disconnected || ls == LinkState::Connecting) {
          q_cv.wait(lk, [this] { return quit || !ctl_q.empty(); });
          continue;
        }
        if (ls == LinkState::Lost) {
          const bool reconnect = io_cfg.auto_reconnect;
          if (!reconnect) {
            q_cv.wait(lk, [this] { return quit || !ctl_q.empty(); });
            continue;
          }
          if (steadyNowS() < next_reconnect_s) {
            q_cv.wait_until(lk, toTimePoint(next_reconnect_s), [this] { return quit || !ctl_q.empty(); });
            continue;
          }
        }
      }
    }
    if (ctl) {
      handleCtl(*ctl);
      continue;
    }
    if (link.load() == LinkState::Lost) {
      // background re-connect: never acknowledges a trip, never re-arms
      const Status st = openLink(false);
      if (!st.ok()) {
        client.close();
        next_reconnect_s = steadyNowS() + std::max(50, io_cfg.reconnect_period_ms) / 1000.0;
      }
      continue;
    }
    stepOnline();
    if (want_lost || !client.isOpen()) goLost(lost_reason.empty() ? "socket closed" : lost_reason);
  }
  // shutdown: nothing may stay blocked on us
  closeLink(LinkState::Disconnected, err::kNotConnected, "PLC driver is shutting down");
  std::deque<std::shared_ptr<Ctl>> ctls;
  {
    std::lock_guard<std::mutex> lk(q_mu);
    ctls.swap(ctl_q);
  }
  for (auto& c : ctls) {
    std::lock_guard<std::mutex> lk(c->mu);
    c->result = Status::Error(err::kNotConnected, "PLC driver is shutting down");
    c->done = true;
    c->cv.notify_all();
  }
}

void PlcDriver::Impl::handleCtl(Ctl& ctl) {
  Status result = Status::Ok();
  if (ctl.kind == Ctl::Kind::Connect) {
    if (link.load() != LinkState::Disconnected) {
      result = Status::Error(err::kBusy, "PLC link is already open - disconnect first");
    } else {
      io_cfg = ctl.config;
      frozen_latched = false;  // an operator connect starts from scratch
      {
        std::lock_guard<std::mutex> lk(cfg_mu);
        cfg = ctl.config;
      }
      servo_max_dps.store(std::max(1.0, ctl.config.servo_max_dps));
      StatusSnapshot copy;
      {
        std::lock_guard<std::mutex> qlk(q_mu);
        link.store(LinkState::Connecting);
      }
      {
        std::lock_guard<std::mutex> lk(s_mu);
        snap.link = LinkState::Connecting;
        snap.valid = false;
        lost_after_ms = std::max(1, io_cfg.lost_after_ms);
        stats = IoStats{};
        copy = snap;
      }
      s_cv.notify_all();
      callListener(copy);
      result = openLink(true);
      if (!result.ok()) closeLink(LinkState::Disconnected, err::kNotConnected, "PLC not connected");
    }
  } else {
    frozen_latched = false;
    closeLink(LinkState::Disconnected, err::kNotConnected, "PLC disconnected");
    abort_connect.store(false);
  }
  std::lock_guard<std::mutex> lk(ctl.mu);
  ctl.result = result;
  ctl.done = true;
  ctl.cv.notify_all();
}

/// TCP connect -> first status read -> seeds. On success the link is Online.
Status PlcDriver::Impl::openLink(bool operator_connect) {
  ModbusConfig mc;
  mc.host = io_cfg.ip;
  mc.port = static_cast<uint16_t>(io_cfg.port);
  mc.unit_id = static_cast<uint8_t>(io_cfg.unit_id);
  // A background re-connect must not block a disconnect() for a whole
  // connect time-out: on a LAN the PLC answers the SYN within milliseconds.
  mc.connect_timeout_ms = operator_connect ? io_cfg.connect_timeout_ms
                                           : std::min(io_cfg.connect_timeout_ms, std::max(50, io_cfg.response_timeout_ms));
  mc.response_timeout_ms = io_cfg.response_timeout_ms;
  client.close();
  client.setConfig(mc);
  want_lost = false;
  lost_reason.clear();

  ModbusError e = client.connect();
  if (!e) return Status::Error(err::kNotConnected, e.message);
  if (abort_connect.load()) {
    client.close();
    return Status::Error(err::kAborted, "connect cancelled");
  }

  // first status read
  std::vector<uint16_t> st_regs;
  const double t0 = steadyNowS();
  e = client.readHoldingRegisters(reg::kStatusBase, reg::kStatusCount, st_regs);
  if (!e) {
    client.close();
    return Status::Error(err::kPlcIo, "connected, but the PLC status (D200-D221) cannot be read: " + e.message);
  }
  const double rtt_ms = (steadyNowS() - t0) * 1000.0;
  if (abort_connect.load()) {
    client.close();
    return Status::Error(err::kAborted, "connect cancelled");
  }
  // SAF-3: the link was closed because the PLC scan stood still. A PLC that
  // answers with the SAME scan counter is still not scanning: stay Lost (no
  // Online / Lost flapping every reconnect period, no "link is back" picture
  // of frozen values).
  if (!operator_connect && frozen_latched) {
    const size_t so = static_cast<size_t>(reg::kScanCounter - reg::kStatusBase);
    if (decDint(st_regs[so], st_regs[so + 1]) == frozen_scan) {
      client.close();
      return Status::Error(err::kPlcIo, "the PLC answers but its scan counter (D220) still does not advance");
    }
  }

  // seeds: D120-D126 = Cmd_Seq, Heartbeat, D124, (D125), D126 in ONE read
  std::vector<uint16_t> seed;
  e = client.readHoldingRegisters(reg::kCmdSeq, 7, seed);
  if (!e) {
    // Without the D124 level bits the first D124 write of this session would
    // drop Servo ON / Manual Mode on an energised arm: do not go online.
    client.close();
    return Status::Error(err::kPlcIo, "connected, but D120-D126 cannot be read (shadow seeding): " + e.message);
  }

  // ---- everything of the previous connection is forgotten -------------------
  d124 = static_cast<uint16_t>(seed[4] & (reg::bit(reg::cmd::kServoOn) | reg::bit(reg::cmd::kManualMode)));
  d126 = 0;
  const int32_t plc_seq = decDint(seed[0], seed[1]);
  const int32_t plc_ack = decDint(st_regs[reg::kCmdAck - reg::kStatusBase], st_regs[reg::kCmdAck - reg::kStatusBase + 1]);
  cmd_seq = std::max<int32_t>(0, std::max(plc_seq, plc_ack)) & 0x7FFFFFFF;
  hb = decDint(seed[2], seed[3]) & 0x7FFFFFFF;  // the first beat differs from what the PLC holds
  ct_seq = 0;
  ct_seeded = false;
  hb_ok = false;
  hb_withheld = false;
  monitor_only_io = false;
  have_prev_actual = false;
  have_scan = false;
  scan_change_s = kNever;
  frozen_latched = false;
  prev_stopping = false;
  mode.store(static_cast<int>(ArmedMode::None));
  beats = 0;
  ack_pending = operator_connect && io_cfg.ack_trip_on_connect;
  ack_tries = 0;
  ack_t_s = kNever;
  const double now = steadyNowS();
  connect_t_s = now;
  last_good_status_s = now;
  last_status_start_s = kNever;
  last_cmd_s = kNever;
  next_status_s = now + std::max(1, io_cfg.status_period_ms) / 1000.0;
  next_hb_s = now;
  next_io_s = now;
  next_mon_s = now;
  status_last = false;
  {
    std::lock_guard<std::mutex> lk(s_mu);
    ack = AckRecord{};
    pending = PendingMove{};
    ct_final_wire.reset();
    stop_t_s = kNever;
    ct_release_t_s = kNever;
    last_motion_t_s = kNever;
    lost_after_ms = std::max(1, io_cfg.lost_after_ms);
    snap.goal_model_deg.reset();
    snap.last_target_model_deg.reset();
    snap.last_reject = 0;
    snap.last_ack_ms = 0.0;
    snap.ct_active = false;
    snap.scan_frozen = false;
    snap.stop_count = 0;
    snap.last_stop_s = 0.0;
    snap.last_motion_s = 0.0;
    io_snap = IoSnapshot{};
    io_stamp_s = kNever;
    mon.valid = false;
    mon_stamp_s = kNever;
    stats.status_period_ms = 0.0;
    stats.status_rtt_ms = 0.0;
    stats.max_cycle_ms = 0.0;
    stats.queue_depth = 0;
    if (!operator_connect) ++stats.reconnects;
    stats.transactions += 3;
  }
  // ---- nothing of an earlier session may keep running -------------------------
  // The shadows start empty, but the PLC may still execute what the previous
  // connection (or a PC program that died) left behind: a held JOG bit, CT
  // ownership with a block in flight, a queued Start, a classic move. The
  // ladder watchdog covers that only when the heartbeat was away for its
  // whole limit (~500 ms) - a link that comes back sooner, or a core that
  // restarts quickly, would otherwise leave the axes moving with nobody
  // watching them (the motion job ended with the link).
  //   * background re-connect: ALWAYS a STOP + D126 := 0;
  //   * operator connect: only when D124 / D126 show such leftovers.
  // It is written BEFORE the first heartbeat of this connection, so it can
  // never acknowledge a watchdog trip (section 3.5 takes a STOP as the
  // acknowledge only while the heartbeat is already alive). Not in
  // MONITOR-ONLY, which writes nothing by itself (OPEN_ISSUES B6).
  {
    const size_t so = static_cast<size_t>(reg::kStatusWord - reg::kStatusBase);
    const StatusFlags f0 = decodeStatusWord(static_cast<uint32_t>(decDint(st_regs[so], st_regs[so + 1])));
    const uint16_t left124 = static_cast<uint16_t>(
        seed[4] & (kStartPauseResume | reg::bit(reg::cmd::kReserved5) | reg::bit(reg::cmd::kCtOwner)));
    const bool leftovers = seed[6] != 0 || left124 != 0;
    if (f0.proto34 && (!operator_connect || leftovers)) {
      const Status a = ioStop();
      const Status b = client.isOpen() ? ioWriteOne(reg::kJogBits, 0, "clear JOG bits (D126)") : a;
      const bool sent = a.ok() && b.ok();
      const std::string why = sent ? std::string() : " " + (a.ok() ? b : a).message;
      char note[160];
      std::snprintf(note, sizeof(note), "%s: plc_d124=0x%04X plc_d126=0x%04X ok=%d",
                    operator_connect ? "connect found leftovers of an earlier session" : "re-connect",
                    static_cast<unsigned>(seed[4]), static_cast<unsigned>(seed[6]), sent ? 1 : 0);
      if (!client.isOpen()) {
        want_lost = false;
        lost_reason.clear();
        return Status::Error(err::kPlcIo,
                             "connected, but the STOP of the (re)connect could not be sent - " + (note + why));
      }
      emit(sent ? Level::Warn : Level::Error, "link_stop", note + why);
    }
  }
  // The seeded shadows are published BEFORE the link reads Online: a reader
  // that sees Online must never see the empty shadows of the closed link
  // (Servo ON / Manual Mode would flicker off in the snapshot - review
  // 2026-11-20, found by a TSan run of the re-connect test).
  {
    std::lock_guard<std::mutex> lk(s_mu);
    snap.d124_shadow = d124;
    snap.d126_shadow = d126;
    snap.ct_owner = false;
  }
  bool cancelled = false;
  {
    std::lock_guard<std::mutex> lk(q_mu);
    cancelled = quit || abort_connect.load();
    if (!cancelled) link.store(LinkState::Online);
  }
  if (cancelled) {
    client.close();
    std::lock_guard<std::mutex> lk(s_mu);
    snap.d124_shadow = 0;
    snap.d126_shadow = 0;
    return Status::Error(err::kAborted, "connect cancelled");
  }
  {
    std::lock_guard<std::mutex> lk(s_mu);
    snap.link = LinkState::Online;
  }
  char buf[160];
  std::snprintf(buf, sizeof(buf), "%s:%d unit %d cmd_seq=%d d124=0x%04X", io_cfg.ip.c_str(), io_cfg.port,
                io_cfg.unit_id, cmd_seq, static_cast<unsigned>(d124));
  emit(Level::Info, operator_connect ? "link_online" : "link_reconnect", buf);
  processStatus(st_regs, t0, rtt_ms);  // publishes the snapshot, wakes waiters, calls the listener
  return Status::Ok();
}

void PlcDriver::Impl::takeQueuedLocked(std::vector<std::shared_ptr<Job>>& out) {
  for (auto& j : prio_q) out.push_back(j);
  for (auto& j : normal_q) out.push_back(j);
  prio_q.clear();
  normal_q.clear();
}

/// Close the socket, forget everything that belonged to the connection, fail
/// the queued commands and tell everybody.
void PlcDriver::Impl::closeLink(LinkState final_state, const char* job_code, const char* job_text) {
  client.close();
  want_lost = false;
  lost_reason.clear();
  std::vector<std::shared_ptr<Job>> dropped;
  bool changed = false;
  link_epoch.fetch_add(1);
  {
    std::lock_guard<std::mutex> lk(q_mu);
    changed = link.load() != final_state;
    link.store(final_state);
    takeQueuedLocked(dropped);
  }
  d124 = 0;
  d126 = 0;
  ct_seeded = false;
  hb_ok = false;
  hb_withheld = false;
  ack_pending = false;
  monitor_only_io = false;
  have_prev_actual = false;
  have_scan = false;
  hold_jog.store(false);  // no session survives a closed link
  mode.store(static_cast<int>(ArmedMode::None));
  StatusSnapshot copy;
  {
    std::lock_guard<std::mutex> lk(s_mu);
    snap.link = final_state;
    snap.valid = false;
    snap.monitor_only = false;
    snap.d124_shadow = 0;
    snap.d126_shadow = 0;
    snap.ct_owner = false;
    snap.ct_active = false;
    snap.heartbeat_ok = false;
    snap.scan_frozen = frozen_latched && final_state == LinkState::Lost;
    snap.goal_model_deg.reset();
    ct_final_wire.reset();
    pending = PendingMove{};
    io_snap.valid = false;
    mon.valid = false;
    stats.queue_depth = 0;
    copy = snap;
    copy.age_ms = snap.seq > 0 ? (steadyNowS() - snap.stamp_s) * 1000.0 : 0.0;
  }
  s_cv.notify_all();
  for (auto& j : dropped) {
    std::lock_guard<std::mutex> lk(j->mu);
    j->result = Status::Error(job_code, job_text);
    j->done = true;
    j->cv.notify_all();
  }
  if (changed) callListener(copy);
}

void PlcDriver::Impl::goLost(const std::string& reason) {
  if (link.load() != LinkState::Online) return;
  next_reconnect_s = steadyNowS() + std::max(50, io_cfg.reconnect_period_ms) / 1000.0;
  closeLink(LinkState::Lost, err::kPlcLost, "PLC link lost");
  emit(Level::Error, "link_lost", reason);
}

// ============================ one step while Online ==========================
void PlcDriver::Impl::stepOnline() {
  std::shared_ptr<Job> job;
  bool queued = false;
  {
    std::lock_guard<std::mutex> lk(q_mu);
    if (quit || !ctl_q.empty()) return;
    if (!prio_q.empty()) {  // a. the STOP lane
      job = prio_q.front();
      prio_q.pop_front();
    }
    queued = !normal_q.empty();
  }
  if (job) {
    runJob(job);
    return;
  }

  double now = steadyNowS();
  const bool busy = queued || (now - last_cmd_s) * 1000.0 < 2.0 * io_cfg.status_period_busy_ms;
  const bool monitor_wanted = now < monitor_wanted_until_s.load();

  // b. cyclic status read. FAIRNESS: on a PLC whose answer takes as long as
  // the status period (the FX5U serves one transaction per END scan) the next
  // read is due the moment the previous one returns. Back-to-back status
  // reads would then starve the heartbeat (the ladder watchdog trips although
  // the link is fine), the queued commands and the slow polls - so after a
  // status read ONE other due item always gets its turn first.
  const bool other_due =
      now >= next_hb_s || queued || now >= next_io_s || (monitor_wanted && now >= next_mon_s);
  if (now >= next_status_s && !(status_last && other_due)) {
    const double period_s =
        std::max(1, busy ? std::max(io_cfg.status_period_ms, io_cfg.status_period_busy_ms) : io_cfg.status_period_ms) /
        1000.0;
    next_status_s += period_s;
    if (next_status_s < now) next_status_s = now + period_s;  // we were late: no burst to catch up
    if (next_status_s > now + period_s) next_status_s = now + period_s;
    status_last = true;
    doStatus();
    return;
  }
  status_last = false;

  // c. heartbeat
  if (now >= next_hb_s) {
    next_hb_s = now + std::max(1, io_cfg.heartbeat_period_ms) / 1000.0;
    doHeartbeat();
    return;
  }

  // d. ONE queued command
  if (queued) {
    {
      std::lock_guard<std::mutex> lk(q_mu);
      if (!normal_q.empty()) {
        job = normal_q.front();
        normal_q.pop_front();
      }
    }
    if (job) {
      runJob(job);
      last_cmd_s = steadyNowS();
    }
    return;
  }

  // e. slow polls
  if (now >= next_io_s) {
    next_io_s = now + std::max(10, io_cfg.io_poll_period_ms) / 1000.0;
    doIoPoll();
    return;
  }
  if (monitor_wanted && now >= next_mon_s) {
    next_mon_s = now + std::max(10, busy ? io_cfg.monitor_period_busy_ms : io_cfg.monitor_period_ms) / 1000.0;
    doMonitorPoll();
    return;
  }

  // nothing due: sleep until the next deadline or until a command arrives
  double wake = std::min(next_status_s, std::min(next_hb_s, next_io_s));
  if (monitor_wanted) wake = std::min(wake, next_mon_s);
  std::unique_lock<std::mutex> lk(q_mu);
  if (quit || !ctl_q.empty() || !prio_q.empty() || !normal_q.empty()) return;
  q_cv.wait_until(lk, toTimePoint(wake));
}

void PlcDriver::Impl::runJob(const std::shared_ptr<Job>& job) {
  {
    std::lock_guard<std::mutex> lk(job->mu);
    if (job->abandoned) return;
  }
  Status result;
  if (job->start_gen != 0 && job->start_gen != stop_gen.load()) {
    result = Status::Error(err::kAborted, "stopped");  // a STOP overtook this start
  } else {
    result = job->fn(*this);
  }
  syncBook();
  uint32_t depth = 0;
  {
    std::lock_guard<std::mutex> qlk(q_mu);
    depth = static_cast<uint32_t>(prio_q.size() + normal_q.size());
  }
  {
    std::lock_guard<std::mutex> lk(s_mu);
    stats.queue_depth = depth;
  }
  std::lock_guard<std::mutex> lk(job->mu);
  job->result = std::move(result);
  job->done = true;
  job->cv.notify_all();
}

// ============================ status cycle ===================================
bool PlcDriver::Impl::doStatus() {
  std::vector<uint16_t> regs;
  const double t0 = steadyNowS();
  const ModbusError e = client.readHoldingRegisters(reg::kStatusBase, reg::kStatusCount, regs);
  const double t1 = steadyNowS();
  {
    std::lock_guard<std::mutex> lk(s_mu);
    ++stats.transactions;
  }
  if (!e) {
    (void)mapError(e, "status read D200-D221");
    // An exception reply leaves the socket open: the link ends only when no
    // status read has succeeded for lost_after_ms.
    if (client.isOpen() && (t1 - last_good_status_s) * 1000.0 >= io_cfg.lost_after_ms) {
      char buf[200];
      std::snprintf(buf, sizeof(buf), "no PLC status for %.0f ms (%s)", (t1 - last_good_status_s) * 1000.0,
                    e.message.c_str());
      want_lost = true;
      lost_reason = buf;
    }
    return false;
  }
  processStatus(regs, t0, (t1 - t0) * 1000.0);
  return true;
}

void PlcDriver::Impl::processStatus(const std::vector<uint16_t>& regs, double t_start_s, double rtt_ms) {
  const double now = steadyNowS();
  Joints6 wire{};
  for (int i = 0; i < kNumJoints; ++i)
    wire[static_cast<size_t>(i)] =
        static_cast<double>(decFloat32(regs[static_cast<size_t>(2 * i)], regs[static_cast<size_t>(2 * i + 1)]));
  auto dint = [&regs](int address) {
    const size_t o = static_cast<size_t>(address - reg::kStatusBase);
    return decDint(regs[o], regs[o + 1]);
  };
  const uint32_t word = static_cast<uint32_t>(dint(reg::kStatusWord));
  const StatusFlags flags = decodeStatusWord(word);
  const int32_t alarm = dint(reg::kAlarmCode);
  const int32_t cmd_ack = dint(reg::kCmdAck);

  // ---- shadow corrections (PlcServo.read_status) ----------------------------
  // The ladder's cancel block (section 13) runs while a start inhibit is
  // active: it clears D124.1 / .7 / .8 and zeroes D126. Mirror that, so a
  // later D124 / D126 write cannot re-assert a request or a jog bit the PLC
  // has dropped. (The reference did it for the heartbeat trip and alarm /
  // E-stop; the stop latch has the same cancel block.)
  if (flags.hb_trip || flags.stopping || flags.estop) {
    d124 = static_cast<uint16_t>(d124 & ~kStartPauseResume);
    d126 = 0;
  }
  if (alarm != 0 || flags.estop) {
    // the ladder drops Servo ON; the next armPosition() re-sends the gate
    d124 = static_cast<uint16_t>(d124 & ~(reg::bit(reg::cmd::kServoOn) | kStartPauseResume));
    d126 = 0;
    mode.store(static_cast<int>(ArmedMode::None));
  }
  const bool monitor_only = !flags.proto34;
  const bool monitor_changed = monitor_only != monitor_only_io;
  monitor_only_io = monitor_only;
  last_flags = flags;
  last_alarm = alarm;

  bool moved = false;
  if (have_prev_actual) {
    for (int i = 0; i < kNumJoints; ++i)
      if (std::fabs(wire[static_cast<size_t>(i)] - prev_actual_wire[static_cast<size_t>(i)]) > kRestEpsDeg) moved = true;
  } else {
    moved = true;  // unknown history counts as "just moved"
  }
  prev_actual_wire = wire;
  have_prev_actual = true;

  Joints6 model{};
  for (int i = 0; i < kNumJoints; ++i) {
    const double dir = io_cfg.invert[static_cast<size_t>(i)] ? -1.0 : 1.0;
    model[static_cast<size_t>(i)] = (wire[static_cast<size_t>(i)] - io_cfg.offset_deg[static_cast<size_t>(i)]) / dir;
  }

  // ---- PLC scan freeze (SAF-3): D220 must keep counting -----------------------
  const int32_t scan = dint(reg::kScanCounter);
  bool scan_frozen_now = false;
  double scan_still_ms = 0.0;
  if (!have_scan || scan != last_scan) {
    have_scan = true;
    last_scan = scan;
    scan_change_s = now;
  } else if (flags.proto34 && io_cfg.scan_frozen_ms > 0 && !frozen_latched) {
    scan_still_ms = (now - scan_change_s) * 1000.0;
    scan_frozen_now = scan_still_ms >= io_cfg.scan_frozen_ms;
  }

  const bool first_of_cycle = last_status_start_s <= kNever + 1.0;
  const double period_ms = first_of_cycle ? 0.0 : (t_start_s - last_status_start_s) * 1000.0;
  last_status_start_s = t_start_s;
  last_good_status_s = now;

  StatusSnapshot copy;
  {
    std::lock_guard<std::mutex> lk(s_mu);
    snap.link = LinkState::Online;
    snap.valid = true;
    ++snap.seq;
    snap.stamp_s = now;
    snap.actual_wire_deg = wire;
    snap.actual_model_deg = model;
    snap.status_word = word;
    snap.flags = flags;
    snap.alarm_code = alarm;
    snap.cmd_ack = cmd_ack;
    snap.heartbeat_echo = dint(reg::kHeartbeatEcho);
    snap.scan_counter = scan;
    snap.monitor_only = monitor_only;
    snap.d124_shadow = d124;
    snap.d126_shadow = d126;
    snap.ct_owner = (d124 & reg::bit(reg::cmd::kCtOwner)) != 0;
    snap.heartbeat_ok = hb_ok && !hb_withheld;
    if (moved) last_motion_t_s = now;
    snap.last_motion_s = last_motion_t_s > kNever + 1.0 ? last_motion_t_s : 0.0;
    if (flags.stopping) {
      if (!prev_stopping) ++snap.stop_count;
      snap.last_stop_s = now;
    }
    prev_stopping = flags.stopping;

    const bool stop_seen = flags.estop || flags.stopping || flags.hb_trip || alarm != 0;
    // the ONE read that first shows Cmd_Ack == seq of the pending point_move
    if (pending.active && cmd_ack == pending.seq) {
      ack.valid = true;
      ack.seq = pending.seq;
      ack.flags = flags;
      // A request this driver stopped before its acknowledge was read was
      // acknowledged by the ladder's cancel block (section 13), not started -
      // also when the stop latch (>= 40 ms) is no longer in THIS read.
      if (pending.stopped) ack.flags.stopping = true;
      ack.alarm_code = alarm;
      if (!(ack.flags.estop || ack.flags.stopping || ack.flags.hb_trip)) snap.goal_model_deg = pending.target_model_deg;
      pending.active = false;
      pending.stopped = false;
      // the ladder cleared D124.1 when it triggered / dropped the request
      d124 = static_cast<uint16_t>(d124 & ~reg::bit(reg::cmd::kStartMove));
      snap.d124_shadow = d124;
    }
    if (stop_seen) {
      snap.goal_model_deg.reset();
    } else if (snap.goal_model_deg) {
      bool reached = true;
      for (int i = 0; i < kNumJoints; ++i)
        if (std::fabs(model[static_cast<size_t>(i)] - (*snap.goal_model_deg)[static_cast<size_t>(i)]) > kGoalTolDeg)
          reached = false;
      if (reached) snap.goal_model_deg.reset();
    }
    bool ct_active = false;
    if (ct_final_wire) {
      double dist = 0.0;
      for (int i = 0; i < kNumJoints; ++i)
        dist = std::max(dist, std::fabs(wire[static_cast<size_t>(i)] - (*ct_final_wire)[static_cast<size_t>(i)]));
      ct_active = dist > kGoalTolDeg;
      ct_max_dist_deg = std::max(ct_max_dist_deg, dist);
    }
    snap.ct_active = ct_active;

    for (int i = 0; i < reg::kStatusCount; ++i) mon.d200[static_cast<size_t>(i)] = regs[static_cast<size_t>(i)];

    // statistics: recent mean (EMA over ~16 reads) and worst period
    if (stats.status_rtt_ms <= 0.0) stats.status_rtt_ms = rtt_ms;
    else stats.status_rtt_ms += (rtt_ms - stats.status_rtt_ms) / 16.0;
    if (period_ms > 0.0) {
      if (stats.status_period_ms <= 0.0) stats.status_period_ms = period_ms;
      else stats.status_period_ms += (period_ms - stats.status_period_ms) / 16.0;
      stats.max_cycle_ms = std::max(stats.max_cycle_ms, period_ms);
    }
    copy = snap;
    copy.age_ms = 0.0;
  }
  s_cv.notify_all();
  if (monitor_changed) {
    if (monitor_only)
      emit(Level::Warn, "monitor_only",
           "the PLC ladder does not show the protocol marker D212.E: MONITOR-ONLY (status is read, every motion "
           "command is refused)");
    else
      emit(Level::Info, "monitor_only", "the protocol marker D212.E appeared: commands are accepted again");
  }
  callListener(copy);

  if (scan_frozen_now && link.load() == LinkState::Online) {
    // The PLC answers Modbus but does not scan: nothing it shows is alive and
    // nothing we write is acted on. Leave a STOP + D126 := 0 behind (the
    // ladder finds them in its first scan when it runs again; no heartbeat
    // follows, so its watchdog trips as well), then end the link.
    char buf[224];
    std::snprintf(buf, sizeof(buf),
                  "PLC scan frozen: the scan counter D220 stood at %d for %.0f ms although the PLC answers (CPU in "
                  "STOP or hung?) - treated as link lost",
                  static_cast<int>(scan), scan_still_ms);
    const Status a = ioStop();
    if (client.isOpen()) (void)ioWriteOne(reg::kJogBits, 0, "clear JOG bits (D126)");
    d126 = 0;
    frozen_latched = true;
    frozen_scan = scan;
    want_lost = true;
    lost_reason = buf;
    emit(Level::Error, "plc_frozen", std::string(buf) + (a.ok() ? " (STOP written)" : " (STOP write failed: " + a.message + ")"));
  }
}

// ============================ heartbeat ======================================
void PlcDriver::Impl::doHeartbeat() {
  if (monitor_only_io) {  // MONITOR-ONLY writes nothing (OPEN_ISSUES B6)
    hb_ok = false;
    return;
  }
  // The beat is withheld when the core's main loop stopped calling
  // notifyAlive(): a frozen core must trip the ladder watchdog exactly like a
  // dead PC (port of ui_alive / _hb_loop). While a jog bit is held the limit
  // is the short one - the held button is a deadman.
  const double now = steadyNowS();
  const double stale_ms = (now - alive_t_s.load()) * 1000.0;
  // ... also a Cartesian hold, which sets no D126 bit (SAF-4, setHoldJogActive)
  const int limit_ms = (d126 != 0 || hold_jog.load()) ? io_cfg.alive_stale_jog_ms : io_cfg.alive_stale_ms;
  if (stale_ms > limit_ms) {
    if (!hb_withheld) {
      hb_withheld = true;
      syncBook();
      char buf[160];
      if (stale_ms > 1.0e9)
        std::snprintf(buf, sizeof(buf), "heartbeat withheld: notifyAlive() was never called (limit %d ms)", limit_ms);
      else
        std::snprintf(buf, sizeof(buf), "heartbeat withheld: notifyAlive() is %.0f ms old (limit %d ms)", stale_ms,
                      limit_ms);
      emit(Level::Warn, "hb_withheld", buf);
    }
    return;
  }
  const bool was_withheld = hb_withheld;
  hb_withheld = false;
  const auto words = encDint(nextHb());
  const Status st = ioWrite(reg::kHeartbeat, words.data(), 2, "heartbeat D122");
  hb_ok = st.ok();
  if (st.ok()) ++beats;
  if (was_withheld || !st.ok()) syncBook();
  if (st.ok() && ack_pending && beats >= kHbAckAfterBeats) tripAckOnConnect();
}

/// Port of _hb_ack_connect: acknowledge the trip the ladder latched while no
/// PC was beating - only while a status read of THIS connection shows it, one
/// STOP every 0.5 s, at most 10, until the bit is seen clear.
void PlcDriver::Impl::tripAckOnConnect() {
  const double now = steadyNowS();
  if (!last_flags.hb_trip) {
    ack_pending = false;
    return;
  }
  if (ack_tries >= kHbAckMaxTries || now - connect_t_s > kHbAckWindowS) {
    ack_pending = false;  // the operator acknowledges with STOP / Reset
    emit(Level::Warn, "hb_trip_ack", "the PLC watchdog trip was not acknowledged on connect - press Reset");
    return;
  }
  if (now - ack_t_s < kHbAckPeriodS) return;
  ack_t_s = now;
  ++ack_tries;
  const Status st = ioStop();
  syncBook();
  char buf[96];
  std::snprintf(buf, sizeof(buf), "try=%d ok=%d", ack_tries, st.ok() ? 1 : 0);
  emit(Level::Info, "hb_trip_ack", buf);
}

// ============================ slow polls =====================================
void PlcDriver::Impl::doIoPoll() {
  std::vector<bool> x;
  std::vector<bool> y;
  ModbusError e = client.readDiscreteInputs(reg::kInputBase, reg::kIoCount, x);
  {
    std::lock_guard<std::mutex> lk(s_mu);
    ++stats.transactions;
  }
  if (e.ok()) {
    e = client.readCoils(reg::kOutputBase, reg::kIoCount, y);
    std::lock_guard<std::mutex> lk(s_mu);
    ++stats.transactions;
  }
  if (!e) {
    (void)mapError(e, "digital I/O poll");
    std::lock_guard<std::mutex> lk(s_mu);
    io_snap.valid = false;
    return;
  }
  uint16_t in = 0;
  uint16_t out = 0;
  for (int i = 0; i < reg::kIoCount; ++i) {
    if (x[static_cast<size_t>(i)]) in = static_cast<uint16_t>(in | (1u << i));
    if (y[static_cast<size_t>(i)]) out = static_cast<uint16_t>(out | (1u << i));
  }
  std::lock_guard<std::mutex> lk(s_mu);
  io_snap.valid = true;
  io_snap.inputs = in;
  io_snap.outputs = out;
  io_stamp_s = steadyNowS();
}

void PlcDriver::Impl::doMonitorPoll() {
  std::vector<uint16_t> a;
  std::vector<uint16_t> b;
  Status st = ioRead(reg::kMonitorABase, reg::kMonitorACount, a, "register monitor D100-D126");
  if (st.ok()) st = ioRead(reg::kMonitorBBase, reg::kMonitorBCount, b, "register monitor D150-D185");
  if (!st.ok()) return;  // the cached picture just gets older (age_ms)
  std::lock_guard<std::mutex> lk(s_mu);
  for (int i = 0; i < reg::kMonitorACount; ++i) mon.d100[static_cast<size_t>(i)] = a[static_cast<size_t>(i)];
  for (int i = 0; i < reg::kMonitorBCount; ++i) mon.d150[static_cast<size_t>(i)] = b[static_cast<size_t>(i)];
  mon.valid = true;
  mon_stamp_s = steadyNowS();
}

}  // namespace rmc::plc
