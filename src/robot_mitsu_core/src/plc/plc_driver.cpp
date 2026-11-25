// robot_mitsu_core/src/plc/plc_driver.cpp
//
// PlcDriver: lifecycle, cached getters, the command queue front end, stop /
// reset, the gate sequences, joint jog, the classic point_move and its
// acknowledge wait, digital I/O, the variable mirror and raw reads.
// Port of class PlcServo (gui/PLC.py); the CT engine is in driver_ct.cpp and
// the I/O thread in driver_io.cpp.
#include "robot_mitsu_core/plc/plc_driver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include "driver_impl.hpp"

namespace rmc::plc {

namespace {

constexpr uint16_t kBitServo = reg::bit(reg::cmd::kServoOn);
constexpr uint16_t kBitStart = reg::bit(reg::cmd::kStartMove);
constexpr uint16_t kBitReset = reg::bit(reg::cmd::kResetAlarm);
constexpr uint16_t kBitManual = reg::bit(reg::cmd::kManualMode);
constexpr uint16_t kBitReserved5 = reg::bit(reg::cmd::kReserved5);
constexpr uint16_t kBitCt = reg::bit(reg::cmd::kCtOwner);

int clampPct(int v) { return std::max(1, std::min(100, v)); }

std::chrono::steady_clock::time_point deadlineIn(double seconds) {
  return std::chrono::steady_clock::now() +
         std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
}

}  // namespace

// ============================ operator texts =================================
std::string estopText() { return "E-STOP active - release it, then request Servo ON again"; }
std::string alarmText(int32_t alarm_code) {
  char buf[96];
  if (alarm_code < 0)  // a 16-bit code >= 8000H that was sign-extended (OPEN_ISSUES P2.11)
    std::snprintf(buf, sizeof(buf), "PLC alarm %d (0x%04X) - Reset the alarm first", alarm_code,
                  static_cast<unsigned>(alarm_code) & 0xFFFFu);
  else
    std::snprintf(buf, sizeof(buf), "PLC alarm %d - Reset the alarm first", alarm_code);
  return buf;
}
std::string watchdogText() {
  return "PLC watchdog tripped (PC heartbeat was lost) - press STOP or Reset to acknowledge";
}
std::string stoppingText() { return "PLC is still stopping (stop latch active) - retry"; }
std::string pauseLatchedText() {
  return "PLC holds a paused move (D212.8) - press Resume, or STOP to cancel it";
}

StatusFlags decodeStatusWord(uint32_t status_word) {
  auto b = [status_word](int n) { return ((status_word >> n) & 1u) != 0; };
  StatusFlags f;
  f.module_ready = b(reg::st::kModuleReady);
  f.servo_on = b(reg::st::kServoOn);
  f.forced_stop_released = b(reg::st::kForcedStopReleased);
  f.manual_mode = b(reg::st::kManualMode);
  f.start_request = b(reg::st::kStartRequest);
  f.stop_request = b(reg::st::kStopRequest);
  f.reset_request = b(reg::st::kResetRequest);
  f.jog_active = b(reg::st::kJogActive);
  f.estop = b(reg::st::kEstop);
  f.stopping = b(reg::st::kStopLatch);
  f.hb_trip = b(reg::st::kHbTrip);
  f.proto34 = b(reg::st::kProtocol34);
  // the pause feedback exists only in a ladder with the marker
  f.pause_latched = f.proto34 && b(reg::st::kPauseLatched);
  f.pause_ready = f.proto34 && b(reg::st::kPauseReady);
  f.any_busy = f.proto34 && b(reg::st::kAnyBusy);
  return f;
}

// ============================ Impl: any thread ===============================
PlcConfig PlcDriver::Impl::configCopy() const {
  std::lock_guard<std::mutex> lk(cfg_mu);
  PlcConfig c = cfg;
  c.servo_max_dps = servo_max_dps.load();
  return c;
}

void PlcDriver::Impl::emit(Level level, const char* code, const std::string& text) const {
  std::shared_ptr<const EventSink> s;
  {
    std::lock_guard<std::mutex> lk(hook_mu);
    s = sink;
  }
  if (!s || !*s) return;
  Event ev;
  ev.level = level;
  ev.source = "plc";
  ev.code = code;
  ev.text = text;
  (*s)(ev);
}

void PlcDriver::Impl::callListener(const StatusSnapshot& snapshot) const {
  std::shared_ptr<const std::function<void(const StatusSnapshot&)>> l;
  {
    std::lock_guard<std::mutex> lk(hook_mu);
    l = listener;
  }
  if (l && *l) (*l)(snapshot);
}

StatusSnapshot PlcDriver::Impl::snapshotCopy() const {
  std::lock_guard<std::mutex> lk(s_mu);
  StatusSnapshot s = snap;
  s.age_ms = s.seq > 0 ? (steadyNowS() - s.stamp_s) * 1000.0 : 0.0;
  return s;
}

uint64_t PlcDriver::Impl::statusSeq() const {
  std::lock_guard<std::mutex> lk(s_mu);
  return snap.seq;
}

double PlcDriver::Impl::restMs() const {
  std::lock_guard<std::mutex> lk(s_mu);
  // D212.D (any axis BUSY) is the ladder's own word: while it is set the
  // arm is not at rest, however steady the positions read.
  if (snap.valid && snap.flags.any_busy) return 0.0;
  return (steadyNowS() - last_motion_t_s) * 1000.0;
}

Status PlcDriver::Impl::linkGate(bool writes) const {
  bool monitor_only = false;
  LinkState ls;
  {
    std::lock_guard<std::mutex> lk(s_mu);
    ls = snap.link;
    monitor_only = snap.monitor_only;
  }
  if (ls == LinkState::Lost) return Status::Error(err::kPlcLost, "PLC link lost");
  if (ls != LinkState::Online) return Status::Error(err::kNotConnected, "PLC not connected");
  if (writes && monitor_only)
    return Status::Error(err::kMonitorOnly,
                         "PLC ladder without the protocol marker (D212.E): monitor only - nothing is written");
  return Status::Ok();
}

Status PlcDriver::Impl::startBlockedImpl(bool check_stopping) const {
  StatusSnapshot s;
  double stop_t = 0.0;
  double release_t = 0.0;
  int lost_ms = 300;
  const double now = steadyNowS();
  {
    std::lock_guard<std::mutex> lk(s_mu);
    s = snap;
    stop_t = stop_t_s;
    release_t = ct_release_t_s;
    lost_ms = lost_after_ms;
  }
  if (s.link == LinkState::Lost) return Status::Error(err::kPlcLost, "PLC link lost");
  if (s.link != LinkState::Online) return Status::Error(err::kNotConnected, "PLC not connected");
  const double age_ms = (now - s.stamp_s) * 1000.0;
  if (!s.valid || age_ms > lost_ms) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "PLC status is stale (no status read for %.0f ms)", age_ms);
    return Status::Error(err::kPlcLost, buf);
  }
  if (s.monitor_only)
    return Status::Error(err::kMonitorOnly,
                         "PLC ladder without the protocol marker (D212.E): monitor only - motion is refused");
  if (s.flags.estop) return Status::Error(err::kEstop, estopText());
  if (s.alarm_code != 0) return Status::Error(err::kAlarm, alarmText(s.alarm_code));
  if (s.flags.hb_trip) return Status::Error(err::kWatchdog, watchdogText());
  if (check_stopping) {
    if (s.flags.stopping) return Status::Error(err::kStopping, stoppingText());
    // the latch bit needs a scan (and a status cycle) to appear after our own STOP
    if (now - stop_t < kStopSettleS) return Status::Error(err::kStopping, stoppingText());
    // section 23: 20 scans of [Cd.180] after D124.6 fell, without a status bit
    if ((now - release_t) * 1000.0 < reg::kCtReleaseSettleMs)
      return Status::Error(err::kStopping, "PLC is finishing the CT release - retry");
  }
  if (s.flags.pause_latched) return Status::Error(err::kPauseLatched, pauseLatchedText());
  return Status::Ok();
}

Status PlcDriver::Impl::refuseStart(const char* where) const {
  const Status why = startBlockedImpl(true);
  if (!why.ok()) emit(Level::Warn, "start_refused", std::string(where) + ": " + why.message);
  return why;
}

Status PlcDriver::Impl::post(JobFn fn, bool priority, uint64_t start_gen) {
  if (onIoThread())
    return Status::Error(err::kInternal,
                         "PlcDriver: a blocking call was made from the I/O thread (status listener / event sink)");
  auto job = std::make_shared<Job>();
  job->fn = std::move(fn);
  job->start_gen = start_gen;
  size_t ahead = 0;
  {
    std::lock_guard<std::mutex> lk(q_mu);
    const LinkState ls = link.load();
    if (ls == LinkState::Lost) return Status::Error(err::kPlcLost, "PLC link lost");
    if (ls != LinkState::Online || quit) return Status::Error(err::kNotConnected, "PLC not connected");
    ahead = priority ? prio_q.size() : prio_q.size() + normal_q.size();
    (priority ? prio_q : normal_q).push_back(job);
  }
  {
    std::lock_guard<std::mutex> lk(s_mu);
    stats.queue_depth = static_cast<uint32_t>(ahead + 1);
  }
  q_cv.notify_all();
  int response_ms = 300;
  {
    std::lock_guard<std::mutex> lk(cfg_mu);
    response_ms = std::max(1, cfg.response_timeout_ms);
  }
  // Every queued item is at most kMaxTransactionsPerJob transactions, and the
  // first one that times out ends the link (all waiters are then released
  // with plc_lost).
  const double bound_s =
      (static_cast<double>(kMaxTransactionsPerJob) * response_ms * static_cast<double>(ahead + 1) + 500.0) / 1000.0;
  std::unique_lock<std::mutex> lk(job->mu);
  if (!job->cv.wait_until(lk, deadlineIn(bound_s), [&job] { return job->done; })) {
    job->abandoned = true;
    return Status::Error(err::kPlcTimeout, "the PLC I/O thread did not execute the command in time");
  }
  return job->result;
}

Result<StatusSnapshot> PlcDriver::Impl::waitStatus(uint64_t seq0, int timeout_ms,
                                                   const std::function<bool(const StatusSnapshot&)>& pred) {
  if (onIoThread())
    return Status::Error(err::kInternal,
                         "PlcDriver: a blocking call was made from the I/O thread (status listener / event sink)");
  const auto deadline = deadlineIn(std::max(0, timeout_ms) / 1000.0);
  std::unique_lock<std::mutex> lk(s_mu);
  uint64_t checked = seq0;
  for (;;) {
    if (snap.link == LinkState::Lost) return Status::Error(err::kPlcLost, "PLC link lost");
    if (snap.link != LinkState::Online) return Status::Error(err::kNotConnected, "PLC not connected");
    if (snap.seq > checked && snap.valid) {
      checked = snap.seq;
      if (!pred || pred(snap)) {
        StatusSnapshot s = snap;
        s.age_ms = (steadyNowS() - s.stamp_s) * 1000.0;
        return s;
      }
    }
    if (s_cv.wait_until(lk, deadline) == std::cv_status::timeout) {
      if (snap.link == LinkState::Lost) return Status::Error(err::kPlcLost, "PLC link lost");
      if (snap.link != LinkState::Online) return Status::Error(err::kNotConnected, "PLC not connected");
      if (snap.seq > checked && snap.valid && (!pred || pred(snap))) {
        StatusSnapshot s = snap;
        s.age_ms = (steadyNowS() - s.stamp_s) * 1000.0;
        return s;
      }
      char buf[80];
      std::snprintf(buf, sizeof(buf), "no PLC status within %d ms", timeout_ms);
      return Status::Error(err::kTimeout, buf);
    }
  }
}

Status PlcDriver::Impl::stopImpl(bool with_jog_clear, const char* event_code) {
  // FIRST: every start that sampled the generation before this point is dead
  // (its queue item ends as `aborted` without writing anything).
  stop_gen.fetch_add(1);
  {
    std::lock_guard<std::mutex> lk(s_mu);
    snap.goal_model_deg.reset();
    if (pending.active) pending.stopped = true;  // its acknowledge, whenever it is read, is a drop
    if (with_jog_clear) {  // safe stop: forget the pending CT target
      ct_final_wire.reset();
      snap.ct_active = false;
    }
  }
  Status st = linkGate(false);  // a STOP is allowed in MONITOR-ONLY, never refused for a state
  if (st.ok()) {
    st = post(
        [with_jog_clear](Impl& io) -> Status {
          const Status a = io.ioStop();
          Status b = Status::Ok();
          if (with_jog_clear) {
            io.d126 = 0;
            b = io.ioWriteOne(reg::kJogBits, 0, "clear JOG bits (D126)");
          }
          return a.ok() ? b : a;
        },
        true);
  }
  if (event_code != nullptr)
    emit(st.ok() ? Level::Info : Level::Error, event_code,
         st.ok() ? std::string("ok=1") : "ok=0 " + st.message);
  return st;
}

void PlcDriver::Impl::setLastTarget(const Joints6& model_deg) {
  std::lock_guard<std::mutex> lk(s_mu);
  snap.last_target_model_deg = model_deg;
}

// ============================ lifecycle ======================================
PlcDriver::PlcDriver() : impl_(new Impl) {}

PlcDriver::~PlcDriver() {
  if (impl_->link.load() == LinkState::Online) (void)impl_->stopImpl(true, "safe_stop");
  impl_.reset();  // stops and joins the I/O thread
}

Status PlcDriver::connect(const PlcConfig& config) {
  Impl& d = *impl_;
  if (d.onIoThread()) return Status::Error(err::kInternal, "PlcDriver::connect called from the I/O thread");
  if (config.ip.empty()) return Status::Error(err::kBadArgs, "PLC address is empty");
  if (config.port < 1 || config.port > 65535) return Status::Error(err::kBadArgs, "PLC port must be 1..65535");
  if (config.unit_id < 0 || config.unit_id > 255) return Status::Error(err::kBadArgs, "PLC unit id must be 0..255");
  if (config.connect_timeout_ms < 1 || config.response_timeout_ms < 1 || config.status_period_ms < 1 ||
      config.heartbeat_period_ms < 1 || config.lost_after_ms < 1)
    return Status::Error(err::kBadArgs, "PLC time-outs and periods must be at least 1 ms");
  for (double o : config.offset_deg)
    if (!std::isfinite(o)) return Status::Error(err::kBadArgs, "PLC joint offsets must be finite numbers");

  auto ctl = std::make_shared<Impl::Ctl>();
  ctl->kind = Impl::Ctl::Kind::Connect;
  ctl->config = config;
  ctl->config.servo_max_dps = std::max(1.0, config.servo_max_dps);
  {
    std::lock_guard<std::mutex> lk(d.q_mu);
    if (d.quit) return Status::Error(err::kNotConnected, "PLC driver is shutting down");
    if (d.link.load() != LinkState::Disconnected || !d.ctl_q.empty())
      return Status::Error(err::kBusy, "PLC link is already open or opening - disconnect first");
    d.abort_connect.store(false);
    d.ctl_q.push_back(ctl);
  }
  d.q_cv.notify_all();
  const double bound_s = (config.connect_timeout_ms + 3.0 * config.response_timeout_ms + 1000.0) / 1000.0;
  std::unique_lock<std::mutex> lk(ctl->mu);
  if (!ctl->cv.wait_until(lk, deadlineIn(bound_s), [&ctl] { return ctl->done; })) {
    d.abort_connect.store(true);  // the I/O thread gives the attempt up at its next step
    return Status::Error(err::kPlcTimeout, "PLC connect did not finish in time");
  }
  return ctl->result;
}

void PlcDriver::disconnect() {
  Impl& d = *impl_;
  if (d.onIoThread()) return;  // cannot wait for ourselves; documented as forbidden
  if (d.link.load() == LinkState::Online) (void)d.stopImpl(true, "safe_stop");
  auto ctl = std::make_shared<Impl::Ctl>();
  ctl->kind = Impl::Ctl::Kind::Disconnect;
  int connect_ms = 1000;
  int response_ms = 300;
  {
    std::lock_guard<std::mutex> lk(d.cfg_mu);
    connect_ms = d.cfg.connect_timeout_ms;
    response_ms = d.cfg.response_timeout_ms;
  }
  {
    std::lock_guard<std::mutex> lk(d.q_mu);
    if (d.quit) return;
    if (d.link.load() == LinkState::Disconnected && d.ctl_q.empty()) return;  // idempotent
    d.abort_connect.store(true);  // a connect / re-connect in flight gives up at its next step
    d.ctl_q.push_back(ctl);
  }
  d.q_cv.notify_all();
  const double bound_s = (connect_ms + 4.0 * response_ms + 1000.0) / 1000.0;
  std::unique_lock<std::mutex> lk(ctl->mu);
  (void)ctl->cv.wait_until(lk, deadlineIn(bound_s), [&ctl] { return ctl->done; });
}

PlcConfig PlcDriver::config() const { return impl_->configCopy(); }

void PlcDriver::setServoMaxDps(double dps) {
  if (!std::isfinite(dps)) return;
  impl_->servo_max_dps.store(std::max(1.0, dps));
}

void PlcDriver::setStatusListener(std::function<void(const StatusSnapshot&)> listener) {
  auto p = std::make_shared<const std::function<void(const StatusSnapshot&)>>(std::move(listener));
  std::lock_guard<std::mutex> lk(impl_->hook_mu);
  impl_->listener = std::move(p);
}

void PlcDriver::setEventSink(EventSink sink) {
  auto p = std::make_shared<const EventSink>(std::move(sink));
  std::lock_guard<std::mutex> lk(impl_->hook_mu);
  impl_->sink = std::move(p);
}

// ============================ state [N] ======================================
LinkState PlcDriver::linkState() const { return impl_->link.load(); }
bool PlcDriver::online() const { return impl_->link.load() == LinkState::Online; }
StatusSnapshot PlcDriver::snapshot() const { return impl_->snapshotCopy(); }

IoSnapshot PlcDriver::io() const {
  std::lock_guard<std::mutex> lk(impl_->s_mu);
  IoSnapshot s = impl_->io_snap;
  s.age_ms = impl_->io_stamp_s > kNever + 1.0 ? (steadyNowS() - impl_->io_stamp_s) * 1000.0 : 0.0;
  return s;
}

Joints6 PlcDriver::modelToWire(const Joints6& model_deg) const {
  std::lock_guard<std::mutex> lk(impl_->cfg_mu);
  Joints6 wire{};
  for (size_t i = 0; i < static_cast<size_t>(kNumJoints); ++i)
    wire[i] = (impl_->cfg.invert[i] ? -1.0 : 1.0) * model_deg[i] + impl_->cfg.offset_deg[i];
  return wire;
}

Joints6 PlcDriver::wireToModel(const Joints6& wire_deg) const {
  std::lock_guard<std::mutex> lk(impl_->cfg_mu);
  Joints6 model{};
  for (size_t i = 0; i < static_cast<size_t>(kNumJoints); ++i)
    model[i] = (wire_deg[i] - impl_->cfg.offset_deg[i]) / (impl_->cfg.invert[i] ? -1.0 : 1.0);
  return model;
}

double PlcDriver::servoMaxDps() const { return impl_->servo_max_dps.load(); }

std::optional<Joints6> PlcDriver::lastTargetDeg() const {
  std::lock_guard<std::mutex> lk(impl_->s_mu);
  return impl_->snap.last_target_model_deg;
}

Status PlcDriver::startBlocked(bool check_stopping) const { return impl_->startBlockedImpl(check_stopping); }

PauseState PlcDriver::pauseState() const {
  std::lock_guard<std::mutex> lk(impl_->s_mu);
  const StatusSnapshot& s = impl_->snap;
  if (!s.valid || s.link != LinkState::Online) return {};
  return {s.flags.pause_latched, s.flags.pause_ready};
}

CtGate PlcDriver::ctArmReady() const {
  const StatusSnapshot s = impl_->snapshotCopy();
  CtGate gate;
  if (!s.valid || s.link != LinkState::Online) {
    gate.missing.push_back("cannot read PLC status");
    return gate;
  }
  // the Ct_Cmd = 2 gate of ladder section 22 (PlcServo._CT_GATE_BITS)
  if (!s.flags.module_ready) gate.missing.push_back("Module Ready");
  if (!s.flags.servo_on) gate.missing.push_back("Servo ON");
  if (!s.flags.forced_stop_released) gate.missing.push_back("Forced Stop Released");
  if (!s.flags.manual_mode) gate.missing.push_back("Manual Mode");
  if (s.flags.jog_active) gate.missing.push_back("JOG Active");
  if (s.flags.estop) gate.missing.push_back("E-STOP active");
  if (s.flags.stopping) gate.missing.push_back("STOP latch active (still stopping)");
  if (s.flags.hb_trip) gate.missing.push_back("PLC watchdog tripped (press STOP or Reset)");
  if (s.alarm_code != 0) gate.missing.push_back("Alarm " + std::to_string(s.alarm_code));
  if (s.flags.pause_latched) gate.missing.push_back("Pause latched (D212.8)");
  gate.ok = gate.missing.empty();
  return gate;
}

bool PlcDriver::ctDone(double tol_deg) const {
  std::lock_guard<std::mutex> lk(impl_->s_mu);
  if (!impl_->ct_final_wire) return true;
  const StatusSnapshot& s = impl_->snap;
  if (!s.valid || s.link != LinkState::Online) return false;
  for (size_t i = 0; i < static_cast<size_t>(kNumJoints); ++i)
    if (!(std::fabs(s.actual_wire_deg[i] - (*impl_->ct_final_wire)[i]) <= tol_deg)) return false;
  return true;
}

// ============================ fresh reads ====================================
Result<StatusSnapshot> PlcDriver::readStatus(int timeout_ms) {
  return impl_->waitStatus(impl_->statusSeq(), timeout_ms);
}

Result<IoSnapshot> PlcDriver::readIo() {
  Impl& d = *impl_;
  if (Status g = d.linkGate(false); !g.ok()) return g;
  const Status st = d.post([](Impl& io) -> Status {
    io.next_io_s = steadyNowS() + std::max(10, io.io_cfg.io_poll_period_ms) / 1000.0;
    io.doIoPoll();
    std::lock_guard<std::mutex> lk(io.s_mu);
    if (!io.io_snap.valid) return Status::Error(err::kPlcIo, "digital I/O (X0-15 / Y0-15) cannot be read");
    return Status::Ok();
  });
  if (!st.ok()) return st;
  return io();
}

Result<std::vector<uint16_t>> PlcDriver::readRegisters(int address, int count) {
  Impl& d = *impl_;
  if (count < 1 || count > 125 || address < 0 || address + count > 65536)
    return Status::Error(err::kBadArgs, "read_regs: address 0..65535, count 1..125");
  if (Status g = d.linkGate(false); !g.ok()) return g;
  auto out = std::make_shared<std::vector<uint16_t>>();
  const Status st = d.post([out, address, count](Impl& io) -> Status {
    return io.ioRead(address, count, *out, "register read");
  });
  if (!st.ok()) return st;
  return *out;
}

MonitorRegisters PlcDriver::monitor() const {
  const double now = steadyNowS();
  impl_->monitor_wanted_until_s.store(now + kMonitorWantedS);
  impl_->q_cv.notify_all();  // the I/O thread may be asleep until its next deadline
  std::lock_guard<std::mutex> lk(impl_->s_mu);
  MonitorRegisters m = impl_->mon;
  m.age_ms = impl_->mon_stamp_s > kNever + 1.0 ? (now - impl_->mon_stamp_s) * 1000.0 : 0.0;
  return m;
}

Result<bool> PlcDriver::isSimulator() {
  Impl& d = *impl_;
  if (Status g = d.linkGate(false); !g.ok()) return g;
  auto is_sim = std::make_shared<bool>(false);
  const Status st = d.post([is_sim](Impl& io) -> Status {
    std::vector<uint16_t> r;
    const ModbusError e = io.client.readHoldingRegisters(reg::kSimMagicReg, 1, r);
    {
      std::lock_guard<std::mutex> lk(io.s_mu);
      ++io.stats.transactions;
    }
    if (e.code == ModbusErrc::Exception) {  // the FX5U has no such register: an answer, and it says "no"
      *is_sim = false;
      return Status::Ok();
    }
    if (!e.ok()) return io.mapError(e, "simulator check D9000");
    *is_sim = !r.empty() && r[0] == reg::kSimMagic;
    return Status::Ok();
  });
  if (!st.ok()) return st;
  return *is_sim;
}

IoStats PlcDriver::stats() const {
  uint32_t depth = 0;
  {
    std::lock_guard<std::mutex> lk(impl_->q_mu);
    depth = static_cast<uint32_t>(impl_->prio_q.size() + impl_->normal_q.size());
  }
  std::lock_guard<std::mutex> lk(impl_->s_mu);
  IoStats s = impl_->stats;
  s.queue_depth = depth;
  return s;
}

// ============================ stop / reset ===================================
Status PlcDriver::safeStop() { return impl_->stopImpl(true, "safe_stop"); }

Status PlcDriver::stop() { return impl_->stopImpl(false, nullptr); }

Status PlcDriver::resetAlarm() {
  Impl& d = *impl_;
  if (Status g = d.linkGate(true); !g.ok()) return g;
  return d.post([](Impl& io) -> Status {
    // PULSE: the ladder clears D124.3 itself, so the shadow must not keep it
    io.d124 = static_cast<uint16_t>(io.d124 | kBitReset);
    const Status st = io.ioWriteD124("Reset Alarm (D124.3)");
    io.d124 = static_cast<uint16_t>(io.d124 & ~kBitReset);
    return st;
  });
}

Status PlcDriver::waitStopped(const AbortFlag& abort, int timeout_ms) {
  Impl& d = *impl_;
  const double t0 = steadyNowS();
  int period_ms = 10;
  {
    std::lock_guard<std::mutex> lk(d.cfg_mu);
    period_ms = std::max(d.cfg.status_period_ms, d.cfg.status_period_busy_ms);
  }
  bool need_fresh = d.snapshotCopy().age_ms > 2.0 * period_ms;
  for (;;) {
    if (abort.isSet()) return Status::Error(err::kAborted, "stopped");
    if (Status g = d.linkGate(false); !g.ok()) return g;
    if (!need_fresh) {
      const Status b = d.startBlockedImpl(true);
      if (b.code != err::kStopping) {
        // not (or no longer) stopping; a lost / stale link is the caller's answer too
        if (b.code == err::kPlcLost || b.code == err::kNotConnected) return b;
        return Status::Ok();
      }
    }
    if ((steadyNowS() - t0) * 1000.0 >= timeout_ms)
      return Status::Error(err::kStopping, "PLC is still stopping (stop latch active)");
    const auto r = d.waitStatus(d.statusSeq(), 20);
    if (!r.ok() && r.code() != err::kTimeout) return r.status();
    need_fresh = !r.ok();
  }
}

// ============================ gates ==========================================
Status PlcDriver::servo(bool on) {
  Impl& d = *impl_;
  const uint64_t gen = d.stop_gen.load();
  if (Status g = d.linkGate(true); !g.ok()) return g;
  if (on) {
    if (Status b = d.refuseStart("servo_on"); !b.ok()) return b;
    return d.post(
        [](Impl& io) -> Status {
          io.d124 = static_cast<uint16_t>(io.d124 | kBitServo);
          return io.ioWriteD124("Servo ON (D124.0)");
        },
        false, gen);
  }
  return d.post([](Impl& io) -> Status {
    io.d124 = static_cast<uint16_t>(io.d124 & ~kBitServo);
    io.mode.store(static_cast<int>(ArmedMode::None));  // the next armPosition() re-sends the gate
    return io.ioWriteD124("Servo OFF (D124.0)");
  });
}

Status PlcDriver::manualMode(bool on) {
  Impl& d = *impl_;
  if (Status g = d.linkGate(true); !g.ok()) return g;
  return d.post([on](Impl& io) -> Status {
    if (on) {
      io.d124 = static_cast<uint16_t>(io.d124 | kBitManual);
    } else {
      io.d124 = static_cast<uint16_t>(io.d124 & ~kBitManual);
      io.mode.store(static_cast<int>(ArmedMode::None));
    }
    return io.ioWriteD124("Manual Mode (D124.4)");
  });
}

Status PlcDriver::armPosition(bool force) {
  Impl& d = *impl_;
  const uint64_t gen = d.stop_gen.load();
  if (Status g = d.linkGate(true); !g.ok()) return g;
  // refused during the stop latch too: the ladder keeps clearing D124.0 until
  // a pending servo-off has completed (PlcServo.arm_position)
  if (Status b = d.refuseStart("arm_position"); !b.ok()) return b;
  if (!force && d.mode.load() == static_cast<int>(ArmedMode::Position)) {
    const StatusSnapshot s = d.snapshotCopy();
    if (s.flags.servo_on && s.flags.manual_mode) return Status::Ok();  // armed, and the PLC agrees
  }
  auto seq_after = std::make_shared<uint64_t>(0);
  const Status st = d.post(
      [seq_after](Impl& io) -> Status {
        // a leftover jog bit blocks the start gates
        io.d126 = 0;
        const Status a = io.ioWriteOne(reg::kJogBits, 0, "clear JOG bits (D126)");
        if (!a.ok()) return a;
        // D124.5 (reserved, former Follow) OFF, Manual Mode ON, Servo ON - ONE write
        io.d124 = static_cast<uint16_t>((io.d124 & ~kBitReserved5) | kBitManual | kBitServo);
        const Status b = io.ioWriteD124("positioning gate (D124)");
        if (!b.ok()) return b;
        io.mode.store(static_cast<int>(ArmedMode::Position));
        std::lock_guard<std::mutex> lk(io.s_mu);
        *seq_after = io.snap.seq;
        return Status::Ok();
      },
      false, gen);
  if (!st.ok()) return st;
  // D212.1 / D212.3 follow the request within one scan when the module lets
  // them. A point_move sent behind a closed gate is refused by the ladder
  // (Last_Reject 8); say why here, before anything is requested.
  const auto confirmed = d.waitStatus(*seq_after, kGateConfirmMs,
                                      [](const StatusSnapshot& s) { return s.flags.servo_on && s.flags.manual_mode; });
  if (confirmed.ok()) return Status::Ok();
  if (confirmed.code() != err::kTimeout) return confirmed.status();
  d.mode.store(static_cast<int>(ArmedMode::None));
  if (Status b = d.startBlockedImpl(true); !b.ok()) return b;
  const StatusSnapshot s = d.snapshotCopy();
  std::string missing;
  auto add = [&missing](const char* name) { missing += (missing.empty() ? "" : ", ") + std::string(name); };
  if (!s.flags.module_ready) add("Module Ready");
  if (!s.flags.forced_stop_released) add("Forced Stop Released");
  if (!s.flags.servo_on) add("Servo ON");
  if (!s.flags.manual_mode) add("Manual Mode");
  const std::string text = "the PLC did not take the positioning gate (missing: " + missing + ")";
  d.emit(Level::Warn, "start_refused", "arm_position: " + text);
  return Status::Error(err::kPlcRejected, text);
}

// ============================ joint jog ======================================
Status PlcDriver::jogSpeed(int speed_pct) {
  Impl& d = *impl_;
  if (Status g = d.linkGate(true); !g.ok()) return g;
  const auto words = encDint(clampPct(speed_pct));
  return d.post([words](Impl& io) -> Status { return io.ioWrite(reg::kSpeed, words.data(), 2, "Common_Speed (D112)"); });
}

namespace {
/// The release write is what stops the axis: one retry, then a full STOP.
/// Runs on the I/O thread. `mask` = the bits to clear (0xFFFF = all).
template <class Io>
Status releaseJogBits(Io& io, uint16_t mask) {
  io.d126 = static_cast<uint16_t>(io.d126 & ~mask);
  Status st = io.ioWriteOne(reg::kJogBits, io.d126, "JOG release (D126)");
  if (st.ok()) return st;
  if (!io.client.isOpen()) return st;  // link gone: the ladder watchdog stops the axis
  st = io.ioWriteOne(reg::kJogBits, io.d126, "JOG release (D126), retry");
  if (st.ok()) return st;
  if (!io.client.isOpen()) return st;
  const Status stop = io.ioStop();
  return Status::Error(err::kPlcIo, std::string("jog release write FAILED - ") +
                                        (stop.ok() ? "STOP sent instead"
                                                   : "STOP failed too, the PLC watchdog must stop the axis") +
                                        " (" + st.message + ")");
}
}  // namespace

Status PlcDriver::jogBit(int joint, int sign, bool on) {
  Impl& d = *impl_;
  if (joint < 0 || joint >= kNumJoints || (sign != 1 && sign != -1))
    return Status::Error(err::kBadArgs, "jog: joint must be 0..5 and sign +1 / -1");
  const uint64_t gen = d.stop_gen.load();
  if (Status g = d.linkGate(true); !g.ok()) return g;
  bool inverted = false;
  {
    std::lock_guard<std::mutex> lk(d.cfg_mu);
    inverted = d.cfg.invert[static_cast<size_t>(joint)];
  }
  // `sign` is in the MODEL frame; the D126 bit is in the WIRE direction
  const bool wire_positive = (sign > 0) != inverted;
  const uint16_t mask = reg::bit(reg::jogBit(joint, wire_positive));

  if (on) {
    if (Status b = d.refuseStart("jog"); !b.ok()) return b;  // alarm / E-stop / latch / CT release / pause
    return d.post(
        [mask](Impl& io) -> Status {
          io.d126 = static_cast<uint16_t>(io.d126 | mask);
          const Status st = io.ioWriteOne(reg::kJogBits, io.d126, "JOG bit (D126)");
          // a refused write was not applied; after a lost link the watchdog zeroes D126
          if (!st.ok()) io.d126 = static_cast<uint16_t>(io.d126 & ~mask);
          if (st.ok()) {
            std::lock_guard<std::mutex> lk(io.s_mu);
            io.snap.goal_model_deg.reset();  // a jog has no goal
          }
          return st;
        },
        false, gen);
  }

  // release: ahead of every queued command, then verified on the status word
  auto seq_after = std::make_shared<uint64_t>(0);
  auto all_clear = std::make_shared<bool>(false);
  const Status st = d.post(
      [mask, seq_after, all_clear](Impl& io) -> Status {
        const Status r = releaseJogBits(io, mask);
        *all_clear = io.d126 == 0;
        std::lock_guard<std::mutex> lk(io.s_mu);
        *seq_after = io.snap.seq;
        return r;
      },
      true);
  if (!st.ok()) return st;
  if (!*all_clear) return Status::Ok();  // another jog bit is still held: D212.7 cannot tell
  const auto seen = d.waitStatus(*seq_after, kJogReleaseVerifyMs,
                                 [](const StatusSnapshot& s) { return !s.flags.jog_active; });
  if (seen.ok()) return Status::Ok();
  if (seen.code() != err::kTimeout) return seen.status();
  const Status stop = d.stopImpl(true, "safe_stop");
  return Status::Error(err::kPlcIo, std::string("jog release not confirmed by the PLC (D212.7 still set) - ") +
                                        (stop.ok() ? "STOP sent" : "STOP failed too: " + stop.message));
}

Status PlcDriver::jogStop() {
  Impl& d = *impl_;
  if (Status g = d.linkGate(true); !g.ok()) return g;
  auto seq_after = std::make_shared<uint64_t>(0);
  const Status st = d.post(
      [seq_after](Impl& io) -> Status {
        const Status r = releaseJogBits(io, 0xFFFF);
        std::lock_guard<std::mutex> lk(io.s_mu);
        *seq_after = io.snap.seq;
        return r;
      },
      true);
  if (!st.ok()) return st;
  const auto seen = d.waitStatus(*seq_after, kJogReleaseVerifyMs,
                                 [](const StatusSnapshot& s) { return !s.flags.jog_active; });
  if (seen.ok()) return Status::Ok();
  if (seen.code() != err::kTimeout) return seen.status();
  const Status stop = d.stopImpl(true, "safe_stop");
  return Status::Error(err::kPlcIo, std::string("jog stop not confirmed by the PLC (D212.7 still set) - ") +
                                        (stop.ok() ? "STOP sent" : "STOP failed too: " + stop.message));
}

// ============================ classic point_move =============================
Result<int32_t> PlcDriver::pointMove(const Joints6& model_deg, int speed_pct, int accel_pct, int decel_pct,
                                     int move_type) {
  Impl& d = *impl_;
  const uint64_t gen = d.stop_gen.load();
  if (Status g = d.linkGate(true); !g.ok()) return g;
  if (Status b = d.refuseStart("point_move"); !b.ok()) return b;
  const auto checked = checkTargetDeg(model_deg);
  if (!checked.ok()) {
    const std::string text = "point_move: " + checked.message();
    d.emit(Level::Warn, "target_refused", text);
    return Status::Error(err::kTargetLimit, text);
  }
  const Joints6 model = checked.value();
  const auto target_words = targetRegs(modelToWire(model));
  std::array<uint16_t, reg::kTargetBlockCount> regs{};
  for (size_t i = 0; i < target_words.size(); ++i) regs[i] = target_words[i];
  auto put = [&regs](int address, int32_t value) {
    const auto w = encDint(value);
    regs[static_cast<size_t>(address - reg::kTargetBase)] = w[0];
    regs[static_cast<size_t>(address - reg::kTargetBase + 1)] = w[1];
  };
  put(reg::kSpeed, clampPct(speed_pct));
  put(reg::kAccel, clampPct(accel_pct));
  put(reg::kDecel, clampPct(decel_pct));
  put(reg::kMoveType, move_type);

  auto seq_out = std::make_shared<int32_t>(0);
  auto note = std::make_shared<std::string>();
  const Status st = d.post(
      [regs, model, seq_out, note](Impl& io) mutable -> Status {
        // The ladder holds a request back - and starts it later BY ITSELF -
        // while a JOG bit is set or CT owns the axes (M501; OPEN_ISSUES P2.5).
        if (io.d126 != 0)
          return Status::Error(err::kBusy,
                               "point_move refused: a JOG bit is set (D126) - the PLC would queue the move");
        if ((io.d124 & kBitCt) != 0)
          return Status::Error(err::kBusy,
                               "point_move refused: CT owns the axes (D124.6) - the PLC would queue the move");
        io.cmd_seq = (io.cmd_seq + 1) & 0x7FFFFFFF;
        const int32_t seq = io.cmd_seq;
        const auto sw = encDint(seq);
        const auto hw = encDint(io.nextHb());
        regs[static_cast<size_t>(reg::kCmdSeq - reg::kTargetBase)] = sw[0];
        regs[static_cast<size_t>(reg::kCmdSeq - reg::kTargetBase + 1)] = sw[1];
        regs[static_cast<size_t>(reg::kHeartbeat - reg::kTargetBase)] = hw[0];
        regs[static_cast<size_t>(reg::kHeartbeat - reg::kTargetBase + 1)] = hw[1];
        {
          std::lock_guard<std::mutex> lk(io.s_mu);
          io.pending.active = true;
          io.pending.stopped = false;
          io.pending.seq = seq;
          io.pending.target_model_deg = model;
          io.ack = Impl::AckRecord{};
          io.snap.last_target_model_deg = model;
          io.snap.goal_model_deg.reset();
        }
        // D100-D123 in ONE write: Cmd_Seq can never land before the target
        const Status w = io.ioWrite(reg::kTargetBase, regs.data(), reg::kTargetBlockCount, "point_move D100-D123");
        if (!w.ok()) {
          // The write may still have ARRIVED (reply lost): the PLC then holds
          // this target with an unacknowledged Cmd_Seq. Take the Start request
          // away - from the shadow and, best effort, from the register.
          io.d124 = static_cast<uint16_t>(io.d124 & ~kBitStart);
          if (io.client.isOpen()) (void)io.ioWriteD124("withdraw Start Move (D124.1)");
          std::lock_guard<std::mutex> lk(io.s_mu);
          io.pending.active = false;
          return Status::Error(w.code, "point_move: target write failed (" + w.message + ")");
        }
        io.d124 = static_cast<uint16_t>(io.d124 | kBitStart);
        const Status s = io.ioWriteD124("Start Move (D124.1)");
        if (!s.ok()) {
          // If it arrived the move runs and is acknowledged as usual, so the
          // sequence is still returned; nothing may re-assert the bit later.
          io.d124 = static_cast<uint16_t>(io.d124 & ~kBitStart);
          *note = "point_move: start request write not confirmed (" + s.message + ")";
        }
        *seq_out = seq;
        return Status::Ok();
      },
      false, gen);
  if (!st.ok()) {
    if (st.code == err::kBusy) d.emit(Level::Warn, "start_refused", st.message);
    return st;
  }
  if (!note->empty()) d.emit(Level::Warn, "start_unconfirmed", *note);
  return *seq_out;
}

Status PlcDriver::pointMoveRejected() {
  Impl& d = *impl_;
  if (Status g = d.linkGate(false); !g.ok()) return g;
  if (d.snapshotCopy().monitor_only) return Status::Ok();  // the old ladder has no Last_Reject
  auto text = std::make_shared<std::string>();
  const Status st = d.post([text](Impl& io) -> Status {
    std::vector<uint16_t> r;
    const int count = reg::kLastReject + 2 - reg::kCmdBits;  // D124..D185, one read
    const Status rd = io.ioRead(reg::kCmdBits, count, r, "Last_Reject read D124-D185");
    if (!rd.ok()) return rd;
    const int32_t code = decDint(r[static_cast<size_t>(count - 2)], r[static_cast<size_t>(count - 1)]);
    const bool start_bit = ((r[0] >> reg::cmd::kStartMove) & 1u) != 0;
    {
      std::lock_guard<std::mutex> lk(io.s_mu);
      io.snap.last_reject = code;
    }
    // Believed only when the ladder has also CONSUMED the Start request: a
    // move that merely waits on its gate keeps D124.1 set, so an old code
    // left in D184 is not mistaken for this request.
    if ((code != static_cast<int32_t>(reg::Reject::MoveTarget) && code != static_cast<int32_t>(reg::Reject::MoveGate)) ||
        start_bit)
      return Status::Ok();
    // dead on the PLC, never acknowledged: a re-asserted Start bit would re-submit it
    io.d124 = static_cast<uint16_t>(io.d124 & ~kBitStart);
    {
      std::lock_guard<std::mutex> lk(io.s_mu);
      io.pending.active = false;
      io.snap.goal_model_deg.reset();
    }
    char buf[200];
    std::snprintf(buf, sizeof(buf), "PLC refused the move: %s (Last_Reject %d)", reg::rejectText(code), code);
    *text = buf;
    return Status::Error(err::kPlcRejected, buf);
  });
  if (st.code == err::kPlcRejected) d.emit(Level::Warn, "move_rejected", *text);
  return st;
}

AckResult PlcDriver::waitCmdAck(int32_t seq, const AbortFlag& abort, int timeout_ms) {
  Impl& d = *impl_;
  AckResult res;
  if (d.onIoThread()) {
    res.outcome = AckOutcome::Lost;
    res.code = err::kInternal;
    res.message = "PlcDriver::waitCmdAck called from the I/O thread";
    return res;
  }
  const double t0 = steadyNowS();
  double next_reject_check = t0 + kRejectPollMs / 1000.0;
  for (;;) {
    {
      std::unique_lock<std::mutex> lk(d.s_mu);
      bool acked = false;
      if (d.ack.valid && d.ack.seq == seq) {
        res.flags_at_ack = d.ack.flags;
        acked = true;
      } else if (d.snap.link == LinkState::Online && d.snap.valid && d.snap.cmd_ack == seq &&
                 !(d.pending.active && d.pending.seq == seq)) {
        res.flags_at_ack = d.snap.flags;  // a sequence this driver did not track
        acked = true;
      }
      if (acked) {
        res.outcome = AckOutcome::Acked;
        const StatusFlags& f = res.flags_at_ack;
        res.dropped = f.estop || f.stopping || f.hb_trip;
        if (f.estop) {
          res.code = err::kEstop;
          res.message = estopText();
        } else if (f.hb_trip) {
          res.code = err::kWatchdog;
          res.message = watchdogText();
        } else if (f.stopping) {
          res.code = err::kStopping;
          res.message = stoppingText();
        }
        return res;
      }
      if (d.snap.link != LinkState::Online) {
        res.outcome = AckOutcome::Lost;
        res.code = d.snap.link == LinkState::Lost ? err::kPlcLost : err::kNotConnected;
        res.message = d.snap.link == LinkState::Lost ? "PLC lost" : "PLC not connected";
        return res;
      }
      d.s_cv.wait_for(lk, std::chrono::milliseconds(5));
    }
    if (abort.isSet()) {
      res.outcome = AckOutcome::Aborted;
      res.code = err::kAborted;
      res.message = "stopped";
      return res;
    }
    const double now = steadyNowS();
    if ((now - t0) * 1000.0 >= timeout_ms) break;
    if (now >= next_reject_check) {
      // the ack is overdue: did the ladder refuse the request (Last_Reject 7 / 8)?
      next_reject_check = now + kRejectPollMs / 1000.0;
      const Status rej = pointMoveRejected();
      if (rej.code == err::kPlcRejected) {
        res.outcome = AckOutcome::Rejected;
        res.code = err::kPlcRejected;
        res.message = rej.message;
        return res;
      }
    }
  }
  // Timeout. The ladder keeps an unacknowledged Cmd_Seq + D124.1 QUEUED and
  // would start the move the moment its gate opens: withdraw the request.
  (void)d.post([seq](Impl& io) -> Status {
    bool mine = false;
    {
      std::lock_guard<std::mutex> lk(io.s_mu);
      mine = io.pending.active && io.pending.seq == seq;
      if (mine) io.pending.active = false;
    }
    if (!mine) return Status::Ok();
    io.d124 = static_cast<uint16_t>(io.d124 & ~kBitStart);
    return io.ioWriteD124("withdraw Start Move (D124.1)");
  });
  res.outcome = AckOutcome::Timeout;
  res.code = err::kPlcTimeout;
  res.message = "refused by PLC (check servo/mode)";
  return res;
}

// ============================ outputs / variables ============================
Status PlcDriver::writeOutput(int index, bool on) {
  Impl& d = *impl_;
  if (index < 0 || index >= reg::kIoCount) {
    char buf[80];
    std::snprintf(buf, sizeof(buf), "write_output: Y index %d outside 0-15", index);
    return Status::Error(err::kBadArgs, buf);
  }
  if (Status g = d.linkGate(true); !g.ok()) return g;
  return d.post([index, on](Impl& io) -> Status {
    const ModbusError e = io.client.writeSingleCoil(static_cast<uint16_t>(reg::kOutputBase + index), on);
    {
      std::lock_guard<std::mutex> lk(io.s_mu);
      ++io.stats.transactions;
    }
    const Status st = io.mapError(e, "output write (FC05)");
    if (st.ok()) {
      std::lock_guard<std::mutex> lk(io.s_mu);
      if (io.io_snap.valid) {
        const uint16_t m = static_cast<uint16_t>(1u << index);
        io.io_snap.outputs = on ? static_cast<uint16_t>(io.io_snap.outputs | m)
                                : static_cast<uint16_t>(io.io_snap.outputs & ~m);
      }
    }
    return st;
  });
}

Status PlcDriver::mirrorVariable(int index, int value) {
  Impl& d = *impl_;
  if (index < 0 || index >= reg::kVarCount) {
    char buf[80];
    std::snprintf(buf, sizeof(buf), "variable index %d outside 0-15", index);
    return Status::Error(err::kBadArgs, buf);
  }
  if (value < reg::kVarMin || value > reg::kVarMax) {
    char buf[80];
    std::snprintf(buf, sizeof(buf), "write_word: %d out of 16-bit range", value);
    return Status::Error(err::kBadArgs, buf);
  }
  if (Status g = d.linkGate(true); !g.ok()) return g;
  const uint16_t word = static_cast<uint16_t>(static_cast<int16_t>(value));
  return d.post([index, word](Impl& io) -> Status {
    return io.ioWriteOne(reg::kVarBase + index, word, "variable mirror (D1000+)");
  });
}

Status PlcDriver::mirrorVariables(const std::array<int, 16>& values) {
  Impl& d = *impl_;
  if (Status g = d.linkGate(true); !g.ok()) return g;
  std::array<uint16_t, 16> words{};
  for (size_t i = 0; i < words.size(); ++i)
    words[i] = static_cast<uint16_t>(static_cast<int16_t>(std::max(reg::kVarMin, std::min(reg::kVarMax, values[i]))));
  return d.post([words](Impl& io) -> Status {
    return io.ioWrite(reg::kVarBase, words.data(), reg::kVarCount, "variable mirror D1000-D1015");
  });
}

// ============================ liveness =======================================
void PlcDriver::notifyAlive() { impl_->alive_t_s.store(steadyNowS()); }
void PlcDriver::setHoldJogActive(bool active) { impl_->hold_jog.store(active); }

}  // namespace rmc::plc
