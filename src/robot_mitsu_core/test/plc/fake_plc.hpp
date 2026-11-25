// test/plc/fake_plc.hpp - an in-process fake Modbus TCP server with a small,
// deterministic model of the plc_v3_4.st behaviour the driver depends on.
//
// It is NOT the simulator (robot_mitsu_plcsim is the independent reading of
// the ladder; test_driver_sim.cpp drives that one). This fake exists for what
// the simulator cannot do on demand: lost replies, exception replies, wrong
// frames, a link that dies in the middle of a handshake, acknowledges that
// never come, stale acknowledges - and for tests that must run without the
// simulator executable.
//
// The "ladder" is evaluated lazily, before every request is served (the
// driver's status cycle keeps it running). All state is behind one mutex;
// tests reach it through lock().
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

namespace rmc::test {

inline double fakeNowS() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct FakeRequest {
  uint8_t function{0};
  uint16_t address{0};
  uint16_t count{0};
  std::vector<uint16_t> values;  ///< FC06 / FC16 payload (FC05: 0 / 1)
  double t_s{0.0};
  bool isWrite() const { return function == 5 || function == 6 || function == 16; }
  bool touches(int a) const { return a >= address && a < address + count; }
};

/// What to do with one request instead of answering it normally.
enum class Fault {
  None,
  NoReplyApplied,   ///< a write is applied, the reply is lost
  NoReplyDropped,   ///< the request is lost
  Exception2,       ///< exception "illegal data address", nothing applied
  Exception4,       ///< exception "server device failure", nothing applied
  Close,            ///< close the connection without a reply
  WrongTid,         ///< reply with another transaction id
  WrongFunction,    ///< reply with another function code
  Truncated,        ///< half a reply, then nothing
  BadLength,        ///< MBAP length field 0
};

class FakePlc {
 public:
  // ---- model switches (set under lock() or before the first connection) ----
  bool marker{true};             ///< D212.E
  bool module_ready{true};
  bool forced_stop_released{true};
  bool estop{false};
  int32_t alarm{0};
  bool alarm_sticky{false};
  bool hb_trip{true};            ///< latched while no PC was beating (power-up state)
  double hb_stale_s{0.5};
  double stop_hold_s{0.04};
  double pause_ready_s{0.05};
  bool ack_moves{true};          ///< false: a point_move is never acknowledged (and not refused)
  bool move_runs{true};          ///< false: acknowledged, but nothing moves
  int ct_ack_suppress{0};        ///< the next N CT commands get no Ct_Ack
  int ct_start_lost{0};          ///< the next N arms answer Start_OK = 1 but nothing moves
  int ct_force_reject{0};        ///< != 0: the next CT slot write is rejected with this code
  double speed_scale{1.0};       ///< axis speed factor
  bool magic{true};              ///< D9000 answers 0x5349 (false: exception 2)
  bool busy_bit{true};           ///< D212.D (any axis BUSY) is reported (false: a ladder revision without it)
  bool busy_stuck{false};        ///< D212.D stays set although nothing moves (BUSY stuck after a stop)
  bool ct_die{false};            ///< the running CT block dies where it stands: BUSY off, no stop latch (ladder v3.4 field 2026-11-23)
  bool scan_frozen{false};       ///< the "ladder" does not scan: registers are served and stored, nothing is acted on (D220 stands)
  std::function<Fault(const FakeRequest&)> fault;  ///< per-request fault injection (called under the lock)

  // ---- observable model state ------------------------------------------------
  std::array<double, 6> pos{};   ///< actual position, WIRE deg
  bool stop_latch{false};
  bool pause_latched{false};
  bool hb_alive{false};
  bool classic_moving{false};
  bool ct_running{false};
  int ct_slot{0};
  int move_starts{0};
  int ct_arms{0};
  int stop_trigs{0};
  int restarts{0};
  int connections{0};
  std::vector<FakeRequest> log;  ///< every request received

  FakePlc() {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    int one = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    ::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    ::listen(listen_fd_, 8);
    socklen_t len = sizeof(addr);
    ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len);
    port_ = ntohs(addr.sin_port);
    last_tick_s_ = fakeNowS();
    hb_change_s_ = -1e9;
    regs_[212] = 0;
    accept_thread_ = std::thread([this] { acceptLoop(); });
  }
  ~FakePlc() {
    quit_.store(true);
    closeClients();
    if (accept_thread_.joinable()) accept_thread_.join();
    ::close(listen_fd_);
    for (auto& t : client_threads_)
      if (t.joinable()) t.join();
  }
  FakePlc(const FakePlc&) = delete;
  FakePlc& operator=(const FakePlc&) = delete;

  int port() const { return port_; }
  std::unique_lock<std::mutex> lock() { return std::unique_lock<std::mutex>(mu_); }

  /// Refuse / accept new connections (existing ones stay).
  void setAccepting(bool on) { accepting_.store(on); }
  /// Close every client connection now (the server keeps listening).
  void closeClients() {
    std::lock_guard<std::mutex> lk(fd_mu_);
    for (int fd : client_fds_) ::shutdown(fd, SHUT_RDWR);
  }

  // ---- device memory (call with lock() held, or use the locked helpers) -----
  uint16_t& R(int address) { return regs_[address]; }
  int32_t dint(int address) {
    const uint32_t u = (static_cast<uint32_t>(regs_[address + 1]) << 16) | regs_[address];
    int32_t v;
    std::memcpy(&v, &u, 4);
    return v;
  }
  void setDint(int address, int32_t v) {
    uint32_t u;
    std::memcpy(&u, &v, 4);
    regs_[address] = static_cast<uint16_t>(u & 0xFFFF);
    regs_[address + 1] = static_cast<uint16_t>(u >> 16);
  }
  float real(int address) {
    const uint32_t u = (static_cast<uint32_t>(regs_[address + 1]) << 16) | regs_[address];
    float f;
    std::memcpy(&f, &u, 4);
    return f;
  }
  void setReal(int address, float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    regs_[address] = static_cast<uint16_t>(u & 0xFFFF);
    regs_[address + 1] = static_cast<uint16_t>(u >> 16);
  }
  uint16_t coils{0};   ///< Y0-15
  uint16_t inputs{1};  ///< X0-15 (X0 = E-stop NC: 1 = normal)

  // locked conveniences for tests
  uint16_t reg(int address) {
    auto lk = lock();
    return regs_[address];
  }
  int32_t regDint(int address) {
    auto lk = lock();
    return dint(address);
  }
  void pokeReg(int address, uint16_t v) {
    auto lk = lock();
    regs_[address] = v;
  }
  void pokeDint(int address, int32_t v) {
    auto lk = lock();
    setDint(address, v);
  }
  size_t countWrites(int address) {
    auto lk = lock();
    size_t n = 0;
    for (const auto& r : log)
      if (r.isWrite() && r.function != 5 && r.touches(address)) ++n;
    return n;
  }
  /// Writes that touched `address` after log index `from`.
  std::vector<FakeRequest> writesTo(int address, size_t from = 0) {
    auto lk = lock();
    std::vector<FakeRequest> out;
    for (size_t i = from; i < log.size(); ++i)
      if (log[i].isWrite() && log[i].function != 5 && log[i].touches(address)) out.push_back(log[i]);
    return out;
  }
  size_t logSize() {
    auto lk = lock();
    return log.size();
  }

 private:
  struct Slot {
    bool written{false};
    std::array<double, 6> target{};
    std::array<int, 6> pattern{};
    std::array<double, 6> speed_dps{};
  };

  static constexpr double kTgtMin[6] = {-186, -61, -221, -361, -126, -361};
  static constexpr double kTgtMax[6] = {186, 77, 151, 361, 126, 361};

  bool targetOk() {
    for (int i = 0; i < 6; ++i) {
      if ((regs_[101 + 2 * i] & 0x7F80) == 0x7F80) return false;  // NaN / INF
      const double v = static_cast<double>(real(100 + 2 * i));
      if (v < kTgtMin[i] || v > kTgtMax[i]) return false;
    }
    return true;
  }

  void stopTrigger(double now) {
    stop_latch = true;
    stop_until_s_ = now + stop_hold_s;
    ++stop_trigs;
  }

  /// One lazy "scan" (called with mu_ held).
  void tick() {
    const double now = fakeNowS();
    const double dt = std::min(0.1, std::max(0.0, now - last_tick_s_));
    last_tick_s_ = now;
    if (scan_frozen) return;  // CPU in STOP: the built-in Modbus server still answers
    uint16_t& d124 = regs_[124];

    // heartbeat watchdog (section 20 / 3.5)
    const int32_t hbv = dint(122);
    if (hbv != hb_last_) {
      hb_last_ = hbv;
      hb_change_s_ = now;
    }
    const bool alive = now - hb_change_s_ < hb_stale_s;
    if (!alive && hb_alive) {
      hb_trip = true;
      stopTrigger(now);
    }
    hb_alive = alive;

    // edges that trigger the stop latch
    if (estop && !estop_prev_) stopTrigger(now);
    estop_prev_ = estop;
    if (alarm != 0 && !alarm_prev_) stopTrigger(now);
    alarm_prev_ = alarm != 0;

    const bool stop_req = (d124 & 0x0004) != 0;
    const bool reset_req = (d124 & 0x0008) != 0;
    if (hb_trip && alive && (stop_req || reset_req)) hb_trip = false;
    if (stop_req) {
      d124 = static_cast<uint16_t>(d124 & ~0x0004);
      stopTrigger(now);
    }
    if (reset_req) {
      d124 = static_cast<uint16_t>(d124 & ~0x0008);
      if (!alarm_sticky) alarm = 0;
    }
    if (stop_latch && now >= stop_until_s_) stop_latch = false;
    const bool inhibit = stop_latch || estop || !alive || hb_trip;

    if (estop || alarm != 0) d124 = static_cast<uint16_t>(d124 & ~0x0001);
    const bool servo = (d124 & 0x0001) != 0 && module_ready && forced_stop_released && !estop && alarm == 0;
    const bool manual = (d124 & 0x0010) != 0;
    const bool owner = (d124 & 0x0040) != 0;

    if (inhibit) {  // the cancel block of section 13
      if ((d124 & 0x0002) != 0 && dint(120) != dint(216) && (dint(184) == 7 || dint(184) == 8)) setDint(184, 0);
      setDint(216, dint(120));
      d124 = static_cast<uint16_t>(d124 & ~(0x0002 | 0x0080 | 0x0100));
      regs_[126] = 0;
      pause_latched = false;
      classic_moving = false;
      ct_running = false;
    }

    // pause / resume (section 13.5)
    if ((d124 & 0x0080) != 0) {
      d124 = static_cast<uint16_t>(d124 & ~0x0080);
      if ((classic_moving || ct_running) && !inhibit && !pause_latched) {
        pause_latched = true;
        pause_t_s_ = now;
      }
    }
    const bool pause_ready = pause_latched && now - pause_t_s_ >= pause_ready_s;
    if ((d124 & 0x0100) != 0) {
      if (!pause_latched) {
        d124 = static_cast<uint16_t>(d124 & ~0x0100);
      } else if (pause_ready) {
        pause_latched = false;
        ++restarts;
        d124 = static_cast<uint16_t>(d124 & ~0x0100);
      }
    }
    if (pause_latched && (d124 & 0x0002) != 0) {  // point_move while paused: dropped
      setDint(216, dint(120));
      d124 = static_cast<uint16_t>(d124 & ~0x0002);
    }

    // classic point_move (section 15)
    const bool jog_active = regs_[126] != 0;
    if ((d124 & 0x0002) != 0 && dint(120) != dint(216) && !jog_active && (d124 & 0x0020) == 0 && !owner &&
        !pause_latched && !inhibit && ack_moves) {
      if (dint(120) != rej_seq_) rej_valid_ = false;
      const bool gate = manual && module_ready && forced_stop_released && servo;
      if (rej_valid_ || !targetOk()) {
        setDint(184, (targetOk() && dint(184) == 8) ? 8 : 7);
        d124 = static_cast<uint16_t>(d124 & ~0x0002);
        rej_seq_ = dint(120);
        rej_valid_ = true;
      } else if (!gate) {
        setDint(184, 8);
        d124 = static_cast<uint16_t>(d124 & ~0x0002);
        rej_seq_ = dint(120);
        rej_valid_ = true;
      } else {
        setDint(184, 0);
        setDint(216, dint(120));
        d124 = static_cast<uint16_t>(d124 & ~0x0002);
        regs_[126] = 0;
        ++move_starts;
        if (move_runs) {
          classic_moving = true;
          ct_running = false;
          for (int i = 0; i < 6; ++i) classic_target_[i] = static_cast<double>(real(100 + 2 * i));
          int32_t pct = dint(112);
          if (pct < 1) pct = 10;
          if (pct > 100) pct = 100;
          classic_speed_ = pct / 100.0 * 33.3333;
        }
      }
    }

    // CT engine (section 22)
    if (dint(152) != dint(180)) {
      if (ct_ack_suppress > 0) {
        if (dint(152) != ct_swallowed_) {
          ct_swallowed_ = dint(152);
          --ct_ack_suppress;
        }
      }
      if (dint(152) != ct_swallowed_) {
        const int32_t cmd = dint(150);
        if (cmd == 1) {
          const int32_t slot = dint(154);
          int32_t code = 0;
          if (slot < 1 || slot > 100) {
            code = 1;
          } else {
            for (int i = 0; i < 6 && code == 0; ++i)
              if (dint(156 + 2 * i) != 0 && dint(156 + 2 * i) != 3) code = 2;
            for (int i = 0; i < 6 && code == 0; ++i)
              if (dint(168 + 2 * i) < 1) code = 3;
            if (code == 0 && !targetOk()) code = 4;
          }
          if (code == 0 && ct_force_reject != 0) {
            code = ct_force_reject;
            ct_force_reject = 0;
          }
          setDint(184, code);
          if (code == 0) {
            Slot& s = slots_[static_cast<size_t>(slot)];
            s.written = true;
            for (int i = 0; i < 6; ++i) {
              s.target[static_cast<size_t>(i)] = static_cast<double>(real(100 + 2 * i));
              s.pattern[static_cast<size_t>(i)] = dint(156 + 2 * i);
              s.speed_dps[static_cast<size_t>(i)] = dint(168 + 2 * i) / 60000.0;
            }
          } else if (owner && ct_running) {
            stopTrigger(now);  // a rejected point during a running block stops the axes
          }
        } else if (cmd == 2) {
          if (manual && module_ready && forced_stop_released && servo && !jog_active && !pause_latched && !inhibit &&
              owner && alarm == 0) {
            setDint(182, 1);
            setDint(184, 0);
            ++ct_arms;
            if (ct_start_lost > 0) {
              --ct_start_lost;
            } else {
              ct_running = true;
              classic_moving = false;
              ct_slot = 1;
            }
          } else {
            setDint(182, 0);
            setDint(184, 5);
          }
        } else {
          setDint(184, 6);
        }
        setDint(180, dint(152));
      }
    }

    // motion
    const bool frozen = pause_latched || stop_latch || !servo;
    if (!frozen && classic_moving) {
      bool all = true;
      for (int i = 0; i < 6; ++i) all = step(i, classic_target_[i], classic_speed_ * speed_scale * dt) && all;
      if (all) classic_moving = false;
    }
    if (ct_die && ct_running) {
      ct_die = false;
      ct_running = false;
      ct_slot = 0;
    }
    if (!frozen && ct_running) {
      double budget = dt;  // several short segments may fit into one lazy tick
      for (int guard = 0; guard < 200 && ct_running && budget > 0.0; ++guard) {
        const Slot& s = slots_[static_cast<size_t>(ct_slot)];
        if (!s.written) {
          ct_running = false;
          break;
        }
        double need = 0.0;  // time this segment still takes
        for (size_t i = 0; i < 6; ++i)
          need = std::max(need, std::fabs(s.target[i] - pos[i]) / std::max(1e-6, s.speed_dps[i] * speed_scale));
        const double use = std::min(need, budget);
        bool all = true;
        for (int i = 0; i < 6; ++i)
          all = step(i, s.target[static_cast<size_t>(i)], s.speed_dps[static_cast<size_t>(i)] * speed_scale * use) && all;
        budget -= use;
        if (all) {
          if (s.pattern[0] == 3 && ct_slot < 100) ++ct_slot;
          else ct_running = false;
        }
      }
      if (!ct_running) ct_slot = 0;
    }
    if (!frozen && regs_[126] != 0 && !inhibit && manual && !owner && !pause_latched) {
      int32_t pct = dint(112);
      if (pct < 1) pct = 10;
      if (pct > 100) pct = 100;
      for (int i = 0; i < 6; ++i) {
        const bool plus = (regs_[126] >> (2 * i)) & 1u;
        const bool minus = (regs_[126] >> (2 * i + 1)) & 1u;
        if (plus != minus) pos[static_cast<size_t>(i)] += (plus ? 1.0 : -1.0) * pct / 100.0 * 33.3333 * speed_scale * dt;
      }
    }

    // status block D200-D221
    for (int i = 0; i < 6; ++i) setReal(200 + 2 * i, static_cast<float>(pos[static_cast<size_t>(i)]));
    uint32_t w = 0;
    if (module_ready) w |= 1u << 0;
    if (servo) w |= 1u << 1;
    if (forced_stop_released) w |= 1u << 2;
    if (manual) w |= 1u << 3;
    if ((d124 & 0x0002) != 0) w |= 1u << 4;
    if (regs_[126] != 0) w |= 1u << 7;
    if (pause_latched) w |= 1u << 8;
    if (pause_latched && now - pause_t_s_ >= pause_ready_s) w |= 1u << 9;
    if (estop) w |= 1u << 10;
    if (stop_latch) w |= 1u << 11;
    if (hb_trip || !alive) w |= 1u << 12;
    const bool jogging = !frozen && regs_[126] != 0 && !inhibit && manual && !owner && !pause_latched;
    if ((busy_bit && (classic_moving || ct_running || jogging)) || busy_stuck) w |= 1u << 13;
    if (marker) w |= 1u << 14;
    setDint(212, static_cast<int32_t>(w));
    setDint(214, alarm);
    setDint(218, dint(122));
    setDint(220, dint(220) + 1);
    inputs = static_cast<uint16_t>((inputs & ~1u) | (estop ? 0u : 1u));
  }

  /// Move axis i towards `target` by at most `max_step`; true when there.
  bool step(int i, double target, double max_step) {
    double& p = pos[static_cast<size_t>(i)];
    const double d = target - p;
    if (std::fabs(d) <= max_step || std::fabs(d) < 1e-9) {
      p = target;
      return true;
    }
    p += d > 0 ? max_step : -max_step;
    return false;
  }

  // ---- Modbus server ---------------------------------------------------------
  void acceptLoop() {
    while (!quit_.load()) {
      pollfd pfd{listen_fd_, POLLIN, 0};
      if (::poll(&pfd, 1, 20) <= 0) continue;
      const int fd = ::accept4(listen_fd_, nullptr, nullptr, SOCK_CLOEXEC);
      if (fd < 0) continue;
      if (!accepting_.load()) {
        ::close(fd);
        continue;
      }
      int one = 1;
      ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      {
        std::lock_guard<std::mutex> lk(fd_mu_);
        client_fds_.push_back(fd);
      }
      {
        std::lock_guard<std::mutex> lk(mu_);
        ++connections;
      }
      client_threads_.emplace_back([this, fd] { serve(fd); });
    }
  }

  static bool readN(int fd, uint8_t* buf, size_t n, std::atomic<bool>& quit) {
    size_t got = 0;
    while (got < n) {
      pollfd pfd{fd, POLLIN, 0};
      const int r = ::poll(&pfd, 1, 20);
      if (quit.load()) return false;
      if (r <= 0) continue;
      const ssize_t k = ::recv(fd, buf + got, n - got, 0);
      if (k <= 0) return false;
      got += static_cast<size_t>(k);
    }
    return true;
  }

  void serve(int fd) {
    for (;;) {
      uint8_t hdr[7];
      if (!readN(fd, hdr, 7, quit_)) break;
      const size_t len = (static_cast<size_t>(hdr[4]) << 8) | hdr[5];
      if (len < 2 || len > 254) break;
      std::vector<uint8_t> pdu(len - 1);
      if (!readN(fd, pdu.data(), pdu.size(), quit_)) break;

      std::vector<uint8_t> reply;  // PDU of the reply
      Fault f = Fault::None;
      {
        std::lock_guard<std::mutex> lk(mu_);
        tick();
        FakeRequest rq;
        rq.function = pdu[0];
        rq.t_s = fakeNowS();
        if (pdu.size() >= 5) {
          rq.address = static_cast<uint16_t>((pdu[1] << 8) | pdu[2]);
          rq.count = static_cast<uint16_t>((pdu[3] << 8) | pdu[4]);
        }
        if (rq.function == 6) {
          rq.values = {rq.count};
          rq.count = 1;
        } else if (rq.function == 5) {
          rq.values = {static_cast<uint16_t>(rq.count == 0xFF00 ? 1 : 0)};
          rq.count = 1;
        } else if (rq.function == 16 && pdu.size() >= 6u + 2u * rq.count) {
          for (uint16_t i = 0; i < rq.count; ++i)
            rq.values.push_back(static_cast<uint16_t>((pdu[6 + 2 * i] << 8) | pdu[7 + 2 * i]));
        }
        log.push_back(rq);
        if (fault) f = fault(rq);
        const bool apply = f == Fault::None || f == Fault::NoReplyApplied || f == Fault::WrongTid ||
                           f == Fault::WrongFunction || f == Fault::Truncated || f == Fault::BadLength;
        if (f == Fault::Exception2) reply = {static_cast<uint8_t>(rq.function | 0x80), 2};
        else if (f == Fault::Exception4) reply = {static_cast<uint8_t>(rq.function | 0x80), 4};
        else if (apply) reply = execute(rq);
        if (apply && rq.isWrite()) tick();  // the "scan" sees the write at once
      }
      if (f == Fault::Close) break;
      if (f == Fault::NoReplyApplied || f == Fault::NoReplyDropped) continue;
      std::vector<uint8_t> adu = {hdr[0], hdr[1], 0, 0, 0, 0, hdr[6]};
      if (f == Fault::WrongTid) adu[1] = static_cast<uint8_t>(adu[1] + 1);
      if (f == Fault::WrongFunction && !reply.empty()) reply[0] = static_cast<uint8_t>(reply[0] ^ 0x02);
      const size_t rl = reply.size() + 1;
      adu[4] = static_cast<uint8_t>(rl >> 8);
      adu[5] = static_cast<uint8_t>(rl & 0xFF);
      if (f == Fault::BadLength) adu[4] = adu[5] = 0;
      adu.insert(adu.end(), reply.begin(), reply.end());
      if (f == Fault::Truncated) adu.resize(adu.size() / 2);
      if (::send(fd, adu.data(), adu.size(), MSG_NOSIGNAL) < 0) break;
    }
    {
      std::lock_guard<std::mutex> lk(fd_mu_);
      for (auto it = client_fds_.begin(); it != client_fds_.end(); ++it)
        if (*it == fd) {
          client_fds_.erase(it);
          break;
        }
    }
    ::close(fd);
  }

  std::vector<uint8_t> execute(const FakeRequest& rq) {
    auto exception = [&rq](uint8_t code) { return std::vector<uint8_t>{static_cast<uint8_t>(rq.function | 0x80), code}; };
    switch (rq.function) {
      case 1:
      case 2: {
        if (rq.count < 1 || rq.address + rq.count > 16) return exception(2);
        const uint16_t src = rq.function == 1 ? coils : inputs;
        std::vector<uint8_t> out = {rq.function, static_cast<uint8_t>((rq.count + 7) / 8)};
        out.resize(2 + (rq.count + 7) / 8, 0);
        for (int i = 0; i < rq.count; ++i)
          if ((src >> (rq.address + i)) & 1u) out[2 + static_cast<size_t>(i) / 8] |= static_cast<uint8_t>(1u << (i % 8));
        return out;
      }
      case 3: {
        if (rq.count < 1 || rq.count > 125) return exception(3);
        if (rq.address >= 9000) {
          if (!magic || rq.address != 9000 || rq.count != 1) return exception(2);
          return {3, 2, 0x53, 0x49};
        }
        std::vector<uint8_t> out = {3, static_cast<uint8_t>(2 * rq.count)};
        for (int i = 0; i < rq.count; ++i) {
          const uint16_t v = regs_[rq.address + i];
          out.push_back(static_cast<uint8_t>(v >> 8));
          out.push_back(static_cast<uint8_t>(v & 0xFF));
        }
        return out;
      }
      case 5: {
        if (rq.address > 15) return exception(2);
        const uint16_t m = static_cast<uint16_t>(1u << rq.address);
        coils = rq.values[0] ? static_cast<uint16_t>(coils | m) : static_cast<uint16_t>(coils & ~m);
        return {5, static_cast<uint8_t>(rq.address >> 8), static_cast<uint8_t>(rq.address & 0xFF),
                static_cast<uint8_t>(rq.values[0] ? 0xFF : 0x00), 0x00};
      }
      case 6: {
        if (rq.address >= 9000) return exception(2);
        regs_[rq.address] = rq.values[0];
        return {6, static_cast<uint8_t>(rq.address >> 8), static_cast<uint8_t>(rq.address & 0xFF),
                static_cast<uint8_t>(rq.values[0] >> 8), static_cast<uint8_t>(rq.values[0] & 0xFF)};
      }
      case 16: {
        if (rq.address >= 9000 || rq.values.size() != rq.count) return exception(2);
        for (int i = 0; i < rq.count; ++i) regs_[rq.address + i] = rq.values[static_cast<size_t>(i)];
        return {16, static_cast<uint8_t>(rq.address >> 8), static_cast<uint8_t>(rq.address & 0xFF),
                static_cast<uint8_t>(rq.count >> 8), static_cast<uint8_t>(rq.count & 0xFF)};
      }
      default:
        return exception(1);
    }
  }

  std::mutex mu_;
  std::map<int, uint16_t> regs_;
  std::array<Slot, 101> slots_{};
  std::array<double, 6> classic_target_{};
  double classic_speed_{0.0};
  double last_tick_s_{0.0};
  double hb_change_s_{0.0};
  int32_t hb_last_{0};
  double stop_until_s_{0.0};
  double pause_t_s_{0.0};
  bool estop_prev_{false};
  bool alarm_prev_{false};
  int32_t rej_seq_{0};
  bool rej_valid_{false};
  int32_t ct_swallowed_{-1};

  int listen_fd_{-1};
  int port_{0};
  std::atomic<bool> quit_{false};
  std::atomic<bool> accepting_{true};
  std::mutex fd_mu_;
  std::vector<int> client_fds_;
  std::thread accept_thread_;
  std::vector<std::thread> client_threads_;
};

}  // namespace rmc::test
