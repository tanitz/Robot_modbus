// robot_mitsu_plcsim/src/runtime.cpp - threads, sockets, stdout protocol.
//
// Timing: one Plc::scan() per (scan_ms / time_scale) of wall time; each scan
// advances the simulated time by scan_ms, so the ladder's scan counts and
// the axis physics are scaled together. Event times (EVT <ms>) and "t_ms"
// are simulated time. The Modbus response delay hook is wall time.
//
// The scan thread does no I/O: every stdout line after READY and the state
// file are written by the output thread (a reader that does not read its
// pipe, or a disk that takes its time over a rename, must not stop the axes
// in SIM mode). Lines are queued under the PLC lock, in PLC order.
#include "runtime.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "modbus.hpp"

namespace plcsim {

namespace {

volatile std::sig_atomic_t g_signal = 0;
int g_wake_write_fd = -1;

void onSignal(int) {
  g_signal = 1;
  if (g_wake_write_fd >= 0) {
    const char c = 's';
    const ssize_t r = ::write(g_wake_write_fd, &c, 1);
    (void)r;
  }
}

// A note for whoever reads stderr, written only when that does not block
// (stderr may be the same pipe nobody reads).
void noteOnStderr(const char* text) {
  pollfd p{STDERR_FILENO, POLLOUT, 0};
  if (::poll(&p, 1, 0) == 1 && (p.revents & POLLOUT) != 0) {
    const ssize_t r = ::write(STDERR_FILENO, text, std::strlen(text));
    (void)r;
  }
}

bool recvAll(int fd, uint8_t* buf, size_t n) {
  size_t got = 0;
  while (got < n) {
    const ssize_t r = ::recv(fd, buf + got, n - got, 0);
    if (r > 0) {
      got += static_cast<size_t>(r);
    } else if (r < 0 && errno == EINTR) {
      continue;
    } else {
      return false;
    }
  }
  return true;
}

bool sendAll(int fd, const uint8_t* buf, size_t n) {
  size_t sent = 0;
  while (sent < n) {
    const ssize_t r = ::send(fd, buf + sent, n - sent, MSG_NOSIGNAL);
    if (r > 0) {
      sent += static_cast<size_t>(r);
    } else if (r < 0 && errno == EINTR) {
      continue;
    } else {
      return false;
    }
  }
  return true;
}

}  // namespace

PlcConfig plcConfigFromOptions(const Options& opt) {
  PlcConfig cfg;
  cfg.scan_ms = opt.scan_ms;
  for (size_t n = 0; n < 6 && n < opt.start_deg.size(); ++n) cfg.start_deg[n] = opt.start_deg[n];
  cfg.estop_pressed = opt.estop_pressed;
  cfg.old_ladder = opt.old_ladder;
  if (const char* e = std::getenv("PLCSIM_ACCEL_DEG_S2")) {
    char* end = nullptr;
    const double a = std::strtod(e, &end);
    if (end != e && *end == '\0' && std::isfinite(a) && a >= 1.0 && a <= 100000.0) {
      cfg.module.accel_deg_s2 = a;
    } else if (opt.accel_deg_s2 <= 0.0) {
      std::fprintf(stderr, "robot_mitsu_plcsim: PLCSIM_ACCEL_DEG_S2=%s ignored (1..100000), using %g deg/s^2\n", e,
                   cfg.module.accel_deg_s2);
    }
  }
  if (opt.accel_deg_s2 > 0.0) cfg.module.accel_deg_s2 = opt.accel_deg_s2;  // --accel wins over the environment
  if (const char* e = std::getenv("PLCSIM_CT_STOP_BUSY")) {
    const std::string v = e;
    if (v == "until_abort") cfg.module.ct_stop_busy = ModuleConfig::CtStopBusy::UntilAbort;
    if (v == "at_rest") cfg.module.ct_stop_busy = ModuleConfig::CtStopBusy::DropAtRest;
    if (v == "stop_signal") cfg.module.ct_stop_busy = ModuleConfig::CtStopBusy::WhileStopSignal;
    if (v != "until_abort" && v != "at_rest" && v != "stop_signal") {
      std::fprintf(stderr, "robot_mitsu_plcsim: PLCSIM_CT_STOP_BUSY=%s ignored (until_abort|at_rest|stop_signal)\n", e);
    }
  }
  if (const char* e = std::getenv("PLCSIM_ZERO_TRAVEL_BUSY")) {
    cfg.module.zero_travel_busy = std::string(e) != "0";
  }
  if (const char* e = std::getenv("PLCSIM_RETAIN_SCAN_COUNTER")) {
    cfg.retain_scan_counter = std::string(e) != "0" && *e != '\0';
  }
  return cfg;
}

Runtime::Runtime(const Options& opt) : opt_(opt), plc_(plcConfigFromOptions(opt)) {}

Runtime::~Runtime() {
  if (listen_fd_ >= 0) ::close(listen_fd_);
  if (wake_fd_[0] >= 0) ::close(wake_fd_[0]);
  if (wake_fd_[1] >= 0) ::close(wake_fd_[1]);
}

void Runtime::out(const std::string& line) {
  std::lock_guard<std::mutex> lk(out_mu_);
  std::fputs(line.c_str(), stdout);
  std::fputc('\n', stdout);
  std::fflush(stdout);
}

void Runtime::writeStateFile(const std::string& json) {
  const std::string tmp = opt_.state_file + ".tmp";
  bool ok = false;
  int err = 0;
  std::FILE* f = std::fopen(tmp.c_str(), "w");
  if (f == nullptr) {
    err = errno;
  } else {
    const bool written = std::fputs(json.c_str(), f) >= 0 && std::fputc('\n', f) != EOF;
    if (!written) err = errno;
    const bool closed = std::fclose(f) == 0;
    if (written && !closed) err = errno;
    if (written && closed) {
      ok = std::rename(tmp.c_str(), opt_.state_file.c_str()) == 0;  // atomic replace
      if (!ok) err = errno;
    }
    if (!ok) std::remove(tmp.c_str());
  }
  // Said once per failure period, on stderr: stdout is the test protocol.
  if (!ok && !state_error_reported_) {
    std::fprintf(stderr, "robot_mitsu_plcsim: cannot write --state-file %s: %s\n", opt_.state_file.c_str(),
                 std::strerror(err));
    state_error_reported_ = true;
  } else if (ok) {
    state_error_reported_ = false;
  }
}

void Runtime::postEvents(std::vector<std::string>& lines, long long t_ms) {
  if (lines.empty()) return;
  {
    std::lock_guard<std::mutex> lk(io_mu_);
    for (std::string& l : lines) {
      if (io_lines_.size() >= kMaxQueuedLines) {
        ++io_lost_;  // nobody reads stdout: drop; the output thread says so when it flows again
        io_lost_t_ms_ = t_ms;
        continue;
      }
      io_lines_.push_back(std::move(l));
    }
  }
  io_cv_.notify_all();
}

void Runtime::postReply(const std::string& line) {
  {
    std::lock_guard<std::mutex> lk(io_mu_);
    io_lines_.push_back(line);
  }
  io_cv_.notify_all();
}

void Runtime::postState(std::string& json) {
  {
    std::lock_guard<std::mutex> lk(io_mu_);
    io_state_.swap(json);  // only the newest one is worth writing
    io_state_pending_ = true;
  }
  io_cv_.notify_all();
}

void Runtime::outputLoop() {
  std::unique_lock<std::mutex> lk(io_mu_);
  for (;;) {
    io_cv_.wait(lk, [&] { return io_stop_ || !io_lines_.empty() || io_state_pending_; });
    std::deque<std::string> lines;
    lines.swap(io_lines_);
    if (io_lost_ > 0) {
      // Everything dropped so far came after the lines taken just now and
      // before whatever is queued from here on: the notice goes in between.
      char buf[96];
      std::snprintf(buf, sizeof(buf), "EVT %lld events_lost n=%llu", io_lost_t_ms_,
                    static_cast<unsigned long long>(io_lost_));
      lines.emplace_back(buf);
      io_lost_ = 0;
    }
    std::string state;
    const bool have_state = io_state_pending_;
    if (have_state) {
      state.swap(io_state_);
      io_state_pending_ = false;
    }
    const bool stop = io_stop_;
    lk.unlock();
    for (const std::string& l : lines) out(l);
    if (have_state) writeStateFile(state);
    lk.lock();
    if (stop && io_lines_.empty() && !io_state_pending_) {
      io_done_ = true;  // run() waits for this, with a bound
      return;
    }
  }
}

void Runtime::scanLoop() {
  using clock = std::chrono::steady_clock;
  const auto period = std::chrono::duration_cast<clock::duration>(
      std::chrono::duration<double, std::milli>(opt_.scan_ms / opt_.time_scale));
  const auto max_lag = std::min<clock::duration>(std::chrono::milliseconds(250), period * kMaxCatchUpScans);
  const auto state_period = std::chrono::milliseconds(opt_.state_ms);
  auto next = clock::now() + period;
  auto next_state = clock::now();
  while (!stop_.load()) {
    const auto now = clock::now();
    if (now < next) {
      std::this_thread::sleep_until(std::min(next, now + std::chrono::milliseconds(50)));
      continue;
    }
    // Far behind: do not burst. The bound is a time (250 ms) AND a number of
    // scans: scans that are caught up run back to back, with no chance for a
    // client's heartbeat write to fall between them at its real rate, so a
    // long burst reads as "heartbeat stale" to the ladder (HB_Stale_Limit =
    // 125 scans). With --time-scale 3 a 250 ms burst would be 187 scans - a
    // host stall alone would trip the watchdog of a PC that never stopped
    // beating.
    if (now - next > max_lag) next = now;
    const bool want_state = !opt_.state_file.empty() && now >= next_state;
    std::vector<std::string> ev;
    std::string json;
    long long t_ms = 0;
    {
      std::lock_guard<FairMutex> lk(mu_);
      if (!opt_.estop_file.empty()) plc_.setEstopFile(::access(opt_.estop_file.c_str(), F_OK) == 0);
      plc_.scan();
      ev = plc_.takeEvents();
      t_ms = std::llround(plc_.timeMs());
      if (want_state) json = plc_.stateJson();
      if (!opt_.quiet) postEvents(ev, t_ms);  // queued under the PLC lock: stdout keeps the PLC's order
    }
    if (want_state) {
      postState(json);
      next_state = now + state_period;
    }
    next += period;
  }
}

void Runtime::clientCountChanged(const char* what) {
  // The count is read INSIDE the PLC lock: read before it, two threads that
  // report at the same time (several clients leaving together, D9112) could
  // store their counts in the wrong order and leave D9022 at a stale value
  // until the next connect. Lock order: mu_, then clients_mu_ (nobody takes
  // mu_ while holding clients_mu_).
  std::lock_guard<FairMutex> lk(mu_);
  int n = 0;
  {
    std::lock_guard<std::mutex> ck(clients_mu_);
    n = static_cast<int>(client_fds_.size());
  }
  plc_.setClientCount(n);
  if (!opt_.quiet) {
    const long long t = std::llround(plc_.timeMs());
    char buf[96];
    std::snprintf(buf, sizeof(buf), "EVT %lld client %s n=%d", t, what, n);
    std::vector<std::string> line{buf};
    postEvents(line, t);
  }
}

void Runtime::closeAllClients() {
  std::lock_guard<std::mutex> lk(clients_mu_);
  for (const int fd : client_fds_) ::shutdown(fd, SHUT_RDWR);
}

void Runtime::acceptLoop() {
  while (!stop_.load()) {
    pollfd p{listen_fd_, POLLIN, 0};
    const int r = ::poll(&p, 1, 100);
    if (r <= 0 || (p.revents & POLLIN) == 0) continue;
    const int c = ::accept(listen_fd_, nullptr, nullptr);
    if (c < 0) {
      // Out of descriptors (EMFILE / ENFILE) leaves the connection pending and
      // poll() ready: wait a moment instead of spinning on it.
      if (errno != EINTR && errno != ECONNABORTED) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      continue;
    }
    int one = 1;
    ::setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    {
      std::lock_guard<std::mutex> lk(clients_mu_);
      client_fds_.insert(c);
    }
    client_threads_.fetch_add(1);
    clientCountChanged("connect");
    std::thread(&Runtime::clientLoop, this, c).detach();
  }
}

void Runtime::clientLoop(int fd) {
  std::vector<uint8_t> frame;
  for (;;) {
    uint8_t hdr[7];
    if (!recvAll(fd, hdr, sizeof(hdr))) break;
    const int protocol = (hdr[2] << 8) | hdr[3];
    const int len = (hdr[4] << 8) | hdr[5];  // unit id + PDU
    if (protocol != 0 || len < 2 || len > 254) break;
    uint8_t pdu[253];
    if (!recvAll(fd, pdu, static_cast<size_t>(len - 1))) break;
    const int unit = hdr[6];
    if (unit != opt_.unit_id && unit != 0 && unit != 255) continue;  // not for us: no answer

    std::vector<uint8_t> resp;
    int delay_ms = 0;
    bool disconnect = false;
    {
      std::lock_guard<FairMutex> lk(mu_);
      resp = handlePdu(plc_, pdu, static_cast<size_t>(len - 1));
      delay_ms = plc_.responseDelayMs();
      disconnect = plc_.takeDisconnectRequest();
    }
    for (int waited = 0; waited < delay_ms && !stop_.load(); waited += 10) {
      std::this_thread::sleep_for(std::chrono::milliseconds(std::min(10, delay_ms - waited)));
    }
    frame.assign(hdr, hdr + 7);
    const size_t rlen = resp.size() + 1;
    frame[4] = static_cast<uint8_t>(rlen >> 8);
    frame[5] = static_cast<uint8_t>(rlen & 0xFF);
    frame.insert(frame.end(), resp.begin(), resp.end());
    if (!sendAll(fd, frame.data(), frame.size())) break;
    if (disconnect) closeAllClients();
  }
  {
    std::lock_guard<std::mutex> lk(clients_mu_);
    client_fds_.erase(fd);
  }
  ::close(fd);
  if (!stop_.load()) clientCountChanged("disconnect");
  // Last access to this object: run() waits for the count to reach 0. One
  // atomic store and nothing after it - not a mutex, which this thread would
  // still be unlocking while run() returns and the Runtime is destroyed.
  client_threads_.fetch_sub(1);
}

void Runtime::handleStdinLine(const std::string& raw) {
  std::string line = raw;
  while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) line.pop_back();
  if (line.empty()) return;
  bool disconnect = false;
  {
    std::lock_guard<FairMutex> lk(mu_);
    const std::string reply = plc_.command(line);
    disconnect = plc_.takeDisconnectRequest();
    if (plc_.quitRequested()) stop_.store(true);
    postReply(reply);
  }
  if (disconnect) closeAllClients();
}

int Runtime::run() {
  if (::pipe(wake_fd_) != 0) {
    std::fprintf(stderr, "robot_mitsu_plcsim: pipe: %s\n", std::strerror(errno));
    return 1;
  }
  g_wake_write_fd = wake_fd_[1];
  struct sigaction sa {};
  sa.sa_handler = onSignal;
  sigemptyset(&sa.sa_mask);
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  std::signal(SIGPIPE, SIG_IGN);

  listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) {
    std::fprintf(stderr, "robot_mitsu_plcsim: socket: %s\n", std::strerror(errno));
    return 1;
  }
  int one = 1;
  ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(opt_.port));
  if (::inet_pton(AF_INET, opt_.bind.c_str(), &addr.sin_addr) != 1) {
    std::fprintf(stderr, "robot_mitsu_plcsim: --bind %s is not an IPv4 address\n", opt_.bind.c_str());
    return 2;
  }
  if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 || ::listen(listen_fd_, 16) != 0) {
    std::fprintf(stderr, "robot_mitsu_plcsim: cannot listen on %s:%d: %s\n", opt_.bind.c_str(), opt_.port,
                 std::strerror(errno));
    return 1;
  }
  socklen_t alen = sizeof(addr);
  ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &alen);

  // One scan before READY, so the first read of a client already sees a
  // scanned PLC (status word, actual positions).
  {
    std::lock_guard<FairMutex> lk(mu_);
    if (!opt_.estop_file.empty()) plc_.setEstopFile(::access(opt_.estop_file.c_str(), F_OK) == 0);
    plc_.scan();
  }
  {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "PLCSIM READY bind=%s port=%d unit=%d scan_ms=%g", opt_.bind.c_str(),
                  ntohs(addr.sin_port), opt_.unit_id, opt_.scan_ms);
    out(buf);
  }
  if (!opt_.quiet) {
    std::vector<std::string> ev;
    {
      std::lock_guard<FairMutex> lk(mu_);
      ev = plc_.takeEvents();
    }
    for (const std::string& e : ev) out(e);
  }

  output_thread_ = std::thread(&Runtime::outputLoop, this);
  scan_thread_ = std::thread(&Runtime::scanLoop, this);
  accept_thread_ = std::thread(&Runtime::acceptLoop, this);

  bool stdin_open = !opt_.no_stdin;
  std::string pending;
  while (!stop_.load() && g_signal == 0) {
    pollfd fds[2];
    fds[0] = {wake_fd_[0], POLLIN, 0};
    fds[1] = {stdin_open ? STDIN_FILENO : -1, POLLIN, 0};
    const int n = ::poll(fds, 2, 200);
    if (n < 0) {
      if (errno == EINTR) continue;
      break;
    }
    if (stdin_open && (fds[1].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)) != 0) {  // NVAL: stdin was closed, not redirected
      char buf[512];
      const ssize_t r = ::read(STDIN_FILENO, buf, sizeof(buf));
      if (r <= 0) {
        stdin_open = false;  // end of file on stdin does NOT stop the simulator
        if (!pending.empty()) handleStdinLine(pending);
        pending.clear();
      } else {
        pending.append(buf, static_cast<size_t>(r));
        size_t pos = 0;
        while ((pos = pending.find('\n')) != std::string::npos) {
          const std::string line = pending.substr(0, pos);
          pending.erase(0, pos + 1);
          handleStdinLine(line);
          if (stop_.load()) break;
        }
        if (pending.size() > kMaxStdinLine) {  // no newline in sight: not a command, do not collect it for ever
          pending.clear();
          postReply("ERR line too long");
        }
      }
    }
  }

  stop_.store(true);
  if (scan_thread_.joinable()) scan_thread_.join();
  if (accept_thread_.joinable()) accept_thread_.join();
  closeAllClients();
  bool clients_gone = false;
  for (int i = 0; i < 500 && !clients_gone; ++i) {  // the client threads end as soon as their sockets are shut down
    clients_gone = client_threads_.load() == 0;
    if (!clients_gone) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ::close(listen_fd_);
  listen_fd_ = -1;
  g_wake_write_fd = -1;
  // Whatever the scan thread still handed over is written before the last
  // line, and the last line goes the same way: the main thread does not
  // write to stdout itself any more. A parent that does not read its pipe
  // blocks the output thread in write() for good - the exit must not wait
  // for that (it used to: SIGTERM / `quit` then never ended the process).
  {
    std::lock_guard<std::mutex> lk(io_mu_);
    io_lines_.emplace_back("PLCSIM EXIT");
    io_stop_ = true;
  }
  io_cv_.notify_all();
  bool drained = false;
  for (int waited = 0; waited <= kExitDrainMs && !drained; waited += 5) {
    {
      std::lock_guard<std::mutex> lk(io_mu_);
      drained = io_done_;
    }
    if (!drained) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (!drained || !clients_gone) {
    // A thread is still inside this object (blocked on stdout, or a client
    // thread that did not end): leaving run() would destroy what it uses.
    // The process ends here, without flushing stdio (that would block too).
    noteOnStderr(!drained ? "robot_mitsu_plcsim: stdout is not being read - exiting without the remaining lines\n"
                          : "robot_mitsu_plcsim: a client thread did not end - exiting without it\n");
    std::_Exit(0);
  }
  if (output_thread_.joinable()) output_thread_.join();
  return 0;
}

}  // namespace plcsim
