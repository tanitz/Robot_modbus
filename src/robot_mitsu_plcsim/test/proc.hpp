// Helpers for the socket-level tests: start the real executable, talk to its
// stdin / stdout, and a minimal blocking Modbus TCP client.
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace plcsim_test {

inline double nowMs() {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

/// The simulator as a child process.
class SimProcess {
 public:
  /// `args` without argv[0]. `env` entries are "NAME=value" for the child.
  explicit SimProcess(std::vector<std::string> args, std::vector<std::string> env = {}) {
    int in_pipe[2], out_pipe[2];
    if (::pipe(in_pipe) != 0 || ::pipe(out_pipe) != 0) return;
    pid_ = ::fork();
    if (pid_ == 0) {
      ::dup2(in_pipe[0], STDIN_FILENO);
      ::dup2(out_pipe[1], STDOUT_FILENO);
      ::close(in_pipe[0]);
      ::close(in_pipe[1]);
      ::close(out_pipe[0]);
      ::close(out_pipe[1]);
      for (std::string& e : env) ::putenv(&e[0]);
      std::vector<char*> argv;
      std::string exe = PLCSIM_EXECUTABLE;
      argv.push_back(&exe[0]);
      for (std::string& a : args) argv.push_back(&a[0]);
      argv.push_back(nullptr);
      ::execv(exe.c_str(), argv.data());
      ::_exit(127);
    }
    ::close(in_pipe[0]);
    ::close(out_pipe[1]);
    in_fd_ = in_pipe[1];
    out_fd_ = out_pipe[0];
  }
  SimProcess(const SimProcess&) = delete;
  SimProcess& operator=(const SimProcess&) = delete;
  ~SimProcess() {
    if (pid_ > 0 && !exited_) {
      ::kill(pid_, SIGTERM);
      if (wait(3000) < 0) {
        ::kill(pid_, SIGKILL);
        wait(2000);
      }
    }
    closeStdin();
    if (out_fd_ >= 0) ::close(out_fd_);
  }

  /// Next stdout line; false on timeout / end of file.
  bool readLine(std::string& line, int timeout_ms = 5000) {
    const double deadline = nowMs() + timeout_ms;
    for (;;) {
      const size_t pos = buf_.find('\n');
      if (pos != std::string::npos) {
        line = buf_.substr(0, pos);
        buf_.erase(0, pos + 1);
        lines.push_back(line);
        return true;
      }
      const double left = deadline - nowMs();
      if (left <= 0 || eof_) return false;
      pollfd p{out_fd_, POLLIN, 0};
      if (::poll(&p, 1, static_cast<int>(left) + 1) <= 0) continue;
      char tmp[4096];
      const ssize_t r = ::read(out_fd_, tmp, sizeof(tmp));
      if (r <= 0) {
        eof_ = true;
      } else {
        buf_.append(tmp, static_cast<size_t>(r));
      }
    }
  }
  /// Read lines until one contains `text`; false on timeout.
  bool waitLine(const std::string& text, int timeout_ms = 5000, std::string* found = nullptr) {
    const double deadline = nowMs() + timeout_ms;
    std::string line;
    while (nowMs() < deadline && readLine(line, static_cast<int>(deadline - nowMs()) + 1)) {
      if (line.find(text) != std::string::npos) {
        if (found != nullptr) *found = line;
        return true;
      }
    }
    return false;
  }
  /// Wait for the READY line and take the port from it.
  bool waitReady(int timeout_ms = 5000) {
    if (!waitLine("PLCSIM READY", timeout_ms, &ready_line)) return false;
    const size_t p = ready_line.find("port=");
    if (p == std::string::npos) return false;
    port = std::atoi(ready_line.c_str() + p + 5);
    return port > 0;
  }
  void send(const std::string& text) {
    if (in_fd_ < 0) return;
    const ssize_t r = ::write(in_fd_, text.data(), text.size());
    (void)r;
  }
  /// Send one stdin command and return its reply line (the next OK / ERR line).
  std::string command(const std::string& cmd, int timeout_ms = 5000) {
    send(cmd + "\n");
    const double deadline = nowMs() + timeout_ms;
    std::string line;
    while (nowMs() < deadline && readLine(line, static_cast<int>(deadline - nowMs()) + 1)) {
      if (line.rfind("OK", 0) == 0 || line.rfind("ERR", 0) == 0) return line;
    }
    return "<no reply>";
  }
  void closeStdin() {
    if (in_fd_ >= 0) ::close(in_fd_);
    in_fd_ = -1;
  }
  void signal(int sig) {
    if (pid_ > 0 && !exited_) ::kill(pid_, sig);
  }
  /// Exit code, or -1 when the process is still running after the timeout.
  int wait(int timeout_ms = 5000) {
    if (exited_) return exit_code_;
    const double deadline = nowMs() + timeout_ms;
    for (;;) {
      int status = 0;
      const pid_t r = ::waitpid(pid_, &status, WNOHANG);
      if (r == pid_) {
        exited_ = true;
        exit_code_ = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
        return exit_code_;
      }
      if (nowMs() >= deadline) return -1;
      sleepMs(2);
    }
  }
  /// Read whatever stdout still holds (after the process ended).
  void drain() {
    std::string line;
    while (readLine(line, 200)) {
    }
  }
  bool hasLine(const std::string& text) const {
    for (const std::string& l : lines) {
      if (l.find(text) != std::string::npos) return true;
    }
    return false;
  }

  int port{0};
  std::string ready_line;
  std::vector<std::string> lines;  ///< every stdout line read so far

 private:
  pid_t pid_{-1};
  int in_fd_{-1};
  int out_fd_{-1};
  std::string buf_;
  bool eof_{false};
  bool exited_{false};
  int exit_code_{-1};
};

/// Minimal blocking Modbus TCP client.
class Mb {
 public:
  Mb() = default;
  explicit Mb(int port) { connectTo(port); }
  Mb(const Mb&) = delete;
  Mb& operator=(const Mb&) = delete;
  ~Mb() { closeNow(); }

  bool connectTo(int port) {
    closeNow();
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd_ < 0) return false;
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(port));
    ::inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
    if (::connect(fd_, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
      closeNow();
      return false;
    }
    int one = 1;
    ::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    return true;
  }
  void closeNow() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }
  bool connected() const { return fd_ >= 0; }
  int fd() const { return fd_; }

  bool sendRaw(const std::vector<uint8_t>& bytes) {
    return ::send(fd_, bytes.data(), bytes.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(bytes.size());
  }
  /// 1 = n bytes read, 0 = connection closed by the peer, -1 = timeout.
  int recvExact(uint8_t* buf, size_t n, int timeout_ms) {
    size_t got = 0;
    const double deadline = nowMs() + timeout_ms;
    while (got < n) {
      const double left = deadline - nowMs();
      if (left <= 0) return -1;
      pollfd p{fd_, POLLIN, 0};
      if (::poll(&p, 1, static_cast<int>(left) + 1) <= 0) continue;
      const ssize_t r = ::recv(fd_, buf + got, n - got, 0);
      if (r <= 0) return 0;
      got += static_cast<size_t>(r);
    }
    return 1;
  }
  static std::vector<uint8_t> frame(uint16_t tid, uint8_t unit, const std::vector<uint8_t>& pdu) {
    std::vector<uint8_t> f{static_cast<uint8_t>(tid >> 8), static_cast<uint8_t>(tid), 0, 0,
                           static_cast<uint8_t>((pdu.size() + 1) >> 8), static_cast<uint8_t>(pdu.size() + 1), unit};
    f.insert(f.end(), pdu.begin(), pdu.end());
    return f;
  }
  /// Read one response frame. 1 = ok, 0 = closed, -1 = timeout.
  int readResponse(std::vector<uint8_t>& pdu, int timeout_ms = 2000, uint16_t* tid = nullptr,
                   uint8_t* unit = nullptr) {
    uint8_t hdr[7];
    const int r = recvExact(hdr, 7, timeout_ms);
    if (r != 1) return r;
    const int len = (hdr[4] << 8) | hdr[5];
    if (len < 1 || len > 260) return 0;
    pdu.resize(static_cast<size_t>(len - 1));
    if (tid != nullptr) *tid = static_cast<uint16_t>((hdr[0] << 8) | hdr[1]);
    if (unit != nullptr) *unit = hdr[6];
    return pdu.empty() ? 1 : recvExact(pdu.data(), pdu.size(), timeout_ms);
  }
  /// One transaction; an empty vector = no answer / connection lost.
  std::vector<uint8_t> request(const std::vector<uint8_t>& pdu, uint8_t unit = 1, int timeout_ms = 2000) {
    std::vector<uint8_t> resp;
    if (!sendRaw(frame(++tid_, unit, pdu))) return {};
    uint16_t tid = 0;
    if (readResponse(resp, timeout_ms, &tid) != 1 || tid != tid_) return {};
    return resp;
  }

  bool read(int addr, int count, std::vector<uint16_t>& out, uint8_t unit = 1) {
    const std::vector<uint8_t> r =
        request({0x03, static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr), static_cast<uint8_t>(count >> 8),
                 static_cast<uint8_t>(count)},
                unit);
    if (r.size() != static_cast<size_t>(2 + 2 * count) || r[0] != 0x03) return false;
    out.resize(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
      out[static_cast<size_t>(i)] =
          static_cast<uint16_t>((r[static_cast<size_t>(2 + 2 * i)] << 8) | r[static_cast<size_t>(3 + 2 * i)]);
    }
    return true;
  }
  /// One register, 0xFFFF on failure (use read() when that value is possible).
  uint16_t r(int addr) {
    std::vector<uint16_t> v;
    return read(addr, 1, v) ? v[0] : 0xFFFF;
  }
  int32_t r32(int addr) {
    std::vector<uint16_t> v;
    if (!read(addr, 2, v)) return -1;
    return static_cast<int32_t>(static_cast<uint32_t>(v[0]) | (static_cast<uint32_t>(v[1]) << 16));
  }
  float rreal(int addr) {
    const auto u = static_cast<uint32_t>(r32(addr));
    float f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
  }
  bool write(int addr, const std::vector<uint16_t>& values) {
    std::vector<uint8_t> p{0x10, static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr),
                           static_cast<uint8_t>(values.size() >> 8), static_cast<uint8_t>(values.size()),
                           static_cast<uint8_t>(values.size() * 2)};
    for (uint16_t v : values) {
      p.push_back(static_cast<uint8_t>(v >> 8));
      p.push_back(static_cast<uint8_t>(v));
    }
    const std::vector<uint8_t> r = request(p);
    return r.size() == 5 && r[0] == 0x10;
  }
  bool w(int addr, uint16_t value) {
    const std::vector<uint8_t> r = request({0x06, static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr),
                                            static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)});
    return r.size() == 5 && r[0] == 0x06;
  }
  bool w32(int addr, int32_t value) {
    const auto u = static_cast<uint32_t>(value);
    return write(addr, {static_cast<uint16_t>(u & 0xFFFF), static_cast<uint16_t>(u >> 16)});
  }
  bool wreals(int addr, const std::vector<float>& values) {
    std::vector<uint16_t> regs;
    for (float f : values) {
      uint32_t u;
      std::memcpy(&u, &f, sizeof(u));
      regs.push_back(static_cast<uint16_t>(u & 0xFFFF));
      regs.push_back(static_cast<uint16_t>(u >> 16));
    }
    return write(addr, regs);
  }
  /// Poll a condition (about every millisecond) until it holds or the timeout expires.
  template <class Pred>
  static bool waitFor(Pred pred, int timeout_ms = 5000) {
    const double deadline = nowMs() + timeout_ms;
    while (nowMs() < deadline) {
      if (pred()) return true;
      sleepMs(1);
    }
    return pred();
  }

 private:
  int fd_{-1};
  uint16_t tid_{0};
};

/// Writes a new Heartbeat (D122-D123) every few milliseconds on its own
/// connection, like the PC does for as long as it is connected.
class HeartbeatPump {
 public:
  explicit HeartbeatPump(int port, int period_ms = 2) : thread_([this, port, period_ms] { run(port, period_ms); }) {}
  ~HeartbeatPump() { stop(); }
  void stop() {
    stop_.store(true);
    if (thread_.joinable()) thread_.join();
  }

 private:
  void run(int port, int period_ms) {
    Mb mb(port);
    int32_t hb = 1;
    while (!stop_.load() && mb.connected()) {
      if (!mb.w32(122, ++hb)) break;
      sleepMs(period_ms);
    }
  }
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace plcsim_test
