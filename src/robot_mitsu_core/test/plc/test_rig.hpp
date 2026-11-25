// test/plc/test_rig.hpp - shared helpers of the plc tests:
//   * waitFor(), the event recorder, the notifyAlive() pump;
//   * SimProcess: robot_mitsu_plcsim as a child process on --port 0 (the
//     executable comes from the environment variable ROBOT_MITSU_PLCSIM, tests
//     are skipped without it) and SimProbe, a second Modbus connection for the
//     simulator's test registers D9000+ (README "Test registers").
#pragma once

#include <gtest/gtest.h>

#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "robot_mitsu_core/plc/codec.hpp"
#include "robot_mitsu_core/plc/modbus_client.hpp"
#include "robot_mitsu_core/plc/plc_driver.hpp"

namespace rmc::test {

inline void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

/// Poll `pred` every millisecond; true as soon as it holds.
inline bool waitFor(const std::function<bool()>& pred, int timeout_ms) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  for (;;) {
    if (pred()) return true;
    if (std::chrono::steady_clock::now() >= end) return pred();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

/// Thread-safe event recorder for PlcDriver::setEventSink.
class EventLog {
 public:
  EventSink sink() {
    return [this](const Event& e) {
      std::lock_guard<std::mutex> lk(mu_);
      events_.push_back(e);
    };
  }
  int count(const std::string& code) const {
    std::lock_guard<std::mutex> lk(mu_);
    int n = 0;
    for (const auto& e : events_)
      if (e.code == code) ++n;
    return n;
  }
  std::string lastText(const std::string& code) const {
    std::lock_guard<std::mutex> lk(mu_);
    for (auto it = events_.rbegin(); it != events_.rend(); ++it)
      if (it->code == code) return it->text;
    return "";
  }
  std::vector<Event> all() const {
    std::lock_guard<std::mutex> lk(mu_);
    return events_;
  }

 private:
  mutable std::mutex mu_;
  std::vector<Event> events_;
};

/// Stands in for the core's main loop: calls notifyAlive() every 10 ms while
/// enabled (a test freezes the "main loop" with set(false)).
class AlivePump {
 public:
  explicit AlivePump(plc::Plc& plc) : plc_(plc), thread_([this] { run(); }) {}
  ~AlivePump() {
    quit_.store(true);
    thread_.join();
  }
  void set(bool on) { on_.store(on); }

 private:
  void run() {
    while (!quit_.load()) {
      if (on_.load()) plc_.notifyAlive();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  plc::Plc& plc_;
  std::atomic<bool> quit_{false};
  std::atomic<bool> on_{true};
  std::thread thread_;
};

inline std::string simExecutable() {
  const char* e = std::getenv("ROBOT_MITSU_PLCSIM");
  return e != nullptr ? std::string(e) : std::string();
}

/// robot_mitsu_plcsim as a child process. stdout is drained by a thread (the
/// EVT lines are kept for diagnostics).
class SimProcess {
 public:
  explicit SimProcess(std::vector<std::string> extra_args = {}, std::vector<std::string> env = {}) {
    const std::string exe = simExecutable();
    if (exe.empty()) return;
    int out_pipe[2];
    int in_pipe[2];
    if (::pipe(out_pipe) != 0) return;
    if (::pipe(in_pipe) != 0) return;
    std::vector<std::string> args = {exe, "--port", "0"};
    for (auto& a : extra_args) args.push_back(a);
    pid_ = ::fork();
    if (pid_ == 0) {
      ::dup2(in_pipe[0], STDIN_FILENO);
      ::dup2(out_pipe[1], STDOUT_FILENO);
      ::close(out_pipe[0]);
      ::close(out_pipe[1]);
      ::close(in_pipe[0]);
      ::close(in_pipe[1]);
      for (std::string& e : env) ::putenv(&e[0]);
      std::vector<char*> argv;
      for (std::string& a : args) argv.push_back(&a[0]);
      argv.push_back(nullptr);
      ::execv(exe.c_str(), argv.data());
      ::_exit(127);
    }
    ::close(out_pipe[1]);
    ::close(in_pipe[0]);
    out_fd_ = out_pipe[0];
    in_fd_ = in_pipe[1];  // kept open: end of file on stdin is harmless, but so is this
    reader_ = std::thread([this] { readLoop(); });
    waitFor([this] { return port_.load() != 0 || eof_.load(); }, 5000);
  }
  ~SimProcess() {
    if (pid_ > 0) {
      ::kill(pid_, SIGTERM);
      int status = 0;
      bool gone = false;
      for (int i = 0; i < 300 && !gone; ++i) {
        gone = ::waitpid(pid_, &status, WNOHANG) == pid_;
        if (!gone) sleepMs(10);
      }
      if (!gone) {
        ::kill(pid_, SIGKILL);
        ::waitpid(pid_, &status, 0);
      }
    }
    if (in_fd_ >= 0) ::close(in_fd_);
    if (reader_.joinable()) reader_.join();
    if (out_fd_ >= 0) ::close(out_fd_);
  }
  SimProcess(const SimProcess&) = delete;
  SimProcess& operator=(const SimProcess&) = delete;

  bool ready() const { return port_.load() != 0; }
  int port() const { return port_.load(); }
  /// The stdout lines so far (READY, EVT ...), for failure messages.
  std::string output() const {
    std::lock_guard<std::mutex> lk(mu_);
    std::string out;
    for (const auto& l : lines_) out += l + "\n";
    return out;
  }
  int countLines(const std::string& needle) const {
    std::lock_guard<std::mutex> lk(mu_);
    int n = 0;
    for (const auto& l : lines_)
      if (l.find(needle) != std::string::npos) ++n;
    return n;
  }

 private:
  void readLoop() {
    std::string buf;
    char chunk[512];
    for (;;) {
      const ssize_t n = ::read(out_fd_, chunk, sizeof(chunk));
      if (n <= 0) break;
      buf.append(chunk, static_cast<size_t>(n));
      size_t pos;
      while ((pos = buf.find('\n')) != std::string::npos) {
        const std::string line = buf.substr(0, pos);
        buf.erase(0, pos + 1);
        if (line.rfind("PLCSIM READY", 0) == 0) {
          const size_t p = line.find("port=");
          if (p != std::string::npos) port_.store(std::atoi(line.c_str() + p + 5));
        }
        std::lock_guard<std::mutex> lk(mu_);
        lines_.push_back(line);
      }
    }
    eof_.store(true);
  }

  pid_t pid_{-1};
  int out_fd_{-1};
  int in_fd_{-1};
  std::atomic<int> port_{0};
  std::atomic<bool> eof_{false};
  mutable std::mutex mu_;
  std::vector<std::string> lines_;
  std::thread reader_;
};

/// A second Modbus connection to the simulator for its test registers. The
/// driver under test never touches them (except D9000 once per connect).
class SimProbe {
 public:
  explicit SimProbe(int port) {
    plc::ModbusConfig c;
    c.host = "127.0.0.1";
    c.port = static_cast<uint16_t>(port);
    c.response_timeout_ms = 1000;
    client_.setConfig(c);
    (void)client_.connect();
  }
  bool ok() const { return client_.isOpen(); }
  void reconnect() { (void)client_.connect(); }

  uint16_t reg(int address) {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<uint16_t> r;
    if (!client_.readHoldingRegisters(static_cast<uint16_t>(address), 1, r).ok()) return 0xDEAD;
    return r[0];
  }
  int32_t dint(int address) {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<uint16_t> r;
    if (!client_.readHoldingRegisters(static_cast<uint16_t>(address), 2, r).ok()) return -999999;
    return plc::decDint(r[0], r[1]);
  }
  std::vector<uint16_t> regs(int address, int count) {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<uint16_t> r;
    (void)client_.readHoldingRegisters(static_cast<uint16_t>(address), static_cast<uint16_t>(count), r);
    return r;
  }
  bool set(int address, uint16_t value) {
    std::lock_guard<std::mutex> lk(mu_);
    return client_.writeSingleRegister(static_cast<uint16_t>(address), value).ok();
  }
  bool setMany(int address, const std::vector<uint16_t>& values) {
    std::lock_guard<std::mutex> lk(mu_);
    return client_.writeMultipleRegisters(static_cast<uint16_t>(address), values).ok();
  }
  bool setDint(int address, int32_t value) {
    const auto w = plc::encDint(value);
    return setMany(address, {w[0], w[1]});
  }
  /// D9003 internal bits of the simulated ladder.
  bool internalBit(int bit) { return ((reg(9003) >> bit) & 1u) != 0; }
  /// Teleport the axes (WIRE deg); true when the simulator applied it.
  bool teleport(const Joints6& wire_deg) {
    std::vector<uint16_t> w;
    for (double v : wire_deg) {
      const auto f = plc::encFloat32(static_cast<float>(v));
      w.push_back(f[0]);
      w.push_back(f[1]);
    }
    if (!setMany(9114, w)) return false;
    if (!set(9126, 1)) return false;
    return waitFor([this] { return reg(9126) == 0; }, 1000);
  }

 private:
  std::mutex mu_;
  plc::ModbusClient client_;
};

}  // namespace rmc::test
