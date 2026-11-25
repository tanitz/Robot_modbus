// robot_mitsu_plcsim/src/runtime.hpp - the running simulator: real-time scan
// thread, Modbus TCP server (one thread per client), stdin commands, state
// file, stdout protocol (README.md is the contract).
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "options.hpp"
#include "plc.hpp"

namespace plcsim {

/// PlcConfig for these options, plus the model switches the executable takes
/// from the environment (PLCSIM_ACCEL_DEG_S2, PLCSIM_CT_STOP_BUSY,
/// PLCSIM_ZERO_TRAVEL_BUSY, PLCSIM_RETAIN_SCAN_COUNTER - see README "Model
/// assumptions"). --accel wins over PLCSIM_ACCEL_DEG_S2.
PlcConfig plcConfigFromOptions(const Options& opt);

/// First come, first served. The scan thread may run scans back to back
/// (high --time-scale) and clients may hammer the server; with a plain
/// std::mutex either side could starve the other.
class FairMutex {
 public:
  void lock() {
    std::unique_lock<std::mutex> lk(m_);
    const uint64_t ticket = next_++;
    cv_.wait(lk, [&] { return ticket == serving_; });
  }
  void unlock() {
    {
      std::lock_guard<std::mutex> lk(m_);
      ++serving_;
    }
    cv_.notify_all();
  }

 private:
  std::mutex m_;
  std::condition_variable cv_;
  uint64_t next_{0};
  uint64_t serving_{0};
};

class Runtime {
 public:
  explicit Runtime(const Options& opt);
  ~Runtime();

  /// Listen, print the READY line, serve until SIGINT / SIGTERM / `quit`,
  /// print the EXIT line. Returns the process exit code (0, 1 or 2).
  int run();

 private:
  void scanLoop();
  void acceptLoop();
  void clientLoop(int fd);
  void closeAllClients();
  void clientCountChanged(const char* what);
  void handleStdinLine(const std::string& line);
  void writeStateFile(const std::string& json);
  void out(const std::string& line);
  // The scan thread never touches stdout or the disk itself: a full pipe or
  // a slow rename() would stall the simulated time (and with it every axis
  // the operator is watching). Every stdout line after READY - event lines,
  // command replies - is queued for the output thread, and so is the newest
  // state JSON. Lines are queued while the PLC lock is held, so stdout shows
  // them in the order things happened to the PLC: the reply to a command
  // comes after every event of the scans before it.
  void outputLoop();
  void postEvents(std::vector<std::string>& lines, long long t_ms);  ///< droppable when nobody reads
  void postReply(const std::string& line);                           ///< never dropped
  void postState(std::string& json);

  Options opt_;
  Plc plc_;
  FairMutex mu_;                   ///< guards plc_: one Modbus request / one scan at a time
  std::atomic<bool> stop_{false};
  std::mutex out_mu_;
  int listen_fd_{-1};
  int wake_fd_[2]{-1, -1};
  std::mutex clients_mu_;
  std::set<int> client_fds_;
  std::atomic<int> client_threads_{0};  ///< detached client threads still running
  std::thread scan_thread_;
  std::thread accept_thread_;

  static constexpr size_t kMaxQueuedLines = 4096;  ///< event lines waiting for a reader that does not read
  static constexpr int kMaxCatchUpScans = 60;      ///< scans run back to back after a host stall (< HB_Stale_Limit / 2)
  static constexpr int kExitDrainMs = 2000;        ///< how long the exit waits for stdout to take the last lines
  static constexpr size_t kMaxStdinLine = 65536;   ///< a stdin "line" longer than this is discarded
  std::mutex io_mu_;
  std::condition_variable io_cv_;
  std::deque<std::string> io_lines_;      ///< guarded by io_mu_
  uint64_t io_lost_{0};                   ///< lines dropped because the queue was full
  long long io_lost_t_ms_{0};             ///< simulated time of the last dropped line
  std::string io_state_;                  ///< newest state JSON not written yet
  bool io_state_pending_{false};
  bool io_stop_{false};
  bool io_done_{false};                   ///< the output thread has written everything and ended
  bool state_error_reported_{false};      ///< output thread only
  std::thread output_thread_;
};

}  // namespace plcsim
