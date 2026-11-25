// robot_mitsu_plcsim/src/module.hpp - model of the FX5-80SSC-G simple-motion
// module as plc_v3_4.st uses it: buffer memory U1\G..., six axes.
// The model assumptions are listed at the top of module.cpp.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace plcsim {

struct ModuleConfig {
  /// Acceleration = deceleration of every axis, deg/s^2 (assumption M1).
  double accel_deg_s2{400.0};
  /// Software stroke limits, WIRE frame, degrees (assumption M9). The
  /// defaults are the ladder's Tgt_Min_Jn / Tgt_Max_Jn.
  std::array<double, 6> stroke_min_deg{{-186.0, -61.0, -221.0, -361.0, -126.0, -361.0}};
  std::array<double, 6> stroke_max_deg{{186.0, 77.0, 151.0, 361.0, 126.0, 361.0}};
  /// BUSY of an axis that [Cd.180] stopped INSIDE a continuous-path table
  /// (assumption M5).
  enum class CtStopBusy {
    WhileStopSignal,  ///< stays ON as long as the stop signal is ON (default)
    UntilAbort,       ///< stays ON until restart + completion, a new start or a JOG
    DropAtRest        ///< drops as soon as the axis is at rest (manual's timing chart)
  };
  CtStopBusy ct_stop_busy{CtStopBusy::WhileStopSignal};
  /// true: a start whose whole table has zero travel shows BUSY for one
  /// module cycle (= one scan). false: it never shows BUSY (assumption M4).
  bool zero_travel_busy{true};
};

/// Buffer memory addresses used by the ladder (n = axis index 0..5).
namespace bm {
constexpr int kForcedStopValid = 35;       ///< [Pr.82] 1 = forced stop input invalid
constexpr int kForcedStopStatus = 4231;    ///< 1 = released, 0 = forced stop active
constexpr int kPlcReady = 5950;            ///< .0 PLC READY
constexpr int kServoOn = 5951;             ///< .0 all axes servo ON
constexpr int kModuleStatus = 31500;       ///< .0 READY
constexpr int kBusy = 31501;               ///< [Md.141] bit n = axis n+1
constexpr int feedValue(int n) { return 2400 + 100 * n; }   ///< DINT, 1e-5 deg
constexpr int feedrate(int n) { return 2404 + 100 * n; }    ///< [Md.22] DINT, 1e-3 deg/min
constexpr int errorNo(int n) { return 2406 + 100 * n; }     ///< [Md.23]
constexpr int startNo(int n) { return 4300 + 100 * n; }     ///< [Cd.3]
constexpr int errorReset(int n) { return 4302 + 100 * n; }  ///< [Cd.5]
constexpr int restart(int n) { return 4303 + 100 * n; }     ///< [Cd.6]
constexpr int jogSpeed(int n) { return 4318 + 100 * n; }    ///< DINT
constexpr int axisStop(int n) { return 30100 + 10 * n; }    ///< .0 [Cd.180]
constexpr int jogFwd(int n) { return 30101 + 10 * n; }      ///< .0
constexpr int jogRev(int n) { return 30102 + 10 * n; }      ///< .0
constexpr int posStart(int n) { return 30104 + 10 * n; }    ///< .0 [Cd.184]
/// Positioning data No. `no` (1..100) of axis n: +0 identifier, +4 speed, +6 target.
constexpr int posData(int n, int no) { return 6000 + 1000 * n + 10 * (no - 1); }
}  // namespace bm

/// Axis errors the model raises by itself (assumption M10).
constexpr uint16_t kErrControlMethod = 0x1B24;  ///< "Control method setting error" (code quoted by the ladder)
constexpr uint16_t kErrSpeedRange = 0x1A40;     ///< command / JOG speed below 1 (simulator's own code)

enum class AxState {
  Idle,         ///< standby
  Positioning,  ///< executing a positioning data table
  StopDecel,    ///< decelerating after [Cd.180] / PLC READY OFF
  Stopped,      ///< at rest, interrupted positioning kept: [Cd.6] restarts it
  Jog,          ///< JOG at speed / accelerating
  JogDecel      ///< JOG signal dropped or stop: decelerating to rest
};

struct SlotData {
  bool valid{false};      ///< control method 01H, pattern 0/1/3, speed >= 1
  int pattern{0};         ///< [Da.1] b1-b0
  double target_deg{0.0};
  double speed_dps{0.0};
};

struct Axis {
  double pos_deg{0.0};
  double vel_dps{0.0};     ///< signed
  AxState st{AxState::Idle};
  bool busy{false};
  int start_no{0};         ///< [Cd.3] of the operation (kept while Stopped)
  int slot{0};             ///< positioning data No. being executed
  SlotData cur;            ///< latched when the slot became current
  int jog_dir{0};
  uint16_t error{0};       ///< [Md.23]
  bool prev_start{false};
  bool prev_jf{false};
  bool prev_jr{false};
  bool just_started{false};
  bool hold_busy{false};   ///< Stopped inside a continuous-path table (M5)
};

class MotionModule {
 public:
  explicit MotionModule(const ModuleConfig& cfg = ModuleConfig{});

  // ---- buffer memory, as the ladder sees it (U1\G...) ----
  uint16_t g(int a) const { return bm_[static_cast<size_t>(a)]; }
  void setG(int a, uint16_t v) { bm_[static_cast<size_t>(a)] = v; }
  int32_t g32(int a) const {
    return static_cast<int32_t>(static_cast<uint32_t>(g(a)) | (static_cast<uint32_t>(g(a + 1)) << 16));
  }
  void setG32(int a, int32_t v) {
    const auto u = static_cast<uint32_t>(v);
    setG(a, static_cast<uint16_t>(u & 0xFFFFu));
    setG(a + 1, static_cast<uint16_t>(u >> 16));
  }
  bool gbit(int a, int b) const { return ((g(a) >> b) & 1u) != 0; }
  void setGbit(int a, int b, bool v) {
    setG(a, static_cast<uint16_t>(v ? (g(a) | (1u << b)) : (g(a) & ~(1u << b))));
  }

  /// One operation cycle of dt seconds: sample the control signals, move
  /// the axes, refresh the monitor data.
  void step(double dt_s);

  // ---- simulator hooks ----
  void setPosition(int axis, double deg);        ///< teleport (axis must be at rest)
  /// Module power cycle: the buffer memory (positioning data, control and
  /// monitor words) is cleared, every operation, restartable state and axis
  /// error is gone, servo and READY are off. The axis positions stay
  /// (absolute encoders); the speed scale and the held-error hook stay too.
  void powerCycle();
  bool allAtRest() const;
  void setSpeedScale(double k) { scale_ = k > 0.0 ? k : 1.0; }
  /// Ignore positioning start edges until every start signal is OFF again.
  void dropNextStart() { drop_start_ = true; }
  void injectError(int axis, uint16_t code);
  /// While held, [Cd.5] does not clear this axis' error (cause still present).
  void setErrorHeld(int axis, bool held) { error_held_[static_cast<size_t>(axis)] = held; }
  /// Bit n set: [Cd.5] cleared an error of axis n since the last call.
  uint8_t takeResetCleared();

  // ---- observation ----
  const Axis& axis(int n) const { return axes_[static_cast<size_t>(n)]; }
  bool servoOn() const { return servo_; }
  bool ready() const { return ready_; }
  uint16_t busyMask() const;
  const ModuleConfig& config() const { return cfg_; }
  std::vector<std::string> takeEvents();

 private:
  SlotData readSlot(int n, int no) const;
  void beginPositioning(int n);
  void stepPositioning(int n, double dt, bool stop_signal);
  void stepJog(int n, double dt);
  double exitSpeed(int n, int slot, const SlotData& cur, int dir, double accel, double dt, int depth) const;
  void raiseError(int n, uint16_t code);
  void finish(Axis& ax);
  void writeMonitors();

  ModuleConfig cfg_;
  std::array<uint16_t, 32768> bm_{};
  std::array<Axis, 6> axes_{};
  std::array<bool, 6> error_held_{};
  std::vector<std::string> events_;
  double scale_{1.0};
  bool servo_{false};
  bool ready_{false};
  bool drop_start_{false};
  uint8_t reset_cleared_{0};
};

}  // namespace plcsim
