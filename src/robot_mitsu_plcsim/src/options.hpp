// robot_mitsu_plcsim/src/options.hpp - command line of the simulator.
// The CLI contract is README.md; keep both in step. Options that are NOT part
// of that contract (model switches) are documented in the README's section
// "Model assumptions": --accel.
#pragma once

#include <string>
#include <vector>

namespace plcsim {

struct Options {
  std::string bind{"127.0.0.1"};  ///< --bind
  int port{1502};                 ///< --port (0 = pick a free port, printed in the READY line)
  int unit_id{1};                 ///< --unit (requests for another unit id get no answer; 0 and 255 are accepted)
  double scan_ms{4.0};            ///< --scan-ms ladder scan period
  double time_scale{1.0};         ///< --time-scale >1 = faster than real time (tests)
  std::string estop_file;         ///< --estop-file: E-stop is pressed while this file exists
  std::string state_file;         ///< --state-file: JSON state written atomically every --state-ms
  int state_ms{100};              ///< --state-ms
  bool no_stdin{false};           ///< --no-stdin: do not read commands from stdin
  bool quiet{false};              ///< --quiet: no event lines on stdout (READY is always printed)
  std::vector<double> start_deg{0, 0, 0, 0, 0, 0};  ///< --start j1,..,j6 initial WIRE-frame position (deg)
  bool estop_pressed{false};      ///< --estop: start with the E-stop pressed
  bool old_ladder{false};         ///< --old-ladder: never set D212.E (to test MONITOR-ONLY)
  double accel_deg_s2{0.0};       ///< --accel: axis acceleration = deceleration, deg/s^2; 0 = not given
                                  ///< (then PLCSIM_ACCEL_DEG_S2, then the model default)
  bool help{false};
  bool version{false};
};

/// Parse argv. On an error returns false and fills `error`.
bool parseOptions(int argc, char** argv, Options& out, std::string& error);
/// The --help text.
std::string usage();

}  // namespace plcsim
