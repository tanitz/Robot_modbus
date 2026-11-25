// robot_mitsu_plcsim - Modbus TCP simulator of plc_v3_4.st.
//
// README.md is the contract (command line, stdout protocol, test hooks).
//   devices.hpp   D registers
//   ladder.*      plc_v3_4.st, one scan per call
//   module.*      the simple-motion module the ladder talks to (U1\G...)
//   plc.*         device memory + ladder + module + test hooks, one cycle per call
//   modbus.*      Modbus requests -> device access
//   runtime.*     real-time scan thread, TCP server, stdin, state file
#include <cstdio>
#include <string>

#include "options.hpp"
#include "runtime.hpp"

int main(int argc, char** argv) {
  plcsim::Options opt;
  std::string error;
  if (!plcsim::parseOptions(argc, argv, opt, error)) {
    std::fprintf(stderr, "robot_mitsu_plcsim: %s\n%s", error.c_str(), plcsim::usage().c_str());
    return 2;
  }
  if (opt.help) {
    std::fputs(plcsim::usage().c_str(), stdout);
    return 0;
  }
  if (opt.version) {
    std::printf("robot_mitsu_plcsim %s (ladder plc_v3_4.st)\n", PLCSIM_VERSION);
    return 0;
  }
  plcsim::Runtime runtime(opt);
  return runtime.run();
}
