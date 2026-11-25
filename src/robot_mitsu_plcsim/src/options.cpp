// robot_mitsu_plcsim/src/options.cpp - the command line of README.md
// ("Command line (contract)") plus the model switch --accel ("Model
// assumptions", M1).
#include "options.hpp"

#include <cmath>
#include <cstdlib>
#include <sstream>

namespace plcsim {

namespace {
bool toInt(const std::string& s, int& out) {
  char* end = nullptr;
  const long v = std::strtol(s.c_str(), &end, 10);
  if (s.empty() || end == nullptr || *end != '\0') return false;
  if (v < -2147483647L || v > 2147483647L) return false;  // would wrap into a "valid" int (--port 4294968798)
  out = static_cast<int>(v);
  return true;
}
bool toDouble(const std::string& s, double& out) {
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (s.empty() || end == nullptr || *end != '\0') return false;
  if (!std::isfinite(v)) return false;  // "nan" / "inf" would pass every range check below
  out = v;
  return true;
}
}  // namespace

std::string usage() {
  return "usage: robot_mitsu_plcsim [options]\n"
         "  --port N           TCP port (default 1502; 0 = any free port)\n"
         "  --bind ADDR        listen address (default 127.0.0.1)\n"
         "  --unit N           Modbus unit id (default 1)\n"
         "  --scan-ms X        ladder scan period in ms (default 4)\n"
         "  --time-scale X     run X times faster than real time (default 1)\n"
         "  --start a,b,c,d,e,f  initial WIRE-frame joint position in deg (default all 0)\n"
         "  --estop            start with the E-stop pressed\n"
         "  --estop-file PATH  the E-stop is pressed while PATH exists\n"
         "  --state-file PATH  write the internal state as JSON every --state-ms\n"
         "  --state-ms N       period of --state-file (default 100)\n"
         "  --old-ladder       emulate a ladder without the protocol marker D212.E\n"
         "  --no-stdin         do not read test commands from stdin\n"
         "  --quiet            no event lines on stdout\n"
         "  --accel X          axis acceleration = deceleration in deg/s^2 (default 400;\n"
         "                     overrides the environment variable PLCSIM_ACCEL_DEG_S2)\n"
         "  --version, --help\n"
         "See README.md for the stdin commands and the D9000+ test registers.\n";
}

bool parseOptions(int argc, char** argv, Options& out, std::string& error) {
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto value = [&](std::string& v) {
      if (i + 1 >= argc) {
        error = "option " + a + " needs a value";
        return false;
      }
      v = argv[++i];
      return true;
    };
    std::string v;
    if (a == "--help" || a == "-h") {
      out.help = true;
    } else if (a == "--version") {
      out.version = true;
    } else if (a == "--no-stdin") {
      out.no_stdin = true;
    } else if (a == "--quiet") {
      out.quiet = true;
    } else if (a == "--estop") {
      out.estop_pressed = true;
    } else if (a == "--old-ladder") {
      out.old_ladder = true;
    } else if (a == "--bind") {
      if (!value(out.bind)) return false;
    } else if (a == "--estop-file") {
      if (!value(out.estop_file)) return false;
    } else if (a == "--state-file") {
      if (!value(out.state_file)) return false;
    } else if (a == "--port") {
      if (!value(v)) return false;
      if (!toInt(v, out.port) || out.port < 0 || out.port > 65535) { error = "--port: 0..65535"; return false; }
    } else if (a == "--unit") {
      if (!value(v)) return false;
      if (!toInt(v, out.unit_id) || out.unit_id < 0 || out.unit_id > 255) { error = "--unit: 0..255"; return false; }
    } else if (a == "--state-ms") {
      if (!value(v)) return false;
      if (!toInt(v, out.state_ms) || out.state_ms < 1) { error = "--state-ms: >= 1"; return false; }
    } else if (a == "--scan-ms") {
      if (!value(v)) return false;
      if (!toDouble(v, out.scan_ms) || out.scan_ms < 0.1 || out.scan_ms > 100.0) { error = "--scan-ms: 0.1..100"; return false; }
    } else if (a == "--time-scale") {
      if (!value(v)) return false;
      if (!toDouble(v, out.time_scale) || out.time_scale <= 0.0 || out.time_scale > 1000.0) { error = "--time-scale: >0..1000"; return false; }
    } else if (a == "--accel") {
      if (!value(v)) return false;
      if (!toDouble(v, out.accel_deg_s2) || !(out.accel_deg_s2 >= 1.0) || !(out.accel_deg_s2 <= 100000.0)) {
        error = "--accel: 1..100000 deg/s^2";
        return false;
      }
    } else if (a == "--start") {
      if (!value(v)) return false;
      std::stringstream ss(v);
      std::string item;
      std::vector<double> vals;
      while (std::getline(ss, item, ',')) {
        double d = 0.0;
        // Finite and inside what the module's DINT feed value (1e-5 deg) can hold.
        if (!toDouble(item, d) || !std::isfinite(d) || std::fabs(d) > 21474.0) {
          error = "--start: six numbers a,b,c,d,e,f";
          return false;
        }
        vals.push_back(d);
      }
      if (vals.size() != 6) { error = "--start: six numbers a,b,c,d,e,f"; return false; }
      out.start_deg = vals;
    } else {
      error = "unknown option " + a;
      return false;
    }
  }
  return true;
}

}  // namespace plcsim
