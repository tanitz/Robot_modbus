// FROZEN SKELETON STUB of server/static_files.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_server_stub, which is linked AFTER the
// real library rmc_server: the linker takes this file only while NOTHING in
// src/server/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/server/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
// Every check refuses.
#include "robot_mitsu_core/server/static_files.hpp"

namespace rmc::server {

std::optional<std::string> resolveStaticPath(const std::string&, const std::string&) { return std::nullopt; }
std::string mimeType(const std::string&) { return "application/octet-stream"; }
bool isLoopbackAddress(const std::string&) { return false; }
bool isLoopbackListenAddress(const std::string&) { return false; }
bool hostAllowed(const std::string&, const std::string&, uint16_t, bool, const std::string&) { return false; }
bool originAllowed(const std::string&, const std::string&, uint16_t, bool, const std::string&, const std::string&,
                   bool) {
  return false;
}
bool hasProxyHeader(const std::string&) { return true; }
std::optional<std::string> cookieValue(const std::string&, const std::string&) { return std::nullopt; }
std::optional<std::string> percentDecode(const std::string&) { return std::nullopt; }
std::string etagFor(uint64_t, int64_t) { return ""; }

}  // namespace rmc::server
