// FROZEN SKELETON STUB of server/audit.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_server_stub, which is linked AFTER the
// real library rmc_server: the linker takes this file only while NOTHING in
// src/server/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/server/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/server/audit.hpp"

namespace rmc::server {

struct AuditLog::Impl {
  std::string dir;
  int keep_files;
};
AuditLog::AuditLog(std::string dir, int keep_files) : impl_(new Impl{std::move(dir), keep_files}) {}
AuditLog::~AuditLog() = default;
void AuditLog::write(const AuditEntry&) {}
std::string AuditLog::currentFile() const { return ""; }
std::string AuditLog::lastError() const { return ""; }
nlohmann::json redactArgs(const nlohmann::json& args) { return args; }

}  // namespace rmc::server
