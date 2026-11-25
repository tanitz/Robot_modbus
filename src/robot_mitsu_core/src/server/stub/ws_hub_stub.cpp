// FROZEN SKELETON STUB of server/ws_hub.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_server_stub, which is linked AFTER the
// real library rmc_server: the linker takes this file only while NOTHING in
// src/server/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/server/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
#include "robot_mitsu_core/server/ws_hub.hpp"

namespace rmc::server {

struct WsHub::Impl {
  HubLimits limits;
  uint64_t next_id{0};
};
WsHub::WsHub(HubLimits limits) : impl_(new Impl{limits}) {}
WsHub::~WsHub() = default;
void WsHub::broadcastState(std::shared_ptr<const std::string>) {}
void WsHub::broadcast(std::shared_ptr<const std::string>) {}
void WsHub::broadcastMinRole(Role, std::shared_ptr<const std::string>) {}
void WsHub::sendTo(uint64_t, std::shared_ptr<const std::string>) {}
void WsHub::disconnect(uint64_t, const std::string&) {}
void WsHub::disconnectUser(const std::string&, const std::string&) {}
void WsHub::disconnectSessions(const std::vector<std::string>&, const std::string&) {}
size_t WsHub::clientCount() const { return 0; }
std::vector<ClientInfo> WsHub::clients() const { return {}; }
uint64_t WsHub::nextConnId() { return ++impl_->next_id; }
WsHub::AddResult WsHub::add(Connection) { return AddResult::Full; }
void WsHub::remove(uint64_t) {}
const HubLimits& WsHub::limits() const { return impl_->limits; }

}  // namespace rmc::server
