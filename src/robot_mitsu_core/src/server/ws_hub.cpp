// server/ws_hub.hpp - the set of open WebSocket connections.
//
// The hub only keeps the registry and applies the SLOT POLICY; the send
// queue of a connection (latest-wins state frame, bounded queue, one write
// in flight) lives in the connection itself (http_server.cpp), behind the
// two callbacks of WsHub::Connection. No callback is ever invoked while the
// hub's mutex is held: a connection may call remove() from inside enqueue()
// or close() without a deadlock, and a slow callback never blocks add().
#include "robot_mitsu_core/server/ws_hub.hpp"

#include <atomic>
#include <map>
#include <mutex>

#include "robot_mitsu_core/server/auth.hpp"

namespace rmc::server {

struct WsHub::Impl {
  explicit Impl(HubLimits l) : limits(l) {}

  using ConnectionPtr = std::shared_ptr<const Connection>;

  const HubLimits limits;
  std::atomic<uint64_t> next_id{0};
  mutable std::mutex mutex;
  std::map<uint64_t, ConnectionPtr> connections;  ///< ordered: broadcasts go out in connection order

  std::vector<ConnectionPtr> snapshot() const {
    std::lock_guard<std::mutex> lock(mutex);
    std::vector<ConnectionPtr> out;
    out.reserve(connections.size());
    for (const auto& kv : connections) out.push_back(kv.second);
    return out;
  }

  /// The pseudo user of a loopback client without a login is not an account.
  static bool isAccount(const ClientInfo& info) { return !info.session_id.empty() && info.user != kLocalUser; }
};

WsHub::WsHub(HubLimits limits) : impl_(new Impl(limits)) {}
WsHub::~WsHub() = default;

void WsHub::broadcastState(std::shared_ptr<const std::string> frame) {
  if (!frame) return;
  for (const auto& c : impl_->snapshot())
    if (c->enqueue) c->enqueue(frame, true);
}

void WsHub::broadcast(std::shared_ptr<const std::string> frame) {
  if (!frame) return;
  for (const auto& c : impl_->snapshot())
    if (c->enqueue) c->enqueue(frame, false);
}

void WsHub::broadcastMinRole(Role min_role, std::shared_ptr<const std::string> frame) {
  if (!frame) return;
  for (const auto& c : impl_->snapshot())
    if (c->enqueue && static_cast<int>(c->info.role) >= static_cast<int>(min_role)) c->enqueue(frame, false);
}

void WsHub::sendTo(uint64_t conn_id, std::shared_ptr<const std::string> frame) {
  if (!frame) return;
  Impl::ConnectionPtr target;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto it = impl_->connections.find(conn_id);
    if (it != impl_->connections.end()) target = it->second;
  }
  if (target && target->enqueue) target->enqueue(std::move(frame), false);
}

void WsHub::disconnect(uint64_t conn_id, const std::string& reason) {
  Impl::ConnectionPtr target;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto it = impl_->connections.find(conn_id);
    if (it != impl_->connections.end()) target = it->second;
  }
  if (target && target->close) target->close(reason);
}

void WsHub::disconnectUser(const std::string& user, const std::string& reason) {
  for (const auto& c : impl_->snapshot())
    if (c->close && Impl::isAccount(c->info) && c->info.user == user) c->close(reason);
}

void WsHub::disconnectSessions(const std::vector<std::string>& session_ids, const std::string& reason) {
  if (session_ids.empty()) return;
  for (const auto& c : impl_->snapshot()) {
    if (!c->close || c->info.session_id.empty()) continue;
    for (const std::string& id : session_ids) {
      if (!id.empty() && id == c->info.session_id) {
        c->close(reason);
        break;
      }
    }
  }
}

size_t WsHub::clientCount() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->connections.size();
}

std::vector<ClientInfo> WsHub::clients() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  std::vector<ClientInfo> out;
  out.reserve(impl_->connections.size());
  for (const auto& kv : impl_->connections) out.push_back(kv.second->info);
  return out;
}

uint64_t WsHub::nextConnId() { return ++impl_->next_id; }

WsHub::AddResult WsHub::add(Connection connection) {
  const HubLimits& limits = impl_->limits;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const size_t open = impl_->connections.size();
  if (connection.info.conn_id == 0 || impl_->connections.count(connection.info.conn_id) != 0) return AddResult::Full;
  if (open >= limits.max_clients) return AddResult::Full;
  if (!connection.info.loopback) {
    // the last `reserved_loopback` slots are for the panel itself
    const size_t remote_limit = limits.max_clients > limits.reserved_loopback
                                    ? limits.max_clients - limits.reserved_loopback
                                    : 0;
    if (open >= remote_limit) return AddResult::RemoteFull;
  }
  if (Impl::isAccount(connection.info)) {
    size_t of_user = 0;
    for (const auto& kv : impl_->connections)
      if (Impl::isAccount(kv.second->info) && kv.second->info.user == connection.info.user) ++of_user;
    if (of_user >= limits.max_per_user) return AddResult::UserLimit;
  }
  const uint64_t id = connection.info.conn_id;
  impl_->connections.emplace(id, std::make_shared<const Connection>(std::move(connection)));
  return AddResult::Ok;
}

void WsHub::remove(uint64_t conn_id) {
  Impl::ConnectionPtr removed;  // destroyed outside the lock (its callbacks may own the connection)
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const auto it = impl_->connections.find(conn_id);
  if (it == impl_->connections.end()) return;
  removed = std::move(it->second);
  impl_->connections.erase(it);
}

const HubLimits& WsHub::limits() const { return impl_->limits; }

}  // namespace rmc::server
