// robot_mitsu_core/server/ws_hub.hpp
//
// WsHub - the set of open WebSocket connections; the production
// `Broadcaster`. Owned by HttpServer (which registers / removes connections);
// app/ only sees the Broadcaster interface.
//
// SEND POLICY (binding):
//   * every connection has ONE write in flight and a queue of pending frames;
//   * a `state` frame replaces a pending (unsent) `state` frame of that
//     connection - latest wins;
//   * other frames queue in order; when a connection has more than
//     `max_queue_frames` pending or more than `max_queue_bytes`, it is closed
//     with close code 1008 ("slow_consumer");
//   * frames are shared (shared_ptr<const std::string>): one serialisation
//     for all clients;
//   * replies to commands go through the same per-connection queue, so a
//     reply never interleaves with another frame. Replies of ORDINARY
//     commands leave in command order; the reply of an urgent command is
//     queued when it is ready (command_handler.hpp).
//
// SLOT POLICY (binding - one account, or a remote network, must not be able
// to lock the panel out; STOP additionally has POST /api/stop, which needs no
// slot):
//   * max_clients       total WebSockets;
//   * reserved_loopback of those are usable by LOOPBACK peers only: a remote
//                       peer is refused once max_clients - reserved_loopback
//                       are open;
//   * max_per_user      per ACCOUNT (a session user). The pseudo user "local"
//                       (loopback without a login) is not counted per user -
//                       only the total applies to it.
//   A refused upgrade is answered HTTP 503 with error code "busy" and a text
//   that says which limit was hit.
// THREADING: all methods are thread-safe; they post to the connection's
// strand and return at once.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "robot_mitsu_core/server/command_handler.hpp"

namespace rmc::server {

struct HubLimits {
  size_t max_clients{16};            ///< further upgrades are refused with HTTP 503
  size_t reserved_loopback{4};       ///< slots only loopback peers may use (must be < max_clients)
  size_t max_per_user{4};            ///< WebSockets per account
  size_t max_queue_frames{256};
  size_t max_queue_bytes{4u << 20};
};

class WsHub final : public Broadcaster {
 public:
  explicit WsHub(HubLimits limits = {});
  ~WsHub() override;
  WsHub(const WsHub&) = delete;
  WsHub& operator=(const WsHub&) = delete;

  // ---- Broadcaster ----
  void broadcastState(std::shared_ptr<const std::string> frame) override;
  void broadcast(std::shared_ptr<const std::string> frame) override;
  void broadcastMinRole(Role min_role, std::shared_ptr<const std::string> frame) override;
  void sendTo(uint64_t conn_id, std::shared_ptr<const std::string> frame) override;
  void disconnect(uint64_t conn_id, const std::string& reason) override;
  void disconnectUser(const std::string& user, const std::string& reason) override;
  void disconnectSessions(const std::vector<std::string>& session_ids, const std::string& reason) override;
  size_t clientCount() const override;
  std::vector<ClientInfo> clients() const override;

  // ---- used by HttpServer's WebSocket sessions ----
  /// What the hub needs from a connection. `enqueue(frame, is_state)` and
  /// `close(reason)` must be callable from any thread.
  struct Connection {
    ClientInfo info;
    std::function<void(std::shared_ptr<const std::string> frame, bool is_state)> enqueue;
    std::function<void(const std::string& reason)> close;
  };
  enum class AddResult { Ok, Full, RemoteFull, UserLimit };
  /// Next connection id (monotonic, starts at 1).
  uint64_t nextConnId();
  /// Apply the SLOT POLICY and register the connection. Anything but Ok: the
  /// connection was not added.
  AddResult add(Connection connection);
  void remove(uint64_t conn_id);
  const HubLimits& limits() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::server
