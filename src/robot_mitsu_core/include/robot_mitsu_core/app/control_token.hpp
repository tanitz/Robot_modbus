// robot_mitsu_core/app/control_token.hpp
//
// The control token (ARCHITECTURE 6): exactly one WebSocket connection may
// command motion. Pure logic, thread-safe, non-blocking.
//
// RULES (binding)
//   * take: role >= operator. Free -> granted. Already held by the caller ->
//     ok. Held by another connection -> control_held ("control is held by
//     <user>") unless `force` is set AND the caller is an engineer: then the
//     token moves and the previous holder is reported (the caller of take()
//     stops a jog of the previous holder and emits the `control` event).
//   * release: only the holder (else no_control).
//   * drop(conn_id): called when a WebSocket closes; frees the token if that
//     connection held it. Returns true when it did.
//   * the token is never handed to anyone automatically.
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/server/command_handler.hpp"

namespace rmc::app {

struct ControlHolder {
  uint64_t conn_id{0};
  std::string user;
  server::Role role{server::Role::None};
  std::string remote_addr;
  double since_s{0.0};  ///< wall-clock seconds since the epoch
};

struct TakeResult {
  Status status;
  std::optional<ControlHolder> previous;  ///< set when the token was taken over from someone else
};

class ControlToken {
 public:
  ControlToken();
  ~ControlToken();
  ControlToken(const ControlToken&) = delete;
  ControlToken& operator=(const ControlToken&) = delete;

  TakeResult take(const server::ClientInfo& client, bool force);
  Status release(const server::ClientInfo& client);
  bool drop(uint64_t conn_id);

  bool heldBy(uint64_t conn_id) const;
  std::optional<ControlHolder> holder() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::app
