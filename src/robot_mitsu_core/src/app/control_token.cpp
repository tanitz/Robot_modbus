// app/control_token.hpp - the control token (ARCHITECTURE 6). Pure logic.
#include <chrono>
#include <mutex>

#include "robot_mitsu_core/app/control_token.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"

namespace rmc::app {

struct ControlToken::Impl {
  mutable std::mutex mu;
  std::optional<ControlHolder> holder;
};

ControlToken::ControlToken() : impl_(new Impl) {}
ControlToken::~ControlToken() = default;

TakeResult ControlToken::take(const server::ClientInfo& client, bool force) {
  TakeResult result;
  if (client.conn_id == 0) {
    result.status = Status::Error(err::kForbidden, "the control token needs a WebSocket connection");
    return result;
  }
  if (static_cast<int>(client.role) < static_cast<int>(server::Role::Operator)) {
    result.status = Status::Error(client.role == server::Role::None ? err::kUnauthenticated : err::kForbidden,
                                  "taking control needs the role operator");
    return result;
  }
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (impl_->holder && impl_->holder->conn_id == client.conn_id) return result;  // already ours
  if (impl_->holder) {
    if (!(force && client.role == server::Role::Engineer)) {
      result.status = Status::Error(
          err::kControlHeld, "control is held by " + impl_->holder->user +
                                 (force ? " - only an engineer can take it over" : ""));
      return result;
    }
    result.previous = impl_->holder;
  }
  ControlHolder h;
  h.conn_id = client.conn_id;
  h.user = client.user;
  h.role = client.role;
  h.remote_addr = client.remote_addr;
  h.since_s = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  impl_->holder = std::move(h);
  return result;
}

Status ControlToken::release(const server::ClientInfo& client) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (!impl_->holder || client.conn_id == 0 || impl_->holder->conn_id != client.conn_id)
    return Status::Error(err::kNoControl, "control token required");
  impl_->holder.reset();
  return Status::Ok();
}

bool ControlToken::drop(uint64_t conn_id) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (!impl_->holder || conn_id == 0 || impl_->holder->conn_id != conn_id) return false;
  impl_->holder.reset();
  return true;
}

bool ControlToken::heldBy(uint64_t conn_id) const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return conn_id != 0 && impl_->holder && impl_->holder->conn_id == conn_id;
}

std::optional<ControlHolder> ControlToken::holder() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->holder;
}

}  // namespace rmc::app
