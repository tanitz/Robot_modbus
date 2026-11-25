// FROZEN SKELETON STUB of server/http_server.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_server_stub, which is linked AFTER the
// real library rmc_server: the linker takes this file only while NOTHING in
// src/server/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/server/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
// Nothing listens. NOTE: this stub owns a WsHub, so it needs the WsHub
// functions - from the ws_hub stub or from your implementation.
#include "robot_mitsu_core/server/http_server.hpp"

namespace rmc::server {

struct HttpServer::Impl {
  ServerConfig config;
  WsHub hub;
  explicit Impl(ServerConfig c) : config(std::move(c)), hub(config.hub) {}
};
HttpServer::HttpServer(ServerConfig config, UserDb&, SessionStore&, LoginRateLimiter&, CommandHandler&, AuditLog&)
    : impl_(new Impl(std::move(config))) {}
HttpServer::~HttpServer() = default;
ServerStatus HttpServer::start() { return {false, "server::HttpServer::start: not implemented"}; }
void HttpServer::stop() {}
bool HttpServer::running() const { return false; }
uint16_t HttpServer::port() const { return 0; }
WsHub& HttpServer::hub() { return impl_->hub; }
Broadcaster& HttpServer::broadcaster() { return impl_->hub; }

}  // namespace rmc::server
