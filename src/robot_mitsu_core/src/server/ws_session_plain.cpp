// server/http_server.hpp - the WebSocket connection over a plain TCP stream (http_server_detail.hpp).
#include "http_server_detail.hpp"

namespace rmc::server::detail {

void startWsSession(std::shared_ptr<Core> core, PlainStream&& stream, std::shared_ptr<ConnTracker::Slot> slot,
                    PeerInfo peer, http::request<http::string_body> request, const Identity& who) {
  auto session = std::make_shared<WsSession<PlainStream>>(std::move(core), std::move(stream), std::move(slot),
                                                          std::move(peer));
  session->run(std::move(request), who);
}

}  // namespace rmc::server::detail
