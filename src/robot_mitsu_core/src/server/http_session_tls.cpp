// server/http_server.hpp - the HTTP connection over TLS (http_server_detail.hpp).
#include "http_server_detail.hpp"

namespace rmc::server::detail {

void startTlsHttp(std::shared_ptr<Core> core, tcp::socket socket, std::shared_ptr<ConnTracker::Slot> slot,
                  PeerInfo peer) {
  ssl::context& tls = *core->tls;  // set whenever TLS is enabled (HttpServer::start)
  std::make_shared<HttpSession<TlsStream>>(std::move(core), TlsStream(std::move(socket), tls), std::move(slot),
                                           std::move(peer))
      ->start();
}

}  // namespace rmc::server::detail
