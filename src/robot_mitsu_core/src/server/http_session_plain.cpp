// server/http_server.hpp - the HTTP connection over a plain TCP stream (http_server_detail.hpp).
#include "http_server_detail.hpp"

namespace rmc::server::detail {

void startPlainHttp(std::shared_ptr<Core> core, tcp::socket socket, std::shared_ptr<ConnTracker::Slot> slot,
                    PeerInfo peer) {
  std::make_shared<HttpSession<PlainStream>>(std::move(core), PlainStream(std::move(socket)), std::move(slot),
                                             std::move(peer))
      ->start();
}

}  // namespace rmc::server::detail
