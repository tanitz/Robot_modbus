// server/http_server.hpp - HttpServer: listen, accept, stop. The connections themselves are in
// http_session_*.cpp / ws_session_*.cpp; THREADS and the rest of the design: http_server_detail.hpp.
#include "robot_mitsu_core/server/http_server.hpp"

#include "http_server_detail.hpp"

namespace rmc::server {

using namespace detail;

// =============================================================================================
// HttpServer
// =============================================================================================
struct HttpServer::Impl {
  Impl(ServerConfig c, UserDb& u, SessionStore& s, LoginRateLimiter& l, CommandHandler& h, AuditLog& a)
      : config(std::move(c)),
        users(u),
        sessions(s),
        limiter(l),
        handler(h),
        audit(a),
        hub(config.hub),
        ioc(std::max(1, config.threads)),
        acceptor(net::make_strand(ioc)),
        retry_timer(acceptor.get_executor()),
        sweep_timer(ioc) {}

  ServerConfig config;
  UserDb& users;
  SessionStore& sessions;
  LoginRateLimiter& limiter;
  CommandHandler& handler;
  AuditLog& audit;
  WsHub hub;  // declared before the io_context: connections die with the io_context, the hub after them

  std::mutex mutex;
  bool started{false};
  bool stopped{false};
  std::atomic<bool> running{false};
  std::atomic<uint16_t> port{0};

  std::shared_ptr<Core> core;
  net::io_context ioc;
  tcp::acceptor acceptor;
  net::steady_timer retry_timer;
  net::steady_timer sweep_timer;
  std::vector<std::thread> io_threads;

  ServerStatus fail(const std::string& text) { return ServerStatus{false, text}; }

  ServerStatus setUpTls(Core& c) {
    if (config.tls.cert_file.empty() || config.tls.key_file.empty())
      return fail("TLS is enabled but server.tls_cert / server.tls_key are not set");
    c.tls.emplace(ssl::context::tls_server);
    ssl::context& ctx = *c.tls;
    boost::system::error_code ec;
    ctx.set_options(ssl::context::default_workarounds | ssl::context::no_sslv2 | ssl::context::no_sslv3 |
                        ssl::context::no_tlsv1 | ssl::context::no_tlsv1_1 | ssl::context::no_compression |
                        ssl::context::single_dh_use,
                    ec);
    if (ec) return fail("TLS options: " + ec.message());
    SSL_CTX* native = ctx.native_handle();
    if (SSL_CTX_set_min_proto_version(native, TLS1_2_VERSION) != 1) return fail("TLS: can not require TLS 1.2");
    SSL_CTX_set_options(native, SSL_OP_CIPHER_SERVER_PREFERENCE | SSL_OP_NO_RENEGOTIATION | SSL_OP_NO_COMPRESSION);
    // TLS 1.2: forward secrecy and AEAD only (TLS 1.3 suites are not affected by this list)
    if (SSL_CTX_set_cipher_list(native, "ECDHE+AESGCM:ECDHE+CHACHA20:DHE+AESGCM") != 1)
      return fail("TLS: no usable cipher suite");
    ctx.use_certificate_chain_file(config.tls.cert_file, ec);
    if (ec) return fail("TLS certificate " + config.tls.cert_file + ": " + ec.message());
    ctx.use_private_key_file(config.tls.key_file, ssl::context::pem, ec);
    if (ec) return fail("TLS private key " + config.tls.key_file + ": " + ec.message());
    if (SSL_CTX_check_private_key(native) != 1)
      return fail("TLS: the private key " + config.tls.key_file + " does not belong to the certificate");
    return ServerStatus{};
  }

  void accept() {
    acceptor.async_accept(net::make_strand(ioc), [this](boost::system::error_code ec, tcp::socket socket) {
      if (!acceptor.is_open() || core->stopping.load()) return;
      if (ec) {
        if (ec == net::error::operation_aborted) return;
        // out of descriptors and the like: do not spin
        logLine("accept: " + ec.message());
        retry_timer.expires_after(std::chrono::milliseconds(100));
        retry_timer.async_wait([this](boost::system::error_code wait_ec) {
          if (!wait_ec && acceptor.is_open()) accept();
        });
        return;
      }
      onSocket(std::move(socket));
      accept();
    });
  }

  void onSocket(tcp::socket socket) {
    boost::system::error_code ec;
    const tcp::endpoint remote = socket.remote_endpoint(ec);
    if (ec) return;
    const tcp::endpoint local = socket.local_endpoint(ec);
    if (ec) return;
    PeerInfo peer;
    peer.ip = addressText(remote.address());
    peer.addr = endpointText(peer.ip, remote.port());
    peer.local_ip = addressText(local.address());
    peer.loopback = isLoopbackAddress(peer.ip);

    auto slot = core->tracker.acquire(core->config, peer.ip, peer.loopback);
    if (!slot) return;  // over a connection limit: closed right after accept()
    socket.set_option(tcp::no_delay(true), ec);

    if (core->tls) {
      startTlsHttp(core, std::move(socket), std::move(slot), std::move(peer));
    } else {
      startPlainHttp(core, std::move(socket), std::move(slot), std::move(peer));
    }
  }

  void armSweep() {
    sweep_timer.expires_after(std::chrono::seconds(1));
    sweep_timer.async_wait([this](boost::system::error_code ec) {
      if (ec || core->stopping.load()) return;
      core->http_dedupe.sweep(core->audit);
      core->applyCredentialChanges();  // one stat() of the users file per second
      armSweep();
    });
  }
};

HttpServer::HttpServer(ServerConfig config, UserDb& users, SessionStore& sessions, LoginRateLimiter& limiter,
                       CommandHandler& handler, AuditLog& audit)
    : impl_(new Impl(std::move(config), users, sessions, limiter, handler, audit)) {}

HttpServer::~HttpServer() {
  stop();
  // Members of Impl go in reverse order: the io_context (and with it every
  // connection still parked in a handler) before the hub and the core.
}

ServerStatus HttpServer::start() {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.started) return s.fail("the server was already started");

  ServerConfig& c = s.config;
  // ---- limits that make no sense ----
  if (c.reserved_loopback_connections >= c.max_http_connections)
    return s.fail("server: reserved_loopback_connections must be smaller than max_http_connections");
  if (c.hub.reserved_loopback >= c.hub.max_clients)
    return s.fail("server: the reserved loopback WebSocket slots must be fewer than max_clients");
  if (c.hub.max_per_user < 1 || c.hub.max_queue_frames < 1 || c.hub.max_queue_bytes < 1)
    return s.fail("server: WebSocket limits must be at least 1");
  if (c.max_header_bytes < 256 || c.max_body_bytes < 16 || c.max_ws_message_bytes < 16)
    return s.fail("server: request size limits are too small");
  if (c.max_header_bytes > (1u << 20) || c.max_body_bytes > (16u << 20) || c.max_ws_message_bytes > (16u << 20))
    return s.fail("server: request size limits are too large");
  if (c.header_timeout_ms < 1 || c.body_timeout_ms < 1 || c.tls_handshake_timeout_ms < 1 ||
      c.keepalive_idle_ms < 1 || c.write_timeout_ms < 1 || c.ws_close_grace_ms < 1)
    return s.fail("server: time-outs must be positive");
  if (c.max_connections_per_ip < 1) return s.fail("server: max_connections_per_ip must be at least 1");
  c.threads = std::max(1, c.threads);
  c.command_threads = std::max(2, c.command_threads);  // "at least 2"
  for (const StaticMount& mount : c.mounts)
    if (mount.url_prefix.size() < 2 || mount.url_prefix.front() != '/' || mount.url_prefix.back() != '/')
      return s.fail("server: mount prefix '" + mount.url_prefix + "' must start and end with '/'");

  // ---- LISTEN RULE ----
  boost::system::error_code ec;
  const net::ip::address address = net::ip::make_address(c.bind_address, ec);
  if (ec) return s.fail("server: listen address '" + c.bind_address + "' is not an IP address");
  const bool loopback_only = isLoopbackListenAddress(c.bind_address);
  if (!loopback_only) {
    if (s.users.count() == 0)
      return s.fail("refusing to listen on " + c.bind_address + ": no enabled account in " + s.users.path() +
                    " (create one with robot_mitsu_passwd, or listen on 127.0.0.1)");
    if (!c.tls.enabled && !c.allow_insecure_remote)
      return s.fail("refusing to listen on " + c.bind_address +
                    " without TLS: passwords and session cookies would cross the network in clear text "
                    "(configure server.tls, or set server.allow_insecure_remote)");
    if (c.local_role != Role::None)
      logLine("WARNING: listening on " + c.bind_address + " with local_role '" + roleName(c.local_role) +
              "' - behind a reverse proxy, an SSH forward or a container port map every client is a loopback "
              "client; use local_role none there");
    if (!c.tls.enabled) logLine("WARNING: listening on " + c.bind_address + " WITHOUT TLS (allow_insecure_remote)");
  }

  // ---- web root ----
  char real[PATH_MAX];
  struct stat st {};
  if (c.web_root.empty() || ::realpath(c.web_root.c_str(), real) == nullptr || ::stat(real, &st) != 0 ||
      !S_ISDIR(st.st_mode))
    return s.fail("server: web_root '" + c.web_root + "' is not a directory");

  auto core = std::make_shared<Core>(c, s.users, s.sessions, s.limiter, s.handler, s.audit, s.hub, s.ioc);
  core->web_root_real = real;
  if (c.tls.enabled) {
    const ServerStatus tls = s.setUpTls(*core);
    if (!tls.ok) return tls;
  }

  // ---- bind ----
  const tcp::endpoint endpoint(address, c.port);
  s.acceptor.open(endpoint.protocol(), ec);
  if (ec) return s.fail("server: socket: " + ec.message());
  s.acceptor.set_option(net::socket_base::reuse_address(true), ec);
  s.acceptor.bind(endpoint, ec);
  if (ec) {
    const std::string text = "server: can not listen on " + endpointText(c.bind_address, c.port) + ": " + ec.message();
    boost::system::error_code ignored;
    s.acceptor.close(ignored);
    return s.fail(text);
  }
  s.acceptor.listen(net::socket_base::max_listen_connections, ec);
  if (ec) {
    const std::string text = "server: listen: " + ec.message();
    boost::system::error_code ignored;
    s.acceptor.close(ignored);
    return s.fail(text);
  }
  core->port = s.acceptor.local_endpoint(ec).port();
  s.port.store(core->port);

  // ---- threads ----
  s.core = core;
  core->pool.start(c.command_threads, "rmc-cmd");
  core->urgent.start(1, "rmc-urgent");
  core->auth.start(1, "rmc-auth");
  s.accept();
  s.armSweep();
  for (int i = 0; i < c.threads; ++i) {
    s.io_threads.emplace_back([&s] {
      for (;;) {
        try {
          s.ioc.run();
          return;
        } catch (const std::exception& e) {
          logLine(std::string("I/O thread: ") + e.what());  // keep serving
        } catch (...) {
          logLine("I/O thread: unknown exception");
        }
      }
    });
    ::pthread_setname_np(s.io_threads.back().native_handle(), "rmc-io");
  }
  s.started = true;
  s.running.store(true);
  return ServerStatus{};
}

void HttpServer::stop() {
  Impl& s = *impl_;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (!s.started || s.stopped) return;
    s.stopped = true;
  }
  s.running.store(false);
  Core& core = *s.core;
  core.stopping.store(true);

  // 1. no new connections
  net::post(s.acceptor.get_executor(), [&s] {
    boost::system::error_code ec;
    s.acceptor.close(ec);
    s.retry_timer.cancel();
  });
  // 2. close what is open (WebSockets with close code 1001) and give the
  //    close frames a moment to leave
  for (const auto& conn : core.liveConns()) conn->shutdownNow();
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(std::min(2000, core.config.ws_close_grace_ms + 200));
  while (std::chrono::steady_clock::now() < deadline) {
    if (core.liveConns().empty()) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  // 3. the lanes: pending logins and ordinary commands are dropped (their
  //    clients are gone); urgent commands still waiting are carried out
  core.auth.stop(false);
  core.pool.stop(false);
  core.urgent.stop(true);
  // 4. the I/O threads
  s.ioc.stop();
  for (std::thread& t : s.io_threads)
    if (t.joinable()) t.join();
  s.io_threads.clear();
  // 5. exactly one onDisconnect per onConnect, also for a connection whose
  //    close did not complete in time
  for (const auto& conn : core.liveConns()) conn->afterIoStopped();
  core.http_dedupe.flush(core.audit);
}

bool HttpServer::running() const { return impl_->running.load(); }

uint16_t HttpServer::port() const { return impl_->port.load(); }

WsHub& HttpServer::hub() { return impl_->hub; }

Broadcaster& HttpServer::broadcaster() { return impl_->hub; }

bool HttpServer::postUrgent(std::function<void()> task) {
  Impl& s = *impl_;
  std::shared_ptr<Core> core;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (!s.started || s.stopped) return false;
    core = s.core;
  }
  return core->urgent.post(std::move(task));
}

}  // namespace rmc::server
