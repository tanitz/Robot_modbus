// robot_mitsu_core/server/http_server.hpp
//
// HttpServer - Boost.Beast HTTP(S) + WebSocket server (ARCHITECTURE 6,
// docs/API.md sections 1-3).
//
// ROUTES
//   GET  /api/version            public   {"api":"1.0","core":"0.1.0","ui":"<build id>","sim":bool,"tls":bool}
//   GET  /api/session            public   who am I (never 401: role "none" when not logged in)
//   POST /api/login              public   {"user","password"} -> Set-Cookie
//   POST /api/logout             session  clears the cookie, revokes the session, closes its WebSockets
//   POST /api/stop               viewer   body {} : the command "stop" without a WebSocket (urgent lane)
//   GET  /ws                     WebSocket upgrade (see checks below)
//   GET  <file routes>           one URL -> one file (e.g. /robot/urdf), min role per route
//   GET  <mounts>                URL prefix -> directory (e.g. /robot/meshes/, /api/motion_logs/), min role per mount
//   GET  /...                    static files from web_root (public; "/" -> index.html)
//   anything else                404; a method other than GET / HEAD / POST -> 405 (OPTIONS too: there is no CORS)
//   The core never serves web_root/js/mock/* (404): the UI's mock backend is
//   for development servers only (docs/WEB.md 7).
//
// EVERY REQUEST, BEFORE ROUTING (in this order)
//   1. HTTP/1.1 with a Host header, header block <= max_header_bytes within
//      header_timeout_ms                        else 400 / 431 / close
//   2. hostAllowed(Host, local address of the connection, port, tls,
//      hostnames_csv)                           else 421   (DNS rebinding, static_files.hpp)
//
// IDENTITY of a request / WebSocket (in this order):
//   1. a valid session cookie -> that account and role;
//   2. else a LOOPBACK peer and local_role != none -> user "local", role = local_role;
//   3. else                   -> role none.
//   "Loopback" is decided from the TCP PEER ADDRESS ONLY (127.0.0.0/8, ::1).
//   Forwarded / X-Forwarded-For / X-Real-IP are NEVER used to grant anything;
//   on the contrary: a request that carries one of them, or Via
//   (hasProxyHeader), came through a proxy and is treated as NOT loopback.
//   A reverse proxy, an SSH -L forward or a container port map in front of
//   the core makes every remote client a loopback peer: such a set-up must
//   run with local_role none (start() logs a warning when the listen address
//   is not loopback and local_role is not none).
//   (final round, SEC-6) SEVERAL session cookies in one request (cookies
//   are not isolated by port: another web service on the same host can plant
//   an "rmc_session" with a more specific Path, which a browser sends first):
//   every one is looked at, in every Cookie header; values that are no live
//   session are ignored; if they name MORE THAN ONE live session - or more
//   than 8 are sent - none is accepted (rule 2 / 3 applies). The first cookie
//   never simply wins. With TLS the cookie has the __Host- prefix, which
//   stops such planting from a plain-HTTP service: use TLS for remote access.
//   (final round, SEC-4) ON THE PANEL THE MINIMUM ROLE IS local_role: rule 2
//   gives every loopback client - a logged-out browser, one with a stale
//   cookie, any local process or Unix user - local_role without a
//   credential. With the default local_role operator a viewer account that
//   logs in on the panel has FEWER rights than nobody, and viewer / operator
//   separation does not exist there. Where operators must log in on the
//   panel, set server.local_role to viewer (or none).
// Routes with a minimum role answer 401 (role none) or 403 (role too low).
//
// WEBSOCKET UPGRADE CHECKS (all must pass, else the HTTP status given):
//   * role >= viewer                                   401
//   * originAllowed(Origin, ...)                       403
//   * WsHub::add() == Ok (SLOT POLICY, ws_hub.hpp)     503
// permessage-deflate is not offered. Server -> client ping every 10 s; no
// pong / traffic for 30 s closes the socket. The server checks
// SessionStore::alive(session_id) before every command and every 5 s: a
// session that expired or was revoked closes its WebSockets with code 1008
// and the reason string "session_expired" / "logged_out" / "account_changed".
//
// HTTP RULES
//   * POST: Content-Type application/json, body <= max_body_bytes (413)
//     within body_timeout_ms, and the Origin check (403).
//   * Time-outs: header_timeout_ms, body_timeout_ms, tls_handshake_timeout_ms,
//     keepalive_idle_ms (idle keep-alive connection), write_timeout_ms (an
//     HTTP response or a WebSocket control frame that cannot be written).
//   * Connection limits (plain HTTP and WebSocket together):
//     max_http_connections in total, of which reserved_loopback_connections
//     can only be used by loopback peers; max_connections_per_ip per remote
//     address (IPv6: per /64; loopback exempt). Beyond a limit the socket is
//     closed right after accept().
//   * Headers on EVERY response:
//       X-Content-Type-Options: nosniff
//       X-Frame-Options: DENY
//       Referrer-Policy: no-referrer
//       Cross-Origin-Opener-Policy: same-origin
//       Cross-Origin-Resource-Policy: same-origin
//     and, on every response sent over TLS (final round, SEC-5):
//       Strict-Transport-Security: max-age=31536000
//     (no includeSubDomains. Browsers apply HSTS per HOST NAME, on every
//     port, and ignore it for IP-address URLs: once a browser saw it, plain
//     http:// services under the same host name are no longer reachable from
//     that browser.)
//     No Access-Control-Allow-* header is ever sent.
//   * Content-Security-Policy on .html (H = the validated Host header value):
//       default-src 'self'; img-src 'self' data: blob:;
//       style-src 'self' 'unsafe-inline'; connect-src 'self' ws://H wss://H;
//       worker-src 'self' blob:; object-src 'none'; base-uri 'none';
//       form-action 'self'; frame-ancestors 'none'
//   * Caching: everything under web_root except vendor/ is sent with
//     Cache-Control: no-cache and an ETag (etagFor(size, mtime)); a matching
//     If-None-Match is answered 304. web_root/vendor/* (pinned files): max-age=86400.
//     /api/* and mounts: Cache-Control: no-store.
//   * HEAD is supported; Range is not.
//   * Cookie: <name>=<token>; HttpOnly; SameSite=Strict; Path=/;
//     Max-Age=<SessionConfig::ttl_s>; name "rmc_session" without TLS,
//     "__Host-rmc_session" plus Secure with TLS.
//   * TLS: minimum protocol version TLS 1.2, server cipher preference, no
//     compression, no renegotiation.
//
// LOGIN (POST /api/login). The password check (PBKDF2, some 100 ms) never
// runs on an I/O thread: there is ONE auth worker thread with a queue of
// login_queue (8) requests; more -> 429 rate_limited, Retry-After: 1. Order:
// LoginRateLimiter::retryAfter -> (final round) wait LoginRateLimiter::delayMs
// on a timer of the connection, at most 10 s, when the source network or
// the panel is throttled -> queue -> lockedFor -> UserDb::verify -> on success
// revoke the session of a still valid cookie that came with the request,
// SessionStore::create, Set-Cookie. Every outcome is audited (cmd
// "http.login") and reported with CommandHandler::onAuthEvent.
//
// LISTEN RULE (binding): start() REFUSES to listen
//   * on a non-loopback address (isLoopbackListenAddress() false - wildcards
//     and host names count as non-loopback) unless the user database holds
//     at least one enabled account;
//   * on a non-loopback address WITHOUT TLS unless allow_insecure_remote is
//     set (passwords and cookies would cross the network in clear text).
//
// THREADING: start() spawns `threads` I/O threads running one io_context
// (socket reads / writes, parsing, static files), `command_threads` pool
// threads, the urgent lane (1 thread) and the auth worker (1 thread) - see
// command_handler.hpp THREADING OF COMMANDS. stop() closes the acceptor and
// all connections and joins. Both are callable from any thread, once each.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "robot_mitsu_core/server/audit.hpp"
#include "robot_mitsu_core/server/auth.hpp"
#include "robot_mitsu_core/server/command_handler.hpp"
#include "robot_mitsu_core/server/ws_hub.hpp"

namespace rmc::server {

struct TlsConfig {
  bool enabled{false};
  std::string cert_file;  ///< PEM certificate chain
  std::string key_file;   ///< PEM private key
};

/// URL prefix -> directory, e.g. {"/robot/meshes/", "<description>/meshes", Viewer}.
struct StaticMount {
  std::string url_prefix;  ///< starts and ends with '/'
  std::string dir;
  Role min_role{Role::Viewer};
  bool attachment{false};  ///< add Content-Disposition: attachment (log downloads)
};

/// One URL -> one file, e.g. {"/robot/urdf", "<description>/urdf/robot.urdf", "application/xml", Viewer}.
struct FileRoute {
  std::string url;
  std::string file;
  std::string content_type;  ///< "" = by extension
  Role min_role{Role::Viewer};
};

struct ServerConfig {
  std::string bind_address{"127.0.0.1"};
  uint16_t port{8080};       ///< 0 = pick a free port (tests); see HttpServer::port()
  TlsConfig tls;
  bool allow_insecure_remote{false};  ///< LISTEN RULE: allow a non-loopback listen without TLS
  std::string web_root;      ///< directory of index.html
  std::vector<StaticMount> mounts;
  std::vector<FileRoute> file_routes;
  /// Role of loopback clients without a session. Role::None = loopback peers
  /// must log in like everyone else.
  Role local_role{Role::Operator};
  std::string hostnames_csv;        ///< DNS names this server may be addressed by (Host allow-list)
  std::string extra_origins_csv;    ///< additional allowed Origin values

  // ---- threads (command_handler.hpp THREADING OF COMMANDS) ----
  int threads{2};                   ///< I/O threads
  int command_threads{4};           ///< command pool, at least 2
  std::vector<std::string> urgent_cmds{"stop", "jog.stop"};  ///< executed on the urgent lane
  int login_queue{8};               ///< pending logins on the auth worker; more -> 429

  // ---- limits ----
  size_t max_header_bytes{8192};
  size_t max_body_bytes{4096};
  size_t max_ws_message_bytes{65536};
  int header_timeout_ms{5000};
  int body_timeout_ms{5000};
  int tls_handshake_timeout_ms{5000};
  int keepalive_idle_ms{15000};
  int write_timeout_ms{10000};
  size_t max_http_connections{64};
  size_t reserved_loopback_connections{8};
  size_t max_connections_per_ip{8};
  double cmd_rate_per_s{50.0};      ///< per WebSocket: token bucket refill
  int cmd_burst{100};               ///< ... and size
  HubLimits hub;

  /// Echoed by GET /api/version.
  std::string core_version{"0.0.0"};
  std::string ui_build;             ///< build id of web_root (app/ computes it); also in `hello`
  bool sim{false};                  ///< the CONFIGURED mode (sim.enabled)

  // ---- (added by the server implementer) WebSocket timing; the defaults are
  // the values of the header text above. Tests shorten them. ----
  int ws_ping_interval_ms{10000};   ///< server -> client ping period
  int ws_idle_timeout_ms{30000};    ///< no frame / pong for this long closes the socket
  int ws_session_check_ms{5000};    ///< period of the SessionStore::alive / account check per WebSocket
  int ws_close_grace_ms{1000};      ///< time a closing handshake may take before the TCP connection is dropped
};

struct ServerStatus {
  bool ok{true};
  std::string text;
};

class HttpServer {
 public:
  /// All references must outlive the server.
  HttpServer(ServerConfig config, UserDb& users, SessionStore& sessions, LoginRateLimiter& limiter,
             CommandHandler& handler, AuditLog& audit);
  ~HttpServer();
  HttpServer(const HttpServer&) = delete;
  HttpServer& operator=(const HttpServer&) = delete;

  /// Bind, listen, start the threads. Errors (ok == false, nothing running):
  /// the LISTEN RULE, address in use, TLS files unreadable, web_root missing,
  /// a limit that makes no sense (reserved slots >= total).
  ServerStatus start();
  void stop();
  bool running() const;
  /// The bound port (useful with port 0).
  uint16_t port() const;

  /// The hub; valid for the life of the server object (also before start()).
  WsHub& hub();
  Broadcaster& broadcaster();

  /// (added by the server implementer) Run `task` on the URGENT LANE, after
  /// the urgent commands already waiting there. For app/: "the jog stop of a
  /// closed connection" (core_app.hpp, onDisconnect) - onDisconnect itself
  /// runs on an I/O thread and must not block. Thread-safe. false = the
  /// server is not running (the task was not taken). An exception thrown by
  /// the task is caught and reported on stderr.
  bool postUrgent(std::function<void()> task);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::server
