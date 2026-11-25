// Shared helpers of the server tests: temp directories, a fake
// CommandHandler, a server fixture on an ephemeral loopback port, an async
// Beast HTTP / WebSocket client whose every wait is bounded, a raw POSIX
// socket client, and the audit-file reader.
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <boost/asio/connect.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/ssl.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/ssl.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/beast/websocket/ssl.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/server/audit.hpp"
#include "robot_mitsu_core/server/auth.hpp"
#include "robot_mitsu_core/server/command_handler.hpp"
#include "robot_mitsu_core/server/http_server.hpp"

namespace rmc::server::test {

namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
using tcp = net::ip::tcp;
using nlohmann::json;
using Ms = std::chrono::milliseconds;

inline double nowS() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

/// Poll `pred` every 5 ms for at most `ms`.
inline bool waitFor(const std::function<bool()>& pred, int ms) {
  const auto deadline = std::chrono::steady_clock::now() + Ms(ms);
  while (!pred()) {
    if (std::chrono::steady_clock::now() >= deadline) return pred();
    std::this_thread::sleep_for(Ms(5));
  }
  return true;
}

// ---- temp directory -------------------------------------------------------------------
class TempDir {
 public:
  TempDir() {
    std::string base = "/tmp";
    if (const char* t = std::getenv("TMPDIR"); t != nullptr && *t != '\0') base = t;
    std::string templ = base + "/rmc_server_test_XXXXXX";
    std::vector<char> buf(templ.begin(), templ.end());
    buf.push_back('\0');
    if (::mkdtemp(buf.data()) == nullptr) throw std::runtime_error("mkdtemp failed");
    path_ = buf.data();
  }
  ~TempDir() {
    const std::string cmd = "rm -rf '" + path_ + "'";
    if (std::system(cmd.c_str()) != 0) std::fprintf(stderr, "could not remove %s\n", path_.c_str());
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  const std::string& path() const { return path_; }
  std::string operator/(const std::string& name) const { return path_ + "/" + name; }

 private:
  std::string path_;
};

inline void writeFile(const std::string& path, const std::string& content) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << content;
}
inline std::string readFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}
inline void makeDir(const std::string& path) { ::mkdir(path.c_str(), 0755); }

/// Audit lines of a file, parsed.
inline std::vector<json> auditLines(const std::string& file) {
  std::vector<json> out;
  std::ifstream in(file);
  std::string line;
  while (std::getline(in, line)) {
    json j = json::parse(line, nullptr, false);
    out.push_back(j.is_discarded() ? json("<<unparsable>>") : j);
  }
  return out;
}

// ---- fake application -----------------------------------------------------------------
/// Commands: "echo" (data = args), "slow" (sleeps args.ms), "stop" (urgent),
/// "jog.stop", "fail" (refusal "bad_state"), "quiet" (ok, not audited),
/// "throw".
class FakeHandler : public CommandHandler {
 public:
  struct Exec {
    std::string cmd;
    uint64_t conn{0};
    double start_s{0};
    double end_s{0};
    double received_s{0};
    bool http{false};
    std::thread::id thread;
  };

  void onConnect(const ClientInfo& client) override {
    std::lock_guard<std::mutex> lock(mutex);
    connects.push_back(client);
  }
  void onDisconnect(const ClientInfo& client) override {
    std::lock_guard<std::mutex> lock(mutex);
    disconnects.push_back(client);
  }
  void onAuthEvent(const AuthEvent& event) override {
    std::lock_guard<std::mutex> lock(mutex);
    auth_events.push_back(event);
  }
  CommandReply handleCommand(const ClientInfo& client, const std::string& cmd, const json& args,
                             const CommandMeta& meta) override {
    Exec e;
    e.cmd = cmd;
    e.conn = client.conn_id;
    e.start_s = nowS();
    e.received_s = meta.received_s;
    e.http = meta.http;
    e.thread = std::this_thread::get_id();
    CommandReply reply;
    if (cmd == "echo") {
      reply.data = std::make_shared<json>(args);
    } else if (cmd == "slow") {
      const int ms = args.value("ms", 500);
      std::this_thread::sleep_for(Ms(std::min(ms, 5000)));
      reply.data = std::make_shared<json>(json{{"slept", ms}});
    } else if (cmd == "stop" || cmd == "jog.stop") {
      reply.data = std::make_shared<json>(json{{"stop_sent", true}, {"text", "stopped"}});
    } else if (cmd == "fail") {
      reply.ok = false;
      reply.error_code = "bad_state";
      reply.error_text = "not now";
    } else if (cmd == "quiet") {
      reply.audit = false;
    } else if (cmd == "throw") {
      throw std::runtime_error("boom");
    } else {
      reply.ok = false;
      reply.error_code = "unknown_command";
      reply.error_text = "no such command";
    }
    e.end_s = nowS();
    std::lock_guard<std::mutex> lock(mutex);
    executed.push_back(e);
    return reply;
  }

  std::vector<Exec> execs() {
    std::lock_guard<std::mutex> lock(mutex);
    return executed;
  }
  size_t disconnectCount() {
    std::lock_guard<std::mutex> lock(mutex);
    return disconnects.size();
  }
  size_t connectCount() {
    std::lock_guard<std::mutex> lock(mutex);
    return connects.size();
  }
  std::vector<AuthEvent> authEvents() {
    std::lock_guard<std::mutex> lock(mutex);
    return auth_events;
  }

  std::mutex mutex;
  std::vector<ClientInfo> connects;
  std::vector<ClientInfo> disconnects;
  std::vector<AuthEvent> auth_events;
  std::vector<Exec> executed;
};

// ---- server fixture -----------------------------------------------------------------------
/// web root:  index.html, app.js, js/mock/mock.js, vendor/lib.js, .hidden,
///            out_link.txt -> ../secret.txt (symlink out of the root)
/// mount:     /robot/meshes/ -> meshes/ (viewer), /api/motion_logs/ -> logs/ (viewer, attachment)
/// route:     /robot/urdf -> robot.urdf (viewer)
struct ServerEnv {
  TempDir dir;
  std::unique_ptr<UserDb> users;
  std::unique_ptr<SessionStore> sessions;
  std::unique_ptr<LoginRateLimiter> limiter;
  FakeHandler handler;
  std::unique_ptr<AuditLog> audit;
  std::unique_ptr<HttpServer> server;
  ServerConfig config;
  uint16_t port{0};

  ServerEnv() {
    const std::string web = dir / "web";
    makeDir(web);
    makeDir(web + "/js");
    makeDir(web + "/js/mock");
    makeDir(web + "/vendor");
    makeDir(dir / "meshes");
    makeDir(dir / "motion_logs");
    writeFile(web + "/index.html", "<!doctype html><title>t</title>");
    writeFile(web + "/app.js", "export const x = 1;\n");
    writeFile(web + "/js/mock/mock.js", "mock\n");
    writeFile(web + "/vendor/lib.js", "lib\n");
    writeFile(web + "/.hidden", "hidden\n");
    writeFile(dir / "secret.txt", "SECRET\n");
    if (::symlink((dir / "secret.txt").c_str(), (web + "/out_link.txt").c_str()) != 0) ADD_FAILURE() << "symlink";
    writeFile(dir / "meshes/link1.STL", "solid x\n");
    writeFile(dir / "motion_logs/motion_1_path.csv", "a,b\n1,2\n");
    writeFile(dir / "robot.urdf", "<robot name=\"r\"/>\n");

    config.port = 0;
    config.web_root = web;
    config.mounts.push_back({"/robot/meshes/", dir / "meshes", Role::Viewer, false});
    config.mounts.push_back({"/api/motion_logs/", dir / "motion_logs", Role::Viewer, true});
    config.file_routes.push_back({"/robot/urdf", dir / "robot.urdf", "application/xml", Role::Viewer});
    config.core_version = "0.1.0";
    config.ui_build = "build42";
    users = std::make_unique<UserDb>(dir / "cfg/users.json");
    audit = std::make_unique<AuditLog>(dir / "logs");
  }
  ~ServerEnv() {
    if (server) server->stop();
  }

  /// Create the accounts before start() (each costs one PBKDF2).
  void addUser(const std::string& name, const std::string& password, Role role) {
    const AuthStatus st = users->add(name, password, role);
    ASSERT_TRUE(st.ok) << st.text;
  }

  ServerStatus start(SessionConfig sc = {}, RateLimitConfig rc = {}) {
    (void)users->load();
    sessions = std::make_unique<SessionStore>(sc);
    limiter = std::make_unique<LoginRateLimiter>(rc);
    server = std::make_unique<HttpServer>(config, *users, *sessions, *limiter, handler, *audit);
    const ServerStatus st = server->start();
    port = server->port();
    return st;
  }

  std::string host() const { return "127.0.0.1:" + std::to_string(port); }
  std::string origin() const { return "http://" + host(); }

  std::vector<json> audits() const { return auditLines(audit->currentFile()); }
  /// Lines with this cmd (and, when given, this error code).
  std::vector<json> auditOf(const std::string& cmd, const std::string& error = "") const {
    std::vector<json> out;
    for (const json& j : audits())
      if (j.is_object() && j.value("cmd", "") == cmd && (error.empty() || j.value("error", "") == error))
        out.push_back(j);
    return out;
  }
  bool waitAudit(const std::string& cmd, const std::string& error = "", int ms = 3000) const {
    return waitFor([&] { return !auditOf(cmd, error).empty(); }, ms);
  }
};

// ---- HTTP client (async, every wait bounded) -----------------------------------------------
struct HttpResult {
  bool ok{false};  ///< a response was received
  int status{0};
  std::map<std::string, std::string> headers;  ///< lower-case names; repeated -> joined with "\n"
  std::string body;
  std::string error;
  std::string header(const std::string& name) const {
    const auto it = headers.find(name);
    return it == headers.end() ? "" : it->second;
  }
  json bodyJson() const { return json::parse(body, nullptr, false); }
};

inline std::string lower(std::string s) {
  for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

using Headers = std::vector<std::pair<std::string, std::string>>;

template <class Stream>
HttpResult exchange(net::io_context& ioc, Stream& stream, http::request<http::string_body>& req, int timeout_ms) {
  HttpResult result;
  beast::flat_buffer buffer;
  http::response_parser<http::string_body> parser;
  parser.body_limit(64 * 1024 * 1024);
  if (req.method() == http::verb::head) parser.skip(true);
  beast::get_lowest_layer(stream).expires_after(Ms(timeout_ms));
  http::async_write(stream, req, [&](beast::error_code ec, size_t) {
    if (ec) {
      result.error = "write: " + ec.message();
      return;
    }
    http::async_read(stream, buffer, parser, [&](beast::error_code rec, size_t) {
      if (rec) {
        result.error = "read: " + rec.message();
        return;
      }
      result.ok = true;
    });
  });
  ioc.restart();
  ioc.run();
  if (result.ok) {
    const auto& res = parser.get();
    result.status = static_cast<int>(res.result_int());
    for (const auto& f : res) {
      std::string& v = result.headers[lower(std::string(f.name_string()))];
      if (!v.empty()) v += "\n";
      v += std::string(f.value());
    }
    result.body = res.body();
  }
  return result;
}

inline http::request<http::string_body> makeRequest(http::verb method, const std::string& target,
                                                    const std::string& host, const Headers& headers,
                                                    const std::string& body) {
  http::request<http::string_body> req(method, target, 11);
  if (!host.empty()) req.set(http::field::host, host);
  for (const auto& h : headers) req.insert(h.first, h.second);
  if (method == http::verb::post || !body.empty()) {
    req.body() = body;
    req.prepare_payload();
  }
  return req;
}

/// One request on a fresh plain connection.
inline HttpResult httpRequest(uint16_t port, http::verb method, const std::string& target, const Headers& headers = {},
                              const std::string& body = "", const std::string& host_override = "",
                              int timeout_ms = 5000) {
  net::io_context ioc;
  beast::tcp_stream stream(ioc);
  HttpResult result;
  stream.expires_after(Ms(timeout_ms));
  bool connected = false;
  stream.async_connect(tcp::endpoint(net::ip::make_address("127.0.0.1"), port), [&](beast::error_code ec) {
    connected = !ec;
    if (ec) result.error = "connect: " + ec.message();
  });
  ioc.run();
  if (!connected) return result;
  const std::string host = host_override.empty() ? "127.0.0.1:" + std::to_string(port) : host_override;
  auto req = makeRequest(method, target, host, headers, body);
  return exchange(ioc, stream, req, timeout_ms);
}

inline HttpResult httpGet(uint16_t port, const std::string& target, const Headers& headers = {}) {
  return httpRequest(port, http::verb::get, target, headers);
}

/// JSON POST with Origin of the server (unless headers carry their own).
inline HttpResult httpPost(uint16_t port, const std::string& target, const std::string& body,
                           const Headers& headers = {}, bool with_origin = true) {
  Headers h = headers;
  bool has_ct = false, has_origin = false;
  for (const auto& kv : h) {
    if (lower(kv.first) == "content-type") has_ct = true;
    if (lower(kv.first) == "origin") has_origin = true;
  }
  if (!has_ct) h.push_back({"Content-Type", "application/json"});
  if (with_origin && !has_origin) h.push_back({"Origin", "http://127.0.0.1:" + std::to_string(port)});
  return httpRequest(port, http::verb::post, target, h, body);
}

/// "rmc_session=<token>" from a Set-Cookie header.
inline std::string cookieOf(const HttpResult& r) {
  const std::string sc = r.header("set-cookie");
  return sc.substr(0, sc.find(';'));
}

// ---- raw socket client --------------------------------------------------------------------
class RawSocket {
 public:
  explicit RawSocket(uint16_t port, int rcvbuf = 0) {
    fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (rcvbuf > 0) ::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof rcvbuf);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    connected_ = ::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) == 0;
  }
  ~RawSocket() {
    if (fd_ >= 0) ::close(fd_);
  }
  RawSocket(const RawSocket&) = delete;
  RawSocket& operator=(const RawSocket&) = delete;
  bool connected() const { return connected_; }
  int fd() const { return fd_; }
  bool send(const std::string& data) {
    size_t done = 0;
    while (done < data.size()) {
      const ssize_t n = ::send(fd_, data.data() + done, data.size() - done, MSG_NOSIGNAL);
      if (n <= 0) return false;
      done += static_cast<size_t>(n);
    }
    return true;
  }
  /// Read until the peer closes or `ms` passed. closed: the peer closed (EOF / reset).
  std::string recvAll(int ms, bool* closed) {
    std::string out;
    *closed = false;
    const auto deadline = std::chrono::steady_clock::now() + Ms(ms);
    for (;;) {
      const auto left = std::chrono::duration_cast<Ms>(deadline - std::chrono::steady_clock::now()).count();
      if (left <= 0) return out;
      timeval tv{};
      tv.tv_sec = left / 1000;
      tv.tv_usec = static_cast<suseconds_t>((left % 1000) * 1000);
      ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
      char buf[8192];
      const ssize_t n = ::recv(fd_, buf, sizeof buf, 0);
      if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
        *closed = true;
        return out;
      }
      if (n > 0) out.append(buf, static_cast<size_t>(n));
    }
  }

 private:
  int fd_{-1};
  bool connected_{false};
};

// ---- WebSocket client (plain or TLS) --------------------------------------------------------
template <class Next>
class BasicWsClient {
 public:
  using Ws = websocket::stream<Next>;

  BasicWsClient() : ws_(ioc_) {}
  explicit BasicWsClient(net::ssl::context& ctx) : ws_(ioc_, ctx) {}

  struct Options {
    std::string host;      ///< "" = 127.0.0.1:port
    std::string origin;    ///< "" = http(s)://127.0.0.1:port ; "-" = none
    std::string cookie;
    Headers extra;
    int rcvbuf{0};         ///< small receive buffer (slow reader)
  };

  /// Upgrade; true = 101. `status` gets the HTTP status of a refusal.
  bool connect(uint16_t port, const Options& o, int* status = nullptr, int timeout_ms = 5000) {
    auto& lowest = beast::get_lowest_layer(ws_);
    const std::string host = o.host.empty() ? "127.0.0.1:" + std::to_string(port) : o.host;
    constexpr bool tls = !std::is_same_v<Next, beast::tcp_stream>;
    const std::string origin =
        o.origin.empty() ? std::string(tls ? "https://" : "http://") + "127.0.0.1:" + std::to_string(port) : o.origin;
    bool ok = false;
    bool done = false;
    lowest.expires_after(Ms(timeout_ms));
    lowest.socket().open(tcp::v4());
    if (o.rcvbuf > 0) lowest.socket().set_option(net::socket_base::receive_buffer_size(o.rcvbuf));
    lowest.async_connect(tcp::endpoint(net::ip::make_address("127.0.0.1"), port), [&](beast::error_code ec) {
      if (ec) {
        done = true;
        return;
      }
      auto handshake = [&] {
        ws_.set_option(websocket::stream_base::decorator([o, origin](websocket::request_type& req) {
          if (origin != "-") req.set(http::field::origin, origin);
          if (!o.cookie.empty()) req.set(http::field::cookie, o.cookie);
          for (const auto& h : o.extra) req.insert(h.first, h.second);
        }));
        ws_.async_handshake(response_, host, "/ws", [&](beast::error_code hec) {
          done = true;
          ok = !hec;
        });
      };
      if constexpr (tls) {
        ws_.next_layer().async_handshake(net::ssl::stream_base::client, [&, handshake](beast::error_code tec) {
          if (tec) {
            done = true;
            return;
          }
          handshake();
        });
      } else {
        handshake();
      }
    });
    ioc_.restart();
    ioc_.run_for(Ms(timeout_ms + 500));
    if (status) *status = static_cast<int>(response_.result_int());
    if (ok) lowest.expires_never();
    (void)done;
    return ok;
  }

  const websocket::response_type& response() const { return response_; }

  bool send(const std::string& text, bool binary = false, int timeout_ms = 3000) {
    bool done = false, ok = false;
    ws_.binary(binary);
    ws_.async_write(net::buffer(text), [&](beast::error_code ec, size_t) {
      done = true;
      ok = !ec;
    });
    runUntil([&] { return done; }, timeout_ms);
    return ok;
  }
  bool sendJson(const json& j) { return send(j.dump()); }

  /// Next frame, or nullopt after `timeout_ms` (the read stays pending) or
  /// when the connection is closed (closed() then true).
  std::optional<std::string> read(int timeout_ms = 3000) {
    if (closed_) return std::nullopt;
    if (!reading_) {
      reading_ = true;
      have_ = false;
      ws_.async_read(buffer_, [this](beast::error_code ec, size_t) {
        reading_ = false;
        if (ec) {
          closed_ = true;
          close_ec_ = ec;
          return;
        }
        have_ = true;
      });
    }
    runUntil([&] { return have_ || closed_; }, timeout_ms);
    if (!have_) return std::nullopt;
    have_ = false;
    std::string out = beast::buffers_to_string(buffer_.data());
    buffer_.consume(buffer_.size());
    return out;
  }

  /// Next frame that is a reply with this id (state / event frames are
  /// collected in `others`).
  std::optional<json> reply(const json& id, int timeout_ms = 3000) {
    const auto deadline = std::chrono::steady_clock::now() + Ms(timeout_ms);
    for (;;) {
      const auto left = std::chrono::duration_cast<Ms>(deadline - std::chrono::steady_clock::now()).count();
      if (left <= 0) return std::nullopt;
      auto frame = read(static_cast<int>(left));
      if (!frame) return std::nullopt;
      json j = json::parse(*frame, nullptr, false);
      if (j.is_object() && j.value("type", "") == "reply" && j["id"] == id) return j;
      others.push_back(*frame);
    }
  }

  std::optional<json> command(const json& id, const std::string& cmd, const json& args = json::object(),
                              int timeout_ms = 3000) {
    if (!sendJson({{"id", id}, {"cmd", cmd}, {"args", args}})) return std::nullopt;
    return reply(id, timeout_ms);
  }

  /// Wait until the server closed the connection; its close reason.
  bool waitClosed(int timeout_ms = 3000) {
    const auto deadline = std::chrono::steady_clock::now() + Ms(timeout_ms);
    while (!closed_) {
      const auto left = std::chrono::duration_cast<Ms>(deadline - std::chrono::steady_clock::now()).count();
      if (left <= 0) return false;
      (void)read(static_cast<int>(left));
    }
    return true;
  }
  bool closed() const { return closed_; }
  websocket::close_reason closeReason() const { return ws_.reason(); }
  std::string closeText() const { return std::string(ws_.reason().reason.data(), ws_.reason().reason.size()); }
  beast::error_code closeError() const { return close_ec_; }

  void closeNow() {
    beast::error_code ec;
    beast::get_lowest_layer(ws_).socket().close(ec);
  }

  Ws& ws() { return ws_; }
  std::vector<std::string> others;

 private:
  bool runUntil(const std::function<bool()>& pred, int timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + Ms(timeout_ms);
    while (!pred()) {
      if (std::chrono::steady_clock::now() >= deadline) return false;
      if (ioc_.stopped()) ioc_.restart();
      if (ioc_.run_one_until(deadline) == 0 && ioc_.stopped() && !pred()) {
        // nothing pending at all
        return pred();
      }
    }
    return true;
  }

  net::io_context ioc_;
  Ws ws_;
  websocket::response_type response_;
  beast::flat_buffer buffer_;
  bool reading_{false};
  bool have_{false};
  bool closed_{false};
  beast::error_code close_ec_;
};

using WsClient = BasicWsClient<beast::tcp_stream>;
using WssClient = BasicWsClient<beast::ssl_stream<beast::tcp_stream>>;

}  // namespace rmc::server::test
