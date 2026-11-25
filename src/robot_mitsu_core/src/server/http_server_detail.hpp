// server/http_server_detail.hpp - PRIVATE header of the server module (not installed, not
// part of any contract): what the translation units of http_server.hpp share. The server is
// split into several units because one unit with Beast for both stream types needed ~5 GB
// of RAM and many minutes to compile (OPEN_ISSUES SV2):
//   http_server.cpp         HttpServer (listen, accept, stop) - no Beast session code
//   http_session_plain.cpp  HttpSession<PlainStream>
//   http_session_tls.cpp    HttpSession<TlsStream>
//   ws_session_plain.cpp    WsSession<PlainStream>
//   ws_session_tls.cpp      WsSession<TlsStream>
//
// Boost.Beast HTTP(S) + WebSocket server.
//
// THREADS
//   I/O threads   one io_context; every connection lives on its own strand.
//                 They read, parse, write and serve files - they never call
//                 CommandHandler::handleCommand and never hash a password.
//   command pool  ordinary commands; one connection's commands strictly in
//                 arrival order (a per-connection queue, at most one of its
//                 commands on the pool at a time).
//   urgent lane   ONE thread for the urgent commands (stop, jog.stop), for
//                 POST /api/stop and for HttpServer::postUrgent().
//   auth worker   ONE thread for UserDb::verify (PBKDF2).
//
// WHY A SLOW CLIENT CAN NOT HOLD ANYBODY UP
//   * Broadcaster calls only touch a mutex-protected queue per connection
//     (WsConn::enqueue) and post at most one "flush" to that connection's
//     strand; they never wait for a socket.
//   * A state frame replaces the unsent state frame of that connection; other
//     frames queue up to HubLimits and then the connection is closed (1008
//     slow_consumer). A write that makes no progress for write_timeout_ms, or
//     a closing handshake that takes longer than ws_close_grace_ms, ends with
//     the TCP connection being dropped.
//   * Reading never stops while a command executes, so a STOP frame is read
//     and handed to the urgent lane at once.
#pragma once

#include "robot_mitsu_core/server/http_server.hpp"

#include <pthread.h>
#include <sys/stat.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <thread>
#include <unordered_map>
#include <unordered_set>

#include <boost/asio/bind_executor.hpp>
#include <boost/asio/dispatch.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/ssl/context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/asio/strand.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/ssl.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/beast/websocket/ssl.hpp>
#include <nlohmann/json.hpp>
#include <openssl/crypto.h>
#include <openssl/ssl.h>

#include "robot_mitsu_core/server/static_files.hpp"

namespace rmc::server::detail {

namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
namespace ssl = net::ssl;
using tcp = net::ip::tcp;
using nlohmann::json;

using PlainStream = beast::tcp_stream;
using TlsStream = beast::ssl_stream<beast::tcp_stream>;
template <class Stream>
inline constexpr bool kIsTls = std::is_same_v<Stream, TlsStream>;

/// ordinary commands waiting per connection; more are refused `busy`
inline constexpr size_t kMaxPendingCommands = 64;
inline constexpr int kMaxUrgentPending = 8;         ///< urgent commands waiting per connection
/// Distinct refusals per connection tracked for the 1/s audit rule. Above what
/// one connection can send inside the rule's window (cmd_burst 100 +
/// cmd_rate_per_s 50), so every distinct (cmd, code) gets its own line.
inline constexpr size_t kDedupeKeysPerConn = 256;
inline constexpr size_t kDedupeSummaryNames = 16;   ///< distinct refusals NAMED in a "*" summary line (the rest is counted)
inline constexpr int kMaxLoginDelayMs = 10000;      ///< upper bound of a login throttle delay, whatever RateLimitConfig says
inline constexpr size_t kMaxSessionCookies = 8;     ///< session cookies looked at per request; more -> none is accepted
inline constexpr size_t kDedupeKeysHttp = 256;      ///< ... and for refusals of plain HTTP requests (keyed by address)
inline constexpr size_t kCloseReasonMax = 123;      ///< RFC 6455: 125 bytes of control payload minus the code
inline constexpr uint64_t kMinSendRate = 32 * 1024; ///< bytes/s a download must at least make (write deadline)
inline constexpr const char* kServerName = "robot_mitsu_core";

inline double steadyNow() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline double wallNow() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

inline void logLine(const std::string& text) { std::fprintf(stderr, "[robot_mitsu_core] server: %s\n", text.c_str()); }

inline std::string dumpJson(const json& value) { return value.dump(-1, ' ', false, json::error_handler_t::replace); }

/// First `max` bytes with everything outside printable ASCII replaced by '?'
/// (client text that goes into a reply or an audit line).
inline std::string printable(std::string_view text, size_t max = kMaxCmdBytes) {
  std::string out(text.substr(0, max));
  for (char& c : out)
    if (static_cast<unsigned char>(c) < 0x20 || static_cast<unsigned char>(c) >= 0x7f) c = '?';
  return out;
}

inline bool startsWithNoCase(std::string_view text, std::string_view prefix) {
  if (text.size() < prefix.size()) return false;
  for (size_t i = 0; i < prefix.size(); ++i) {
    char a = text[i], b = prefix[i];
    if (a >= 'A' && a <= 'Z') a = static_cast<char>(a - 'A' + 'a');
    if (b >= 'A' && b <= 'Z') b = static_cast<char>(b - 'A' + 'a');
    if (a != b) return false;
  }
  return true;
}

/// JSON with the nesting limit enforced WHILE parsing (the parser itself is
/// iterative): a container deeper than kMaxJsonDepth is discarded on the
/// spot and `too_deep` set. -> a discarded value when the text is not JSON.
inline json parseLimited(std::string_view text, bool* too_deep) {
  *too_deep = false;
  const json::parser_callback_t callback = [too_deep](int depth, json::parse_event_t event, json&) {
    // `depth` counts the containers already open: the top-level object is 0
    if ((event == json::parse_event_t::object_start || event == json::parse_event_t::array_start) &&
        depth >= kMaxJsonDepth) {
      *too_deep = true;
      return false;
    }
    return true;
  };
  return json::parse(text.begin(), text.end(), callback, /*allow_exceptions=*/false);
}

inline std::string errorBody(const std::string& code, const std::string& text) {
  return "{\"ok\":false,\"error\":{\"code\":" + dumpJson(code) + ",\"text\":" + dumpJson(text) + "}}";
}

inline std::shared_ptr<const std::string> replyFrame(const json& id, const CommandReply& reply) {
  std::string frame = "{\"type\":\"reply\",\"id\":" + dumpJson(id);
  if (reply.ok) {
    frame += ",\"ok\":true,\"data\":";
    frame += (reply.data && !reply.data->is_null()) ? dumpJson(*reply.data) : std::string("{}");
  } else {
    frame += ",\"ok\":false,\"error\":{\"code\":" + dumpJson(reply.error_code.empty() ? "internal" : reply.error_code) +
             ",\"text\":" + dumpJson(reply.error_text) + "}";
  }
  frame += "}";
  return std::make_shared<const std::string>(std::move(frame));
}

inline CommandReply refusal(std::string code, std::string text) {
  CommandReply reply;
  reply.ok = false;
  reply.error_code = std::move(code);
  reply.error_text = std::move(text);
  return reply;
}

// ---- a thread (or a few) with a task queue ------------------------------------------------
class Lane {
 public:
  Lane() = default;
  ~Lane() { stop(false); }
  Lane(const Lane&) = delete;
  Lane& operator=(const Lane&) = delete;

  void start(int threads, const char* name) {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = false;
    accepting_ = true;
    for (int i = 0; i < threads; ++i) {
      threads_.emplace_back([this] { run(); });
      ::pthread_setname_np(threads_.back().native_handle(), name);
    }
  }

  /// false: not running, or `max_pending` (> 0) tasks are already waiting.
  bool post(std::function<void()> task, size_t max_pending = 0) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!accepting_) return false;
      if (max_pending > 0 && queue_.size() >= max_pending) return false;
      queue_.push_back(std::move(task));
    }
    wake_.notify_one();
    return true;
  }

  /// Join the threads. drain: run what is still queued first; otherwise the
  /// queued tasks are dropped (the one being executed always finishes).
  void stop(bool drain) {
    std::vector<std::thread> threads;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      accepting_ = false;
      stopping_ = true;
      if (!drain) queue_.clear();
      threads.swap(threads_);
    }
    wake_.notify_all();
    for (std::thread& t : threads)
      if (t.joinable()) t.join();
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.clear();
  }

 private:
  void run() {
    for (;;) {
      std::function<void()> task;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
        if (queue_.empty()) return;  // stopping and nothing left
        task = std::move(queue_.front());
        queue_.pop_front();
      }
      try {
        task();
      } catch (const std::exception& e) {
        logLine(std::string("task failed: ") + e.what());
      } catch (...) {
        logLine("task failed: unknown exception");
      }
    }
  }

  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<std::function<void()>> queue_;
  std::vector<std::thread> threads_;
  bool stopping_{false};
  bool accepting_{false};
};

// ---- "identical refusals at most once per second" (audit.hpp) ----------------------------
// Only IDENTICAL refusals (same key = same connection / address, cmd and error
// code) are ever merged into one line with `repeats`. When the table of keys
// is full, further DIFFERENT refusals are not filed under one of their names
// (final round, SEC-2): they are counted per (cmd, code) and written as ONE
// summary line per second with cmd "*", error "merged" and
//   "args": {"merged": {"<key>": <count>, ...}, "others": <count of refusals
//            beyond kDedupeSummaryNames distinct keys>}
class RefusalDedupe {
 public:
  explicit RefusalDedupe(size_t max_keys) : max_keys_(std::max<size_t>(max_keys, 1)) {}

  /// Write `entry` now, or count it when the same key was written less than
  /// 1 s ago (the next line of that key then carries `repeats`).
  void refusal(AuditLog& audit, std::string key, AuditEntry entry) {
    const double now = steadyNow();
    std::lock_guard<std::mutex> lock(mutex_);
    if (overflow_.total > 0 && now - overflow_.first_s >= 1.0) writeOverflowLocked(audit);
    auto it = slots_.find(key);
    if (it == slots_.end() && slots_.size() >= max_keys_) {
      sweepLocked(audit, now);
      if (slots_.size() >= max_keys_) {
        // too many DIFFERENT refusals within a second: one summary line that names them
        noteOverflowLocked(now, key, entry);
        return;
      }
    }
    if (it == slots_.end()) {
      slots_.emplace(std::move(key), Slot{now, 0, AuditEntry{}});
      entry.repeats = 0;
      audit.write(entry);
      return;
    }
    Slot& slot = it->second;
    if (now - slot.last_s >= 1.0) {
      entry.repeats = slot.suppressed;
      slot.suppressed = 0;
      slot.last_s = now;
      audit.write(entry);
    } else {
      ++slot.suppressed;
      slot.pending = std::move(entry);
    }
  }

  /// Forget keys that were quiet for a second; what they still held back is
  /// written as one line.
  void sweep(AuditLog& audit) {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = steadyNow();
    if (overflow_.total > 0 && now - overflow_.first_s >= 1.0) writeOverflowLocked(audit);
    sweepLocked(audit, now);
  }

  /// Write everything that is still held back (connection closed, shutdown).
  void flush(AuditLog& audit) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& kv : slots_) writeHeldLocked(audit, kv.second);
    slots_.clear();
    writeOverflowLocked(audit);
  }

 private:
  struct Slot {
    double last_s{0.0};
    uint32_t suppressed{0};
    AuditEntry pending;  ///< the newest suppressed entry
  };

  /// Refusals that found no slot, since `first_s`.
  struct Overflow {
    double first_s{0.0};
    uint32_t total{0};
    uint32_t others{0};                      ///< ... of them beyond kDedupeSummaryNames distinct keys
    std::map<std::string, uint32_t> counts;  ///< printable key -> count
    AuditEntry who;                          ///< user / role / remote / conn of the first one
    bool same_remote{true};
  };

  /// A key as it appears in a summary line: bounded, printable ASCII only
  /// (the command name comes from the client).
  static std::string summaryName(const std::string& key) {
    std::string out = key.substr(0, 80);
    for (char& c : out)
      if (static_cast<unsigned char>(c) < 0x20 || static_cast<unsigned char>(c) > 0x7e || c == '"' || c == '\\') c = '?';
    return out;
  }

  void noteOverflowLocked(double now, const std::string& key, const AuditEntry& entry) {
    Overflow& o = overflow_;
    if (o.total == 0) {
      o.first_s = now;
      o.who.user = entry.user;
      o.who.role = entry.role;
      o.who.remote_addr = entry.remote_addr;
      o.who.conn_id = entry.conn_id;
      o.same_remote = true;
    } else if (o.who.user != entry.user || o.who.remote_addr != entry.remote_addr) {
      o.same_remote = false;
    }
    ++o.total;
    const std::string name = summaryName(key);
    const auto it = o.counts.find(name);
    if (it != o.counts.end())
      ++it->second;
    else if (o.counts.size() < kDedupeSummaryNames)
      o.counts.emplace(name, 1);
    else
      ++o.others;
  }

  void writeOverflowLocked(AuditLog& audit) {
    Overflow& o = overflow_;
    if (o.total == 0) return;
    AuditEntry entry;
    if (o.same_remote) {  // refusals of several clients (HTTP): the keys name the addresses
      entry.user = o.who.user;
      entry.role = o.who.role;
      entry.remote_addr = o.who.remote_addr;
    }
    entry.conn_id = o.who.conn_id;
    entry.cmd = "*";
    entry.ok = false;
    entry.error_code = "merged";
    entry.error_text = std::to_string(o.total) + " refusals of " +
                       std::to_string(o.counts.size()) + (o.others > 0 ? "+" : "") +
                       " further different commands within one second - see args.merged";
    try {
      json merged = json::object();
      for (const auto& kv : o.counts) merged[kv.first] = kv.second;
      entry.args = std::make_shared<const json>(json{{"merged", std::move(merged)}, {"others", o.others}});
    } catch (...) {
      // out of memory: the line is written without the names
    }
    audit.write(entry);
    o = Overflow{};
  }

  static void writeHeldLocked(AuditLog& audit, Slot& slot) {
    if (slot.suppressed == 0) return;
    slot.pending.repeats = slot.suppressed - 1;  // this line stands for the last of them
    audit.write(slot.pending);
    slot.suppressed = 0;
  }

  void sweepLocked(AuditLog& audit, double now) {
    for (auto it = slots_.begin(); it != slots_.end();) {
      if (now - it->second.last_s >= 1.0) {
        writeHeldLocked(audit, it->second);
        it = slots_.erase(it);
      } else {
        ++it;
      }
    }
  }

  const size_t max_keys_;
  std::mutex mutex_;
  std::unordered_map<std::string, Slot> slots_;
  Overflow overflow_;
};

// ---- connection limits (HTTP and WebSocket together) --------------------------------------
class ConnTracker {
 public:
  struct State {
    std::mutex mutex;
    size_t total{0};
    std::unordered_map<std::string, size_t> per_ip;
  };
  struct Slot {
    std::shared_ptr<State> state;
    std::string key;  ///< "" = not counted per address (loopback)
    ~Slot() {
      std::lock_guard<std::mutex> lock(state->mutex);
      --state->total;
      if (!key.empty()) {
        const auto it = state->per_ip.find(key);
        if (it != state->per_ip.end() && --it->second == 0) state->per_ip.erase(it);
      }
    }
  };

  /// nullptr = over a limit: the socket is closed right after accept().
  std::shared_ptr<Slot> acquire(const ServerConfig& config, const std::string& ip, bool loopback) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->total >= config.max_http_connections) return nullptr;
    std::string key;
    if (!loopback) {
      const size_t remote_limit = config.max_http_connections > config.reserved_loopback_connections
                                      ? config.max_http_connections - config.reserved_loopback_connections
                                      : 0;
      if (state_->total >= remote_limit) return nullptr;
      // IPv4: the address; IPv6: its /64 (one host owns the whole prefix)
      key = ip.find(':') != std::string::npos ? rateKeyOfIp(ip) : ip;
      const auto it = state_->per_ip.find(key);
      if (it != state_->per_ip.end() && it->second >= config.max_connections_per_ip) return nullptr;
    }
    auto slot = std::make_shared<Slot>();
    slot->state = state_;
    slot->key = key;
    ++state_->total;
    if (!key.empty()) ++state_->per_ip[key];
    return slot;
  }

  size_t total() const {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->total;
  }

 private:
  std::shared_ptr<State> state_{std::make_shared<State>()};
};

/// Something stop() can close.
class Closable {
 public:
  virtual ~Closable() = default;
  /// Any thread: close this connection (WebSocket: close code 1001 first).
  virtual void shutdownNow() = 0;
  /// stop(), after the I/O threads were joined: make up for an onDisconnect
  /// that the (now stopped) I/O threads did not deliver.
  virtual void afterIoStopped() {}
};

struct PeerInfo {
  std::string ip;        ///< remote address (an IPv4-mapped IPv6 address as IPv4)
  std::string addr;      ///< "ip:port"
  std::string local_ip;  ///< the address this connection was accepted on
  bool loopback{false};  ///< the TCP peer is 127.0.0.0/8 or ::1
};

struct Identity {
  std::string user;
  Role role{Role::None};
  bool loopback{false};     ///< loopback TCP peer AND no proxy header
  bool has_session{false};
  std::string session_id;
  std::string token;        ///< the cookie token of a valid session
};

// ---- what every connection shares -----------------------------------------------------------
struct Core {
  Core(ServerConfig c, UserDb& u, SessionStore& s, LoginRateLimiter& l, CommandHandler& h, AuditLog& a, WsHub& hb,
       net::io_context& io)
      : config(std::move(c)), users(u), sessions(s), limiter(l), handler(h), audit(a), hub(hb), ioc(io) {
    for (const std::string& cmd : config.urgent_cmds) urgent_cmds.insert(cmd);
  }

  const ServerConfig config;
  UserDb& users;
  SessionStore& sessions;
  LoginRateLimiter& limiter;
  CommandHandler& handler;
  AuditLog& audit;
  WsHub& hub;
  net::io_context& ioc;

  std::optional<ssl::context> tls;
  uint16_t port{0};
  std::string web_root_real;            ///< realpath(web_root)
  std::unordered_set<std::string> urgent_cmds;

  Lane pool;
  Lane urgent;
  Lane auth;
  ConnTracker tracker;
  RefusalDedupe http_dedupe{kDedupeKeysHttp};
  std::atomic<bool> stopping{false};

  // live connections, for stop()
  std::mutex registry_mutex;
  std::unordered_map<uint64_t, std::weak_ptr<Closable>> registry;
  uint64_t next_registry_id{0};

  std::mutex credential_mutex;  ///< applyCredentialChanges() and the session creation of a login

  // sessions whose end was already reported (one AuthEvent per session)
  std::mutex ended_mutex;
  std::deque<std::string> ended_order;
  std::unordered_set<std::string> ended;

  bool tlsEnabled() const { return tls.has_value(); }
  const char* cookieName() const { return tlsEnabled() ? kSessionCookieTls : kSessionCookie; }

  uint64_t registerConn(std::weak_ptr<Closable> conn) {
    std::lock_guard<std::mutex> lock(registry_mutex);
    const uint64_t id = ++next_registry_id;
    registry.emplace(id, std::move(conn));
    return id;
  }
  void unregisterConn(uint64_t id) {
    std::lock_guard<std::mutex> lock(registry_mutex);
    registry.erase(id);
  }
  std::vector<std::shared_ptr<Closable>> liveConns() {
    std::lock_guard<std::mutex> lock(registry_mutex);
    std::vector<std::shared_ptr<Closable>> out;
    for (auto& kv : registry)
      if (auto c = kv.second.lock()) out.push_back(std::move(c));
    return out;
  }

  /// true the FIRST time the end of this session is noted.
  bool noteSessionEnded(const std::string& session_id) {
    if (session_id.empty()) return false;
    std::lock_guard<std::mutex> lock(ended_mutex);
    if (!ended.insert(session_id).second) return false;
    ended_order.push_back(session_id);
    if (ended_order.size() > 256) {
      ended.erase(ended_order.front());
      ended_order.pop_front();
    }
    return true;
  }

  /// Is the account behind a session still what the session says? The users
  /// file may have been changed with robot_mitsu_passwd while the core runs.
  bool accountMatches(const std::string& user, Role role) {
    const std::optional<UserInfo> account = users.find(user);
    if (applyCredentialChanges(user)) return false;
    return account && !account->disabled && account->role == role;
  }

  /// A password changed with robot_mitsu_passwd while the core runs: every
  /// session and WebSocket of that account ends (whoever holds an old cookie
  /// is locked out). -> true when `user` was one of the accounts.
  /// `credential_mutex` also covers the creation of a session after a login,
  /// so that the session made with the NEW password is never the one dropped.
  bool applyCredentialChanges(const std::string& user = std::string()) {
    std::lock_guard<std::mutex> lock(credential_mutex);
    return applyCredentialChangesLocked(user);
  }
  bool applyCredentialChangesLocked(const std::string& user) {
    bool hit = false;
    for (const std::string& name : users.takeCredentialChanges()) {
      dropAccount(name);
      if (name == user) hit = true;
    }
    return hit;
  }

  /// The account of a session is gone / disabled / has another role: end
  /// every session and WebSocket of it.
  void dropAccount(const std::string& user) {
    for (const std::string& id : sessions.revokeUser(user)) noteSessionEnded(id);
    hub.disconnectUser(user, "account_changed");
  }

  void auditHttp(const PeerInfo& peer, const std::string& user, Role role, const std::string& cmd, bool ok,
                 const std::string& code, const std::string& text, bool dedupe) {
    AuditEntry entry;
    entry.user = user;
    entry.role = role;
    entry.remote_addr = peer.addr;
    entry.conn_id = 0;
    entry.cmd = cmd;
    entry.ok = ok;
    entry.error_code = code;
    entry.error_text = text;
    if (!ok && dedupe)
      http_dedupe.refusal(audit, peer.ip + "|" + cmd + "|" + code, std::move(entry));
    else
      audit.write(entry);
  }

  /// handleCommand that never throws.
  CommandReply execute(const ClientInfo& client, const std::string& cmd, const json& args, const CommandMeta& meta) {
    try {
      return handler.handleCommand(client, cmd, args, meta);
    } catch (const std::exception& e) {
      logLine("command '" + cmd + "' threw: " + e.what());
      return refusal("internal", "internal error while executing the command");
    } catch (...) {
      logLine("command '" + cmd + "' threw an unknown exception");
      return refusal("internal", "internal error while executing the command");
    }
  }
};

/// `tls`: the response goes out over TLS - it then carries HSTS (final round,
/// SEC-5), so that a browser which once reached the core by https:// never
/// falls back to http:// for that host name.
template <class Fields>
inline void setSecurityHeaders(http::header<false, Fields>& header, bool tls) {
  header.set(http::field::server, kServerName);
  if (tls) header.set(http::field::strict_transport_security, "max-age=31536000");
  header.set("X-Content-Type-Options", "nosniff");
  header.set("X-Frame-Options", "DENY");
  header.set("Referrer-Policy", "no-referrer");
  header.set("Cross-Origin-Opener-Policy", "same-origin");
  header.set("Cross-Origin-Resource-Policy", "same-origin");
}

inline std::string addressText(const net::ip::address& address) {
  if (address.is_v6() && address.to_v6().is_v4_mapped())
    return net::ip::make_address_v4(net::ip::v4_mapped, address.to_v6()).to_string();
  return address.to_string();
}

inline std::string endpointText(const std::string& ip, uint16_t port) {
  return (ip.find(':') != std::string::npos ? "[" + ip + "]" : ip) + ":" + std::to_string(port);
}

// =============================================================================================
// WebSocket connection: the part that does not depend on the stream type
// =============================================================================================
class WsConn : public Closable, public std::enable_shared_from_this<WsConn> {
 public:
  WsConn(std::shared_ptr<Core> core, std::shared_ptr<ConnTracker::Slot> slot)
      : core_(std::move(core)), slot_(std::move(slot)) {}

  /// Any thread. Never blocks on the socket.
  void enqueue(std::shared_ptr<const std::string> frame, bool is_state) {
    if (!frame) return;
    bool overflow = false;
    bool kick = false;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (queue_closed_) return;
      const HubLimits& limits = core_->hub.limits();
      if (is_state && state_seq_ >= head_seq_) {
        // latest wins: replace the state frame that was not sent yet
        Item& pending = queue_[static_cast<size_t>(state_seq_ - head_seq_)];
        queue_bytes_ = queue_bytes_ - pending.frame->size() + frame->size();
        pending.frame = std::move(frame);
      } else {
        queue_bytes_ += frame->size();
        queue_.push_back(Item{std::move(frame), is_state});
        if (is_state) state_seq_ = next_seq_;
        ++next_seq_;
      }
      if (queue_.size() > limits.max_queue_frames || queue_bytes_ > limits.max_queue_bytes) {
        overflow = true;
        queue_closed_ = true;
        queue_.clear();
        queue_bytes_ = 0;
      } else if (!kick_pending_) {
        kick_pending_ = true;
        kick = true;
      }
    }
    if (overflow) {
      requestClose(1008, "slow_consumer", true);
    } else if (kick) {
      auto self = shared_from_this();
      postToStrand([self] {
        {
          std::lock_guard<std::mutex> lock(self->queue_mutex_);
          self->kick_pending_ = false;
        }
        self->flushOnStrand();
      });
    }
  }

  /// Any thread: close with a close code and reason. `policy`: the reason is
  /// one of the documented 1008 strings and goes to the audit log.
  void requestClose(uint16_t code, std::string reason, bool policy) {
    auto self = shared_from_this();
    postToStrand([self, code, reason = std::move(reason), policy] { self->closeOnStrand(code, reason, policy); });
  }

  void shutdownNow() override { requestClose(1001, "server shutting down", false); }

  void afterIoStopped() override {
    closeQueue();
    forgetInHub();
    notifyDisconnect();
  }

  const ClientInfo& info() const { return info_; }

 protected:
  struct Item {
    std::shared_ptr<const std::string> frame;
    bool is_state{false};
  };
  struct Command {
    json id;
    std::string cmd;
    std::shared_ptr<const json> args;
    CommandMeta meta;
  };

  virtual void postToStrand(std::function<void()> fn) = 0;
  /// stop(), I/O threads joined: take the connection out of the hub.
  virtual void forgetInHub() {}
  virtual void flushOnStrand() = 0;
  virtual void closeOnStrand(uint16_t code, const std::string& reason, bool policy) = 0;

  /// Strand: next frame to write, or null.
  std::shared_ptr<const std::string> popFrame() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (queue_.empty()) return nullptr;
    std::shared_ptr<const std::string> frame = std::move(queue_.front().frame);
    queue_bytes_ -= frame->size();
    queue_.pop_front();
    ++head_seq_;
    return frame;
  }

  void closeQueue() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    queue_closed_ = true;
    queue_.clear();
    queue_bytes_ = 0;
  }

  /// onDisconnect exactly once per onConnect, whoever gets there first.
  void notifyDisconnect() {
    if (!connected_.load()) return;
    if (disconnect_sent_.exchange(true)) return;
    try {
      core_->handler.onDisconnect(info_);
    } catch (...) {
      logLine("onDisconnect threw");
    }
  }

  void auditEntry(const std::string& cmd, const CommandReply& reply, const std::shared_ptr<const json>& args) {
    AuditEntry entry;
    entry.user = info_.user;
    entry.role = info_.role;
    entry.remote_addr = info_.remote_addr;
    entry.conn_id = info_.conn_id;
    entry.cmd = cmd;
    entry.ok = reply.ok;
    entry.error_code = reply.error_code;
    entry.error_text = reply.error_text;
    entry.args = args;
    if (!reply.ok)
      dedupe_.refusal(core_->audit, cmd + "|" + reply.error_code, std::move(entry));
    else if (reply.audit)
      core_->audit.write(entry);
  }

  /// Pool thread / urgent lane: run one command, audit it, queue the reply.
  void executeCommand(const Command& command) {
    const CommandReply reply = core_->execute(info_, command.cmd, *command.args, command.meta);
    auditEntry(command.cmd, reply, command.args);  // before the reply leaves: the line exists when the client reads it
    if (reply.ok && reply.audit && !info_.session_id.empty()) core_->sessions.touch(info_.session_id);
    enqueue(replyFrame(command.id, reply), false);
  }

  /// I/O thread: hand an urgent command to its lane. false = too many pending.
  bool dispatchUrgent(Command command) {
    if (urgent_pending_.fetch_add(1) >= kMaxUrgentPending) {
      urgent_pending_.fetch_sub(1);
      return false;
    }
    auto self = shared_from_this();
    auto shared = std::make_shared<Command>(std::move(command));
    const bool posted = core_->urgent.post([self, shared] {
      // an urgent command (STOP) is executed even when its connection has closed meanwhile
      self->executeCommand(*shared);
      self->urgent_pending_.fetch_sub(1);
    });
    if (!posted) urgent_pending_.fetch_sub(1);
    return posted;
  }

  /// I/O thread: queue an ordinary command behind the earlier ones of this
  /// connection. false = the per-connection queue is full.
  bool dispatchOrdinary(Command command) {
    bool start = false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if (commands_.size() >= kMaxPendingCommands) return false;
      commands_.push_back(std::move(command));
      if (!command_running_) {
        command_running_ = true;
        start = true;
      }
    }
    if (start) scheduleNextCommand();
    return true;
  }

  void scheduleNextCommand() {
    auto self = shared_from_this();
    if (!core_->pool.post([self] { self->runNextCommand(); })) {
      std::lock_guard<std::mutex> lock(command_mutex_);  // server stopping
      commands_.clear();
      command_running_ = false;
    }
  }

  /// Pool thread: exactly one command of this connection, then back in line
  /// (so that one busy connection does not occupy a pool thread for good).
  void runNextCommand() {
    Command command;
    // "before every command": a session that ended (logout, expiry, revoked)
    // while the command waited does not get it executed either
    const bool session_ended = !info_.session_id.empty() && !core_->sessions.alive(info_.session_id);
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      if ((gone_.load() || session_ended) && !commands_.empty()) {
        // The client is gone: what it queued is NOT executed late (a motion
        // start must not fire after its connection closed).
        const size_t dropped = commands_.size();
        Command first = std::move(commands_.front());
        commands_.clear();
        command_running_ = false;
        CommandReply reply = refusal("aborted", "connection closed before the command was executed (" +
                                                    std::to_string(dropped) + " dropped)");
        AuditEntry entry;
        entry.user = info_.user;
        entry.role = info_.role;
        entry.remote_addr = info_.remote_addr;
        entry.conn_id = info_.conn_id;
        entry.cmd = first.cmd;
        entry.ok = false;
        entry.error_code = reply.error_code;
        entry.error_text = reply.error_text;
        entry.args = first.args;
        core_->audit.write(entry);
        // (any thread; a no-op when the socket is closing already)
        if (session_ended) requestClose(1008, "session_expired", true);
        return;
      }
      if (commands_.empty()) {
        command_running_ = false;
        return;
      }
      command = std::move(commands_.front());
      commands_.pop_front();
    }
    executeCommand(command);
    bool more = false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      more = !commands_.empty();
      if (!more) command_running_ = false;
    }
    if (more) scheduleNextCommand();
  }

  const std::shared_ptr<Core> core_;
  const std::shared_ptr<ConnTracker::Slot> slot_;
  ClientInfo info_;
  RefusalDedupe dedupe_{kDedupeKeysPerConn};
  std::atomic<bool> connected_{false};        ///< onConnect was delivered
  std::atomic<bool> disconnect_sent_{false};
  std::atomic<bool> gone_{false};             ///< the socket is closed or the server is closing it: queued commands are dropped

 private:
  // send queue (any thread)
  std::mutex queue_mutex_;
  std::deque<Item> queue_;
  size_t queue_bytes_{0};
  int64_t head_seq_{0};    ///< sequence number of queue_.front()
  int64_t next_seq_{0};
  int64_t state_seq_{-1};  ///< sequence number of the unsent state frame (< head_seq_: none)
  bool kick_pending_{false};
  bool queue_closed_{false};

  // ordinary commands of this connection, in arrival order
  std::mutex command_mutex_;
  std::deque<Command> commands_;
  bool command_running_{false};
  std::atomic<int> urgent_pending_{0};
};

// ---- the stream-type specific parts: one translation unit each ---------------------------------
// http_session_plain.cpp / http_session_tls.cpp: an accepted socket becomes an HTTP connection.
void startPlainHttp(std::shared_ptr<Core> core, tcp::socket socket, std::shared_ptr<ConnTracker::Slot> slot,
                    PeerInfo peer);
void startTlsHttp(std::shared_ptr<Core> core, tcp::socket socket, std::shared_ptr<ConnTracker::Slot> slot,
                  PeerInfo peer);
// ws_session_plain.cpp / ws_session_tls.cpp: an upgrade request that passed every check becomes a
// WebSocket connection (called on the strand of the HTTP connection that hands its stream over).
void startWsSession(std::shared_ptr<Core> core, PlainStream&& stream, std::shared_ptr<ConnTracker::Slot> slot,
                    PeerInfo peer, http::request<http::string_body> request, const Identity& who);
void startWsSession(std::shared_ptr<Core> core, TlsStream&& stream, std::shared_ptr<ConnTracker::Slot> slot,
                    PeerInfo peer, http::request<http::string_body> request, const Identity& who);

// =============================================================================================
// WebSocket connection over a plain or a TLS stream
// =============================================================================================
template <class Stream>
class WsSession final : public WsConn {
 public:
  WsSession(std::shared_ptr<Core> core, Stream&& stream, std::shared_ptr<ConnTracker::Slot> slot, PeerInfo peer)
      : WsConn(std::move(core), std::move(slot)),
        ws_(std::move(stream)),
        executor_(ws_.get_executor()),
        tick_timer_(executor_),
        guard_timer_(executor_),
        peer_(std::move(peer)) {}

  ~WsSession() override {
    if (registry_id_ != 0) core_->unregisterConn(registry_id_);
  }

  /// Strand of the connection. `request` is the upgrade request that passed
  /// the role and Origin checks.
  void run(http::request<http::string_body> request, const Identity& who) {
    registry_id_ = core_->registerConn(weak_from_this());
    info_.conn_id = core_->hub.nextConnId();
    info_.user = who.user;
    info_.role = who.role;
    info_.remote_addr = peer_.addr;
    info_.loopback = who.loopback;
    info_.session_id = who.session_id;
    info_.since_s = wallNow();

    std::weak_ptr<WsConn> weak = weak_from_this();
    WsHub::Connection connection;
    connection.info = info_;
    connection.enqueue = [weak](std::shared_ptr<const std::string> frame, bool is_state) {
      if (auto self = weak.lock()) self->enqueue(std::move(frame), is_state);
    };
    connection.close = [weak](const std::string& reason) {
      if (auto self = weak.lock()) self->requestClose(1008, reason, true);
    };
    const WsHub::AddResult added = core_->hub.add(std::move(connection));
    if (added != WsHub::AddResult::Ok) {
      refuseBusy(request, added);
      return;
    }
    in_hub_ = true;

    ws_.read_message_max(core_->config.max_ws_message_bytes);
    ws_.auto_fragment(false);  // one frame per message, written straight from the shared buffer
    ws_.set_option(websocket::stream_base::decorator(
        [tls = core_->tlsEnabled()](websocket::response_type& response) { setSecurityHeaders(response.base(), tls); }));
    ws_.control_callback([this](websocket::frame_type, beast::string_view) { last_rx_ = steadyNow(); });

    armGuard(core_->config.write_timeout_ms);  // the opening handshake must not hang
    request_ = std::make_shared<http::request<http::string_body>>(std::move(request));
    ws_.async_accept(*request_, beast::bind_front_handler(&WsSession::onAccept, self()));
  }

 private:
  std::shared_ptr<WsSession> self() { return std::static_pointer_cast<WsSession>(shared_from_this()); }
  beast::tcp_stream& lowest() { return beast::get_lowest_layer(ws_); }

  void postToStrand(std::function<void()> fn) override { net::post(executor_, std::move(fn)); }
  void forgetInHub() override {
    if (in_hub_ && !finished_) core_->hub.remove(info_.conn_id);
  }

  /// 503 for an upgrade that found no slot (ws_hub.hpp SLOT POLICY).
  void refuseBusy(const http::request<http::string_body>& request, WsHub::AddResult why) {
    const HubLimits& limits = core_->hub.limits();
    std::string text;
    switch (why) {
      case WsHub::AddResult::RemoteFull:
        text = "no free connection slot: the last " + std::to_string(limits.reserved_loopback) + " of " +
               std::to_string(limits.max_clients) + " are reserved for the panel itself";
        break;
      case WsHub::AddResult::UserLimit:
        text = "this account already has " + std::to_string(limits.max_per_user) + " connections open";
        break;
      default:
        text = "all " + std::to_string(limits.max_clients) + " connection slots are in use";
        break;
    }
    core_->auditHttp(peer_, info_.user, info_.role, "ws.connect", false, "busy", text, true);
    auto response = std::make_shared<http::response<http::string_body>>(http::status::service_unavailable,
                                                                         request.version());
    setSecurityHeaders(response->base(), core_->tlsEnabled());
    response->set(http::field::content_type, "application/json");
    response->set(http::field::cache_control, "no-store");
    response->set(http::field::retry_after, "2");
    response->keep_alive(false);
    response->body() = errorBody("busy", text);
    response->prepare_payload();
    lowest().expires_after(std::chrono::milliseconds(core_->config.write_timeout_ms));
    auto me = self();
    http::async_write(ws_.next_layer(), *response, [me, response](beast::error_code, size_t) { me->hardClose(); });
  }

  void onAccept(beast::error_code ec) {
    guard_timer_.cancel();
    request_.reset();
    if (ec || closing_) {
      finish();
      return;
    }
    accepted_ = true;
    const double now = steadyNow();
    last_rx_ = last_ping_ = last_session_check_ = bucket_time_ = now;
    tokens_ = static_cast<double>(std::max(1, core_->config.cmd_burst));
    try {
      core_->handler.onConnect(info_);
    } catch (...) {
      logLine("onConnect threw");
    }
    connected_.store(true);
    doRead();
    armTick();
    flushOnStrand();
  }

  // ---- reading ----
  void doRead() { ws_.async_read(read_buffer_, beast::bind_front_handler(&WsSession::onRead, self())); }

  void onRead(beast::error_code ec, size_t) {
    if (ec) {
      // error::closed (normal), a frame over the limit (Beast answers 1009),
      // a protocol error, or the socket was dropped
      if (ec == websocket::error::message_too_big && policy_reason_.empty()) policy_reason_ = "frame_too_large";
      finish();
      return;
    }
    last_rx_ = steadyNow();
    const bool text = ws_.got_text();
    const std::string message = beast::buffers_to_string(read_buffer_.data());
    read_buffer_.consume(read_buffer_.size());
    if (!closing_) {
      handleFrame(message, text);
    } else {
      // closing: keep reading until the peer's close arrives. Nothing is
      // answered any more - but a STOP that was read is carried out. (Once our
      // close frame is out, Beast itself suspends the read and discards data
      // frames until the peer's close: only frames read before that get here.)
      urgentOnly(message, text);
    }
    doRead();
  }

  void replyBadRequest(const json& id, const std::string& cmd_for_audit, const std::string& code,
                       const std::string& text) {
    const CommandReply reply = refusal(code, text);
    auditEntry(cmd_for_audit, reply, nullptr);  // the args of a refused frame never reach the log
    enqueue(replyFrame(id, reply), false);
  }

  void handleFrame(const std::string& message, bool is_text) {
    CommandMeta meta;
    meta.received_s = steadyNow();
    meta.http = false;

    // rate limit: a token bucket per connection
    if (core_->config.cmd_rate_per_s > 0.0) {
      const double burst = static_cast<double>(std::max(1, core_->config.cmd_burst));
      tokens_ = std::min(burst, tokens_ + (meta.received_s - bucket_time_) * core_->config.cmd_rate_per_s);
      bucket_time_ = meta.received_s;
      if (tokens_ < 1.0) {
        // the socket is closed - but a STOP in this very frame is still carried out
        urgentOnly(message, is_text);
        closeOnStrand(1008, "rate_limited", true);
        return;
      }
      tokens_ -= 1.0;
    }

    std::optional<Command> command = parseCommand(message, is_text, meta, true);
    if (!command) return;  // refused (answered)
    const std::string cmd = command->cmd;
    if (core_->urgent_cmds.count(cmd) != 0) {
      // URGENT LANE. Not held back by the session check either: a STOP from a
      // connection that was authenticated when it was opened is always
      // carried out (the periodic check closes an expired session's socket).
      const json id_copy = command->id;
      if (!dispatchUrgent(std::move(*command)))
        replyBadRequest(id_copy, cmd, "rate_limited", "too many urgent commands are already waiting");
      return;
    }
    if (!sessionStillValid()) return;  // the socket is being closed
    const json id_copy = command->id;
    if (!dispatchOrdinary(std::move(*command)))
      replyBadRequest(id_copy, cmd, "busy",
                      "too many commands of this connection are waiting (" + std::to_string(kMaxPendingCommands) + ")");
  }

  /// A frame that is otherwise ignored (the connection is closing, or the
  /// frame is over the rate limit): a valid URGENT command in it is still
  /// handed to the urgent lane. Nothing is answered.
  void urgentOnly(const std::string& message, bool is_text) {
    if (finished_ || !accepted_) return;
    CommandMeta meta;
    meta.received_s = steadyNow();
    meta.http = false;
    std::optional<Command> command = parseCommand(message, is_text, meta, false);
    if (command && core_->urgent_cmds.count(command->cmd) != 0) (void)dispatchUrgent(std::move(*command));
  }

  /// The frame format (command_handler.hpp). nullopt = not a valid command;
  /// with `answer` the refusal was audited and answered.
  std::optional<Command> parseCommand(const std::string& message, bool is_text, const CommandMeta& meta,
                                      bool answer) {
    auto refuse = [&](const json& id, const std::string& cmd_for_audit, const std::string& text) {
      if (answer) replyBadRequest(id, cmd_for_audit, "bad_request", text);
      return std::optional<Command>();
    };
    if (!is_text) return refuse(nullptr, "<invalid>", "text frames with one JSON object are expected");
    bool too_deep = false;
    const json doc = parseLimited(message, &too_deep);
    if (doc.is_discarded() || !doc.is_object())
      return refuse(nullptr, "<invalid>",
                    doc.is_discarded() ? "the frame is not valid JSON" : "the frame must be one JSON object");
    // id: echoed whenever it is readable
    json id = nullptr;
    bool id_ok = false;
    const auto id_it = doc.find("id");
    if (id_it != doc.end()) {
      if (id_it->is_number()) {
        id = *id_it;
        id_ok = true;
      } else if (id_it->is_string() && id_it->get_ref<const std::string&>().size() <= kMaxIdBytes) {
        id = *id_it;
        id_ok = true;
      }
    }
    // cmd: never echoed in full when it is not a command name
    std::string cmd;
    std::string cmd_shown = "<invalid>";
    bool cmd_ok = false;
    const auto cmd_it = doc.find("cmd");
    if (cmd_it != doc.end() && cmd_it->is_string()) {
      const std::string& raw = cmd_it->get_ref<const std::string&>();
      cmd_shown = printable(raw);
      cmd_ok = !raw.empty() && raw.size() <= kMaxCmdBytes && std::all_of(raw.begin(), raw.end(), [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '.';
      });
      if (cmd_ok) cmd = raw;
    }
    if (too_deep)
      return refuse(id, cmd_shown, "the frame is nested deeper than " + std::to_string(kMaxJsonDepth) + " levels");
    if (!id_ok) return refuse(nullptr, cmd_shown, "\"id\" must be a number or a string of at most 64 bytes");
    if (!cmd_ok)
      return refuse(id, cmd_shown,
                    cmd_it == doc.end() ? std::string("\"cmd\" is missing")
                                        : "\"cmd\" is not a command name: '" + cmd_shown + "'");
    std::shared_ptr<const json> args;
    const auto args_it = doc.find("args");
    if (args_it == doc.end()) {
      args = std::make_shared<const json>(json::object());
    } else if (args_it->is_object()) {
      args = std::make_shared<const json>(*args_it);
    } else {
      return refuse(id, cmd, "\"args\" must be an object");
    }
    for (auto it = doc.begin(); it != doc.end(); ++it)
      if (it.key() != "id" && it.key() != "cmd" && it.key() != "args")
        return refuse(id, cmd, "unknown key '" + printable(it.key(), 32) + "' in the frame");
    return Command{std::move(id), cmd, std::move(args), meta};
  }

  /// Strand. false: the session behind this socket ended - closing.
  bool sessionStillValid() {
    if (info_.session_id.empty()) return true;  // loopback identity: nothing to expire
    last_session_check_ = steadyNow();
    if (!core_->sessions.alive(info_.session_id)) {
      if (core_->noteSessionEnded(info_.session_id)) {
        AuthEvent event;
        event.kind = AuthEvent::Kind::SessionExpired;
        event.user = info_.user;
        event.role = info_.role;
        event.remote_addr = info_.remote_addr;
        try {
          core_->handler.onAuthEvent(event);
        } catch (...) {
          logLine("onAuthEvent threw");
        }
      }
      closeOnStrand(1008, "session_expired", true);
      return false;
    }
    if (!core_->accountMatches(info_.user, info_.role)) {
      core_->dropAccount(info_.user);  // closes this socket too (posted)
      closeOnStrand(1008, "account_changed", true);
      return false;
    }
    return true;
  }

  // ---- writing ----
  void flushOnStrand() override {
    if (writing_ || closing_ || !accepted_ || finished_) return;
    current_ = popFrame();
    if (!current_) return;
    writing_ = true;
    write_started_ = steadyNow();
    ws_.text(true);
    ws_.async_write(net::buffer(*current_), beast::bind_front_handler(&WsSession::onWrite, self()));
  }

  void onWrite(beast::error_code ec, size_t) {
    writing_ = false;
    current_.reset();
    if (ec) {
      hardClose();  // the read loop notices and finishes
      return;
    }
    flushOnStrand();
  }

  // ---- periodic checks ----
  int tickMs() const {
    const ServerConfig& c = core_->config;
    int period = 1000;
    for (int v : {c.ws_ping_interval_ms, c.ws_idle_timeout_ms, c.ws_session_check_ms, c.write_timeout_ms})
      if (v > 0) period = std::min(period, v / 4);
    return std::max(period, 10);
  }

  void armTick() {
    tick_timer_.expires_after(std::chrono::milliseconds(tickMs()));
    tick_timer_.async_wait(beast::bind_front_handler(&WsSession::onTick, self()));
  }

  void onTick(beast::error_code ec) {
    if (ec || finished_) return;
    const ServerConfig& c = core_->config;
    const double now = steadyNow();
    dedupe_.sweep(core_->audit);
    if (!closing_) {
      if (c.ws_idle_timeout_ms > 0 && now - last_rx_ > c.ws_idle_timeout_ms / 1000.0) {
        policy_reason_ = "idle_timeout";  // not a close-reason string: the peer is not listening any more
        closing_ = true;
        closeQueue();
        hardClose();
        return;
      }
      if (writing_ && c.write_timeout_ms > 0 && now - write_started_ > c.write_timeout_ms / 1000.0) {
        policy_reason_ = "slow_consumer";
        closing_ = true;
        closeQueue();
        hardClose();
        return;
      }
      if (c.ws_ping_interval_ms > 0 && !ping_in_flight_ && now - last_ping_ >= c.ws_ping_interval_ms / 1000.0) {
        ping_in_flight_ = true;
        last_ping_ = now;
        ws_.async_ping({}, [me = self()](beast::error_code) { me->ping_in_flight_ = false; });
      }
      if (c.ws_session_check_ms > 0 && now - last_session_check_ >= c.ws_session_check_ms / 1000.0) {
        last_session_check_ = now;
        if (!sessionStillValid()) {
          armTick();
          return;
        }
      }
    }
    armTick();
  }

  // ---- closing ----
  void armGuard(int ms) {
    guard_timer_.expires_after(std::chrono::milliseconds(std::max(ms, 1)));
    guard_timer_.async_wait([me = self()](beast::error_code ec) {
      if (!ec) me->hardClose();
    });
  }

  void closeOnStrand(uint16_t code, const std::string& reason, bool policy) override {
    if (closing_ || finished_) return;
    closing_ = true;
    // kicked, logged out, expired, rate-limited, shutting down: what this
    // connection still has queued is not executed during the closing handshake
    gone_.store(true);
    if (policy) policy_reason_ = reason;
    closeQueue();
    if (!accepted_) {
      hardClose();  // still in the opening handshake: onAccept finishes
      return;
    }
    armGuard(core_->config.ws_close_grace_ms);
    websocket::close_reason why;
    why.code = code;
    why.reason.assign(reason.data(), std::min(reason.size(), kCloseReasonMax));
    ws_.async_close(why, [me = self()](beast::error_code) {
      // handshake done or failed; the pending read ends with error::closed
      me->guard_timer_.cancel();
      me->hardClose();
    });
  }

  void hardClose() {
    beast::error_code ec;
    lowest().socket().close(ec);
    if (!accepted_ && !in_hub_) finish();  // refused before the upgrade: nothing else will call finish
  }

  /// The connection is over (exactly once).
  void finish() {
    if (finished_) return;
    finished_ = true;
    closing_ = true;
    gone_.store(true);
    tick_timer_.cancel();
    guard_timer_.cancel();
    closeQueue();
    if (in_hub_) core_->hub.remove(info_.conn_id);
    notifyDisconnect();
    dedupe_.flush(core_->audit);
    if (!policy_reason_.empty()) {
      AuditEntry entry;
      entry.user = info_.user;
      entry.role = info_.role;
      entry.remote_addr = info_.remote_addr;
      entry.conn_id = info_.conn_id;
      entry.cmd = "ws.close";
      entry.ok = false;
      entry.error_code = policy_reason_;
      entry.error_text = "connection closed by the server";
      core_->audit.write(entry);
    }
    beast::error_code ec;
    lowest().socket().close(ec);
  }

  websocket::stream<Stream> ws_;
  const typename websocket::stream<Stream>::executor_type executor_;  ///< the connection's strand (a copy: usable from any thread)
  net::steady_timer tick_timer_;
  net::steady_timer guard_timer_;
  const PeerInfo peer_;
  beast::flat_buffer read_buffer_;
  std::shared_ptr<http::request<http::string_body>> request_;
  std::shared_ptr<const std::string> current_;  ///< the frame being written
  uint64_t registry_id_{0};
  bool in_hub_{false};
  bool accepted_{false};
  bool writing_{false};
  bool closing_{false};
  bool finished_{false};
  bool ping_in_flight_{false};
  double last_rx_{0.0};
  double last_ping_{0.0};
  double last_session_check_{0.0};
  double write_started_{0.0};
  double tokens_{0.0};
  double bucket_time_{0.0};
  std::string policy_reason_;
};

// =============================================================================================
// HTTP connection
// =============================================================================================
template <class Stream>
class HttpSession final : public Closable, public std::enable_shared_from_this<HttpSession<Stream>> {
 public:
  HttpSession(std::shared_ptr<Core> core, Stream&& stream, std::shared_ptr<ConnTracker::Slot> slot, PeerInfo peer)
      : core_(std::move(core)),
        stream_(std::move(stream)),
        executor_(stream_.get_executor()),
        slot_(std::move(slot)),
        peer_(std::move(peer)),
        buffer_(core_->config.max_header_bytes + core_->config.max_body_bytes + 1024) {}

  ~HttpSession() override {
    if (registry_id_ != 0) core_->unregisterConn(registry_id_);
  }

  void start() {
    registry_id_ = core_->registerConn(this->weak_from_this());
    net::dispatch(executor_, [self = this->shared_from_this()] { self->begin(); });
  }

  void shutdownNow() override {
    net::post(executor_, [self = this->shared_from_this()] { self->dropConnection(); });
  }

 private:
  using Request = http::request<http::string_body>;

  beast::tcp_stream& lowest() { return beast::get_lowest_layer(stream_); }
  const ServerConfig& config() const { return core_->config; }

  void begin() {
    if constexpr (kIsTls<Stream>) {
      lowest().expires_after(std::chrono::milliseconds(config().tls_handshake_timeout_ms));
      stream_.async_handshake(ssl::stream_base::server, [self = this->shared_from_this()](beast::error_code ec) {
        if (ec) {
          self->dropConnection();
          return;
        }
        self->readHeader();
      });
    } else {
      readHeader();
    }
  }

  // ---- reading one request ----
  /// Keep-alive: wait (at most keepalive_idle_ms) for the first bytes of the
  /// next request; from then on the header timeout applies.
  void waitNextRequest() {
    if (moved_) return;
    if (buffer_.size() > 0) {
      readHeader();
      return;
    }
    lowest().expires_after(std::chrono::milliseconds(config().keepalive_idle_ms));
    stream_.async_read_some(buffer_.prepare(1024), [self = this->shared_from_this()](beast::error_code ec, size_t n) {
      if (ec) {
        self->dropConnection();
        return;
      }
      self->buffer_.commit(n);
      self->readHeader();
    });
  }

  void readHeader() {
    parser_.emplace();
    parser_->header_limit(static_cast<std::uint32_t>(config().max_header_bytes));
    parser_->body_limit(config().max_body_bytes);
    head_ = false;
    keep_alive_ = false;
    // one deadline for the whole header block: a client that trickles bytes is cut off
    lowest().expires_after(std::chrono::milliseconds(config().header_timeout_ms));
    http::async_read_header(stream_, buffer_, *parser_,
                            beast::bind_front_handler(&HttpSession::onHeader, this->shared_from_this()));
  }

  static bool isParseError(const beast::error_code& ec) {
    return ec.category() == http::make_error_code(http::error::bad_method).category();
  }

  void onHeader(beast::error_code ec, size_t) {
    if (ec) {
      if (ec == http::error::header_limit || ec == http::error::buffer_overflow)
        sendError(http::status::request_header_fields_too_large, "bad_request", "request header too large", true);
      else if (ec == http::error::body_limit)  // the parser checks Content-Length against the limit
        sendError(http::status::payload_too_large, "bad_request", "request body too large", true);
      else if (ec == http::error::end_of_stream || !isParseError(ec))
        dropConnection();  // closed, timed out, reset
      else
        sendError(http::status::bad_request, "bad_request", "malformed HTTP request", true);
      return;
    }
    const Request& request = parser_->get();
    head_ = request.method() == http::verb::head;
    keep_alive_ = request.keep_alive();

    // 1. HTTP/1.1 with exactly one Host header
    if (request.version() != 11) {
      sendError(http::status::bad_request, "bad_request", "HTTP/1.1 is required", true);
      return;
    }
    const auto hosts = request.equal_range(http::field::host);
    if (hosts.first == hosts.second || std::next(hosts.first) != hosts.second) {
      sendError(http::status::bad_request, "bad_request", "exactly one Host header is required", true);
      return;
    }
    // 2. Host allow-list (DNS rebinding)
    const std::string host(request[http::field::host]);
    if (!hostAllowed(host, peer_.local_ip, core_->port, core_->tlsEnabled(), config().hostnames_csv)) {
      core_->auditHttp(peer_, "", Role::None, auditName(request), false, "forbidden",
                       "Host header not in the allow-list: '" + printable(host) + "'", true);
      sendError(http::status::misdirected_request, "forbidden",
                "this server is not reachable under that host name (server.hostnames)", true);
      return;
    }
    // 3. methods
    const http::verb method = request.method();
    if (method != http::verb::get && method != http::verb::head && method != http::verb::post) {
      sendError(http::status::method_not_allowed, "bad_request", "method not allowed", true, "GET, HEAD, POST");
      return;
    }
    if (method == http::verb::post) {
      const auto length = parser_->content_length();
      if (length && *length > config().max_body_bytes) {
        sendError(http::status::payload_too_large, "bad_request", "request body too large", true);
        return;
      }
      if (parser_->is_done()) {
        onBody({}, 0);
        return;
      }
      lowest().expires_after(std::chrono::milliseconds(config().body_timeout_ms));
      http::async_read(stream_, buffer_, *parser_,
                       beast::bind_front_handler(&HttpSession::onBody, this->shared_from_this()));
      return;
    }
    if (!parser_->is_done()) {  // GET / HEAD with a body
      sendError(http::status::bad_request, "bad_request", "a GET request must not have a body", true);
      return;
    }
    lowest().expires_never();
    routeGet();
  }

  void onBody(beast::error_code ec, size_t) {
    if (ec) {
      if (ec == http::error::body_limit || ec == http::error::buffer_overflow)
        sendError(http::status::payload_too_large, "bad_request", "request body too large", true);
      else if (!isParseError(ec))
        dropConnection();
      else
        sendError(http::status::bad_request, "bad_request", "malformed HTTP request", true);
      return;
    }
    lowest().expires_never();
    routePost();
  }

  // ---- helpers on a request ----
  static std::string pathOf(const Request& request) {
    const beast::string_view target = request.target();
    const size_t cut = target.find_first_of("?#");
    return std::string(cut == beast::string_view::npos ? target : target.substr(0, cut));
  }

  /// Name of a request in the audit log.
  static std::string auditName(const Request& request) {
    const std::string path = pathOf(request);
    if (path == "/ws") return "ws.connect";
    if (path == "/api/login") return "http.login";
    if (path == "/api/logout") return "http.logout";
    if (path == "/api/stop") return "stop";
    return "http.request";
  }

  /// IDENTITY (http_server.hpp): session cookie, else loopback, else nobody.
  Identity identify(const Request& request) {
    Identity who;
    std::string names;
    for (const auto& field : request) {
      names.append(field.name_string().data(), field.name_string().size());
      names.push_back(',');
    }
    // decided from the TCP peer only; a proxy header takes the status away
    who.loopback = peer_.loopback && !hasProxyHeader(names);

    // SEVERAL session cookies may arrive (cookies are not isolated by port:
    // another web service on this host can plant one with a more specific
    // Path, which the browser then sends FIRST). Every one is looked at; a
    // value that is no live session is ignored; and when they name more than
    // one live session nobody can tell which is the user's own - then none
    // of them is accepted (SEC-6: no first-cookie-wins).
    std::optional<Session> found;
    std::string found_token;
    bool ambiguous = false;
    size_t tried = 0;
    const auto cookies = request.equal_range(http::field::cookie);
    for (auto field = cookies.first; field != cookies.second && !ambiguous; ++field) {
      for (const std::string& token : cookieValues(std::string(field->value()), core_->cookieName())) {
        if (++tried > kMaxSessionCookies) {
          ambiguous = true;
          break;
        }
        const std::optional<Session> session = core_->sessions.validate(token);
        if (!session) continue;
        if (!core_->accountMatches(session->user, session->role)) {
          core_->dropAccount(session->user);
          continue;
        }
        if (found && found->id != session->id) {
          ambiguous = true;
          break;
        }
        found = session;
        found_token = token;
      }
    }
    if (found && !ambiguous) {
      who.user = found->user;
      who.role = found->role;
      who.has_session = true;
      who.session_id = found->id;
      who.token = found_token;
      return who;
    }
    if (who.loopback && config().local_role != Role::None) {
      who.user = kLocalUser;
      who.role = config().local_role;
    }
    return who;
  }

  std::string sessionCookie(const std::string& token, bool clear) const {
    std::string cookie = std::string(core_->cookieName()) + "=" + (clear ? "" : token) +
                         "; HttpOnly; SameSite=Strict; Path=/";
    if (clear)
      cookie += "; Max-Age=0";
    else if (core_->sessions.config().ttl_s > 0)
      cookie += "; Max-Age=" + std::to_string(core_->sessions.config().ttl_s);
    if (core_->tlsEnabled()) cookie += "; Secure";
    return cookie;
  }

  // ---- responses ----
  template <class Body>
  void write(http::response<Body>&& response, bool close, uint64_t payload_bytes) {
    setSecurityHeaders(response.base(), core_->tlsEnabled());
    close_after_ = close || !keep_alive_;
    response.keep_alive(!close_after_);
    auto shared = std::make_shared<http::response<Body>>(std::move(response));
    response_ = shared;
    const auto deadline = std::chrono::milliseconds(config().write_timeout_ms) +
                          std::chrono::seconds(payload_bytes / kMinSendRate);
    lowest().expires_after(deadline);
    http::async_write(stream_, *shared, beast::bind_front_handler(&HttpSession::onWrite, this->shared_from_this()));
  }

  struct ExtraHeader {
    std::string name;
    std::string value;
  };

  void sendText(http::status status, const std::string& content_type, std::string body, bool close,
                const std::vector<ExtraHeader>& extra = {}) {
    http::response<http::string_body> response(status, 11);
    response.set(http::field::content_type, content_type);
    response.set(http::field::cache_control, "no-store");
    for (const ExtraHeader& h : extra) response.insert(h.name, h.value);
    response.body() = std::move(body);
    response.prepare_payload();
    const uint64_t size = response.body().size();
    if (head_) response.body().clear();  // HEAD: the headers of the GET, no body
    write(std::move(response), close, size);
  }

  void sendJson(http::status status, const std::string& body, bool close = false,
                const std::vector<ExtraHeader>& extra = {}) {
    sendText(status, "application/json", body, close, extra);
  }

  void sendError(http::status status, const std::string& code, const std::string& text, bool close,
                 const std::string& allow = "") {
    std::vector<ExtraHeader> extra;
    if (!allow.empty()) extra.push_back({"Allow", allow});
    sendJson(status, errorBody(code, text), close, extra);
  }

  void onWrite(beast::error_code ec, size_t) {
    response_.reset();
    if (ec) {
      dropConnection();
      return;
    }
    if (close_after_) {
      gracefulClose();
      return;
    }
    waitNextRequest();
  }

  /// Close after a response: let the peer read it first (closing a socket
  /// with unread request bytes would reset the connection under the reply).
  void gracefulClose() {
    lowest().expires_after(std::chrono::milliseconds(1000));
    if constexpr (kIsTls<Stream>) {
      stream_.async_shutdown([self = this->shared_from_this()](beast::error_code) { self->dropConnection(); });
    } else {
      beast::error_code ec;
      stream_.socket().shutdown(tcp::socket::shutdown_send, ec);
      drain(0);
    }
  }

  void drain(size_t discarded) {
    if (discarded > 256 * 1024) {
      dropConnection();
      return;
    }
    buffer_.consume(buffer_.size());
    stream_.async_read_some(buffer_.prepare(4096),
                            [self = this->shared_from_this(), discarded](beast::error_code ec, size_t n) {
                              if (ec) {
                                self->dropConnection();  // EOF or the 1 s deadline
                                return;
                              }
                              self->drain(discarded + n);
                            });
  }

  void dropConnection() {
    if (login_timer_) login_timer_->cancel();
    if (moved_) return;
    beast::error_code ec;
    lowest().socket().close(ec);
  }

  // ---- routing: GET / HEAD ----
  void routeGet() {
    const Request& request = parser_->get();
    const std::string path = pathOf(request);

    if (path == "/api/version") {
      json body = {{"api", "1.0"},
                   {"core", config().core_version},
                   {"ui", config().ui_build},
                   {"sim", config().sim},
                   {"tls", core_->tlsEnabled()}};
      sendJson(http::status::ok, dumpJson(body));
      return;
    }
    if (path == "/api/session") {
      const Identity who = identify(request);
      json body = {{"authenticated", who.has_session},
                   {"user", who.user},
                   {"role", roleName(who.role)},
                   {"loopback", who.loopback},
                   {"login_required", who.role == Role::None},
                   {"sim", config().sim}};
      sendJson(http::status::ok, dumpJson(body));
      return;
    }
    if (path == "/api/login" || path == "/api/logout" || path == "/api/stop") {
      sendError(http::status::method_not_allowed, "bad_request", "use POST", false, "POST");
      return;
    }
    if (path == "/ws") {
      upgrade();
      return;
    }
    if (path.compare(0, 5, "/api/") == 0 && !mountFor(path)) {
      sendError(http::status::not_found, "not_found", "no such API endpoint", false);
      return;
    }

    // one URL -> one file
    for (const FileRoute& route : config().file_routes) {
      if (route.url != path) continue;
      if (!allowed(request, route.min_role)) return;
      serveFile(request, route.file, route.content_type, FileKind::Protected, false);
      return;
    }
    // URL prefix -> directory
    if (const StaticMount* mount = mountFor(path)) {
      if (!allowed(request, mount->min_role)) return;
      const std::string rest = "/" + std::string(request.target().substr(mount->url_prefix.size()));
      const std::optional<std::string> file = resolveStaticPath(mount->dir, rest);
      if (!file) {
        sendError(http::status::not_found, "not_found", "no such file", false);
        return;
      }
      serveFile(request, *file, "", FileKind::Protected, mount->attachment);
      return;
    }
    // the UI
    const std::optional<std::string> file = resolveStaticPath(config().web_root, std::string(request.target()));
    const std::string mock_dir = core_->web_root_real + "/js/mock/";
    // the mock backend is never served by the core; a protected file is
    // served under its own URL only (with its role check), never as a UI file
    if (!file || file->compare(0, mock_dir.size(), mock_dir) == 0 || isProtectedFile(*file)) {
      sendError(http::status::not_found, "not_found", "no such file", false);
      return;
    }
    const std::string vendor_dir = core_->web_root_real + "/vendor/";
    serveFile(request, *file, "", file->compare(0, vendor_dir.size(), vendor_dir) == 0 ? FileKind::Vendor : FileKind::Ui,
              false);
  }

  /// Does `file` (a realpath) belong to a mount or a file route with a role
  /// check? Routing compares the RAW request path with the mount prefixes, so
  /// "/%70rivate/x" or the plain directory name would otherwise reach a
  /// mount directory that lies inside the web root without the role check.
  bool isProtectedFile(const std::string& file) const {
    char real[PATH_MAX];
    for (const StaticMount& mount : config().mounts) {
      if (mount.min_role == Role::None || ::realpath(mount.dir.c_str(), real) == nullptr) continue;
      std::string dir(real);
      if (dir != "/") dir.push_back('/');
      if (file.compare(0, dir.size(), dir) == 0) return true;
    }
    for (const FileRoute& route : config().file_routes)
      if (route.min_role != Role::None && ::realpath(route.file.c_str(), real) != nullptr && file == real) return true;
    return false;
  }

  /// The mount with the longest matching prefix, or null.
  const StaticMount* mountFor(const std::string& path) const {
    const StaticMount* best = nullptr;
    for (const StaticMount& mount : config().mounts) {
      if (mount.url_prefix.empty() || path.compare(0, mount.url_prefix.size(), mount.url_prefix) != 0) continue;
      if (!best || mount.url_prefix.size() > best->url_prefix.size()) best = &mount;
    }
    return best;
  }

  /// Role check of a protected route; answers 401 / 403 itself.
  bool allowed(const Request& request, Role min_role) {
    if (min_role == Role::None) return true;
    const Identity who = identify(request);
    if (who.role == Role::None) {
      sendError(http::status::unauthorized, "unauthenticated", "login required", false);
      return false;
    }
    if (static_cast<int>(who.role) < static_cast<int>(min_role)) {
      sendError(http::status::forbidden, "forbidden", std::string("role ") + roleName(min_role) + " required", false);
      return false;
    }
    return true;
  }

  enum class FileKind { Ui, Vendor, Protected };

  static bool etagMatches(beast::string_view header, const std::string& etag) {
    auto opaque = [](beast::string_view tag) {
      while (!tag.empty() && (tag.front() == ' ' || tag.front() == '\t')) tag.remove_prefix(1);
      while (!tag.empty() && (tag.back() == ' ' || tag.back() == '\t')) tag.remove_suffix(1);
      if (tag.size() >= 2 && tag[0] == 'W' && tag[1] == '/') tag.remove_prefix(2);
      return tag;
    };
    const beast::string_view mine = opaque(etag);
    size_t start = 0;
    while (start <= header.size()) {
      size_t comma = header.find(',', start);
      if (comma == beast::string_view::npos) comma = header.size();
      const beast::string_view candidate = opaque(header.substr(start, comma - start));
      if (candidate == "*" || (!candidate.empty() && candidate == mine)) return true;
      start = comma + 1;
    }
    return false;
  }

  void serveFile(const Request& request, const std::string& file, const std::string& content_type_override,
                 FileKind kind, bool attachment) {
    http::file_body::value_type body;
    beast::error_code ec;
    body.open(file.c_str(), beast::file_mode::scan, ec);
    struct stat st {};
    if (ec || ::fstat(body.file().native_handle(), &st) != 0 || !S_ISREG(st.st_mode)) {
      sendError(http::status::not_found, "not_found", "no such file", false);
      return;
    }
    const uint64_t size = static_cast<uint64_t>(st.st_size);
    const std::string content_type = content_type_override.empty() ? mimeType(file) : content_type_override;
    const std::string etag = etagFor(size, static_cast<int64_t>(st.st_mtime));
    const char* cache = kind == FileKind::Ui ? "no-cache" : kind == FileKind::Vendor ? "max-age=86400" : "no-store";

    auto common = [&](auto& response) {
      response.set(http::field::cache_control, cache);
      if (kind != FileKind::Protected) response.set(http::field::etag, etag);
      if (startsWithNoCase(content_type, "text/html")) {
        // H is the Host header that passed the allow-list (host[:port], nothing else)
        const std::string host(request[http::field::host]);
        response.set("Content-Security-Policy",
                     "default-src 'self'; img-src 'self' data: blob:; style-src 'self' 'unsafe-inline'; "
                     "connect-src 'self' ws://" + host + " wss://" + host +
                         "; worker-src 'self' blob:; object-src 'none'; base-uri 'none'; form-action 'self'; "
                         "frame-ancestors 'none'");
      }
      if (attachment) {
        std::string name = file.substr(file.find_last_of('/') + 1);
        for (char& c : name) {
          const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' ||
                          c == '_' || c == '-';
          if (!ok) c = '_';
        }
        response.set(http::field::content_disposition, "attachment; filename=\"" + name + "\"");
      }
    };

    const auto if_none_match = request.find(http::field::if_none_match);
    if (kind != FileKind::Protected && if_none_match != request.end() && etagMatches(if_none_match->value(), etag)) {
      http::response<http::empty_body> response(http::status::not_modified, 11);
      common(response);
      write(std::move(response), false, 0);
      return;
    }
    if (head_) {
      http::response<http::empty_body> response(http::status::ok, 11);
      response.set(http::field::content_type, content_type);
      common(response);
      response.content_length(size);
      write(std::move(response), false, 0);
      return;
    }
    http::response<http::file_body> response(std::piecewise_construct, std::make_tuple(std::move(body)),
                                             std::make_tuple(http::status::ok, 11));
    response.set(http::field::content_type, content_type);
    common(response);
    response.content_length(size);
    write(std::move(response), false, size);
  }

  // ---- routing: POST ----
  void routePost() {
    const Request& request = parser_->get();
    const std::string path = pathOf(request);
    const bool known = path == "/api/login" || path == "/api/logout" || path == "/api/stop";
    if (!known) {
      if (path == "/api/version" || path == "/api/session" || path == "/ws")
        sendError(http::status::method_not_allowed, "bad_request", "use GET", false, "GET, HEAD");
      else if (path.compare(0, 5, "/api/") == 0)
        sendError(http::status::not_found, "not_found", "no such API endpoint", false);
      else
        sendError(http::status::method_not_allowed, "bad_request", "use GET", false, "GET, HEAD");
      return;
    }
    const std::string name = auditName(request);
    const beast::string_view content_type = request[http::field::content_type];
    const std::string_view ctype(content_type.data(), content_type.size());
    constexpr std::string_view kJson = "application/json";
    const bool json_type = startsWithNoCase(ctype, kJson) &&
                           (ctype.size() == kJson.size() || ctype[kJson.size()] == ';' || ctype[kJson.size()] == ' ');
    if (!json_type) {
      core_->auditHttp(peer_, "", Role::None, name, false, "bad_request", "Content-Type is not application/json", true);
      sendError(http::status::unsupported_media_type, "bad_request", "Content-Type must be application/json", false);
      return;
    }
    const Identity who = identify(request);
    // the Origin is compared with the allow-list, never with this request's Host
    const std::string origin(request[http::field::origin]);
    if (!originAllowed(origin, peer_.local_ip, core_->port, core_->tlsEnabled(), config().hostnames_csv,
                       config().extra_origins_csv, who.loopback)) {
      core_->auditHttp(peer_, who.user, who.role, name, false, "forbidden",
                       "Origin not allowed: '" + printable(origin) + "'", true);
      sendError(http::status::forbidden, "forbidden", "cross-origin request refused", false);
      return;
    }
    if (path == "/api/login")
      handleLogin(request, who);
    else if (path == "/api/logout")
      handleLogout(who);
    else
      handleStop(who);
  }

  // ---- POST /api/login ----
  struct LoginJob {
    std::string user;
    std::string password;
    Role role{Role::None};
    bool failed{false};
    int locked_s{0};  ///< > 0: the source got locked while this attempt waited - the password was NOT checked
    ~LoginJob() { OPENSSL_cleanse(password.data(), password.size()); }  // also when a waiting attempt is dropped
  };

  void handleLogin(const Request& request, const Identity& who) {
    bool too_deep = false;
    const json doc = parseLimited(request.body(), &too_deep);
    const bool shape = !too_deep && doc.is_object() && doc.size() == 2 && doc.contains("user") &&
                       doc["user"].is_string() && doc.contains("password") && doc["password"].is_string();
    if (!shape) {
      core_->auditHttp(peer_, "", Role::None, "http.login", false, "bad_request", "malformed login request", true);
      sendError(http::status::bad_request, "bad_request", "expected {\"user\": string, \"password\": string}", false);
      return;
    }
    auto job = std::make_shared<LoginJob>();
    job->user = doc["user"].get<std::string>();
    job->password = doc["password"].get<std::string>();

    const int wait = core_->limiter.retryAfter(peer_.ip, job->user, who.loopback);
    if (wait > 0) {
      OPENSSL_cleanse(job->password.data(), job->password.size());
      core_->auditHttp(peer_, printable(job->user), Role::None, "http.login", false, "rate_limited",
                       "too many login attempts", true);
      sendJson(http::status::too_many_requests, errorBody("rate_limited", "too many login attempts - try again later"),
               false, {{"Retry-After", std::to_string(wait)}});
      return;
    }
    // THROTTLE (auth.hpp): the source network - or the panel - had failures;
    // this attempt waits before its password is checked. A timer on this
    // connection's strand: neither an I/O thread nor the auth worker sleeps.
    const int delay_ms = std::min(core_->limiter.delayMs(peer_.ip, job->user, who.loopback), kMaxLoginDelayMs);
    if (delay_ms <= 0) {
      queueLogin(job, who.token, who.loopback);
      return;
    }
    auto timer = std::make_shared<net::steady_timer>(executor_);
    login_timer_ = timer;  // dropConnection() cancels it (stop() does not wait for a throttled login)
    timer->expires_after(std::chrono::milliseconds(delay_ms));
    timer->async_wait([self = this->shared_from_this(), timer, job, old_token = who.token,
                       loopback = who.loopback](beast::error_code ec) {
      self->login_timer_.reset();
      if (ec || self->core_->stopping.load() || !self->lowest().socket().is_open()) {
        self->dropConnection();  // ~LoginJob wipes the password
        return;
      }
      self->queueLogin(job, old_token, loopback);
    });
  }

  /// Strand: hand a login to the auth worker (the password check never runs
  /// on an I/O thread).
  void queueLogin(const std::shared_ptr<LoginJob>& job, const std::string& old_token, bool loopback) {
    auto self = this->shared_from_this();
    const bool queued = core_->auth.post(
        [self, job, old_token, loopback] {
          // Attempts sent in parallel all passed retryAfter() before the
          // first failure was known: ask again here and record the outcome
          // here, on the one auth thread, so that a lock takes effect for
          // the very next attempt in the queue.
          Core& core = *self->core_;
          try {
            job->locked_s = core.limiter.lockedFor(self->peer_.ip, job->user, loopback);
            if (job->locked_s == 0) {
              job->role = core.users.verify(job->user, job->password);
              if (job->role == Role::None)
                core.limiter.onFailure(self->peer_.ip, job->user, loopback);
              else
                core.limiter.onSuccess(self->peer_.ip, job->user, loopback);
            }
          } catch (...) {
            job->failed = true;
          }
          OPENSSL_cleanse(job->password.data(), job->password.size());
          net::post(self->executor_,
                    [self, job, old_token, loopback] { self->onLoginChecked(*job, old_token, loopback); });
        },
        static_cast<size_t>(std::max(1, config().login_queue)));
    if (!queued) {
      OPENSSL_cleanse(job->password.data(), job->password.size());
      core_->auditHttp(peer_, printable(job->user), Role::None, "http.login", false, "rate_limited",
                       "too many logins in progress", true);
      sendJson(http::status::too_many_requests, errorBody("rate_limited", "too many logins in progress - try again"),
               false, {{"Retry-After", "1"}});
    }
  }

  void authEvent(AuthEvent::Kind kind, const std::string& user, Role role) {
    AuthEvent event;
    event.kind = kind;
    event.user = user;
    event.role = role;
    event.remote_addr = peer_.addr;
    try {
      core_->handler.onAuthEvent(event);
    } catch (...) {
      logLine("onAuthEvent threw");
    }
  }

  /// Strand, after the auth worker checked the password.
  void onLoginChecked(const LoginJob& job, const std::string& old_token, bool /*loopback*/) {
    if (job.failed) {
      core_->auditHttp(peer_, printable(job.user), Role::None, "http.login", false, "internal", "password check failed",
                       false);
      sendError(http::status::internal_server_error, "internal", "the login could not be checked", false);
      return;
    }
    if (job.locked_s > 0) {
      core_->auditHttp(peer_, printable(job.user), Role::None, "http.login", false, "rate_limited",
                       "too many login attempts", true);
      sendJson(http::status::too_many_requests, errorBody("rate_limited", "too many login attempts - try again later"),
               false, {{"Retry-After", std::to_string(job.locked_s)}});
      return;
    }
    if (job.role == Role::None) {
      // the attempted name goes to the audit log only (it may be a mistyped password)
      core_->auditHttp(peer_, printable(job.user), Role::None, "http.login", false, "unauthenticated",
                       "wrong user or password", false);
      authEvent(AuthEvent::Kind::LoginFailed, "", Role::None);
      sendError(http::status::unauthorized, "unauthenticated", "wrong user or password", false);
      return;
    }
    // a still valid session that came with the request is replaced
    if (!old_token.empty()) {
      const std::string old_id = core_->sessions.revoke(old_token);
      if (!old_id.empty()) {
        core_->noteSessionEnded(old_id);
        core_->hub.disconnectSessions({old_id}, "logged_out");
      }
    }
    std::vector<std::string> evicted;
    std::string token;
    {
      // sessions of a password that robot_mitsu_passwd replaced end BEFORE
      // the session of this login (made with the new password) exists
      std::lock_guard<std::mutex> lock(core_->credential_mutex);
      core_->applyCredentialChangesLocked(job.user);
      token = core_->sessions.create(job.user, job.role, peer_.ip, &evicted);
    }
    for (const std::string& id : evicted) core_->noteSessionEnded(id);
    core_->hub.disconnectSessions(evicted, "session_expired");
    if (token.empty()) {
      core_->auditHttp(peer_, job.user, job.role, "http.login", false, "internal", "no session could be created", false);
      sendError(http::status::internal_server_error, "internal", "no session could be created", false);
      return;
    }
    core_->auditHttp(peer_, job.user, job.role, "http.login", true, "", "", false);
    authEvent(AuthEvent::Kind::Login, job.user, job.role);
    const json body = {{"ok", true}, {"user", job.user}, {"role", roleName(job.role)}};
    sendJson(http::status::ok, dumpJson(body), false, {{"Set-Cookie", sessionCookie(token, false)}});
  }

  // ---- POST /api/logout ----
  void handleLogout(const Identity& who) {
    if (!who.has_session) {
      core_->auditHttp(peer_, "", Role::None, "http.logout", false, "unauthenticated", "no session", true);
      sendJson(http::status::unauthorized, errorBody("unauthenticated", "not logged in"), false,
               {{"Set-Cookie", sessionCookie("", true)}});
      return;
    }
    const std::string id = core_->sessions.revoke(who.token);
    core_->noteSessionEnded(who.session_id);
    core_->hub.disconnectSessions({id.empty() ? who.session_id : id}, "logged_out");
    core_->auditHttp(peer_, who.user, who.role, "http.logout", true, "", "", false);
    authEvent(AuthEvent::Kind::Logout, who.user, who.role);
    sendJson(http::status::ok, "{\"ok\":true}", false, {{"Set-Cookie", sessionCookie("", true)}});
  }

  // ---- POST /api/stop ----
  static http::status statusOfError(const std::string& code) {
    if (code == "unauthenticated") return http::status::unauthorized;
    if (code == "forbidden") return http::status::forbidden;
    if (code == "rate_limited") return http::status::too_many_requests;
    if (code == "bad_request" || code == "bad_args") return http::status::bad_request;
    if (code == "internal" || code == "not_implemented") return http::status::internal_server_error;
    return http::status::conflict;  // a refusal of the application (state, PLC ...)
  }

  void handleStop(const Identity& who) {
    if (static_cast<int>(who.role) < static_cast<int>(Role::Viewer)) {
      core_->auditHttp(peer_, "", Role::None, "stop", false, "unauthenticated", "login required", true);
      sendError(http::status::unauthorized, "unauthenticated", "login required", false);
      return;
    }
    // The body is not interpreted: a STOP is never refused for its payload.
    ClientInfo client;
    client.conn_id = 0;
    client.user = who.user;
    client.role = who.role;
    client.remote_addr = peer_.addr;
    client.loopback = who.loopback;
    client.session_id = who.session_id;
    client.since_s = wallNow();
    CommandMeta meta;
    meta.received_s = steadyNow();
    meta.http = true;

    auto self = this->shared_from_this();
    const bool posted = core_->urgent.post([self, client, meta] {
      Core& core = *self->core_;
      const CommandReply reply = core.execute(client, "stop", json::object(), meta);
      AuditEntry entry;
      entry.user = client.user;
      entry.role = client.role;
      entry.remote_addr = client.remote_addr;
      entry.conn_id = 0;
      entry.cmd = "stop";
      entry.ok = reply.ok;
      entry.error_code = reply.error_code;
      entry.error_text = reply.error_text;
      if (!reply.ok || reply.audit) core.audit.write(entry);  // every STOP over HTTP leaves a line
      if (reply.ok && reply.audit && !client.session_id.empty()) core.sessions.touch(client.session_id);
      net::post(self->executor_, [self, reply] {
        if (reply.ok) {
          const std::string data = (reply.data && !reply.data->is_null()) ? dumpJson(*reply.data) : std::string("{}");
          self->sendJson(http::status::ok, "{\"ok\":true,\"data\":" + data + "}");
        } else {
          self->sendJson(statusOfError(reply.error_code),
                         errorBody(reply.error_code.empty() ? "internal" : reply.error_code, reply.error_text));
        }
      });
    });
    if (!posted) sendError(http::status::service_unavailable, "busy", "the server is shutting down", true);
  }

  // ---- GET /ws ----
  void upgrade() {
    Request& request = parser_->get();
    if (!websocket::is_upgrade(request)) {
      sendJson(http::status::upgrade_required, errorBody("bad_request", "WebSocket upgrade expected"), false,
               {{"Upgrade", "websocket"}});
      return;
    }
    const Identity who = identify(request);
    if (static_cast<int>(who.role) < static_cast<int>(Role::Viewer)) {
      core_->auditHttp(peer_, "", Role::None, "ws.connect", false, "unauthenticated", "login required", true);
      sendError(http::status::unauthorized, "unauthenticated", "login required", false);
      return;
    }
    const std::string origin(request[http::field::origin]);
    if (!originAllowed(origin, peer_.local_ip, core_->port, core_->tlsEnabled(), config().hostnames_csv,
                       config().extra_origins_csv, who.loopback)) {
      core_->auditHttp(peer_, who.user, who.role, "ws.connect", false, "forbidden",
                       "Origin not allowed: '" + printable(origin) + "'", true);
      sendError(http::status::forbidden, "forbidden", "cross-origin WebSocket refused", false);
      return;
    }
    // hand the stream over; this object does nothing with it afterwards
    lowest().expires_never();
    moved_ = true;
    startWsSession(core_, std::move(stream_), slot_, peer_, parser_->release(), who);
  }

  const std::shared_ptr<Core> core_;
  Stream stream_;
  const typename Stream::executor_type executor_;  ///< the connection's strand (a copy: valid after the stream moved on)
  const std::shared_ptr<ConnTracker::Slot> slot_;
  const PeerInfo peer_;
  beast::flat_buffer buffer_;
  std::optional<http::request_parser<http::string_body>> parser_;
  std::shared_ptr<void> response_;
  std::shared_ptr<net::steady_timer> login_timer_;  ///< a login waiting out its throttle delay
  uint64_t registry_id_{0};
  bool head_{false};
  bool keep_alive_{false};
  bool close_after_{false};
  bool moved_{false};  ///< the stream now belongs to a WebSocket session
};

}  // namespace rmc::server::detail
