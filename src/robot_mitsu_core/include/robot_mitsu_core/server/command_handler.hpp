// robot_mitsu_core/server/command_handler.hpp
//
// The seam between server/ and the rest of the core. server/ includes NO
// header of another module (not even common/): everything it needs from the
// application comes through the two abstract classes below.
//
//   CommandHandler  implemented by app/ (CoreApp). The server calls it for
//                   every command (WebSocket, and POST /api/stop), for
//                   connection life-cycle and for login / logout notices.
//   Broadcaster     implemented by server/ (WsHub). app/ pushes `state` and
//                   `event` frames through it.
//
// WIRE FORMAT (docs/API.md 3): the server parses the client frame
// {"id":..,"cmd":"..","args":{..}}, calls handleCommand(), and sends
// {"type":"reply","id":..,"ok":true,"data":{..}} or
// {"type":"reply","id":..,"ok":false,"error":{"code":"..","text":".."}}.
//
// FRAME LIMITS (binding; a frame that breaks one is answered by the server
// itself with code "bad_request" - or closes the socket where stated - and
// reaches NEITHER the handler NOR the audit log's args):
//   * size <= ServerConfig::max_ws_message_bytes (64 KiB), else close 1009;
//   * valid UTF-8 JSON, ONE object, nesting depth <= kMaxJsonDepth (8),
//     enforced DURING parsing (nlohmann parser callback) so that a deeply
//     nested frame can never make dump() / redactArgs() recurse deeply;
//   * `id`: a number, or a string of at most kMaxIdBytes (64) bytes;
//   * `cmd`: 1..kMaxCmdBytes (64) characters of [a-z0-9_.]; an invalid cmd is
//     never echoed in full (reply text and audit line carry the first 64
//     bytes, non-printable bytes replaced by '?');
//   * `args`: an object, or absent (= {}).
//   * RATE: a token bucket per connection, ServerConfig::cmd_rate_per_s (50)
//     with burst cmd_burst (100). Exceeding it closes the socket with 1008
//     "rate_limited".
//
// THREADING OF COMMANDS (binding - this is what bounds the latency of STOP)
//   * handleCommand() is NEVER called on an I/O thread (the threads that read
//     and write sockets). An I/O thread only parses the frame, stamps it with
//     its receive time (CommandMeta::received_s) and hands it on.
//   * ORDINARY commands run on the COMMAND POOL (ServerConfig::command_threads,
//     default 4, at least 2). One connection's ordinary commands are executed
//     strictly one after another in arrival order, and their replies leave in
//     that order; different connections run concurrently.
//   * URGENT commands (ServerConfig::urgent_cmds - app/ passes
//     kUrgentCommands: "stop", "jog.stop") are executed AT ONCE on the URGENT
//     LANE: one extra thread that runs nothing else, so it is never occupied
//     by a slow command. An urgent command does not wait for an earlier
//     ordinary command of the same connection; its reply may OVERTAKE the
//     reply of that earlier command (docs/API.md 3.2). Two urgent commands
//     run one after the other.
//   * POST /api/stop is handled like the urgent command "stop" (same lane),
//     with CommandMeta::http == true and client.conn_id == 0.
//   * A command that waited before it could be dispatched still reaches the
//     handler, with its true receive time: app/ refuses the motion-starting
//     ones that are too old (app/command_table.hpp kStaleCommandMs).
//   * onConnect / onDisconnect / onAuthEvent are called on an I/O thread and
//     must only store / enqueue (onDisconnect: release the control token and
//     hand the jog stop to the urgent lane - app/ documents how).
//   The handler may therefore block for what a command needs (a few short PLC
//   writes, one file operation, the 1 s wait of `reset`): it delays only the
//   later ordinary commands of the same connection, never a STOP, never the
//   state frames, never another client.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json_fwd.hpp>

namespace rmc::server {

inline constexpr int kMaxJsonDepth = 8;
inline constexpr size_t kMaxIdBytes = 64;
inline constexpr size_t kMaxCmdBytes = 64;

enum class Role { None = 0, Viewer = 1, Operator = 2, Engineer = 3 };
constexpr const char* roleName(Role r) {
  switch (r) {
    case Role::None: return "none";
    case Role::Viewer: return "viewer";
    case Role::Operator: return "operator";
    case Role::Engineer: return "engineer";
  }
  return "none";
}
/// "viewer" | "operator" | "engineer" -> role; anything else (also "none")
/// -> Role::None. Header-only, complete.
inline Role roleFromName(const std::string& name) {
  if (name == "viewer") return Role::Viewer;
  if (name == "operator") return Role::Operator;
  if (name == "engineer") return Role::Engineer;
  return Role::None;
}

/// Who is on the other end of a WebSocket. Fixed for the life of the
/// connection (a role change, logout or session expiry closes the socket).
struct ClientInfo {
  uint64_t conn_id{0};       ///< unique per core run, never reused, > 0 (0 = a plain HTTP request: POST /api/stop)
  std::string user;          ///< account name; "local" for a loopback client without a session
  Role role{Role::None};
  std::string remote_addr;   ///< "ip:port" of the TCP peer
  bool loopback{false};      ///< TCP peer is 127.0.0.0/8 or ::1 AND the request carried no proxy header (http_server.hpp IDENTITY)
  std::string session_id;    ///< short public id of the session (NOT the cookie token); "" for local
  double since_s{0.0};       ///< wall-clock seconds since the epoch when the WebSocket was accepted
};

/// Per-command facts the server knows and the handler needs.
struct CommandMeta {
  /// When the frame was READ from the socket, seconds on the steady clock
  /// (std::chrono::steady_clock::now().time_since_epoch() as double - the
  /// same expression as rmc::steadyNowS() in common/cancel.hpp).
  double received_s{0.0};
  bool http{false};          ///< true: POST /api/stop, no WebSocket behind it
};

/// Reply of one command.
struct CommandReply {
  bool ok{true};
  std::string error_code;                  ///< when !ok: docs/API.md error table
  std::string error_text;                  ///< when !ok: operator text
  std::shared_ptr<nlohmann::json> data;    ///< optional `data` object (null = omitted)
  /// false = do not write this command to the audit log (keepalives, reads).
  /// Refusals are audited regardless of this flag, but IDENTICAL refusals
  /// (same connection, command and error code) at most once per second, the
  /// next line carrying `repeats` (audit.hpp).
  /// The server also takes `ok && audit` as "the user did something": only
  /// such a command refreshes the idle timer of the session
  /// (SessionStore::touch).
  bool audit{true};
};

/// A login / logout seen by the HTTP side (docs/API.md 4.2: events `login`,
/// `login_failed`, `logout`, source "auth").
struct AuthEvent {
  enum class Kind { Login, LoginFailed, Logout, SessionExpired };
  Kind kind{Kind::Login};
  std::string user;          ///< the ACCOUNT for Login / Logout / SessionExpired; EMPTY for LoginFailed
                             ///< (the attempted name is written to the audit log only - it may be a mistyped password)
  Role role{Role::None};
  std::string remote_addr;   ///< "ip:port"
};

class CommandHandler {
 public:
  virtual ~CommandHandler() = default;

  /// A WebSocket was accepted (after all upgrade checks). I/O thread; must
  /// not block.
  virtual void onConnect(const ClientInfo& client) = 0;
  /// The WebSocket is gone (closed, error, kicked). Called exactly once per
  /// onConnect, on an I/O thread, possibly while a command of that
  /// connection is still executing on the pool. app/ releases the control
  /// token and stops a jog here.
  virtual void onDisconnect(const ClientInfo& client) = 0;
  /// A login / logout / expiry happened on the HTTP side. I/O thread; must
  /// only enqueue. app/ turns it into an `event` of source "auth" (sent to
  /// engineers only) and keeps it in the event history.
  virtual void onAuthEvent(const AuthEvent& event) = 0;

  /// Execute one command. Called on a command-pool thread or on the urgent
  /// lane (see THREADING OF COMMANDS). Long motions are started on the
  /// worker and reported through state / event frames. Must not throw (the
  /// server answers "internal" if it does).
  virtual CommandReply handleCommand(const ClientInfo& client, const std::string& cmd, const nlohmann::json& args,
                                     const CommandMeta& meta) = 0;
};

/// Outgoing frames. Thread-safe; never blocks on a slow client.
class Broadcaster {
 public:
  virtual ~Broadcaster() = default;

  /// Send a `state` frame to every client. LATEST WINS: a client that has
  /// not finished sending the previous state frame gets only the newest one
  /// (older unsent state frames are dropped), so a slow link never builds a
  /// backlog.
  virtual void broadcastState(std::shared_ptr<const std::string> frame) = 0;
  /// Send any other frame (`event`) to every client, in order. A client
  /// whose queue exceeds the configured limit is disconnected.
  virtual void broadcast(std::shared_ptr<const std::string> frame) = 0;
  /// Like broadcast(), but only to connections whose role is >= min_role
  /// (events of source "auth" go to engineers only).
  virtual void broadcastMinRole(Role min_role, std::shared_ptr<const std::string> frame) = 0;
  /// Send a frame to one client (no-op when it is gone).
  virtual void sendTo(uint64_t conn_id, std::shared_ptr<const std::string> frame) = 0;
  /// Close one client's WebSocket with code 1008 and `reason` as the close
  /// reason string (docs/API.md 3: "logged_out", "kicked" ...).
  virtual void disconnect(uint64_t conn_id, const std::string& reason) = 0;
  /// Close every WebSocket of an account (role changed, account removed or
  /// disabled, password set by an engineer).
  virtual void disconnectUser(const std::string& user, const std::string& reason) = 0;
  /// Close every WebSocket that belongs to one of these sessions
  /// (ClientInfo::session_id) - the ids SessionStore::revoke* returned. Used
  /// where the caller's own connection must stay open
  /// (account.set_password: "other sessions are revoked").
  virtual void disconnectSessions(const std::vector<std::string>& session_ids, const std::string& reason) = 0;

  virtual size_t clientCount() const = 0;
  virtual std::vector<ClientInfo> clients() const = 0;
};

}  // namespace rmc::server
