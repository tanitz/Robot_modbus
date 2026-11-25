// robot_mitsu_core/server/auth.hpp
//
// Accounts, password hashing, sessions and the login rate limit.
// Crypto by OpenSSL (PKCS5_PBKDF2_HMAC, RAND_bytes, CRYPTO_memcmp).
//
// USERS FILE (JSON, written atomically, mode 0600; its directory is created
// with mode 0700). Default location: ~/.config/robot_mitsu_core/users.json -
// deliberately NOT under the data directory, which by default is the git
// work tree shared with the old GUI (password hashes must not end up in a
// commit):
//   {
//     "version": 1,
//     "users": [
//       { "name": "eng1", "role": "engineer", "algo": "pbkdf2-sha256",
//         "iterations": 600000, "salt": "<base64, 16 bytes>",
//         "hash": "<base64, 32 bytes>", "disabled": false }
//     ]
//   }
// Rules: name 1..32 chars of [A-Za-z0-9_.-], unique, not "local"; role one of
// viewer / operator / engineer; iterations >= 200000 (kMinIterations) - an
// entry below that or with another algo is REFUSED at load (the whole file is
// refused: the server then has no users). New hashes are written with
// kDefaultIterations; an entry with fewer (but >= kMinIterations) is
// re-hashed at that user's next successful login. Password: 8..128 bytes.
// The LAST enabled engineer cannot be removed, disabled or demoted.
//
// THREADING: every class here is thread-safe.
//
// NOTES OF THE IMPLEMENTATION (server implementer; additions, nothing above
// is changed):
//   * The users file is shared with robot_mitsu_passwd. After load() a UserDb
//     follows the file: every accessor compares the file's identity (inode,
//     size, mtime) and re-reads it when it changed, so an account added,
//     disabled or removed with the tool takes effect without a restart (the
//     HTTP server closes the sessions of an account that is gone, disabled
//     or has another role within its 5 s session check). A file that became
//     unusable leaves NO users (fail closed). Mutations take an advisory
//     lock (flock on the directory, at most 2 s) around read-modify-write.
//   * After a load that failed (invalid_file / io_error) every mutation is
//     refused with invalid_file: add() must not replace a damaged file that
//     may still hold the other accounts.
//   * Unknown keys in the file are refused (invalid_file); salt 16..64 bytes,
//     iterations kMinIterations..10 000 000, at most 256 accounts.
//   * SessionConfig::ttl_s / idle_s <= 0 switch that limit off.
//   * (review) A password changed with robot_mitsu_passwd while the core runs
//     ends the sessions of that account too: UserDb::takeCredentialChanges().
//   * LoginRateLimiter::onSuccess clears the (account, address) key only -
//     the network key keeps its failures (a valid low-privilege account must
//     not reset the slow-down for guesses at other accounts).
//   * (final round, SEC-1 / SEC-4) Only the pair (account, source ADDRESS) is
//     ever LOCKED. The source network and loopback are THROTTLED: further
//     attempts are delayed (LoginRateLimiter::delayMs), never refused - see
//     the class comment. defaultUsersFile() is the one place that knows where
//     the users file is when nobody names it (DEP-14).
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "robot_mitsu_core/server/command_handler.hpp"

namespace rmc::server {

inline constexpr int kMinIterations = 200000;       ///< ARCHITECTURE 6 floor: older entries still load
inline constexpr int kDefaultIterations = 600000;   ///< OWASP figure for PBKDF2-HMAC-SHA256
inline constexpr int kSaltBytes = 16;
inline constexpr int kHashBytes = 32;
inline constexpr int kPasswordMinLen = 8;
inline constexpr int kPasswordMaxLen = 128;
inline constexpr const char* kSessionCookie = "rmc_session";            ///< cookie name without TLS
inline constexpr const char* kSessionCookieTls = "__Host-rmc_session";  ///< cookie name with TLS (Secure, Path=/, no Domain)
inline constexpr const char* kLocalUser = "local";

/// Result type of server/ (it does not use common/result.hpp).
struct AuthStatus {
  bool ok{true};
  std::string code;   ///< "bad_args" | "not_found" | "exists" | "io_error" | "invalid_file" | "forbidden" | "last_engineer"
  std::string text;
  static AuthStatus Ok() { return {}; }
  static AuthStatus Error(std::string code, std::string text) { return {false, std::move(code), std::move(text)}; }
};

// ---- primitives ----------------------------------------------------------------
/// PBKDF2-HMAC-SHA256. Empty vector on an OpenSSL failure.
std::vector<uint8_t> pbkdf2Sha256(const std::string& password, const std::vector<uint8_t>& salt, int iterations,
                                  int out_len = kHashBytes);
/// Constant-time comparison (false when the lengths differ).
bool constantTimeEqual(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b);
/// Cryptographically secure random bytes; empty on failure.
std::vector<uint8_t> randomBytes(int n);
std::string base64Encode(const std::vector<uint8_t>& data);
/// nullopt on invalid input.
std::optional<std::vector<uint8_t>> base64Decode(const std::string& text);
/// URL-safe token (base64url without padding) of n random bytes.
std::string randomToken(int n_bytes = 32);

// ---- accounts ---------------------------------------------------------------------
struct UserInfo {
  std::string name;
  Role role{Role::None};
  bool disabled{false};
};

class UserDb {
 public:
  /// Does not read the file; call load().
  explicit UserDb(std::string path);
  ~UserDb();
  UserDb(const UserDb&) = delete;
  UserDb& operator=(const UserDb&) = delete;

  const std::string& path() const;
  /// Missing file = no users, ok. Invalid file = no users, error invalid_file
  /// (the file is left untouched).
  AuthStatus load();

  size_t count() const;                     ///< enabled accounts
  std::vector<UserInfo> list() const;
  std::optional<UserInfo> find(const std::string& name) const;

  /// Check a login. ALWAYS runs one full PBKDF2 of kDefaultIterations (also
  /// for an unknown or disabled user and for a name that fails
  /// checkUserName - against a dummy salt) and compares in constant time.
  /// -> the role, or Role::None. After a SUCCESSFUL check of an entry stored
  /// with fewer than kDefaultIterations the entry is re-hashed and saved
  /// (best effort: a save error is ignored, the login still succeeds).
  /// Blocks for the PBKDF2 (some 100 ms): the HTTP server calls it on its
  /// auth worker thread only, command handlers on a pool thread.
  Role verify(const std::string& name, const std::string& password);

  /// Each mutation saves the file atomically; on a save error the in-memory
  /// state is rolled back and io_error returned.
  AuthStatus add(const std::string& name, const std::string& password, Role role);
  AuthStatus remove(const std::string& name);
  AuthStatus setPassword(const std::string& name, const std::string& password);
  AuthStatus setRole(const std::string& name, Role role);
  AuthStatus setDisabled(const std::string& name, bool disabled);

  /// (added by the server review) Accounts whose stored password (salt /
  /// hash) was changed by ANOTHER process since the previous call - i.e.
  /// `robot_mitsu_passwd passwd <name>` while the core runs - each name
  /// once. A change made through THIS object (setPassword, the re-hash at
  /// login) is not reported: its caller decides which sessions end. The
  /// HTTP server ends every session and WebSocket of a reported account
  /// (`account_changed`): a changed password must lock out whoever holds an
  /// old session cookie. Thread-safe; re-reads the file when it changed.
  std::vector<std::string> takeCredentialChanges();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/// (final round, DEP-14) The users file when none is named: $ROBOT_MITSU_USERS
/// when set and not empty, else ~/.config/robot_mitsu_core/users.json (HOME,
/// else the passwd entry of the user); "" when there is no home directory.
/// robot_mitsu_passwd (without --file) uses it; the core must use the SAME
/// function for an empty server.users_file, or the tool creates accounts in a
/// file the core never reads.
std::string defaultUsersFile();

/// Name / password rules (used by UserDb and robot_mitsu_passwd).
AuthStatus checkUserName(const std::string& name);
AuthStatus checkPassword(const std::string& password);

// ---- sessions ------------------------------------------------------------------------
struct Session {
  std::string id;        ///< short public id (first 8 chars of a hash of the token)
  std::string user;
  Role role{Role::None};
  std::string remote_ip; ///< where it was created (informational)
  double created_s{0};   ///< steady seconds
  double last_seen_s{0};
};

struct SessionConfig {
  int ttl_s{12 * 3600};   ///< absolute lifetime (also the cookie's Max-Age)
  /// Expires when the USER did nothing for this long. Only touch() counts -
  /// the server calls it for commands that were executed and are audited
  /// (CommandReply ok && audit). An open WebSocket, state frames, `hello`,
  /// `ping`, jog keepalives and read-only commands do NOT keep a session
  /// alive: an engineer who walks away from the shared panel is logged out.
  int idle_s{30 * 60};
  int max_sessions{64};          ///< in total; beyond it the oldest session of the account with the MOST sessions is evicted
  int max_sessions_per_user{4};  ///< beyond it the oldest session of THAT user is evicted
};

class SessionStore {
 public:
  explicit SessionStore(SessionConfig config = {});
  ~SessionStore();
  SessionStore(const SessionStore&) = delete;
  SessionStore& operator=(const SessionStore&) = delete;

  /// New session -> the secret cookie token (randomToken(32)). Applies
  /// max_sessions_per_user / max_sessions; `evicted` (may be nullptr)
  /// receives the public ids of sessions that had to go (the server closes
  /// their WebSockets, reason "session_expired").
  std::string create(const std::string& user, Role role, const std::string& remote_ip,
                     std::vector<std::string>* evicted = nullptr);
  /// Look a token up. nullopt when unknown / expired (ttl or idle). Does NOT
  /// refresh the idle timer.
  std::optional<Session> validate(const std::string& token);
  /// User activity on this session: refresh its idle timer (see SessionConfig::idle_s).
  void touch(const std::string& session_id);
  /// true while the session exists and has not expired. Called by the server
  /// before every command and every 5 s per WebSocket.
  bool alive(const std::string& session_id);
  /// Remove one session by its token -> its public id ("" when unknown).
  std::string revoke(const std::string& token);
  /// Remove every session of an account (role change, removal, password set
  /// by an engineer) -> the public ids removed.
  std::vector<std::string> revokeUser(const std::string& user);
  /// Remove every session of an account EXCEPT `keep_session_id`
  /// (account.set_password: the caller stays logged in) -> the ids removed.
  std::vector<std::string> revokeUserExcept(const std::string& user, const std::string& keep_session_id);
  size_t size() const;
  const SessionConfig& config() const;
  /// (added by the server implementer) Move this store's clock FORWARD by
  /// `seconds` (<= 0 is ignored): sessions age as if that time had passed.
  /// For tests of ttl / idle expiry; it can only end sessions earlier.
  void advanceClock(double seconds);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// ---- login rate limit --------------------------------------------------------------------
struct RateLimitConfig {
  int max_failures{5};      ///< within window_s ...
  int window_s{60};
  int lock_s{30};           ///< ... locks the (account, address) key for this long; doubles per further lock
  int max_lock_s{900};
  int global_per_s{20};     ///< login attempts per second over ALL sources; beyond it 429 (retry after 1 s)
  size_t max_keys{4096};    ///< size of the key table (least recently used entries are dropped)
  // (final round) THROTTLE - a delay before the password check, never a refusal:
  int net_delay_ms{500};          ///< per failure of the source NETWORK from the max_failures-th within window_s on ...
  int net_delay_max_ms{4000};     ///< ... up to this
  int loopback_delay_ms{250};     ///< the same for all loopback peers together (the panel is slowed down, never locked)
  int loopback_delay_max_ms{1000};
};

/// The network a remote address is throttled as: an IPv4 address -> its
/// /24 ("192.168.3.0/24"), an IPv6 address -> its /64, an IPv4-mapped IPv6
/// address like the IPv4 one; unparsable text -> "?". Pure.
std::string rateKeyOfIp(const std::string& remote_ip);

/// (final round) The source a remote address is LOCKED as: an IPv4 address
/// (also IPv4-mapped) -> that address ("192.168.3.20"); an IPv6 address ->
/// its /64 (one host owns the whole prefix); unparsable text -> "?". Pure.
std::string addressKeyOfIp(const std::string& remote_ip);

/// Login rate limit (HTTP 429 + Retry-After). KEYS (binding; changed in the
/// final round, SEC-1: the network key used to be a lock, which let one
/// device keep every host of its /24 locked out):
///   * LOCK: the pair (account, source address - addressKeyOfIp) and nothing
///     else. max_failures wrong passwords within window_s lock THAT account
///     from THAT address for lock_s (doubling up to max_lock_s). Neither the
///     account as a whole nor another host of the same network is ever
///     refused because of somebody else's failures;
///   * THROTTLE: the source network (rateKeyOfIp). From the max_failures-th
///     failure of a network within window_s on, every further attempt from
///     that network is DELAYED by delayMs() (net_delay_ms per failure, at
///     most net_delay_max_ms) before its password is checked. A correct
///     password is still accepted;
///   * an attempted name longer than 32 bytes or failing checkUserName is
///     counted under the one account key "<invalid>" (attacker-chosen
///     strings never become keys);
///   * LOOPBACK peers are never locked. Their failures are counted under one
///     key and slow further loopback attempts down (loopback_delay_ms per
///     failure, at most loopback_delay_max_ms); besides that the global cap
///     and the single auth worker bound them.
/// The key table holds at most max_keys entries.
class LoginRateLimiter {
 public:
  explicit LoginRateLimiter(RateLimitConfig config = {});
  ~LoginRateLimiter();
  LoginRateLimiter(const LoginRateLimiter&) = delete;
  LoginRateLimiter& operator=(const LoginRateLimiter&) = delete;

  /// 0 = an attempt is allowed now (and is counted against the global cap),
  /// else the seconds to wait.
  int retryAfter(const std::string& remote_ip, const std::string& user, bool loopback);
  void onFailure(const std::string& remote_ip, const std::string& user, bool loopback);
  void onSuccess(const std::string& remote_ip, const std::string& user, bool loopback);
  /// (added by the server review) Seconds the (account, address) pair is
  /// still locked for, 0 = not locked. Unlike
  /// retryAfter() it counts nothing against the global cap. The HTTP server
  /// asks again on its auth worker right before UserDb::verify and records
  /// the outcome there, so that attempts sent in parallel (which all passed
  /// retryAfter() before the first failure was known) can not get more than
  /// max_failures password checks out of one window.
  int lockedFor(const std::string& remote_ip, const std::string& user, bool loopback);
  /// (final round) Milliseconds to WAIT before the password of this attempt
  /// is checked (0 = none): the throttle of the source network, or of
  /// loopback. Counts nothing and refuses nothing. The caller waits without
  /// blocking the thread that checks other logins (the HTTP server uses a
  /// timer; a command handler on a pool thread may sleep), then goes on with
  /// lockedFor() / verify / onFailure|onSuccess as before.
  int delayMs(const std::string& remote_ip, const std::string& user, bool loopback);
  /// (added by the server implementer) Move this limiter's clock FORWARD by
  /// `seconds` (<= 0 is ignored). For tests of windows and locks.
  void advanceClock(double seconds);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::server
