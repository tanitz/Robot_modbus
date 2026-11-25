// FROZEN SKELETON STUB of server/auth.hpp (architect-owned - do NOT edit, do NOT delete).
// It is compiled into the library rmc_server_stub, which is linked AFTER the
// real library rmc_server: the linker takes this file only while NOTHING in
// src/server/*.cpp defines these functions yet. Implement the header in your own
// file(s) under src/server/ - ALL functions of it at once (a "multiple
// definition" link error means a part is still missing; see docs/BUILD.md 2).
// Every login fails.
#include "robot_mitsu_core/server/auth.hpp"

namespace rmc::server {

namespace {
AuthStatus ni(const char* what) { return AuthStatus::Error("not_implemented", std::string("server::") + what + ": not implemented"); }
}  // namespace

// ---- primitives ----
std::vector<uint8_t> pbkdf2Sha256(const std::string&, const std::vector<uint8_t>&, int, int) { return {}; }
bool constantTimeEqual(const std::vector<uint8_t>&, const std::vector<uint8_t>&) { return false; }
std::vector<uint8_t> randomBytes(int) { return {}; }
std::string base64Encode(const std::vector<uint8_t>&) { return ""; }
std::optional<std::vector<uint8_t>> base64Decode(const std::string&) { return std::nullopt; }
std::string randomToken(int) { return ""; }
AuthStatus checkUserName(const std::string&) { return ni("checkUserName"); }
AuthStatus checkPassword(const std::string&) { return ni("checkPassword"); }

// ---- UserDb ----
struct UserDb::Impl {
  std::string path;
};
UserDb::UserDb(std::string path) : impl_(new Impl{std::move(path)}) {}
UserDb::~UserDb() = default;
const std::string& UserDb::path() const { return impl_->path; }
AuthStatus UserDb::load() { return ni("UserDb::load"); }
size_t UserDb::count() const { return 0; }
std::vector<UserInfo> UserDb::list() const { return {}; }
std::optional<UserInfo> UserDb::find(const std::string&) const { return std::nullopt; }
Role UserDb::verify(const std::string&, const std::string&) { return Role::None; }
AuthStatus UserDb::add(const std::string&, const std::string&, Role) { return ni("UserDb::add"); }
AuthStatus UserDb::remove(const std::string&) { return ni("UserDb::remove"); }
AuthStatus UserDb::setPassword(const std::string&, const std::string&) { return ni("UserDb::setPassword"); }
AuthStatus UserDb::setRole(const std::string&, Role) { return ni("UserDb::setRole"); }
AuthStatus UserDb::setDisabled(const std::string&, bool) { return ni("UserDb::setDisabled"); }

// ---- SessionStore ----
struct SessionStore::Impl {
  SessionConfig config;
};
SessionStore::SessionStore(SessionConfig config) : impl_(new Impl{config}) {}
SessionStore::~SessionStore() = default;
std::string SessionStore::create(const std::string&, Role, const std::string&, std::vector<std::string>*) { return ""; }
std::optional<Session> SessionStore::validate(const std::string&) { return std::nullopt; }
void SessionStore::touch(const std::string&) {}
bool SessionStore::alive(const std::string&) { return false; }
std::string SessionStore::revoke(const std::string&) { return ""; }
std::vector<std::string> SessionStore::revokeUser(const std::string&) { return {}; }
std::vector<std::string> SessionStore::revokeUserExcept(const std::string&, const std::string&) { return {}; }
size_t SessionStore::size() const { return 0; }
const SessionConfig& SessionStore::config() const { return impl_->config; }

// ---- LoginRateLimiter ----
std::string rateKeyOfIp(const std::string&) { return "?"; }
struct LoginRateLimiter::Impl {
  RateLimitConfig config;
};
LoginRateLimiter::LoginRateLimiter(RateLimitConfig config) : impl_(new Impl{config}) {}
LoginRateLimiter::~LoginRateLimiter() = default;
int LoginRateLimiter::retryAfter(const std::string&, const std::string&, bool) { return 0; }
void LoginRateLimiter::onFailure(const std::string&, const std::string&, bool) {}
void LoginRateLimiter::onSuccess(const std::string&, const std::string&, bool) {}

}  // namespace rmc::server
