// server/auth.hpp - accounts, password hashing, sessions, login rate limit.
//
// Crypto by OpenSSL only: PKCS5_PBKDF2_HMAC (password hashes), RAND_bytes
// (salts, session tokens), CRYPTO_memcmp (comparison), SHA-256 (the session
// table is keyed by the hash of the cookie token, so that neither a memory
// dump nor a timing difference of the table lookup gives a token away).
#include "robot_mitsu_core/server/auth.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <pwd.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <list>
#include <mutex>
#include <thread>
#include <unordered_map>

#include <nlohmann/json.hpp>
#include <openssl/crypto.h>
#include <openssl/evp.h>
#include <openssl/rand.h>

namespace rmc::server {

namespace {

constexpr size_t kMaxUsersFileBytes = 1u << 20;
constexpr size_t kMaxUsers = 256;
constexpr int kMaxIterations = 10'000'000;  ///< sanity bound for a hand-edited file
constexpr int kMaxSaltBytes = 64;
constexpr const char* kAlgo = "pbkdf2-sha256";
constexpr const char* kInvalidUserKey = "<invalid>";

double steadyNow() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

std::string errnoText(int err) {
  char buf[128];
  // GNU strerror_r returns the message pointer (it may not use buf)
  return std::string(::strerror_r(err, buf, sizeof buf));
}

std::string hexOf(const uint8_t* data, size_t n) {
  static const char kHex[] = "0123456789abcdef";
  std::string out;
  out.reserve(n * 2);
  for (size_t i = 0; i < n; ++i) {
    out.push_back(kHex[data[i] >> 4]);
    out.push_back(kHex[data[i] & 15]);
  }
  return out;
}

std::array<uint8_t, 32> sha256(const std::string& text) {
  std::array<uint8_t, 32> out{};
  unsigned int len = 0;
  if (EVP_Digest(text.data(), text.size(), out.data(), &len, EVP_sha256(), nullptr) != 1 || len != out.size())
    out.fill(0);
  return out;
}

std::string dirOf(const std::string& path) {
  const size_t slash = path.find_last_of('/');
  if (slash == std::string::npos) return ".";
  if (slash == 0) return "/";
  return path.substr(0, slash);
}

/// mkdir -p; directories that had to be created get `mode`.
bool makeDirs(const std::string& dir, mode_t mode, std::string* error) {
  if (dir.empty() || dir == "." || dir == "/") return true;
  struct stat st {};
  if (::stat(dir.c_str(), &st) == 0) {
    if (S_ISDIR(st.st_mode)) return true;
    *error = dir + ": not a directory";
    return false;
  }
  if (!makeDirs(dirOf(dir), mode, error)) return false;
  if (::mkdir(dir.c_str(), mode) != 0 && errno != EEXIST) {
    *error = dir + ": " + errnoText(errno);
    return false;
  }
  return true;
}

bool writeAll(int fd, const std::string& data) {
  size_t done = 0;
  while (done < data.size()) {
    const ssize_t n = ::write(fd, data.data() + done, data.size() - done);
    if (n < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    done += static_cast<size_t>(n);
  }
  return true;
}

/// Write `content` to `path` atomically (temp file in the same directory,
/// fsync, rename, fsync of the directory). The file gets mode 0600.
bool atomicWrite0600(const std::string& path, const std::string& content, std::string* error) {
  const std::string dir = dirOf(path);
  if (!makeDirs(dir, 0700, error)) return false;
  const std::string tmp = path + ".tmp." + std::to_string(::getpid()) + "." + randomToken(6);
  const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
  if (fd < 0) {
    *error = tmp + ": " + errnoText(errno);
    return false;
  }
  bool ok = ::fchmod(fd, 0600) == 0 && writeAll(fd, content) && ::fsync(fd) == 0;
  int err = errno;
  if (::close(fd) != 0 && ok) {
    ok = false;
    err = errno;
  }
  if (ok && ::rename(tmp.c_str(), path.c_str()) != 0) {
    ok = false;
    err = errno;
  }
  if (!ok) {
    *error = path + ": " + errnoText(err);
    ::unlink(tmp.c_str());
    return false;
  }
  const int dfd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (dfd >= 0) {
    ::fsync(dfd);  // durability of the rename; the content is already safe either way
    ::close(dfd);
  }
  return true;
}

/// Advisory lock on the directory of the users file, so that the core and
/// robot_mitsu_passwd never interleave a read-modify-write. Bounded wait.
class DirLock {
 public:
  explicit DirLock(const std::string& dir) {
    fd_ = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd_ < 0) {
      locked_ = errno == ENOENT;  // nothing to protect yet (first write creates the directory)
      return;
    }
    for (int attempt = 0; attempt < 200; ++attempt) {  // up to 2 s
      if (::flock(fd_, LOCK_EX | LOCK_NB) == 0) {
        locked_ = true;
        return;
      }
      if (errno != EWOULDBLOCK && errno != EINTR) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  ~DirLock() {
    if (fd_ >= 0) {
      ::flock(fd_, LOCK_UN);
      ::close(fd_);
    }
  }
  DirLock(const DirLock&) = delete;
  DirLock& operator=(const DirLock&) = delete;
  bool locked() const { return locked_; }

 private:
  int fd_{-1};
  bool locked_{false};
};

struct IpParsed {
  std::array<uint8_t, 16> bytes{};
  int len{0};
};

IpParsed parseIp(const std::string& text) {
  IpParsed out;
  if (text.empty() || text.size() > 64 || text.find('\0') != std::string::npos) return out;
  in_addr v4{};
  if (inet_pton(AF_INET, text.c_str(), &v4) == 1) {
    std::memcpy(out.bytes.data(), &v4, 4);
    out.len = 4;
    return out;
  }
  in6_addr v6{};
  if (inet_pton(AF_INET6, text.c_str(), &v6) == 1) {
    static const uint8_t kMapped[12] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xff};
    if (std::memcmp(v6.s6_addr, kMapped, 12) == 0) {
      std::memcpy(out.bytes.data(), v6.s6_addr + 12, 4);
      out.len = 4;
    } else {
      std::memcpy(out.bytes.data(), v6.s6_addr, 16);
      out.len = 16;
    }
  }
  return out;
}

}  // namespace

// ---- primitives ---------------------------------------------------------------------

std::vector<uint8_t> pbkdf2Sha256(const std::string& password, const std::vector<uint8_t>& salt, int iterations,
                                  int out_len) {
  if (iterations < 1 || out_len < 1 || out_len > 1024) return {};
  std::vector<uint8_t> out(static_cast<size_t>(out_len));
  static const uint8_t kNoSalt = 0;
  const uint8_t* salt_ptr = salt.empty() ? &kNoSalt : salt.data();
  if (PKCS5_PBKDF2_HMAC(password.data(), static_cast<int>(password.size()), salt_ptr, static_cast<int>(salt.size()),
                        iterations, EVP_sha256(), out_len, out.data()) != 1)
    return {};
  return out;
}

bool constantTimeEqual(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
  if (a.size() != b.size()) return false;
  if (a.empty()) return true;
  return CRYPTO_memcmp(a.data(), b.data(), a.size()) == 0;
}

std::vector<uint8_t> randomBytes(int n) {
  if (n < 1 || n > 4096) return {};
  std::vector<uint8_t> out(static_cast<size_t>(n));
  if (RAND_bytes(out.data(), n) != 1) return {};
  return out;
}

std::string base64Encode(const std::vector<uint8_t>& data) {
  static const char kAlphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve((data.size() + 2) / 3 * 4);
  size_t i = 0;
  for (; i + 2 < data.size(); i += 3) {
    const uint32_t v = (uint32_t{data[i]} << 16) | (uint32_t{data[i + 1]} << 8) | data[i + 2];
    out.push_back(kAlphabet[(v >> 18) & 63]);
    out.push_back(kAlphabet[(v >> 12) & 63]);
    out.push_back(kAlphabet[(v >> 6) & 63]);
    out.push_back(kAlphabet[v & 63]);
  }
  if (i + 1 == data.size()) {
    const uint32_t v = uint32_t{data[i]} << 16;
    out.push_back(kAlphabet[(v >> 18) & 63]);
    out.push_back(kAlphabet[(v >> 12) & 63]);
    out += "==";
  } else if (i + 2 == data.size()) {
    const uint32_t v = (uint32_t{data[i]} << 16) | (uint32_t{data[i + 1]} << 8);
    out.push_back(kAlphabet[(v >> 18) & 63]);
    out.push_back(kAlphabet[(v >> 12) & 63]);
    out.push_back(kAlphabet[(v >> 6) & 63]);
    out.push_back('=');
  }
  return out;
}

std::optional<std::vector<uint8_t>> base64Decode(const std::string& text) {
  if (text.size() % 4 != 0) return std::nullopt;
  auto value = [](char c) -> int {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
  };
  std::vector<uint8_t> out;
  out.reserve(text.size() / 4 * 3);
  for (size_t i = 0; i < text.size(); i += 4) {
    const bool last = i + 4 == text.size();
    int pad = 0;
    if (last && text[i + 3] == '=') pad = text[i + 2] == '=' ? 2 : 1;
    int v[4] = {0, 0, 0, 0};
    for (int k = 0; k < 4 - pad; ++k) {
      v[k] = value(text[i + static_cast<size_t>(k)]);
      if (v[k] < 0) return std::nullopt;
    }
    const uint32_t word = (static_cast<uint32_t>(v[0]) << 18) | (static_cast<uint32_t>(v[1]) << 12) |
                          (static_cast<uint32_t>(v[2]) << 6) | static_cast<uint32_t>(v[3]);
    // canonical form only: the unused low bits must be zero
    if (pad == 2 && (word & 0xffff) != 0) return std::nullopt;
    if (pad == 1 && (word & 0xff) != 0) return std::nullopt;
    out.push_back(static_cast<uint8_t>(word >> 16));
    if (pad < 2) out.push_back(static_cast<uint8_t>(word >> 8));
    if (pad < 1) out.push_back(static_cast<uint8_t>(word));
  }
  return out;
}

std::string randomToken(int n_bytes) {
  const std::vector<uint8_t> bytes = randomBytes(n_bytes);
  if (bytes.empty()) return "";
  std::string out = base64Encode(bytes);
  while (!out.empty() && out.back() == '=') out.pop_back();
  for (char& c : out) {
    if (c == '+') c = '-';
    if (c == '/') c = '_';
  }
  return out;
}

AuthStatus checkUserName(const std::string& name) {
  if (name.empty() || name.size() > 32) return AuthStatus::Error("bad_args", "user name: 1 to 32 characters");
  for (char c : name) {
    const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' ||
                    c == '.' || c == '-';
    if (!ok) return AuthStatus::Error("bad_args", "user name: only letters, digits, '_', '.' and '-' are allowed");
  }
  if (name == kLocalUser) return AuthStatus::Error("bad_args", "user name: \"local\" is reserved");
  return AuthStatus::Ok();
}

AuthStatus checkPassword(const std::string& password) {
  if (password.size() < static_cast<size_t>(kPasswordMinLen))
    return AuthStatus::Error("bad_args", "password: at least " + std::to_string(kPasswordMinLen) + " characters");
  if (password.size() > static_cast<size_t>(kPasswordMaxLen))
    return AuthStatus::Error("bad_args", "password: at most " + std::to_string(kPasswordMaxLen) + " bytes");
  return AuthStatus::Ok();
}

// ---- UserDb ---------------------------------------------------------------------------

namespace {

struct UserEntry {
  std::string name;
  Role role{Role::None};
  int iterations{0};
  std::vector<uint8_t> salt;
  std::vector<uint8_t> hash;
  bool disabled{false};
};

/// What identifies one version of the file on disk.
struct FileStamp {
  bool exists{false};
  dev_t dev{0};
  ino_t ino{0};
  off_t size{0};
  int64_t mtime_s{0};
  long mtime_ns{0};
  bool operator==(const FileStamp& o) const {
    return exists == o.exists && dev == o.dev && ino == o.ino && size == o.size && mtime_s == o.mtime_s &&
           mtime_ns == o.mtime_ns;
  }
};

FileStamp stampOf(const std::string& path) {
  FileStamp s;
  struct stat st {};
  if (::stat(path.c_str(), &st) != 0) return s;
  s.exists = true;
  s.dev = st.st_dev;
  s.ino = st.st_ino;
  s.size = st.st_size;
  s.mtime_s = st.st_mtim.tv_sec;
  s.mtime_ns = st.st_mtim.tv_nsec;
  return s;
}

AuthStatus invalidFile(const std::string& path, const std::string& what) {
  return AuthStatus::Error("invalid_file", path + ": " + what);
}

/// Parse and validate the whole file content. All or nothing.
AuthStatus parseUsers(const std::string& path, const std::string& content, std::vector<UserEntry>* out) {
  using nlohmann::json;
  const json doc = json::parse(content, nullptr, /*allow_exceptions=*/false, /*ignore_comments=*/false);
  if (doc.is_discarded()) return invalidFile(path, "not valid JSON");
  if (!doc.is_object()) return invalidFile(path, "top level must be an object");
  for (auto it = doc.begin(); it != doc.end(); ++it)
    if (it.key() != "version" && it.key() != "users") return invalidFile(path, "unknown key \"" + it.key() + "\"");
  const auto version = doc.find("version");
  if (version == doc.end() || !version->is_number_integer() || version->get<int64_t>() != 1)
    return invalidFile(path, "\"version\" must be 1");
  const auto users = doc.find("users");
  if (users == doc.end() || !users->is_array()) return invalidFile(path, "\"users\" must be an array");
  if (users->size() > kMaxUsers) return invalidFile(path, "more than " + std::to_string(kMaxUsers) + " accounts");

  std::vector<UserEntry> list;
  size_t index = 0;
  for (const json& u : *users) {
    const std::string where = "users[" + std::to_string(index++) + "]";
    if (!u.is_object()) return invalidFile(path, where + " must be an object");
    for (auto it = u.begin(); it != u.end(); ++it) {
      const std::string& k = it.key();
      if (k != "name" && k != "role" && k != "algo" && k != "iterations" && k != "salt" && k != "hash" &&
          k != "disabled")
        return invalidFile(path, where + ": unknown key \"" + k + "\"");
    }
    auto text = [&](const char* key, std::string* value) {
      const auto it = u.find(key);
      if (it == u.end() || !it->is_string()) return false;
      *value = it->get<std::string>();
      return true;
    };
    UserEntry e;
    std::string role, algo, salt, hash;
    if (!text("name", &e.name) || !checkUserName(e.name).ok) return invalidFile(path, where + ".name is not a valid user name");
    const std::string who = where + " (" + e.name + ")";
    if (!text("role", &role) || (e.role = roleFromName(role)) == Role::None)
      return invalidFile(path, who + ".role must be viewer, operator or engineer");
    if (!text("algo", &algo) || algo != kAlgo) return invalidFile(path, who + ".algo must be \"pbkdf2-sha256\"");
    const auto iterations = u.find("iterations");
    if (iterations == u.end() || !iterations->is_number_integer())
      return invalidFile(path, who + ".iterations must be a whole number");
    const int64_t n = iterations->get<int64_t>();
    if (n < kMinIterations || n > kMaxIterations)
      return invalidFile(path, who + ".iterations must be " + std::to_string(kMinIterations) + ".." +
                                   std::to_string(kMaxIterations));
    e.iterations = static_cast<int>(n);
    if (!text("salt", &salt)) return invalidFile(path, who + ".salt must be a base64 string");
    auto salt_bytes = base64Decode(salt);
    if (!salt_bytes || salt_bytes->size() < static_cast<size_t>(kSaltBytes) ||
        salt_bytes->size() > static_cast<size_t>(kMaxSaltBytes))
      return invalidFile(path, who + ".salt must be base64 of at least 16 bytes");
    e.salt = std::move(*salt_bytes);
    if (!text("hash", &hash)) return invalidFile(path, who + ".hash must be a base64 string");
    auto hash_bytes = base64Decode(hash);
    if (!hash_bytes || hash_bytes->size() != static_cast<size_t>(kHashBytes))
      return invalidFile(path, who + ".hash must be base64 of 32 bytes");
    e.hash = std::move(*hash_bytes);
    const auto disabled = u.find("disabled");
    if (disabled != u.end()) {
      if (!disabled->is_boolean()) return invalidFile(path, who + ".disabled must be true or false");
      e.disabled = disabled->get<bool>();
    }
    for (const UserEntry& other : list)
      if (other.name == e.name) return invalidFile(path, who + ": duplicate user name");
    list.push_back(std::move(e));
  }
  *out = std::move(list);
  return AuthStatus::Ok();
}

std::string serializeUsers(const std::vector<UserEntry>& users) {
  using nlohmann::ordered_json;
  ordered_json list = ordered_json::array();
  for (const UserEntry& e : users) {
    ordered_json u = ordered_json::object();
    u["name"] = e.name;
    u["role"] = roleName(e.role);
    u["algo"] = kAlgo;
    u["iterations"] = e.iterations;
    u["salt"] = base64Encode(e.salt);
    u["hash"] = base64Encode(e.hash);
    u["disabled"] = e.disabled;
    list.push_back(std::move(u));
  }
  ordered_json doc = ordered_json::object();
  doc["version"] = 1;
  doc["users"] = std::move(list);
  return doc.dump(2) + "\n";
}

size_t enabledEngineers(const std::vector<UserEntry>& users) {
  return static_cast<size_t>(std::count_if(users.begin(), users.end(), [](const UserEntry& e) {
    return e.role == Role::Engineer && !e.disabled;
  }));
}

bool makeHash(const std::string& password, UserEntry* e) {
  e->salt = randomBytes(kSaltBytes);
  if (e->salt.empty()) return false;
  e->hash = pbkdf2Sha256(password, e->salt, kDefaultIterations, kHashBytes);
  e->iterations = kDefaultIterations;
  return !e->hash.empty();
}

}  // namespace

struct UserDb::Impl {
  explicit Impl(std::string p) : path(std::move(p)) {
    dummy_salt = randomBytes(kSaltBytes);
    if (dummy_salt.empty()) dummy_salt.assign(static_cast<size_t>(kSaltBytes), 0x5a);
  }

  const std::string path;
  std::mutex write_mutex;    ///< serialises mutations (taken before DirLock and `mutex`)
  mutable std::mutex mutex;  ///< guards the fields below; never held across a write or a lock wait
  std::vector<UserEntry> users;
  bool loaded_once{false};   ///< load() was called (or a mutation loaded the file)
  bool load_failed{false};   ///< the file on disk could not be used: mutations are refused
  std::string load_error;
  FileStamp stamp;           ///< the version of the file `users` reflects
  std::vector<uint8_t> dummy_salt;
  bool writing{false};       ///< mutate() of THIS object is between its write and its commit
  std::vector<std::string> credential_changes;  ///< takeCredentialChanges(); at most kMaxUsers names

  /// A re-read found other content: remember the accounts whose password
  /// was changed by another process (robot_mitsu_passwd).
  void noteCredentialChangesLocked(const std::vector<UserEntry>& before) {
    for (const UserEntry& now : users) {
      for (const UserEntry& old : before) {
        if (old.name != now.name) continue;
        if ((old.hash != now.hash || old.salt != now.salt) &&
            std::find(credential_changes.begin(), credential_changes.end(), now.name) == credential_changes.end() &&
            credential_changes.size() < kMaxUsers)
          credential_changes.push_back(now.name);
        break;
      }
    }
  }

  AuthStatus loadLocked() {
    // what a reload is compared with: only a list that was read successfully
    // before, and not while this object itself is writing the file (the new
    // content is then its own - the caller of the mutation deals with sessions)
    const bool compare = loaded_once && !load_failed && !writing;
    const std::vector<UserEntry> before = compare ? users : std::vector<UserEntry>();
    const AuthStatus status = readFileLocked();
    if (status.ok && compare) noteCredentialChangesLocked(before);
    return status;
  }

  AuthStatus readFileLocked() {
    loaded_once = true;
    users.clear();
    load_failed = false;
    load_error.clear();
    stamp = stampOf(path);

    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
      if (errno == ENOENT) return AuthStatus::Ok();  // no file = no users
      load_failed = true;
      load_error = path + ": " + errnoText(errno);
      return AuthStatus::Error("io_error", load_error);
    }
    std::string content;
    AuthStatus status = AuthStatus::Ok();
    struct stat st {};
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
      status = invalidFile(path, "not a regular file");
    } else if (static_cast<size_t>(st.st_size) > kMaxUsersFileBytes) {
      status = invalidFile(path, "file too large");
    } else {
      content.resize(static_cast<size_t>(st.st_size));
      size_t done = 0;
      while (done < content.size()) {
        const ssize_t n = ::read(fd, content.data() + done, content.size() - done);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) break;
        done += static_cast<size_t>(n);
      }
      if (done != content.size()) status = AuthStatus::Error("io_error", path + ": short read");
      // the stamp must describe exactly the bytes that were read
      stamp.exists = true;
      stamp.dev = st.st_dev;
      stamp.ino = st.st_ino;
      stamp.size = st.st_size;
      stamp.mtime_s = st.st_mtim.tv_sec;
      stamp.mtime_ns = st.st_mtim.tv_nsec;
    }
    ::close(fd);
    if (status.ok) status = parseUsers(path, content, &users);
    if (!status.ok) {
      users.clear();
      load_failed = true;
      load_error = status.text;
    }
    return status;
  }

  /// The file is shared with robot_mitsu_passwd: an account added, removed or
  /// disabled there takes effect here without a restart.
  void refreshLocked() {
    if (!loaded_once) return;
    if (stampOf(path) == stamp) return;
    (void)loadLocked();  // an unusable file leaves no users (fail closed); load_error says why
  }

  const UserEntry* findLocked(const std::string& name) const {
    for (const UserEntry& e : users)
      if (e.name == name) return &e;
    return nullptr;
  }

  /// Commit a list that was just written to disk (data mutex held).
  void commitLocked(std::vector<UserEntry> next) {
    users = std::move(next);
    stamp = stampOf(path);
    loaded_once = true;
    load_failed = false;
    load_error.clear();
  }

  /// Common frame of every mutation. Lock order: write_mutex (one mutation
  /// of this process at a time) -> DirLock (other processes) -> `mutex`
  /// (data; held only for the short read of the file and the commit). The
  /// atomic write with its fsync runs WITHOUT `mutex`, so the readers on
  /// the I/O threads (find() per request) never wait for the disk or for
  /// the advisory lock of robot_mitsu_passwd.
  template <typename Change>
  AuthStatus mutate(Change&& change) {
    std::lock_guard<std::mutex> write_lock(write_mutex);
    DirLock dir_lock(dirOf(path));
    if (!dir_lock.locked()) return AuthStatus::Error("io_error", path + ": the users file is locked by another process");
    std::vector<UserEntry> next;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!loaded_once || !(stampOf(path) == stamp)) (void)loadLocked();
      if (load_failed)
        return AuthStatus::Error("invalid_file", "the users file can not be used (" + load_error +
                                                     ") - repair or remove it before changing accounts");
      next = users;
    }
    const AuthStatus status = change(next);
    if (!status.ok) return status;
    {
      std::lock_guard<std::mutex> lock(mutex);
      writing = true;  // a reader that re-reads the file meanwhile sees OUR change, not a foreign one
    }
    std::string error;
    const bool written = atomicWrite0600(path, serializeUsers(next), &error);
    std::lock_guard<std::mutex> lock(mutex);
    writing = false;
    if (!written) return AuthStatus::Error("io_error", error);
    commitLocked(std::move(next));
    return AuthStatus::Ok();
  }
};

UserDb::UserDb(std::string path) : impl_(new Impl(std::move(path))) {}
UserDb::~UserDb() = default;

const std::string& UserDb::path() const { return impl_->path; }

AuthStatus UserDb::load() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->loadLocked();
}

size_t UserDb::count() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->refreshLocked();
  return static_cast<size_t>(
      std::count_if(impl_->users.begin(), impl_->users.end(), [](const UserEntry& e) { return !e.disabled; }));
}

std::vector<UserInfo> UserDb::list() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->refreshLocked();
  std::vector<UserInfo> out;
  out.reserve(impl_->users.size());
  for (const UserEntry& e : impl_->users) out.push_back(UserInfo{e.name, e.role, e.disabled});
  return out;
}

std::optional<UserInfo> UserDb::find(const std::string& name) const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->refreshLocked();
  if (const UserEntry* e = impl_->findLocked(name)) return UserInfo{e->name, e->role, e->disabled};
  return std::nullopt;
}

std::vector<std::string> UserDb::takeCredentialChanges() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->refreshLocked();
  std::vector<std::string> out;
  out.swap(impl_->credential_changes);
  return out;
}

Role UserDb::verify(const std::string& name, const std::string& password) {
  // Take a copy of the entry; the PBKDF2 runs without the lock.
  UserEntry entry;
  bool found = false;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->refreshLocked();
    if (name.size() <= 32) {
      if (const UserEntry* e = impl_->findLocked(name)) {
        entry = *e;
        found = true;
      }
    }
  }

  // Same work for every outcome: an unknown, invalid or disabled account
  // costs one PBKDF2 of kDefaultIterations, like a real one.
  const bool password_usable = password.size() <= static_cast<size_t>(kPasswordMaxLen);
  bool match = false;
  int spent = 0;
  if (found) {
    const std::vector<uint8_t> hash = pbkdf2Sha256(password, entry.salt, entry.iterations, kHashBytes);
    spent = entry.iterations;
    match = !hash.empty() && constantTimeEqual(hash, entry.hash) && password_usable;
  } else {
    const std::vector<uint8_t> hash = pbkdf2Sha256(password, impl_->dummy_salt, kDefaultIterations, kHashBytes);
    spent = kDefaultIterations;
    // compare against something, so the unknown-user path has the same shape
    (void)constantTimeEqual(hash, std::vector<uint8_t>(static_cast<size_t>(kHashBytes), 0));
  }
  const bool success = found && match && !entry.disabled;
  if (!success) {
    // an entry stored with a lower cost must not answer faster than "unknown user"
    if (spent < kDefaultIterations)
      (void)pbkdf2Sha256(password, impl_->dummy_salt, kDefaultIterations - spent, kHashBytes);
    return Role::None;
  }

  if (entry.iterations < kDefaultIterations) {
    // Upgrade the stored hash to the current cost (best effort).
    UserEntry upgraded = entry;
    if (makeHash(password, &upgraded)) {
      // only when nobody changed the entry in the meantime; a save error is
      // ignored (the login still succeeds)
      (void)impl_->mutate([&](std::vector<UserEntry>& users) {
        for (UserEntry& e : users) {
          if (e.name == entry.name && e.hash == entry.hash && e.salt == entry.salt) {
            e.salt = upgraded.salt;
            e.hash = upgraded.hash;
            e.iterations = upgraded.iterations;
            return AuthStatus::Ok();
          }
        }
        return AuthStatus::Error("not_found", "entry changed meanwhile");
      });
    }
  }
  return entry.role;
}

AuthStatus UserDb::add(const std::string& name, const std::string& password, Role role) {
  AuthStatus status = checkUserName(name);
  if (!status.ok) return status;
  status = checkPassword(password);
  if (!status.ok) return status;
  if (role == Role::None) return AuthStatus::Error("bad_args", "role: must be viewer, operator or engineer");
  UserEntry entry;
  entry.name = name;
  entry.role = role;
  if (!makeHash(password, &entry)) return AuthStatus::Error("io_error", "password hashing failed (OpenSSL)");
  return impl_->mutate([&](std::vector<UserEntry>& users) {
    for (const UserEntry& e : users)
      if (e.name == name) return AuthStatus::Error("exists", "user \"" + name + "\" already exists");
    if (users.size() >= kMaxUsers)
      return AuthStatus::Error("bad_args", "at most " + std::to_string(kMaxUsers) + " accounts");
    users.push_back(entry);
    return AuthStatus::Ok();
  });
}

AuthStatus UserDb::remove(const std::string& name) {
  return impl_->mutate([&](std::vector<UserEntry>& users) {
    const auto it = std::find_if(users.begin(), users.end(), [&](const UserEntry& e) { return e.name == name; });
    if (it == users.end()) return AuthStatus::Error("not_found", "user \"" + name + "\" does not exist");
    if (it->role == Role::Engineer && !it->disabled && enabledEngineers(users) <= 1)
      return AuthStatus::Error("last_engineer", "\"" + name + "\" is the last enabled engineer account");
    users.erase(it);
    return AuthStatus::Ok();
  });
}

AuthStatus UserDb::setPassword(const std::string& name, const std::string& password) {
  const AuthStatus status = checkPassword(password);
  if (!status.ok) return status;
  UserEntry hashed;
  if (!makeHash(password, &hashed)) return AuthStatus::Error("io_error", "password hashing failed (OpenSSL)");
  return impl_->mutate([&](std::vector<UserEntry>& users) {
    for (UserEntry& e : users) {
      if (e.name != name) continue;
      e.salt = hashed.salt;
      e.hash = hashed.hash;
      e.iterations = hashed.iterations;
      return AuthStatus::Ok();
    }
    return AuthStatus::Error("not_found", "user \"" + name + "\" does not exist");
  });
}

AuthStatus UserDb::setRole(const std::string& name, Role role) {
  if (role == Role::None) return AuthStatus::Error("bad_args", "role: must be viewer, operator or engineer");
  return impl_->mutate([&](std::vector<UserEntry>& users) {
    for (UserEntry& e : users) {
      if (e.name != name) continue;
      if (e.role == Role::Engineer && role != Role::Engineer && !e.disabled && enabledEngineers(users) <= 1)
        return AuthStatus::Error("last_engineer", "\"" + name + "\" is the last enabled engineer account");
      e.role = role;
      return AuthStatus::Ok();
    }
    return AuthStatus::Error("not_found", "user \"" + name + "\" does not exist");
  });
}

AuthStatus UserDb::setDisabled(const std::string& name, bool disabled) {
  return impl_->mutate([&](std::vector<UserEntry>& users) {
    for (UserEntry& e : users) {
      if (e.name != name) continue;
      if (disabled && !e.disabled && e.role == Role::Engineer && enabledEngineers(users) <= 1)
        return AuthStatus::Error("last_engineer", "\"" + name + "\" is the last enabled engineer account");
      e.disabled = disabled;
      return AuthStatus::Ok();
    }
    return AuthStatus::Error("not_found", "user \"" + name + "\" does not exist");
  });
}

// ---- SessionStore -----------------------------------------------------------------------

struct SessionStore::Impl {
  explicit Impl(SessionConfig c) : config(c) {}

  const SessionConfig config;
  mutable std::mutex mutex;
  std::unordered_map<std::string, Session> by_key;  ///< hex(SHA-256(token)) -> session
  double clock_offset{0.0};

  double now() const { return steadyNow() + clock_offset; }

  static std::string keyOf(const std::string& token) {
    const auto digest = sha256(token);
    return hexOf(digest.data(), digest.size());
  }
  static std::string idOf(const std::string& token) {
    const auto digest = sha256("rmc-session-id:" + token);
    return hexOf(digest.data(), 4);  // 8 hex characters
  }

  bool expired(const Session& s, double t) const {
    if (config.ttl_s > 0 && t - s.created_s >= config.ttl_s) return true;
    if (config.idle_s > 0 && t - s.last_seen_s >= config.idle_s) return true;
    return false;
  }

  void purgeLocked(double t) {
    for (auto it = by_key.begin(); it != by_key.end();)
      it = expired(it->second, t) ? by_key.erase(it) : std::next(it);
  }

  std::unordered_map<std::string, Session>::iterator findIdLocked(const std::string& id) {
    return std::find_if(by_key.begin(), by_key.end(), [&](const auto& kv) { return kv.second.id == id; });
  }

  /// Remove the oldest session of `user`; false when it has none.
  bool evictOldestLocked(const std::string& user, std::vector<std::string>* evicted) {
    auto oldest = by_key.end();
    for (auto it = by_key.begin(); it != by_key.end(); ++it)
      if (it->second.user == user && (oldest == by_key.end() || it->second.created_s < oldest->second.created_s))
        oldest = it;
    if (oldest == by_key.end()) return false;
    if (evicted) evicted->push_back(oldest->second.id);
    by_key.erase(oldest);
    return true;
  }
};

SessionStore::SessionStore(SessionConfig config) : impl_(new Impl(config)) {}
SessionStore::~SessionStore() = default;

std::string SessionStore::create(const std::string& user, Role role, const std::string& remote_ip,
                                 std::vector<std::string>* evicted) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const double t = impl_->now();
  impl_->purgeLocked(t);

  // per-account limit: the oldest session of THAT account goes
  const size_t per_user = static_cast<size_t>(std::max(1, impl_->config.max_sessions_per_user));
  auto countOf = [&](const std::string& u) {
    return static_cast<size_t>(std::count_if(impl_->by_key.begin(), impl_->by_key.end(),
                                             [&](const auto& kv) { return kv.second.user == u; }));
  };
  while (countOf(user) >= per_user && impl_->evictOldestLocked(user, evicted)) {
  }
  // total limit: the oldest session of the account with the MOST sessions goes
  const size_t total = static_cast<size_t>(std::max(1, impl_->config.max_sessions));
  while (impl_->by_key.size() >= total) {
    std::unordered_map<std::string, size_t> counts;
    for (const auto& kv : impl_->by_key) ++counts[kv.second.user];
    const auto most = std::max_element(counts.begin(), counts.end(),
                                       [](const auto& a, const auto& b) { return a.second < b.second; });
    if (most == counts.end() || !impl_->evictOldestLocked(most->first, evicted)) break;
  }

  for (int attempt = 0; attempt < 8; ++attempt) {
    const std::string token = randomToken(32);
    if (token.empty()) return "";  // no entropy: no session
    Session s;
    s.id = Impl::idOf(token);
    if (impl_->findIdLocked(s.id) != impl_->by_key.end()) continue;  // public ids are unique
    s.user = user;
    s.role = role;
    s.remote_ip = remote_ip;
    s.created_s = t;
    s.last_seen_s = t;
    impl_->by_key.emplace(Impl::keyOf(token), std::move(s));
    return token;
  }
  return "";
}

std::optional<Session> SessionStore::validate(const std::string& token) {
  if (token.empty() || token.size() > 256) return std::nullopt;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const auto it = impl_->by_key.find(Impl::keyOf(token));
  if (it == impl_->by_key.end()) return std::nullopt;
  if (impl_->expired(it->second, impl_->now())) {
    impl_->by_key.erase(it);
    return std::nullopt;
  }
  return it->second;
}

void SessionStore::touch(const std::string& session_id) {
  if (session_id.empty()) return;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const auto it = impl_->findIdLocked(session_id);
  if (it == impl_->by_key.end()) return;
  const double t = impl_->now();
  if (impl_->expired(it->second, t)) {
    impl_->by_key.erase(it);  // activity does not bring an expired session back
    return;
  }
  it->second.last_seen_s = t;
}

bool SessionStore::alive(const std::string& session_id) {
  if (session_id.empty()) return false;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const auto it = impl_->findIdLocked(session_id);
  if (it == impl_->by_key.end()) return false;
  if (impl_->expired(it->second, impl_->now())) {
    impl_->by_key.erase(it);
    return false;
  }
  return true;
}

std::string SessionStore::revoke(const std::string& token) {
  if (token.empty() || token.size() > 256) return "";
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const auto it = impl_->by_key.find(Impl::keyOf(token));
  if (it == impl_->by_key.end()) return "";
  std::string id = it->second.id;
  impl_->by_key.erase(it);
  return id;
}

std::vector<std::string> SessionStore::revokeUser(const std::string& user) { return revokeUserExcept(user, ""); }

std::vector<std::string> SessionStore::revokeUserExcept(const std::string& user, const std::string& keep_session_id) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  std::vector<std::string> removed;
  for (auto it = impl_->by_key.begin(); it != impl_->by_key.end();) {
    if (it->second.user == user && (keep_session_id.empty() || it->second.id != keep_session_id)) {
      removed.push_back(it->second.id);
      it = impl_->by_key.erase(it);
    } else {
      ++it;
    }
  }
  return removed;
}

size_t SessionStore::size() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->purgeLocked(impl_->now());
  return impl_->by_key.size();
}

const SessionConfig& SessionStore::config() const { return impl_->config; }

void SessionStore::advanceClock(double seconds) {
  if (!(seconds > 0.0)) return;  // forward only: this can end sessions early, never extend them
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->clock_offset += seconds;
}

// ---- login rate limit ----------------------------------------------------------------------

std::string rateKeyOfIp(const std::string& remote_ip) {
  const IpParsed ip = parseIp(remote_ip);
  char text[INET6_ADDRSTRLEN];
  if (ip.len == 4) {
    uint8_t net[4] = {ip.bytes[0], ip.bytes[1], ip.bytes[2], 0};
    if (inet_ntop(AF_INET, net, text, sizeof text) == nullptr) return "?";
    return std::string(text) + "/24";
  }
  if (ip.len == 16) {
    uint8_t net[16] = {};
    std::memcpy(net, ip.bytes.data(), 8);
    if (inet_ntop(AF_INET6, net, text, sizeof text) == nullptr) return "?";
    return std::string(text) + "/64";
  }
  return "?";
}

std::string addressKeyOfIp(const std::string& remote_ip) {
  const IpParsed ip = parseIp(remote_ip);
  if (ip.len == 4) {
    char text[INET_ADDRSTRLEN];
    if (inet_ntop(AF_INET, ip.bytes.data(), text, sizeof text) == nullptr) return "?";
    return text;
  }
  return rateKeyOfIp(remote_ip);  // IPv6: one host owns its whole /64; unparsable: "?"
}

struct LoginRateLimiter::Impl {
  explicit Impl(RateLimitConfig c) : config(c) {}

  struct Key {
    std::deque<double> failures;  ///< times of the failures inside the window
    double locked_until{0.0};
    int locks{0};                 ///< consecutive locks (doubling)
    double last_failure{0.0};
    std::list<std::string>::iterator lru;
  };

  const RateLimitConfig config;
  std::mutex mutex;
  std::unordered_map<std::string, Key> keys;
  std::list<std::string> lru;  ///< most recently used first
  double window_start{0.0};
  int window_count{0};
  double clock_offset{0.0};

  double now() const { return steadyNow() + clock_offset; }

  /// THROTTLE key (a delay, never a lock): the source network, or all of loopback.
  static std::string netKey(const std::string& ip, bool loopback) {
    return loopback ? std::string("L|") : "N|" + rateKeyOfIp(ip);
  }
  /// LOCK key: the pair (account, source ADDRESS). Not the network: one
  /// device must not be able to lock an account for the other hosts of its
  /// /24 (final round, SEC-1).
  static std::string pairKey(const std::string& ip, const std::string& user) {
    // attacker-chosen strings never become keys
    const bool valid = user.size() <= 32 && checkUserName(user).ok;
    return "A|" + (valid ? user : std::string(kInvalidUserKey)) + "|" + addressKeyOfIp(ip);
  }

  /// A key forgets its lock history after a quiet period.
  void decayLocked(Key& k, double t) const {
    while (!k.failures.empty() && t - k.failures.front() > config.window_s) k.failures.pop_front();
    if (k.locks > 0 && t >= k.locked_until && t - k.last_failure > config.max_lock_s + config.window_s) k.locks = 0;
  }

  Key* findLocked(const std::string& name, double t) {
    const auto it = keys.find(name);
    if (it == keys.end()) return nullptr;
    decayLocked(it->second, t);
    return &it->second;
  }

  Key& touchLocked(const std::string& name, double t) {
    auto it = keys.find(name);
    if (it == keys.end()) {
      // bounded table: drop the least recently used key that is not locked
      // right now (a flood of new keys must not lift somebody's lock)
      while (keys.size() >= std::max<size_t>(config.max_keys, 2)) {
        auto victim = std::prev(lru.end());
        int scanned = 0;
        for (auto candidate = lru.rbegin(); candidate != lru.rend() && scanned < 64; ++candidate, ++scanned) {
          const auto found = keys.find(*candidate);
          if (found != keys.end() && t >= found->second.locked_until) {
            victim = std::prev(candidate.base());
            break;
          }
        }
        keys.erase(*victim);
        lru.erase(victim);
      }
      lru.push_front(name);
      it = keys.emplace(name, Key{}).first;
      it->second.lru = lru.begin();
    } else {
      lru.splice(lru.begin(), lru, it->second.lru);
      decayLocked(it->second, t);
    }
    return it->second;
  }

  void failLocked(const std::string& name, double t) {
    Key& k = touchLocked(name, t);
    k.last_failure = t;
    if (config.max_failures <= 0) return;
    if (t < k.locked_until) return;  // already locked; this attempt should not have been made
    k.failures.push_back(t);
    if (static_cast<int>(k.failures.size()) >= config.max_failures) {
      double lock = static_cast<double>(config.lock_s) * std::pow(2.0, std::min(k.locks, 30));
      lock = std::min(lock, static_cast<double>(config.max_lock_s));
      k.locked_until = t + std::max(lock, 0.0);
      ++k.locks;
      k.failures.clear();
    }
  }

  /// A failure under a throttle key: counted, never locks.
  void noteLocked(const std::string& name, double t) {
    Key& k = touchLocked(name, t);
    k.last_failure = t;
    k.failures.push_back(t);
    const size_t keep = static_cast<size_t>(std::max(config.max_failures, 0)) + kThrottleHistory;
    while (k.failures.size() > keep) k.failures.pop_front();
  }

  /// Delay for the next attempt under a throttle key.
  int delayLocked(const std::string& name, double t, int step_ms, int max_ms) {
    if (config.max_failures <= 0 || step_ms <= 0 || max_ms <= 0) return 0;
    const Key* k = findLocked(name, t);
    if (k == nullptr) return 0;
    const long over = static_cast<long>(k->failures.size()) - config.max_failures + 1;
    if (over <= 0) return 0;
    return static_cast<int>(std::min<long>(max_ms, over * static_cast<long>(step_ms)));
  }

  static constexpr size_t kThrottleHistory = 64;

  static int secondsLeft(double until, double t) {
    return std::max(1, static_cast<int>(std::ceil(until - t)));
  }
};

LoginRateLimiter::LoginRateLimiter(RateLimitConfig config) : impl_(new Impl(config)) {}
LoginRateLimiter::~LoginRateLimiter() = default;

int LoginRateLimiter::retryAfter(const std::string& remote_ip, const std::string& user, bool loopback) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const double t = impl_->now();
  if (!loopback) {
    // a locked (account, address) pair is told to wait WITHOUT using up the global budget
    if (const Impl::Key* k = impl_->findLocked(Impl::pairKey(remote_ip, user), t))
      if (t < k->locked_until) return Impl::secondsLeft(k->locked_until, t);
  }
  if (impl_->config.global_per_s > 0) {
    if (t - impl_->window_start >= 1.0) {
      impl_->window_start = t;
      impl_->window_count = 0;
    }
    if (impl_->window_count >= impl_->config.global_per_s) return 1;
    ++impl_->window_count;
  }
  return 0;
}

int LoginRateLimiter::lockedFor(const std::string& remote_ip, const std::string& user, bool loopback) {
  if (loopback) return 0;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const double t = impl_->now();
  if (const Impl::Key* k = impl_->findLocked(Impl::pairKey(remote_ip, user), t))
    if (t < k->locked_until) return Impl::secondsLeft(k->locked_until, t);
  return 0;
}

int LoginRateLimiter::delayMs(const std::string& remote_ip, const std::string& /*user*/, bool loopback) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const RateLimitConfig& c = impl_->config;
  return impl_->delayLocked(Impl::netKey(remote_ip, loopback), impl_->now(),
                            loopback ? c.loopback_delay_ms : c.net_delay_ms,
                            loopback ? c.loopback_delay_max_ms : c.net_delay_max_ms);
}

void LoginRateLimiter::onFailure(const std::string& remote_ip, const std::string& user, bool loopback) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  const double t = impl_->now();
  // the network (or loopback as a whole) is only slowed down: delayMs()
  impl_->noteLocked(Impl::netKey(remote_ip, loopback), t);
  // the panel can always try again: loopback is never locked
  if (!loopback) impl_->failLocked(Impl::pairKey(remote_ip, user), t);
}

void LoginRateLimiter::onSuccess(const std::string& remote_ip, const std::string& user, bool loopback) {
  if (loopback) return;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  // Only the (account, address) pair is cleared. The throttle key keeps its
  // failures: otherwise somebody with one valid account could log in between
  // guesses and try other accounts' names without ever being slowed down.
  const std::string name = Impl::pairKey(remote_ip, user);
  const auto it = impl_->keys.find(name);
  if (it != impl_->keys.end()) {
    impl_->lru.erase(it->second.lru);
    impl_->keys.erase(it);
  }
}

void LoginRateLimiter::advanceClock(double seconds) {
  if (!(seconds > 0.0)) return;  // forward only
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->clock_offset += seconds;
}

std::string defaultUsersFile() {
  if (const char* env = std::getenv("ROBOT_MITSU_USERS"); env != nullptr && *env != '\0') return env;
  std::string home;
  if (const char* h = std::getenv("HOME"); h != nullptr && *h != '\0') {
    home = h;
  } else if (const passwd* pw = ::getpwuid(::getuid()); pw != nullptr && pw->pw_dir != nullptr) {
    home = pw->pw_dir;
  }
  if (home.empty()) return "";
  return home + "/.config/robot_mitsu_core/users.json";
}

}  // namespace rmc::server
