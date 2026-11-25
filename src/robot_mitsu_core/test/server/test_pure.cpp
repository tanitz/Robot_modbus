// Socket-free tests of the server module: static_files helpers, audit log,
// accounts / password hashing, sessions, login rate limit, hub slot policy.
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <climits>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/server/audit.hpp"
#include "robot_mitsu_core/server/auth.hpp"
#include "robot_mitsu_core/server/static_files.hpp"
#include "robot_mitsu_core/server/ws_hub.hpp"

using namespace rmc::server;
using nlohmann::json;

namespace {

class Tmp {
 public:
  Tmp() {
    const char* base = std::getenv("TMPDIR");
    std::string templ = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/rmc_server_pure_XXXXXX";
    if (::mkdtemp(templ.data()) == nullptr) throw std::runtime_error("mkdtemp failed");
    path_ = templ;
  }
  ~Tmp() {
    const std::string cmd = "rm -rf '" + path_ + "'";
    if (std::system(cmd.c_str()) != 0) std::fprintf(stderr, "cleanup failed\n");
  }
  std::string operator/(const std::string& n) const { return path_ + "/" + n; }
  const std::string& path() const { return path_; }

 private:
  std::string path_;
};

void put(const std::string& path, const std::string& content) { std::ofstream(path, std::ios::trunc) << content; }
std::string get(const std::string& path) {
  std::ifstream in(path);
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}
int modeOf(const std::string& path) {
  struct stat st {};
  if (::stat(path.c_str(), &st) != 0) return -1;
  return static_cast<int>(st.st_mode & 07777);
}
std::vector<json> lines(const std::string& file) {
  std::vector<json> out;
  std::ifstream in(file);
  std::string line;
  while (std::getline(in, line)) out.push_back(json::parse(line, nullptr, false));
  return out;
}

}  // namespace

// ============================================================================ static_files
TEST(StaticFiles, ResolveAndTraversal) {
  Tmp t;
  ::mkdir((t / "root").c_str(), 0755);
  ::mkdir((t / "root/sub").c_str(), 0755);
  put(t / "root/index.html", "i");
  put(t / "root/sub/index.html", "s");
  put(t / "root/a b.js", "x");
  put(t / "root/.env", "secret");
  put(t / "outside.txt", "secret");
  ASSERT_EQ(::symlink((t / "outside.txt").c_str(), (t / "root/link.txt").c_str()), 0);
  ASSERT_EQ(::symlink((t / "root/index.html").c_str(), (t / "root/inner.html").c_str()), 0);
  const std::string root = t / "root";
  char real[PATH_MAX];
  ASSERT_NE(::realpath(root.c_str(), real), nullptr);
  const std::string r(real);

  EXPECT_EQ(resolveStaticPath(root, "/"), r + "/index.html");
  EXPECT_EQ(resolveStaticPath(root, "/index.html?x=1#f"), r + "/index.html");
  EXPECT_EQ(resolveStaticPath(root, "/sub/"), r + "/sub/index.html");
  EXPECT_EQ(resolveStaticPath(root, "/a%20b.js"), r + "/a b.js");
  EXPECT_EQ(resolveStaticPath(root, "/inner.html"), r + "/index.html");  // symlink inside the root: fine
  for (const char* bad : {"/../outside.txt", "/sub/../../outside.txt", "/%2e%2e/outside.txt", "/%2E%2E%2Foutside.txt",
                          "/sub/%2e%2e/index.html", "/.env", "/%2eenv", "/link.txt", "/index.html%00.js",
                          "//etc/passwd", "etc/passwd", "/..\\outside.txt", "/%5c..%5coutside.txt",
                          "/%zz", "/%4", "/sub", "/missing.js", "/%252e%252e/outside.txt"}) {
    EXPECT_FALSE(resolveStaticPath(root, bad).has_value()) << bad;
  }
  EXPECT_FALSE(resolveStaticPath(root, std::string("/index.html\0x", 13)).has_value());
  EXPECT_FALSE(resolveStaticPath("", "/index.html").has_value());
  EXPECT_FALSE(resolveStaticPath(t / "nope", "/index.html").has_value());
}

TEST(StaticFiles, MimeTypes) {
  EXPECT_EQ(mimeType("/a/index.HTML"), "text/html; charset=utf-8");
  EXPECT_EQ(mimeType("x.mjs"), "text/javascript; charset=utf-8");
  EXPECT_EQ(mimeType("x.css"), "text/css; charset=utf-8");
  EXPECT_EQ(mimeType("x.json"), "application/json");
  EXPECT_EQ(mimeType("link1.STL"), "model/stl");
  EXPECT_EQ(mimeType("r.urdf"), "application/xml");
  EXPECT_EQ(mimeType("l.csv"), "text/csv; charset=utf-8");
  EXPECT_EQ(mimeType("w.woff2"), "font/woff2");
  EXPECT_EQ(mimeType("noext"), "application/octet-stream");
  EXPECT_EQ(mimeType("dir.d/noext"), "application/octet-stream");
  EXPECT_EQ(mimeType("x.exe"), "application/octet-stream");
}

TEST(StaticFiles, LoopbackAndListenAddresses) {
  EXPECT_TRUE(isLoopbackAddress("127.0.0.1"));
  EXPECT_TRUE(isLoopbackAddress("127.255.0.9"));
  EXPECT_TRUE(isLoopbackAddress("::1"));
  EXPECT_TRUE(isLoopbackAddress("::ffff:127.0.0.1"));
  EXPECT_FALSE(isLoopbackAddress("128.0.0.1"));
  EXPECT_FALSE(isLoopbackAddress("localhost"));
  EXPECT_FALSE(isLoopbackAddress("::"));
  EXPECT_FALSE(isLoopbackAddress(""));
  EXPECT_TRUE(isLoopbackListenAddress("127.0.0.1"));
  EXPECT_TRUE(isLoopbackListenAddress("::1"));
  EXPECT_FALSE(isLoopbackListenAddress("0.0.0.0"));
  EXPECT_FALSE(isLoopbackListenAddress("::"));
  EXPECT_FALSE(isLoopbackListenAddress("localhost"));
  EXPECT_FALSE(isLoopbackListenAddress("192.168.3.10"));
}

TEST(StaticFiles, HostAllowList) {
  EXPECT_TRUE(hostAllowed("127.0.0.1:8080", "127.0.0.1", 8080, false, ""));
  EXPECT_TRUE(hostAllowed("localhost:8080", "127.0.0.1", 8080, false, ""));
  EXPECT_TRUE(hostAllowed("LocalHost:8080", "127.0.0.1", 8080, false, ""));
  EXPECT_FALSE(hostAllowed("localhost:8080", "192.168.3.10", 8080, false, ""));
  EXPECT_FALSE(hostAllowed("127.0.0.1:8081", "127.0.0.1", 8080, false, ""));
  EXPECT_FALSE(hostAllowed("127.0.0.1", "127.0.0.1", 8080, false, ""));  // = port 80
  EXPECT_TRUE(hostAllowed("127.0.0.1", "127.0.0.1", 80, false, ""));
  EXPECT_TRUE(hostAllowed("127.0.0.1", "127.0.0.1", 443, true, ""));
  EXPECT_FALSE(hostAllowed("evil.example:8080", "127.0.0.1", 8080, false, ""));  // DNS rebinding
  EXPECT_TRUE(hostAllowed("Panel.Local:8080", "192.168.3.10", 8080, false, "panel.local, other"));
  EXPECT_FALSE(hostAllowed("panel.local.evil:8080", "192.168.3.10", 8080, false, "panel.local"));
  EXPECT_TRUE(hostAllowed("192.168.3.10:8080", "192.168.3.10", 8080, false, ""));
  EXPECT_TRUE(hostAllowed("192.168.3.10:8080", "::ffff:192.168.3.10", 8080, false, ""));
  EXPECT_FALSE(hostAllowed("192.168.3.11:8080", "192.168.3.10", 8080, false, ""));
  EXPECT_TRUE(hostAllowed("[::1]:8080", "::1", 8080, false, ""));
  EXPECT_FALSE(hostAllowed("::1:8080", "::1", 8080, false, ""));
  for (const char* bad : {"", ":8080", "127.0.0.1:", "127.0.0.1:99999", "127.0.0.1:80a", "user@127.0.0.1:8080",
                          "127.0.0.1:8080/x", "127.0.0.1 :8080", "[garbage]:8080", "127.0.0.1:8080,evil"})
    EXPECT_FALSE(hostAllowed(bad, "127.0.0.1", 8080, false, "")) << bad;
}

TEST(StaticFiles, OriginCheck) {
  EXPECT_TRUE(originAllowed("http://127.0.0.1:8080", "127.0.0.1", 8080, false, "", "", false));
  EXPECT_TRUE(originAllowed("http://localhost:8080", "127.0.0.1", 8080, false, "", "", false));
  EXPECT_FALSE(originAllowed("https://127.0.0.1:8080", "127.0.0.1", 8080, false, "", "", false));
  EXPECT_TRUE(originAllowed("https://127.0.0.1:8443", "127.0.0.1", 8443, true, "", "", false));
  EXPECT_FALSE(originAllowed("http://evil.example:8080", "127.0.0.1", 8080, false, "", "", false));
  EXPECT_FALSE(originAllowed("null", "127.0.0.1", 8080, false, "", "", true));
  EXPECT_FALSE(originAllowed("", "127.0.0.1", 8080, false, "", "", false));
  EXPECT_TRUE(originAllowed("", "127.0.0.1", 8080, false, "", "", true));  // curl on the panel
  EXPECT_FALSE(originAllowed("http://127.0.0.1:8080/x", "127.0.0.1", 8080, false, "", "", false));
  EXPECT_TRUE(originAllowed("http://panel.local:9000", "127.0.0.1", 8080, false, "", "http://panel.local:9000", false));
  EXPECT_FALSE(originAllowed("http://panel.local:9001", "127.0.0.1", 8080, false, "", "http://panel.local:9000", false));
}

TEST(StaticFiles, ProxyHeadersCookiesEtag) {
  EXPECT_TRUE(hasProxyHeader("Host,X-Forwarded-For,"));
  EXPECT_TRUE(hasProxyHeader("forwarded"));
  EXPECT_TRUE(hasProxyHeader("Host, Via"));
  EXPECT_TRUE(hasProxyHeader("x-real-ip"));
  EXPECT_TRUE(hasProxyHeader("X-Forwarded-Host"));
  EXPECT_FALSE(hasProxyHeader("Host,Cookie,Origin"));
  EXPECT_EQ(cookieValue("a=1; rmc_session=tok; b=2", "rmc_session"), std::optional<std::string>("tok"));
  EXPECT_EQ(cookieValue("rmc_session=\"q\"", "rmc_session"), std::optional<std::string>("q"));
  EXPECT_FALSE(cookieValue("xrmc_session=1", "rmc_session").has_value());
  EXPECT_FALSE(cookieValue("", "rmc_session").has_value());
  // (final round, SEC-6) every value of the name, in the order sent
  EXPECT_EQ(cookieValues("rmc_session=bad; a=1;rmc_session=\"tok\" ; xrmc_session=no; rmc_session=", "rmc_session"),
            (std::vector<std::string>{"bad", "tok", ""}));
  EXPECT_TRUE(cookieValues("a=1; b=2", "rmc_session").empty());
  EXPECT_TRUE(cookieValues("rmc_session=1", "").empty());
  EXPECT_EQ(percentDecode("a%2Fb"), std::optional<std::string>("a/b"));
  EXPECT_FALSE(percentDecode("a%2").has_value());
  EXPECT_EQ(etagFor(12, 345), "W/\"12-345\"");
}

// ============================================================================ audit
TEST(Audit, LineFormatRedactionAndInjection) {
  Tmp t;
  AuditLog log(t / "logs");
  AuditEntry e;
  e.user = "eng1\n{\"cmd\":\"forged\"}";
  e.role = Role::Engineer;
  e.remote_addr = "192.168.3.20:51234";
  e.conn_id = 7;
  e.cmd = std::string("program.run\xff\xfe", 13);
  e.ok = false;
  e.error_code = "no_control";
  e.error_text = std::string(1000, 'x');
  json args = {{"password", "hunter22"}, {"Old_Password", "x"}, {"loop", false}, {"nested", {{"new_password", "y"}}}};
  e.args = std::make_shared<const json>(args);
  log.write(e);
  e.ok = true;
  e.args = std::make_shared<const json>(json{{"big", std::string(5000, 'a')}});
  e.repeats = 3;
  log.write(e);

  const std::string text = get(log.currentFile());
  EXPECT_EQ(text.find("hunter22"), std::string::npos);
  const auto l = lines(log.currentFile());
  ASSERT_EQ(l.size(), 2u);  // the newline in the user name did not make a third line
  ASSERT_TRUE(l[0].is_object());
  EXPECT_EQ(l[0]["user"], e.user);  // kept as data, escaped in the line
  EXPECT_EQ(l[0]["cmd"].get<std::string>().substr(0, 11), "program.run");  // invalid UTF-8 replaced
  EXPECT_EQ(l[0]["role"], "engineer");
  EXPECT_EQ(l[0]["conn"], 7);
  EXPECT_EQ(l[0]["ok"], false);
  EXPECT_EQ(l[0]["error"], "no_control");
  EXPECT_EQ(l[0]["text"].get<std::string>().size(), static_cast<size_t>(kMaxTextBytes));
  EXPECT_EQ(l[0]["args"]["password"], "***");
  EXPECT_EQ(l[0]["args"]["Old_Password"], "***");
  EXPECT_EQ(l[0]["args"]["nested"]["new_password"], "***");
  EXPECT_EQ(l[0]["args"]["loop"], false);
  EXPECT_TRUE(l[0].contains("t"));
  EXPECT_EQ(l[1]["repeats"], 3);
  EXPECT_EQ(l[1]["args_truncated"], true);
  EXPECT_FALSE(l[1].contains("error"));
  EXPECT_EQ(modeOf(log.currentFile()), 0640);
  EXPECT_TRUE(log.lastError().empty());
}

TEST(Audit, DepthLimitAndDisabled) {
  json deep = json::object();
  json* cur = &deep;
  for (int i = 0; i < 20; ++i) {
    (*cur)["a"] = json::object();
    cur = &(*cur)["a"];
  }
  const json r = redactArgs(deep);
  EXPECT_NE(r.dump().find("<too deep>"), std::string::npos);
  AuditLog off("");
  off.write(AuditEntry{});
  EXPECT_EQ(off.currentFile(), "");
}

TEST(Audit, RetentionKeepsNewestFiles) {
  Tmp t;
  ::mkdir((t / "logs").c_str(), 0750);
  for (int d = 1; d <= 12; ++d) {
    char name[64];
    std::snprintf(name, sizeof name, "logs/audit-2020%02d01.jsonl", d);
    put(t / name, "{}\n");
  }
  put(t / "logs/other.txt", "keep");
  AuditLog log(t / "logs", 5);
  log.write(AuditEntry{});
  int count = 0;
  for (int d = 1; d <= 12; ++d) {
    char name[64];
    std::snprintf(name, sizeof name, "logs/audit-2020%02d01.jsonl", d);
    if (::access((t / name).c_str(), F_OK) == 0) ++count;
  }
  EXPECT_EQ(count, 4);  // + today's file = 5
  EXPECT_EQ(::access((t / "logs/audit-20201201.jsonl").c_str(), F_OK), 0);
  EXPECT_NE(::access((t / "logs/audit-20200101.jsonl").c_str(), F_OK), 0);
  EXPECT_EQ(::access((t / "logs/other.txt").c_str(), F_OK), 0);
}

TEST(Audit, WriteErrorIsReportedNotThrown) {
  Tmp t;
  put(t / "file", "x");
  AuditLog log(t / "file/logs");  // a file where the directory should be
  EXPECT_NO_THROW(log.write(AuditEntry{}));
  EXPECT_FALSE(log.lastError().empty());
}

// (final round, DEP-6) a failure is countable and dated, and stays visible after a later success
TEST(Audit, HealthCountsFailuresAndKeepsTheLastOne) {
  Tmp t;
  AuditLog log(t / "logs");
  log.write(AuditEntry{});
  AuditHealth h = log.health();
  EXPECT_FALSE(h.failing);
  EXPECT_EQ(h.failures, 0u);
  EXPECT_EQ(h.written, 1u);
  EXPECT_TRUE(h.last_failure_text.empty());
  EXPECT_TRUE(h.last_failure_time.empty());
  EXPECT_EQ(h.last_failure_unix_ms, 0);

  // the directory is replaced by something that can not hold today's file
  const std::string file = log.currentFile();
  ASSERT_EQ(::unlink(file.c_str()), 0);
  ASSERT_EQ(::mkdir(file.c_str(), 0750), 0);  // a directory where the file should be
  AuditLog broken(t / "logs");
  const int64_t before_ms = static_cast<int64_t>(::time(nullptr)) * 1000;
  broken.write(AuditEntry{});
  broken.write(AuditEntry{});
  h = broken.health();
  EXPECT_TRUE(h.failing);
  EXPECT_EQ(h.failures, 2u);
  EXPECT_EQ(h.written, 0u);
  EXPECT_EQ(h.last_failure_text, broken.lastError());
  EXPECT_NE(h.last_failure_text.find("audit-"), std::string::npos);
  EXPECT_EQ(h.last_failure_time.size(), std::string("2026-11-19T14:03:22.512+07:00").size());
  EXPECT_GE(h.last_failure_unix_ms, before_ms);

  // the cause goes away: writing works again, the record of the failure stays
  ASSERT_EQ(::rmdir(file.c_str()), 0);
  broken.write(AuditEntry{});
  h = broken.health();
  EXPECT_FALSE(h.failing);
  EXPECT_TRUE(broken.lastError().empty());
  EXPECT_EQ(h.failures, 2u);
  EXPECT_EQ(h.written, 1u);
  EXPECT_FALSE(h.last_failure_text.empty());
  EXPECT_EQ(lines(broken.currentFile()).size(), 1u);
}

// ============================================================================ primitives
TEST(AuthPrimitives, Pbkdf2KnownVector) {
  // RFC 7914 section 11 / common PBKDF2-HMAC-SHA256 vector: P="password", S="salt", c=1
  const auto out = pbkdf2Sha256("password", {'s', 'a', 'l', 't'}, 1, 32);
  const std::vector<uint8_t> expect = {0x12, 0x0f, 0xb6, 0xcf, 0xfc, 0xf8, 0xb3, 0x2c, 0x43, 0xe7, 0x22,
                                       0x52, 0x56, 0xc4, 0xf8, 0x37, 0xa8, 0x65, 0x48, 0xc9, 0x2c, 0xcc,
                                       0x35, 0x48, 0x08, 0x05, 0x98, 0x7c, 0xb7, 0x0b, 0xe1, 0x7b};
  EXPECT_EQ(out, expect);
  EXPECT_TRUE(constantTimeEqual(out, expect));
  auto other = expect;
  other[31] ^= 1;
  EXPECT_FALSE(constantTimeEqual(out, other));
  EXPECT_FALSE(constantTimeEqual(out, std::vector<uint8_t>(31, 0)));
}

TEST(AuthPrimitives, Base64AndTokens) {
  for (size_t n = 0; n < 40; ++n) {
    const auto bytes = randomBytes(static_cast<int>(n == 0 ? 1 : n));
    const auto back = base64Decode(base64Encode(bytes));
    ASSERT_TRUE(back.has_value());
    EXPECT_EQ(*back, bytes);
  }
  EXPECT_EQ(base64Encode({'f', 'o', 'o', 'b'}), "Zm9vYg==");
  EXPECT_FALSE(base64Decode("Zm9vYh==").has_value());  // non-canonical
  EXPECT_FALSE(base64Decode("Zm9").has_value());
  EXPECT_FALSE(base64Decode("Zm9*").has_value());
  const std::string a = randomToken(32), b = randomToken(32);
  EXPECT_EQ(a.size(), 43u);
  EXPECT_NE(a, b);
  EXPECT_EQ(a.find_first_of("+/="), std::string::npos);
  EXPECT_TRUE(randomBytes(0).empty());
}

TEST(AuthPrimitives, NameAndPasswordRules) {
  EXPECT_TRUE(checkUserName("eng_1.a-b").ok);
  EXPECT_FALSE(checkUserName("").ok);
  EXPECT_FALSE(checkUserName(std::string(33, 'a')).ok);
  EXPECT_FALSE(checkUserName("a b").ok);
  EXPECT_FALSE(checkUserName("local").ok);
  EXPECT_FALSE(checkUserName("ä").ok);
  EXPECT_TRUE(checkPassword("12345678").ok);
  EXPECT_FALSE(checkPassword("1234567").ok);
  EXPECT_FALSE(checkPassword(std::string(129, 'a')).ok);
}

// ============================================================================ UserDb
TEST(UserDb, AddVerifyFileModesAndRules) {
  Tmp t;
  const std::string file = t / "cfg/sub/users.json";
  UserDb db(file);
  EXPECT_TRUE(db.load().ok);  // missing file = no users
  EXPECT_EQ(db.count(), 0u);
  ASSERT_TRUE(db.add("eng1", "engineer-pw", Role::Engineer).ok);
  EXPECT_EQ(modeOf(file), 0600);
  EXPECT_EQ(modeOf(t / "cfg/sub"), 0700);
  EXPECT_EQ(db.add("eng1", "engineer-pw", Role::Viewer).code, "exists");
  EXPECT_EQ(db.add("local", "engineer-pw", Role::Viewer).code, "bad_args");
  EXPECT_EQ(db.add("v1", "short", Role::Viewer).code, "bad_args");
  EXPECT_EQ(db.add("v1", "viewer-pw1", Role::None).code, "bad_args");
  ASSERT_TRUE(db.add("op1", "operator-pw", Role::Operator).ok);

  const json doc = json::parse(get(file));
  EXPECT_EQ(doc["version"], 1);
  EXPECT_EQ(doc["users"][0]["iterations"], kDefaultIterations);
  EXPECT_EQ(doc["users"][0]["algo"], "pbkdf2-sha256");
  EXPECT_EQ(get(file).find("engineer-pw"), std::string::npos);

  EXPECT_EQ(db.verify("eng1", "engineer-pw"), Role::Engineer);
  EXPECT_EQ(db.verify("eng1", "wrong-password"), Role::None);
  EXPECT_EQ(db.verify("nobody", "engineer-pw"), Role::None);
  EXPECT_EQ(db.verify("bad name!", "engineer-pw"), Role::None);

  // last engineer
  EXPECT_EQ(db.remove("eng1").code, "last_engineer");
  EXPECT_EQ(db.setRole("eng1", Role::Operator).code, "last_engineer");
  EXPECT_EQ(db.setDisabled("eng1", true).code, "last_engineer");
  EXPECT_EQ(db.remove("ghost").code, "not_found");

  ASSERT_TRUE(db.setDisabled("op1", true).ok);
  EXPECT_EQ(db.count(), 1u);
  EXPECT_EQ(db.verify("op1", "operator-pw"), Role::None);  // disabled
  ASSERT_TRUE(db.setDisabled("op1", false).ok);
  ASSERT_TRUE(db.setPassword("op1", "new-operator-pw").ok);
  EXPECT_EQ(db.verify("op1", "operator-pw"), Role::None);
  EXPECT_EQ(db.verify("op1", "new-operator-pw"), Role::Operator);
  ASSERT_TRUE(db.setRole("op1", Role::Engineer).ok);
  ASSERT_TRUE(db.remove("eng1").ok);  // op1 is an engineer now
  ASSERT_EQ(db.list().size(), 1u);

  // a second instance (the passwd tool) sees the same file; this one follows changes
  UserDb other(file);
  ASSERT_TRUE(other.load().ok);
  ASSERT_TRUE(other.add("v2", "viewer-pw2", Role::Viewer).ok);
  EXPECT_TRUE(db.find("v2").has_value());
}

TEST(UserDb, RehashOfOlderEntryAndInvalidFiles) {
  Tmp t;
  const std::string file = t / "users.json";
  const std::vector<uint8_t> salt(16, 7);
  const auto hash = pbkdf2Sha256("old-password", salt, kMinIterations);
  json doc = {{"version", 1},
              {"users", {{{"name", "old"}, {"role", "operator"}, {"algo", "pbkdf2-sha256"}, {"iterations", kMinIterations},
                          {"salt", base64Encode(salt)}, {"hash", base64Encode(hash)}, {"disabled", false}}}}};
  put(file, doc.dump());
  UserDb db(file);
  ASSERT_TRUE(db.load().ok);
  EXPECT_EQ(db.verify("old", "wrong-password"), Role::None);
  EXPECT_EQ(json::parse(get(file))["users"][0]["iterations"], kMinIterations);  // no re-hash on failure
  EXPECT_EQ(db.verify("old", "old-password"), Role::Operator);
  const json after = json::parse(get(file));
  EXPECT_EQ(after["users"][0]["iterations"], kDefaultIterations);
  EXPECT_NE(after["users"][0]["salt"], base64Encode(salt));
  EXPECT_EQ(db.verify("old", "old-password"), Role::Operator);

  // weak cost / unknown key / bad JSON: refused, no users, mutations refused
  json weak = doc;
  weak["users"][0]["iterations"] = 1000;
  for (const std::string& content : {weak.dump(), std::string("{\"version\":1,\"users\":[],\"x\":1}"),
                                     std::string("not json"), std::string("{\"version\":2,\"users\":[]}")}) {
    put(file, content);
    UserDb bad(file);
    const AuthStatus st = bad.load();
    EXPECT_FALSE(st.ok);
    EXPECT_EQ(st.code, "invalid_file");
    EXPECT_EQ(bad.count(), 0u);
    EXPECT_EQ(bad.add("new1", "password-1", Role::Engineer).code, "invalid_file");
    EXPECT_EQ(get(file), content);  // untouched
  }
  // the running instance follows the file and fails closed
  EXPECT_EQ(db.count(), 0u);
  EXPECT_EQ(db.verify("old", "old-password"), Role::None);
}

// ============================================================================ sessions
TEST(Sessions, LifeCycle) {
  SessionConfig cfg;
  cfg.ttl_s = 100;
  cfg.idle_s = 30;
  cfg.max_sessions = 5;
  cfg.max_sessions_per_user = 2;
  SessionStore store(cfg);
  std::vector<std::string> evicted;
  const std::string t1 = store.create("eng1", Role::Engineer, "1.2.3.4", &evicted);
  ASSERT_EQ(t1.size(), 43u);
  const auto s1 = store.validate(t1);
  ASSERT_TRUE(s1);
  EXPECT_EQ(s1->user, "eng1");
  EXPECT_EQ(s1->id.size(), 8u);
  EXPECT_EQ(s1->id.find(t1.substr(0, 8)), std::string::npos);
  EXPECT_FALSE(store.validate("x").has_value());
  EXPECT_FALSE(store.validate("").has_value());

  // idle: validate() does not refresh, touch() does
  store.advanceClock(20);
  store.touch(s1->id);
  store.advanceClock(20);
  EXPECT_TRUE(store.alive(s1->id));
  ASSERT_TRUE(store.validate(t1));
  store.advanceClock(31);
  EXPECT_FALSE(store.alive(s1->id));
  EXPECT_FALSE(store.validate(t1));

  // ttl
  const std::string t2 = store.create("op1", Role::Operator, "ip");
  const std::string id2 = store.validate(t2)->id;
  for (int i = 0; i < 4; ++i) {
    store.advanceClock(25);
    store.touch(id2);
  }
  EXPECT_FALSE(store.alive(id2));  // 100 s total

  // per-user and total eviction
  const std::string a1 = store.create("u", Role::Viewer, "ip");
  const std::string a1id = store.validate(a1)->id;
  store.advanceClock(1);
  const std::string a2 = store.create("u", Role::Viewer, "ip");
  evicted.clear();
  store.advanceClock(1);
  const std::string a3 = store.create("u", Role::Viewer, "ip", &evicted);
  ASSERT_EQ(evicted.size(), 1u);
  EXPECT_EQ(evicted[0], a1id);
  EXPECT_FALSE(store.validate(a1));
  EXPECT_TRUE(store.validate(a2));
  for (const char* u : {"x", "y", "z"}) store.create(u, Role::Viewer, "ip");
  EXPECT_EQ(store.size(), 5u);
  evicted.clear();
  store.create("w", Role::Viewer, "ip", &evicted);
  EXPECT_EQ(store.size(), 5u);
  ASSERT_EQ(evicted.size(), 1u);  // the oldest of "u" (the account with the most)
  EXPECT_FALSE(store.validate(a2));

  // revoke
  const std::string b1 = store.create("acc", Role::Operator, "ip");
  const std::string b2 = store.create("acc", Role::Operator, "ip");
  const std::string b2id = store.validate(b2)->id;
  const auto removed = store.revokeUserExcept("acc", b2id);
  EXPECT_EQ(removed.size(), 1u);
  EXPECT_FALSE(store.validate(b1));
  EXPECT_TRUE(store.validate(b2));
  EXPECT_EQ(store.revoke(b2), b2id);
  EXPECT_EQ(store.revoke(b2), "");
  EXPECT_TRUE(store.revokeUser("nobody").empty());
}

// ============================================================================ rate limit
TEST(RateLimit, KeysLocksAndExemptions) {
  EXPECT_EQ(rateKeyOfIp("192.168.3.20"), "192.168.3.0/24");
  EXPECT_EQ(rateKeyOfIp("::ffff:192.168.3.20"), "192.168.3.0/24");
  EXPECT_EQ(rateKeyOfIp("2001:db8:1:2:3:4:5:6"), "2001:db8:1:2::/64");
  EXPECT_EQ(rateKeyOfIp("garbage"), "?");

  RateLimitConfig cfg;
  cfg.global_per_s = 1000;
  LoginRateLimiter rl(cfg);
  const std::string ip = "10.0.0.5";
  for (int i = 0; i < 5; ++i) {
    ASSERT_EQ(rl.retryAfter(ip, "eng1", false), 0);
    rl.onFailure(ip, "eng1", false);
  }
  const int wait = rl.retryAfter(ip, "eng1", false);
  EXPECT_GE(wait, 29);
  EXPECT_LE(wait, 30);
  // (final round, SEC-1) only the (account, address) pair is locked: another
  // host of the same /24 and another account from the same address are not
  EXPECT_EQ(rl.retryAfter("10.0.0.77", "other", false), 0);
  EXPECT_EQ(rl.retryAfter("10.0.0.77", "eng1", false), 0);
  EXPECT_EQ(rl.retryAfter(ip, "other", false), 0);
  EXPECT_EQ(rl.retryAfter("10.0.1.5", "eng1", false), 0);    // other network
  EXPECT_EQ(rl.retryAfter(ip, "eng1", true), 0);             // loopback exempt
  rl.advanceClock(31);
  EXPECT_EQ(rl.retryAfter(ip, "eng1", false), 0);
  for (int i = 0; i < 5; ++i) rl.onFailure(ip, "eng1", false);
  EXPECT_GE(rl.retryAfter(ip, "eng1", false), 59);  // doubled

  // success clears only the pair key
  LoginRateLimiter rl2(cfg);
  for (int i = 0; i < 4; ++i) rl2.onFailure(ip, "x", false);
  rl2.onSuccess(ip, "x", false);
  rl2.onFailure(ip, "y", false);
  EXPECT_EQ(rl2.retryAfter(ip, "z", false), 0);  // nobody is locked ...
  EXPECT_EQ(rl2.retryAfter(ip, "x", false), 0);
  EXPECT_GT(rl2.delayMs(ip, "z", false), 0);     // ... but the network key kept its 4 failures: throttled

  // invalid names share one key
  LoginRateLimiter rl3(cfg);
  for (int i = 0; i < 5; ++i) rl3.onFailure("10.9.0.1", std::string("bad name ") + std::to_string(i), false);
  EXPECT_GT(rl3.retryAfter("10.9.0.1", "<another bad>", false), 0);

  // loopback failures never lock
  LoginRateLimiter rl4(cfg);
  for (int i = 0; i < 20; ++i) rl4.onFailure("127.0.0.1", "eng1", true);
  EXPECT_EQ(rl4.retryAfter("127.0.0.1", "eng1", true), 0);
  EXPECT_EQ(rl4.lockedFor("127.0.0.1", "eng1", true), 0);

  // global cap
  RateLimitConfig capped;
  capped.global_per_s = 3;
  LoginRateLimiter rl5(capped);
  EXPECT_EQ(rl5.retryAfter("127.0.0.1", "a", true), 0);
  EXPECT_EQ(rl5.retryAfter("127.0.0.1", "a", true), 0);
  EXPECT_EQ(rl5.retryAfter("127.0.0.1", "a", true), 0);
  EXPECT_EQ(rl5.retryAfter("127.0.0.1", "a", true), 1);
  rl5.advanceClock(1.1);
  EXPECT_EQ(rl5.retryAfter("127.0.0.1", "a", true), 0);

  // bounded key table
  RateLimitConfig small = cfg;
  small.max_keys = 16;
  LoginRateLimiter rl6(small);
  for (int i = 0; i < 1000; ++i) rl6.onFailure("10." + std::to_string(i % 250) + ".0.1", "u" + std::to_string(i), false);
  SUCCEED();
}

// (final round, SEC-1) One device must not be able to lock out the other hosts of its network.
TEST(RateLimit, OnlyTheAccountAddressPairIsLockedTheNetworkIsThrottled) {
  EXPECT_EQ(addressKeyOfIp("192.168.3.20"), "192.168.3.20");
  EXPECT_EQ(addressKeyOfIp("::ffff:192.168.3.20"), "192.168.3.20");
  EXPECT_EQ(addressKeyOfIp("2001:db8:1:2:3:4:5:6"), "2001:db8:1:2::/64");
  EXPECT_EQ(addressKeyOfIp("garbage"), "?");

  RateLimitConfig cfg;
  cfg.global_per_s = 100000;
  LoginRateLimiter rl(cfg);
  const std::string attacker = "10.99.0.2", engineer = "10.99.0.1", elsewhere = "10.99.1.1";
  EXPECT_EQ(rl.delayMs(engineer, "eng1", false), 0);

  // the reviewer's scenario, kept up for an hour: 5 wrong passwords whenever the lock allows
  int attacker_checks = 0;
  for (int second = 0; second < 3600; ++second) {
    for (int i = 0; i < 8; ++i) {
      if (rl.retryAfter(attacker, "eng1", false) > 0 || rl.lockedFor(attacker, "eng1", false) > 0) continue;
      rl.onFailure(attacker, "eng1", false);
      ++attacker_checks;
    }
    // the engineer's own host, the same /24: NEVER refused, at any moment
    ASSERT_EQ(rl.retryAfter(engineer, "eng1", false), 0) << second;
    ASSERT_EQ(rl.lockedFor(engineer, "eng1", false), 0) << second;
    ASSERT_LE(rl.delayMs(engineer, "eng1", false), cfg.net_delay_max_ms) << second;
    rl.advanceClock(1.0);
  }
  // the attacker himself IS bounded: 5 per lock, the lock doubling to 15 min
  EXPECT_GE(attacker_checks, 5);
  EXPECT_LE(attacker_checks, 5 * 9);
  EXPECT_GT(rl.retryAfter(attacker, "eng1", false), 0);
  EXPECT_EQ(rl.retryAfter(attacker, "op1", false), 0);  // another account from that address: its own key

  // the network is slowed down - not refused - while failures are recent; other networks are not
  LoginRateLimiter rl2(cfg);
  for (int i = 0; i < 4; ++i) rl2.onFailure(attacker, "eng1", false);
  EXPECT_EQ(rl2.delayMs(engineer, "eng1", false), 0);
  rl2.onFailure(attacker, "eng1", false);  // the 5th
  EXPECT_EQ(rl2.delayMs(engineer, "eng1", false), cfg.net_delay_ms);
  EXPECT_EQ(rl2.delayMs(attacker, "other", false), cfg.net_delay_ms);
  EXPECT_EQ(rl2.delayMs(elsewhere, "eng1", false), 0);
  EXPECT_EQ(rl2.delayMs("127.0.0.1", "eng1", true), 0);
  for (const char* name : {"a", "b", "c"}) rl2.onFailure(attacker, name, false);
  EXPECT_EQ(rl2.delayMs(engineer, "eng1", false), 4 * cfg.net_delay_ms);
  for (int i = 0; i < 200; ++i) rl2.onFailure("10.99.0." + std::to_string(3 + i % 200), "u" + std::to_string(i), false);
  EXPECT_EQ(rl2.delayMs(engineer, "eng1", false), cfg.net_delay_max_ms);  // capped
  EXPECT_EQ(rl2.retryAfter(engineer, "eng1", false), 0);                  // and still not a refusal
  // a success of the engineer does not lift the throttle (a valid account must not reset it)
  rl2.onSuccess(engineer, "eng1", false);
  EXPECT_EQ(rl2.delayMs(engineer, "eng1", false), cfg.net_delay_max_ms);
  rl2.advanceClock(cfg.window_s + 1);
  EXPECT_EQ(rl2.delayMs(engineer, "eng1", false), 0);  // the failures left the window

  // (SEC-4) loopback: a small delay after max_failures failures, never a lock
  LoginRateLimiter rl3(cfg);
  for (int i = 0; i < 4; ++i) rl3.onFailure("127.0.0.1", "eng1", true);
  EXPECT_EQ(rl3.delayMs("127.0.0.1", "eng1", true), 0);
  rl3.onFailure("::1", "eng1", true);  // loopback is one key
  EXPECT_EQ(rl3.delayMs("127.0.0.1", "op1", true), cfg.loopback_delay_ms);
  for (int i = 0; i < 100; ++i) rl3.onFailure("127.0.0.1", "eng1", true);
  EXPECT_EQ(rl3.delayMs("127.0.0.1", "eng1", true), cfg.loopback_delay_max_ms);
  EXPECT_EQ(rl3.retryAfter("127.0.0.1", "eng1", true), 0);
  EXPECT_EQ(rl3.lockedFor("127.0.0.1", "eng1", true), 0);
  EXPECT_EQ(rl3.delayMs("10.0.0.1", "eng1", false), 0);  // loopback failures do not throttle a network
  rl3.advanceClock(cfg.window_s + 1);
  EXPECT_EQ(rl3.delayMs("127.0.0.1", "eng1", true), 0);

  // the delays can be switched off
  RateLimitConfig off = cfg;
  off.net_delay_ms = 0;
  off.loopback_delay_max_ms = 0;
  LoginRateLimiter rl4(off);
  for (int i = 0; i < 10; ++i) {
    rl4.onFailure(attacker, "u" + std::to_string(i), false);
    rl4.onFailure("127.0.0.1", "eng1", true);
  }
  EXPECT_EQ(rl4.delayMs(engineer, "eng1", false), 0);
  EXPECT_EQ(rl4.delayMs("127.0.0.1", "eng1", true), 0);
}

// (final round, DEP-14) one definition of "the users file when none is named"
TEST(UserDb, DefaultUsersFileHonoursTheEnvironment) {
  const char* old_users = std::getenv("ROBOT_MITSU_USERS");
  const std::string saved_users = old_users ? old_users : "";
  const char* old_home = std::getenv("HOME");
  const std::string saved_home = old_home ? old_home : "";
  ::setenv("HOME", "/home/somebody", 1);
  ::unsetenv("ROBOT_MITSU_USERS");
  EXPECT_EQ(defaultUsersFile(), "/home/somebody/.config/robot_mitsu_core/users.json");
  ::setenv("ROBOT_MITSU_USERS", "", 1);  // empty = not set
  EXPECT_EQ(defaultUsersFile(), "/home/somebody/.config/robot_mitsu_core/users.json");
  ::setenv("ROBOT_MITSU_USERS", "/etc/robot/users.json", 1);
  EXPECT_EQ(defaultUsersFile(), "/etc/robot/users.json");
  if (old_users) ::setenv("ROBOT_MITSU_USERS", saved_users.c_str(), 1); else ::unsetenv("ROBOT_MITSU_USERS");
  if (old_home) ::setenv("HOME", saved_home.c_str(), 1); else ::unsetenv("HOME");
}

// ============================================================================ hub slot policy
TEST(WsHubSlots, PolicyAndBroadcast) {
  HubLimits limits;
  limits.max_clients = 4;
  limits.reserved_loopback = 1;
  limits.max_per_user = 2;
  WsHub hub(limits);
  std::vector<std::string> got;
  std::vector<std::string> closed;
  auto conn = [&](bool loopback, const std::string& user, const std::string& session) {
    WsHub::Connection c;
    c.info.conn_id = hub.nextConnId();
    c.info.loopback = loopback;
    c.info.user = user;
    c.info.session_id = session;
    c.info.role = user == "local" ? Role::Operator : Role::Engineer;
    const uint64_t id = c.info.conn_id;
    c.enqueue = [&got, id](std::shared_ptr<const std::string> f, bool st) {
      got.push_back(std::to_string(id) + (st ? ":S:" : ":E:") + *f);
    };
    c.close = [&closed, id](const std::string& r) { closed.push_back(std::to_string(id) + ":" + r); };
    return c;
  };
  EXPECT_EQ(hub.add(conn(false, "eng1", "s1")), WsHub::AddResult::Ok);
  EXPECT_EQ(hub.add(conn(false, "eng1", "s2")), WsHub::AddResult::Ok);
  EXPECT_EQ(hub.add(conn(false, "eng1", "s3")), WsHub::AddResult::UserLimit);
  EXPECT_EQ(hub.add(conn(false, "op1", "s4")), WsHub::AddResult::Ok);
  EXPECT_EQ(hub.add(conn(false, "op2", "s5")), WsHub::AddResult::RemoteFull);  // last slot is the panel's
  EXPECT_EQ(hub.add(conn(true, "local", "")), WsHub::AddResult::Ok);
  EXPECT_EQ(hub.add(conn(true, "local", "")), WsHub::AddResult::Full);
  EXPECT_EQ(hub.clientCount(), 4u);

  hub.broadcast(std::make_shared<const std::string>("ev"));
  EXPECT_EQ(got.size(), 4u);
  got.clear();
  hub.broadcastMinRole(Role::Engineer, std::make_shared<const std::string>("auth"));
  EXPECT_EQ(got.size(), 3u);  // the local operator does not get it
  got.clear();
  hub.broadcastState(std::make_shared<const std::string>("st"));
  EXPECT_EQ(got.size(), 4u);
  EXPECT_NE(got[0].find(":S:"), std::string::npos);
  got.clear();
  hub.sendTo(1, std::make_shared<const std::string>("one"));
  hub.sendTo(999, std::make_shared<const std::string>("none"));
  EXPECT_EQ(got.size(), 1u);
  hub.disconnectUser("eng1", "account_changed");
  EXPECT_EQ(closed.size(), 2u);
  hub.disconnectSessions({"s4"}, "logged_out");
  EXPECT_EQ(closed.back(), "4:logged_out");
  hub.disconnect(1, "kicked");
  EXPECT_EQ(closed.back(), "1:kicked");
  hub.disconnectUser("local", "x");  // "local" is not an account
  EXPECT_EQ(closed.size(), 4u);
  hub.remove(1);
  hub.remove(1);
  EXPECT_EQ(hub.clientCount(), 3u);
  EXPECT_EQ(hub.clients().size(), 3u);
}
