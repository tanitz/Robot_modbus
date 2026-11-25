// HTTP side of the real server on an ephemeral loopback port: static files,
// traversal, security / cache headers, Host / Origin checks, login, logout,
// rate limit, sessions, POST /api/stop, request limits, slow clients,
// connection limits, the listen rule, and the audit lines of each case.
#include "server_test_util.hpp"

using namespace rmc::server;
using namespace rmc::server::test;

namespace {

/// A server with local_role none (loopback clients must log in) and three accounts.
struct LoginEnv : ServerEnv {
  explicit LoginEnv(bool with_users = true) {
    config.local_role = Role::None;
    if (with_users) {
      addUser("eng1", "engineer-pw", Role::Engineer);
      addUser("op1", "operator-pw", Role::Operator);
    }
  }
};

}  // namespace

TEST(HttpStatic, ServesUiWithHeadersAndCaching) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  const HttpResult r = httpGet(env.port, "/");
  ASSERT_TRUE(r.ok) << r.error;
  EXPECT_EQ(r.status, 200);
  EXPECT_EQ(r.body, "<!doctype html><title>t</title>");
  EXPECT_EQ(r.header("content-type"), "text/html; charset=utf-8");
  EXPECT_EQ(r.header("x-content-type-options"), "nosniff");
  EXPECT_EQ(r.header("x-frame-options"), "DENY");
  EXPECT_EQ(r.header("referrer-policy"), "no-referrer");
  EXPECT_EQ(r.header("cross-origin-opener-policy"), "same-origin");
  EXPECT_EQ(r.header("cross-origin-resource-policy"), "same-origin");
  EXPECT_EQ(r.header("cache-control"), "no-cache");
  const std::string csp = r.header("content-security-policy");
  EXPECT_NE(csp.find("connect-src 'self' ws://" + env.host() + " wss://" + env.host() + ";"), std::string::npos) << csp;
  for (const char* part : {"default-src 'self'", "frame-ancestors 'none'", "object-src 'none'", "base-uri 'none'",
                           "form-action 'self'", "worker-src 'self' blob:", "img-src 'self' data: blob:"})
    EXPECT_NE(csp.find(part), std::string::npos) << part;
  for (const auto& kv : r.headers) EXPECT_NE(kv.first.rfind("access-control-", 0), 0u) << kv.first;

  const std::string etag = r.header("etag");
  ASSERT_EQ(etag.rfind("W/\"", 0), 0u);
  const HttpResult again = httpGet(env.port, "/index.html", {{"If-None-Match", etag}});
  EXPECT_EQ(again.status, 304);
  EXPECT_TRUE(again.body.empty());

  const HttpResult js = httpGet(env.port, "/app.js");
  EXPECT_EQ(js.status, 200);
  EXPECT_EQ(js.header("content-type"), "text/javascript; charset=utf-8");
  EXPECT_TRUE(js.header("content-security-policy").empty());
  const HttpResult vendor = httpGet(env.port, "/vendor/lib.js");
  EXPECT_EQ(vendor.status, 200);
  EXPECT_EQ(vendor.header("cache-control"), "max-age=86400");
  EXPECT_EQ(httpGet(env.port, "/js/mock/mock.js").status, 404);  // never served by the core
  EXPECT_EQ(httpGet(env.port, "/js/%6dock/mock.js").status, 404);

  const HttpResult head = httpRequest(env.port, http::verb::head, "/app.js");
  ASSERT_TRUE(head.ok) << head.error;
  EXPECT_EQ(head.status, 200);
  EXPECT_EQ(head.header("content-length"), "20");
  EXPECT_TRUE(head.body.empty());

  const HttpResult version = httpGet(env.port, "/api/version");
  EXPECT_EQ(version.status, 200);
  EXPECT_EQ(version.header("cache-control"), "no-store");
  const json v = version.bodyJson();
  EXPECT_EQ(v["api"], "1.0");
  EXPECT_EQ(v["core"], "0.1.0");
  EXPECT_EQ(v["ui"], "build42");
  EXPECT_EQ(v["tls"], false);
  EXPECT_EQ(v["sim"], false);
}

TEST(HttpStatic, TraversalAttemptsAre404) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  for (const char* target :
       {"/../secret.txt", "/%2e%2e/secret.txt", "/%2E%2E%2Fsecret.txt", "/js/../../secret.txt", "//etc/passwd",
        "/etc/passwd", "/index.html%00.js", "/out_link.txt", "/.hidden", "/%2ehidden", "/..%5csecret.txt",
        "/%252e%252e/secret.txt", "/robot/meshes/../../secret.txt", "/robot/meshes/%2e%2e/%2e%2e/secret.txt",
        "/api/motion_logs/../secret.txt", "/nope.js", "http://127.0.0.1/secret.txt"}) {
    const HttpResult r = httpGet(env.port, target);
    ASSERT_TRUE(r.ok) << target << " " << r.error;
    EXPECT_TRUE(r.status == 404 || r.status == 400) << target << " -> " << r.status;
    EXPECT_EQ(r.body.find("SECRET"), std::string::npos) << target;
  }
  // a raw NUL byte in the request line
  RawSocket raw(env.port);
  ASSERT_TRUE(raw.connected());
  static const char kLine[] = "GET /index.html\0/../../secret.txt HTTP/1.1\r\nHost: ";
  raw.send(std::string(kLine, sizeof kLine - 1) + env.host() + "\r\n\r\n");
  bool closed = false;
  const std::string answer = raw.recvAll(2000, &closed);
  EXPECT_EQ(answer.rfind("HTTP/1.1 400", 0), 0u) << answer;
  EXPECT_EQ(answer.find("SECRET"), std::string::npos);
}

TEST(HttpStatic, ProtectedRoutesNeedARole) {
  LoginEnv env;
  ASSERT_TRUE(env.start().ok);
  HttpResult r = httpGet(env.port, "/robot/urdf");
  EXPECT_EQ(r.status, 401);
  EXPECT_EQ(r.bodyJson()["error"]["code"], "unauthenticated");
  EXPECT_EQ(httpGet(env.port, "/robot/meshes/link1.STL").status, 401);
  EXPECT_EQ(httpGet(env.port, "/api/nothing").status, 404);
  EXPECT_EQ(httpGet(env.port, "/index.html").status, 200);  // web/ is public

  const HttpResult login = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})");
  ASSERT_EQ(login.status, 200);
  const Headers cookie = {{"Cookie", cookieOf(login)}};
  r = httpGet(env.port, "/robot/urdf", cookie);
  EXPECT_EQ(r.status, 200);
  EXPECT_EQ(r.header("content-type"), "application/xml");
  EXPECT_EQ(r.header("cache-control"), "no-store");
  r = httpGet(env.port, "/robot/meshes/link1.STL", cookie);
  EXPECT_EQ(r.status, 200);
  EXPECT_EQ(r.header("content-type"), "model/stl");
  r = httpGet(env.port, "/api/motion_logs/motion_1_path.csv", cookie);
  EXPECT_EQ(r.status, 200);
  EXPECT_EQ(r.header("content-disposition"), "attachment; filename=\"motion_1_path.csv\"");
  EXPECT_EQ(r.body, "a,b\n1,2\n");
}

TEST(HttpStatic, LocalRoleForLoopbackAndProxyHeaders) {
  ServerEnv env;  // local_role operator
  ASSERT_TRUE(env.start().ok);
  EXPECT_EQ(httpGet(env.port, "/robot/urdf").status, 200);
  json s = httpGet(env.port, "/api/session").bodyJson();
  EXPECT_EQ(s["authenticated"], false);
  EXPECT_EQ(s["user"], "local");
  EXPECT_EQ(s["role"], "operator");
  EXPECT_EQ(s["loopback"], true);
  EXPECT_EQ(s["login_required"], false);
  // a proxy header: not loopback, no role
  for (const char* h : {"X-Forwarded-For", "Forwarded", "X-Real-IP", "Via"}) {
    const HttpResult r = httpGet(env.port, "/api/session", {{h, "10.1.1.1"}});
    s = r.bodyJson();
    EXPECT_EQ(s["role"], "none") << h;
    EXPECT_EQ(s["loopback"], false) << h;
    EXPECT_EQ(s["login_required"], true) << h;
    EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{h, "127.0.0.1"}}).status, 401) << h;
  }
}

TEST(HttpChecks, HostMethodsOriginAndLimits) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  // Host allow-list
  HttpResult r = httpRequest(env.port, http::verb::get, "/", {}, "", "evil.example:" + std::to_string(env.port));
  EXPECT_EQ(r.status, 421);
  r = httpRequest(env.port, http::verb::get, "/", {}, "", "127.0.0.1:1");
  EXPECT_EQ(r.status, 421);
  r = httpRequest(env.port, http::verb::get, "/", {}, "", "localhost:" + std::to_string(env.port));
  EXPECT_EQ(r.status, 200);
  EXPECT_TRUE(env.waitAudit("http.request", "forbidden"));
  // no Host / HTTP/1.0
  {
    RawSocket raw(env.port);
    raw.send("GET / HTTP/1.1\r\n\r\n");
    bool closed = false;
    EXPECT_EQ(raw.recvAll(2000, &closed).rfind("HTTP/1.1 400", 0), 0u);
  }
  {
    RawSocket raw(env.port);
    raw.send("GET / HTTP/1.0\r\nHost: " + env.host() + "\r\n\r\n");
    bool closed = false;
    EXPECT_EQ(raw.recvAll(2000, &closed).rfind("HTTP/1.1 400", 0), 0u);
  }
  // methods
  EXPECT_EQ(httpRequest(env.port, http::verb::put, "/").status, 405);
  r = httpRequest(env.port, http::verb::options, "/api/login");
  EXPECT_EQ(r.status, 405);
  EXPECT_TRUE(r.header("access-control-allow-origin").empty());
  EXPECT_EQ(httpGet(env.port, "/api/login").status, 405);
  EXPECT_EQ(httpPost(env.port, "/api/version", "{}").status, 405);
  // POST rules
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {{"Content-Type", "text/plain"}}).status, 415);
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {{"Content-Type", "application/jsonx"}}).status, 415);
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {{"Origin", "http://evil.example"}}).status, 403);
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {{"Origin", "null"}}).status, 403);
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {}, /*with_origin=*/false).status, 200);  // loopback curl
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {{"X-Forwarded-For", "1.2.3.4"}}, false).status, 403);
  EXPECT_TRUE(env.waitAudit("stop", "forbidden"));
  EXPECT_EQ(httpPost(env.port, "/api/stop", std::string(5000, ' ')).status, 413);
  // header block over 8 KiB
  r = httpGet(env.port, "/", {{"X-Big", std::string(9000, 'a')}});
  EXPECT_EQ(r.status, 431);
}

TEST(HttpChecks, SlowClientsAreCutOff) {
  ServerEnv env;
  env.config.header_timeout_ms = 300;
  env.config.body_timeout_ms = 300;
  env.config.keepalive_idle_ms = 400;
  ASSERT_TRUE(env.start().ok);
  {  // a header that never ends
    RawSocket raw(env.port);
    raw.send("GET / HTTP/1.1\r\nHost: " + env.host() + "\r\nX-Slow: ");
    const double t0 = nowS();
    bool closed = false;
    raw.recvAll(3000, &closed);
    EXPECT_TRUE(closed);
    EXPECT_LT(nowS() - t0, 1.5);
  }
  {  // a body that never comes
    RawSocket raw(env.port);
    raw.send("POST /api/stop HTTP/1.1\r\nHost: " + env.host() +
             "\r\nContent-Type: application/json\r\nContent-Length: 100\r\n\r\n{");
    bool closed = false;
    raw.recvAll(3000, &closed);
    EXPECT_TRUE(closed);
  }
  {  // an idle keep-alive connection
    RawSocket raw(env.port);
    raw.send("GET /app.js HTTP/1.1\r\nHost: " + env.host() + "\r\n\r\n");
    const double t0 = nowS();
    bool closed = false;
    const std::string got = raw.recvAll(3000, &closed);
    EXPECT_EQ(got.rfind("HTTP/1.1 200", 0), 0u);
    EXPECT_TRUE(closed);
    EXPECT_LT(nowS() - t0, 1.5);
  }
}

TEST(HttpChecks, ConnectionLimit) {
  ServerEnv env;
  env.config.max_http_connections = 6;
  env.config.reserved_loopback_connections = 2;
  ASSERT_TRUE(env.start().ok);
  std::vector<std::unique_ptr<RawSocket>> held;
  for (int i = 0; i < 6; ++i) {
    held.push_back(std::make_unique<RawSocket>(env.port));
    ASSERT_TRUE(held.back()->connected());
  }
  // let the server accept them all
  ASSERT_TRUE(waitFor(
      [&] {
        RawSocket probe(env.port);
        bool closed = false;
        probe.recvAll(200, &closed);
        return closed;  // the 7th is closed right after accept()
      },
      3000));
  held.pop_back();  // one slot free again
  ASSERT_TRUE(waitFor([&] { return httpGet(env.port, "/app.js").status == 200; }, 3000));
}

TEST(HttpLogin, SuccessFailureCookieLogout) {
  LoginEnv env;
  ASSERT_TRUE(env.start().ok);
  json s = httpGet(env.port, "/api/session").bodyJson();
  EXPECT_EQ(s["login_required"], true);
  EXPECT_EQ(s["role"], "none");

  const double t0 = nowS();
  HttpResult bad = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"wrong-pass"})");
  const double wrong_pw_s = nowS() - t0;
  EXPECT_EQ(bad.status, 401);
  EXPECT_EQ(bad.bodyJson()["error"]["text"], "wrong user or password");
  const double t1 = nowS();
  HttpResult unknown = httpPost(env.port, "/api/login", R"({"user":"ghost","password":"wrong-pass"})");
  const double unknown_s = nowS() - t1;
  EXPECT_EQ(unknown.status, 401);
  EXPECT_EQ(unknown.body, bad.body);  // no user enumeration
  std::printf("[ measure ] login check: wrong password %.0f ms, unknown user %.0f ms\n", wrong_pw_s * 1000,
              unknown_s * 1000);
  EXPECT_LT(std::abs(wrong_pw_s - unknown_s), std::max(0.5 * wrong_pw_s, 0.15));
  EXPECT_EQ(httpPost(env.port, "/api/login", R"({"user":"eng1"})").status, 400);
  EXPECT_EQ(httpPost(env.port, "/api/login", "not json").status, 400);
  EXPECT_EQ(httpPost(env.port, "/api/login", R"({"user":"eng1","password":"x","extra":1})").status, 400);

  const HttpResult ok = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"engineer-pw"})");
  ASSERT_EQ(ok.status, 200);
  EXPECT_EQ(ok.bodyJson()["role"], "engineer");
  const std::string set_cookie = ok.header("set-cookie");
  EXPECT_EQ(set_cookie.rfind("rmc_session=", 0), 0u);
  for (const char* flag : {"; HttpOnly", "; SameSite=Strict", "; Path=/", "; Max-Age=43200"})
    EXPECT_NE(set_cookie.find(flag), std::string::npos) << flag;
  EXPECT_EQ(set_cookie.find("Secure"), std::string::npos);
  EXPECT_EQ(ok.header("cache-control"), "no-store");

  const Headers cookie = {{"Cookie", cookieOf(ok)}};
  s = httpGet(env.port, "/api/session", cookie).bodyJson();
  EXPECT_EQ(s["authenticated"], true);
  EXPECT_EQ(s["user"], "eng1");
  EXPECT_EQ(s["role"], "engineer");

  // a second login with the cookie replaces the old session
  const HttpResult again = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})", cookie);
  ASSERT_EQ(again.status, 200);
  EXPECT_EQ(httpGet(env.port, "/api/session", cookie).bodyJson()["authenticated"], false);
  const Headers cookie2 = {{"Cookie", cookieOf(again)}};

  const HttpResult out = httpPost(env.port, "/api/logout", "{}", cookie2);
  EXPECT_EQ(out.status, 200);
  EXPECT_NE(out.header("set-cookie").find("Max-Age=0"), std::string::npos);
  EXPECT_EQ(httpGet(env.port, "/api/session", cookie2).bodyJson()["authenticated"], false);
  EXPECT_EQ(httpPost(env.port, "/api/logout", "{}", cookie2).status, 401);

  // audit and auth events
  EXPECT_EQ(env.auditOf("http.login", "unauthenticated").size(), 2u);
  const auto okLines = env.auditOf("http.login");
  int successes = 0;
  for (const json& j : okLines) successes += j.value("ok", false) ? 1 : 0;
  EXPECT_EQ(successes, 2);
  bool ghost_logged = false;
  for (const json& j : env.auditOf("http.login", "unauthenticated")) ghost_logged |= j["user"] == "ghost";
  EXPECT_TRUE(ghost_logged);  // the attempted name is in the audit log ...
  EXPECT_FALSE(env.auditOf("http.logout").empty());
  int failed = 0, logins = 0, logouts = 0;
  for (const AuthEvent& e : env.handler.authEvents()) {
    if (e.kind == AuthEvent::Kind::LoginFailed) {
      ++failed;
      EXPECT_TRUE(e.user.empty());  // ... and nowhere else
    }
    logins += e.kind == AuthEvent::Kind::Login;
    logouts += e.kind == AuthEvent::Kind::Logout;
  }
  EXPECT_EQ(failed, 2);
  EXPECT_EQ(logins, 2);
  EXPECT_EQ(logouts, 1);
  const std::string audit_text = readFile(env.audit->currentFile());
  EXPECT_EQ(audit_text.find("engineer-pw"), std::string::npos);
  EXPECT_EQ(audit_text.find("wrong-pass"), std::string::npos);
}

TEST(HttpLogin, RateLimitForRemoteNotForLoopback) {
  LoginEnv env;
  ASSERT_TRUE(env.start().ok);
  // a proxy header makes the request non-loopback (the limiter then applies)
  const Headers remote = {{"X-Forwarded-For", "10.0.0.9"}};
  for (int i = 0; i < 5; ++i) {
    const HttpResult r = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"wrong-pass"})", remote);
    EXPECT_EQ(r.status, 401) << i;
  }
  HttpResult r = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"engineer-pw"})", remote);
  EXPECT_EQ(r.status, 429);
  EXPECT_EQ(r.bodyJson()["error"]["code"], "rate_limited");
  const int retry = std::atoi(r.header("retry-after").c_str());
  EXPECT_GE(retry, 1);
  EXPECT_LE(retry, 30);
  EXPECT_TRUE(env.waitAudit("http.login", "rate_limited"));
  // the panel (loopback) is never locked
  r = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"engineer-pw"})");
  EXPECT_EQ(r.status, 200);
  env.limiter->advanceClock(31);
  r = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"engineer-pw"})", remote);
  EXPECT_EQ(r.status, 200);
}

TEST(HttpLogin, ExpiredSessionAndAccountChange) {
  LoginEnv env;
  SessionConfig sc;
  sc.idle_s = 60;
  ASSERT_TRUE(env.start(sc).ok);
  const HttpResult ok = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})");
  ASSERT_EQ(ok.status, 200);
  const Headers cookie = {{"Cookie", cookieOf(ok)}};
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", cookie).status, 200);
  env.sessions->advanceClock(61);
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", cookie).status, 401);
  EXPECT_EQ(httpGet(env.port, "/api/session", cookie).bodyJson()["authenticated"], false);

  // an account disabled with the tool (another UserDb on the same file) loses its session
  const HttpResult ok2 = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})");
  ASSERT_EQ(ok2.status, 200);
  UserDb tool(env.users->path());
  ASSERT_TRUE(tool.load().ok);
  ASSERT_TRUE(tool.setDisabled("op1", true).ok);
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", cookieOf(ok2)}}).status, 401);
  EXPECT_EQ(httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})").status, 401);
}

TEST(HttpStop, StopWithoutWebSocket) {
  LoginEnv env;
  ASSERT_TRUE(env.start().ok);
  HttpResult r = httpPost(env.port, "/api/stop", "{}");
  EXPECT_EQ(r.status, 401);  // local_role none
  const HttpResult login = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})");
  r = httpPost(env.port, "/api/stop", "garbage is not interpreted", {{"Cookie", cookieOf(login)}});
  EXPECT_EQ(r.status, 200);
  EXPECT_EQ(r.bodyJson()["ok"], true);
  EXPECT_EQ(r.bodyJson()["data"]["stop_sent"], true);
  const auto execs = env.handler.execs();
  ASSERT_EQ(execs.size(), 1u);
  EXPECT_EQ(execs[0].cmd, "stop");
  EXPECT_TRUE(execs[0].http);
  EXPECT_EQ(execs[0].conn, 0u);
  const auto lines = env.auditOf("stop");
  ASSERT_FALSE(lines.empty());
  EXPECT_EQ(lines.back()["conn"], 0);
  EXPECT_EQ(lines.back()["user"], "op1");
  EXPECT_EQ(lines.back()["ok"], true);
}

TEST(HttpListenRule, RefusesUnsafeListen) {
  {
    ServerEnv env;
    env.config.bind_address = "0.0.0.0";
    const ServerStatus st = env.start();
    EXPECT_FALSE(st.ok);
    EXPECT_NE(st.text.find("no enabled account"), std::string::npos) << st.text;
  }
  {
    ServerEnv env;
    env.addUser("eng1", "engineer-pw", Role::Engineer);
    env.config.bind_address = "0.0.0.0";
    ServerStatus st = env.start();
    EXPECT_FALSE(st.ok);
    EXPECT_NE(st.text.find("without TLS"), std::string::npos) << st.text;
    env.config.allow_insecure_remote = true;
    env.config.local_role = Role::None;
    st = env.start();
    EXPECT_TRUE(st.ok) << st.text;
  }
  {
    ServerEnv env;
    env.config.bind_address = "localhost";  // host names are refused
    EXPECT_FALSE(env.start().ok);
  }
  {
    ServerEnv env;
    env.config.web_root = env.dir / "missing";
    EXPECT_FALSE(env.start().ok);
  }
  {
    ServerEnv env;
    env.config.reserved_loopback_connections = env.config.max_http_connections;
    EXPECT_FALSE(env.start().ok);
  }
  {
    ServerEnv env;
    env.config.tls.enabled = true;
    env.config.tls.cert_file = env.dir / "nope.pem";
    env.config.tls.key_file = env.dir / "nope.key";
    EXPECT_FALSE(env.start().ok);
  }
  {  // address in use
    ServerEnv a;
    ASSERT_TRUE(a.start().ok);
    ServerEnv b;
    b.config.port = a.port;
    EXPECT_FALSE(b.start().ok);
  }
}
