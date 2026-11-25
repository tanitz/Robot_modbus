// Regression tests of the final review round (group "server"):
//   SEC-1 / SEC-4  a throttled login is delayed, not refused; the panel is
//                  slowed down after repeated failures but never locked;
//   SEC-2          every distinct refused command gets its own audit line -
//                  none is filed under another command's name; beyond the
//                  cap a "*" summary line names what it merged;
//   SEC-5          no HSTS header without TLS (with TLS: test_tls.cpp);
//   SEC-6          several session cookies: the first one does not simply win.
#include <chrono>
#include <map>
#include <set>

#include "server_test_util.hpp"

using namespace rmc::server;
using namespace rmc::server::test;

namespace {

WsClient::Options opts(const std::string& cookie = "") {
  WsClient::Options o;
  o.cookie = cookie;
  return o;
}

std::string loginCookie(uint16_t port, const std::string& user, const std::string& pw) {
  const HttpResult r = httpPost(port, "/api/login", json{{"user", user}, {"password", pw}}.dump());
  EXPECT_EQ(r.status, 200) << r.body;
  return cookieOf(r);
}

double secondsOf(const std::function<void()>& fn) {
  const auto t0 = std::chrono::steady_clock::now();
  fn();
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

/// Read until `n` replies arrived, in whatever order the pool finished them.
int collectReplies(WsClient& c, int n, int timeout_ms = 10000) {
  std::set<std::string> ids;
  const auto deadline = std::chrono::steady_clock::now() + Ms(timeout_ms);
  while (static_cast<int>(ids.size()) < n && std::chrono::steady_clock::now() < deadline) {
    const auto frame = c.read(500);
    if (!frame) {
      if (c.closed()) break;
      continue;
    }
    const json j = json::parse(*frame, nullptr, false);
    if (j.is_object() && j.value("type", "") == "reply") ids.insert(j["id"].dump());
  }
  return static_cast<int>(ids.size());
}

}  // namespace

// ---- SEC-6 -------------------------------------------------------------------------------------
TEST(FinalCookies, SeveralSessionCookiesFirstOneDoesNotWin) {
  ServerEnv env;
  env.config.local_role = Role::None;
  env.addUser("op1", "operator-pw", Role::Operator);
  env.addUser("view1", "viewer-pw1", Role::Viewer);
  ASSERT_TRUE(env.start().ok);
  const std::string op = loginCookie(env.port, "op1", "operator-pw");    // "rmc_session=<token>"
  const std::string view = loginCookie(env.port, "view1", "viewer-pw1");
  ASSERT_NE(op, view);

  auto session = [&](const Headers& headers) { return httpGet(env.port, "/api/session", headers).bodyJson(); };
  // a planted invalid cookie BEFORE the user's own one (a more specific Path is sent first)
  json s = session({{"Cookie", "rmc_session=planted-by-another-service; " + op}});
  EXPECT_EQ(s["authenticated"], true);
  EXPECT_EQ(s["user"], "op1");
  EXPECT_EQ(s["role"], "operator");
  s = session({{"Cookie", op + "; rmc_session=planted-by-another-service"}});
  EXPECT_EQ(s["user"], "op1");
  s = session({{"Cookie", "a=1; rmc_session=; rmc_session=\"x\"; " + op + "; b=2"}});
  EXPECT_EQ(s["user"], "op1");
  // ... also in a Cookie header of its own
  s = session({{"Cookie", "rmc_session=planted"}, {"Cookie", op}});
  EXPECT_EQ(s["user"], "op1");
  // the same session twice is one session
  s = session({{"Cookie", op + "; " + op}});
  EXPECT_EQ(s["user"], "op1");

  // TWO live sessions (somebody planted the cookie of his own account): neither order logs anybody in
  for (const std::string& cookies : {view + "; " + op, op + "; " + view}) {
    s = session({{"Cookie", cookies}});
    EXPECT_EQ(s["authenticated"], false) << cookies;
    EXPECT_EQ(s["role"], "none") << cookies;
    EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", cookies}}).status, 401);
    WsClient ws;
    int status = 0;
    EXPECT_FALSE(ws.connect(env.port, opts(cookies), &status));
    EXPECT_EQ(status, 401);
  }
  s = session({{"Cookie", view}, {"Cookie", op}});
  EXPECT_EQ(s["authenticated"], false);
  // more session cookies than anybody has a use for: none is accepted
  std::string many;
  for (int i = 0; i < 9; ++i) many += "rmc_session=junk" + std::to_string(i) + "; ";
  s = session({{"Cookie", many + op}});
  EXPECT_EQ(s["authenticated"], false);

  // each session alone is untouched by all of that
  EXPECT_EQ(session({{"Cookie", op}})["user"], "op1");
  EXPECT_EQ(session({{"Cookie", view}})["user"], "view1");
  WsClient ws;
  ASSERT_TRUE(ws.connect(env.port, opts("rmc_session=planted; " + op)));
  ASSERT_TRUE(waitFor([&] { return env.handler.connectCount() == 1; }, 2000));
  EXPECT_EQ(env.handler.connects[0].user, "op1");
  EXPECT_EQ(env.handler.connects[0].role, Role::Operator);
}

TEST(FinalCookies, AmbiguousCookiesOnThePanelFallBackToLocalRole) {
  ServerEnv env;  // local_role operator (the default)
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  env.addUser("view1", "viewer-pw1", Role::Viewer);
  ASSERT_TRUE(env.start().ok);
  const std::string eng = loginCookie(env.port, "eng1", "engineer-pw");
  const std::string view = loginCookie(env.port, "view1", "viewer-pw1");
  const json s = httpGet(env.port, "/api/session", {{"Cookie", view + "; " + eng}}).bodyJson();
  EXPECT_EQ(s["authenticated"], false);
  EXPECT_EQ(s["user"], "local");  // never the engineer because his cookie happened to be there too
  EXPECT_EQ(s["role"], "operator");
}

// ---- SEC-5 -------------------------------------------------------------------------------------
TEST(FinalHeaders, NoHstsWithoutTls) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  for (const char* target : {"/", "/api/version", "/nope"}) {
    const HttpResult r = httpGet(env.port, target);
    ASSERT_TRUE(r.ok);
    EXPECT_EQ(r.header("strict-transport-security"), "") << target;
    EXPECT_EQ(r.header("x-content-type-options"), "nosniff") << target;
  }
}

// ---- SEC-1 / SEC-4 -----------------------------------------------------------------------------
TEST(FinalLogin, ThrottledLoginIsDelayedNotRefused) {
  RateLimitConfig rc;
  rc.loopback_delay_ms = 900;
  rc.loopback_delay_max_ms = 900;
  rc.net_delay_ms = 900;
  rc.net_delay_max_ms = 900;
  ServerEnv env;
  env.config.local_role = Role::None;
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  env.addUser("op1", "operator-pw", Role::Operator);
  ASSERT_TRUE(env.start({}, rc).ok);

  // the panel: wrong passwords without end are never answered 429 ...
  for (int i = 0; i < 5; ++i)
    EXPECT_EQ(httpPost(env.port, "/api/login", R"({"user":"eng1","password":"wrong-pass"})").status, 401) << i;
  EXPECT_EQ(env.limiter->delayMs("127.0.0.1", "eng1", true), 900);
  // ... but from the 5th failure on every further attempt waits first - the right password too
  HttpResult r;
  double took = secondsOf([&] { r = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"wrong-pass"})"); });
  EXPECT_EQ(r.status, 401);
  EXPECT_GE(took, 0.85);
  took = secondsOf([&] { r = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"engineer-pw"})"); });
  EXPECT_EQ(r.status, 200) << r.body;
  EXPECT_GE(took, 0.85);
  EXPECT_TRUE(env.auditOf("http.login", "rate_limited").empty());

  // a "remote" client (proxy header): its network (127.0.0.0/24 here) has no failures yet
  const Headers remote = {{"X-Forwarded-For", "10.0.0.9"}};
  took = secondsOf([&] { r = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})", remote); });
  EXPECT_EQ(r.status, 200);
  EXPECT_LT(took, 0.85);
  // five wrong passwords for eng1 lock (eng1, that address) ...
  for (int i = 0; i < 5; ++i)
    EXPECT_EQ(httpPost(env.port, "/api/login", R"({"user":"eng1","password":"wrong-pass"})", remote).status, 401) << i;
  r = httpPost(env.port, "/api/login", R"({"user":"eng1","password":"engineer-pw"})", remote);
  EXPECT_EQ(r.status, 429);
  EXPECT_GE(std::atoi(r.header("retry-after").c_str()), 1);
  // ... and NOT another account from the same network: it is delayed, then accepted
  took = secondsOf([&] { r = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})", remote); });
  EXPECT_EQ(r.status, 200) << r.body;
  EXPECT_GE(took, 0.85);
}

TEST(FinalLogin, StopDoesNotWaitForAThrottledLogin) {
  RateLimitConfig rc;
  rc.max_failures = 1;
  rc.loopback_delay_ms = 8000;
  rc.loopback_delay_max_ms = 8000;
  ServerEnv env;
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  ASSERT_TRUE(env.start({}, rc).ok);
  EXPECT_EQ(httpPost(env.port, "/api/login", R"({"user":"eng1","password":"wrong-pass"})").status, 401);
  // this one now waits 8 s on its connection
  RawSocket waiting(env.port);
  ASSERT_TRUE(waiting.connected());
  const std::string body = R"({"user":"eng1","password":"engineer-pw"})";
  waiting.send("POST /api/login HTTP/1.1\r\nHost: " + env.host() + "\r\nContent-Type: application/json\r\nContent-Length: " +
               std::to_string(body.size()) + "\r\n\r\n" + body);
  std::this_thread::sleep_for(Ms(300));
  const double took = secondsOf([&] { env.server->stop(); });
  EXPECT_LT(took, 1.5) << "stop() must cancel the delay, not sit out its grace period";
  bool closed = false;
  const std::string answer = waiting.recvAll(1500, &closed);
  EXPECT_TRUE(closed);
  EXPECT_EQ(answer.find("200 OK"), std::string::npos);
  EXPECT_EQ(env.auditOf("http.login", "").size(), 1u);  // only the failure; the waiting one was never checked
}

// ---- SEC-2 -------------------------------------------------------------------------------------
TEST(FinalAudit, EveryDistinctRefusalHasItsOwnLine) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts()));
  // the reviewer's case: ~50 different refused commands in a burst, some of them repeated
  constexpr int kCommands = 50;
  std::map<std::string, int> sent;
  int id = 0;
  for (int round = 0; round < 2; ++round) {
    for (int i = 0; i < kCommands; ++i) {
      if (round == 1 && i % 5 != 0) continue;  // every 5th one twice
      const std::string cmd = "refused.cmd" + std::to_string(i);
      ASSERT_TRUE(c.sendJson({{"id", ++id}, {"cmd", cmd}, {"args", json::object()}}));
      ++sent[cmd];
    }
  }
  ASSERT_EQ(collectReplies(c, id), id);
  c.closeNow();
  // the connection is gone: whatever was held back has been written
  ASSERT_TRUE(waitFor([&] {
    int total = 0;
    for (const json& j : env.audits())
      if (j.value("error", "") == "unknown_command") total += 1 + j.value("repeats", 0);
    return total == id;
  }, 4000));
  std::map<std::string, int> seen;
  for (const json& j : env.audits()) {
    if (j.value("error", "") != "unknown_command") continue;
    const std::string cmd = j.value("cmd", "");
    ASSERT_TRUE(sent.count(cmd)) << j.dump();  // never "*" here, never a name that was not sent
    seen[cmd] += 1 + j.value("repeats", 0);
    // `repeats` only ever counts refusals of THIS command
    EXPECT_LE(j.value("repeats", 0), sent[cmd] - 1) << j.dump();
  }
  EXPECT_EQ(seen, sent);  // each command present, with exactly its own count
  EXPECT_TRUE(env.auditOf("*").empty());
}

TEST(FinalAudit, BeyondTheCapASummaryLineNamesWhatItMerged) {
  ServerEnv env;
  env.config.cmd_rate_per_s = 100000.0;
  env.config.cmd_burst = 100000;
  ASSERT_TRUE(env.start().ok);
  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts()));
  constexpr int kCommands = 300;  // more distinct refusals in one second than a connection has slots (256)
  std::set<std::string> sent;
  const auto t0 = std::chrono::steady_clock::now();
  // in batches of 50: a connection may have 64 commands waiting, more are refused `busy`
  for (int first = 1; first <= kCommands; first += 50) {
    for (int i = first; i < first + 50; ++i) {
      const std::string cmd = "flood.cmd" + std::to_string(i);
      ASSERT_TRUE(c.sendJson({{"id", i}, {"cmd", cmd}}));
      sent.insert(cmd);
    }
    ASSERT_EQ(collectReplies(c, 50), 50) << first;
  }
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  c.closeNow();
  auto accounted = [&] {
    int total = 0;
    for (const json& j : env.audits()) {
      if (j.value("cmd", "") == "*") {
        if (!j.contains("args") || !j["args"].is_object()) continue;
        for (const auto& kv : j["args"]["merged"].items()) total += kv.value().get<int>();
        total += j["args"].value("others", 0);
      } else if (j.value("error", "") == "unknown_command") {
        total += 1 + j.value("repeats", 0);
      }
    }
    return total;
  };
  ASSERT_TRUE(waitFor([&] { return accounted() == kCommands; }, 4000)) << accounted();

  int own_lines = 0;
  for (const json& j : env.audits()) {
    const std::string cmd = j.value("cmd", "");
    if (cmd == "*") {
      // the summary: never a real command's name, and it says what it stands for
      EXPECT_EQ(j["ok"], false);
      EXPECT_EQ(j["error"], "merged");
      EXPECT_EQ(j["user"], "local");
      EXPECT_FALSE(j.contains("repeats"));
      ASSERT_TRUE(j["args"].is_object()) << j.dump();
      EXPECT_FALSE(j.value("args_truncated", false));
      EXPECT_LE(j["args"]["merged"].size(), 16u);
      for (const auto& kv : j["args"]["merged"].items()) {
        const std::string key = kv.key();  // "<cmd>|<code>"
        ASSERT_NE(key.find('|'), std::string::npos) << key;
        EXPECT_TRUE(sent.count(key.substr(0, key.find('|')))) << key;
        EXPECT_EQ(key.substr(key.find('|') + 1), "unknown_command");
      }
    } else if (j.value("error", "") == "unknown_command") {
      EXPECT_TRUE(sent.count(cmd)) << j.dump();
      EXPECT_FALSE(j.contains("repeats")) << "distinct commands are never merged: " << j.dump();
      ++own_lines;
    }
  }
  if (took < 0.9) {
    // all 300 inside the one-second window: 256 lines of their own, the rest in the summary
    EXPECT_EQ(own_lines, 256);
    EXPECT_FALSE(env.auditOf("*").empty());
  } else {
    std::printf("[ note ] the burst took %.2f s: the cap was not necessarily reached\n", took);
    EXPECT_GE(own_lines, 256);
  }
}
