// Regression tests of the server review (security / concurrency):
//   * a password changed with robot_mitsu_passwd ends the account's sessions;
//   * logins sent in parallel get no more than max_failures password checks;
//   * commands still queued when the server closes a connection (kick,
//     logout) or when their session ended are not executed;
//   * hostile HTTP shapes (conflicting framing, repeated headers, cookie
//     reuse after logout) and WebSocket shapes (fragments, control frames,
//     unmasked frames) are refused without harm;
//   * a STOP that reaches the server is carried out even when its frame is
//     over the rate limit (the socket is closed all the same);
//   * the per-address and remote connection limits (needs a non-loopback
//     IPv4 address on this machine; skipped otherwise).
#include <ifaddrs.h>
#include <net/if.h>

#include <thread>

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

size_t countOf(const std::string& text, const std::string& what) {
  size_t n = 0;
  for (size_t pos = text.find(what); pos != std::string::npos; pos = text.find(what, pos + what.size())) ++n;
  return n;
}

size_t execsOf(FakeHandler& handler, const std::string& cmd) {
  size_t n = 0;
  for (const auto& e : handler.execs())
    if (e.cmd == cmd) ++n;
  return n;
}

/// One raw request -> everything the server sent until it closed (or `ms`).
std::string rawExchange(uint16_t port, const std::string& request, int ms = 1500) {
  RawSocket s(port);
  EXPECT_TRUE(s.connected());
  s.send(request);
  bool closed = false;
  return s.recvAll(ms, &closed);
}

/// A masked client frame (payload < 126 bytes).
std::string wsFrame(uint8_t first_byte, const std::string& payload, bool masked = true) {
  std::string out;
  out.push_back(static_cast<char>(first_byte));
  out.push_back(static_cast<char>((masked ? 0x80 : 0x00) | payload.size()));
  if (masked) {
    const char key[4] = {0x11, 0x22, 0x33, 0x44};
    out.append(key, 4);
    for (size_t i = 0; i < payload.size(); ++i) out.push_back(static_cast<char>(payload[i] ^ key[i % 4]));
  } else {
    out += payload;
  }
  return out;
}

/// A raw socket that completed the WebSocket upgrade as the loopback client.
struct RawWs {
  RawSocket socket;
  explicit RawWs(uint16_t port) : socket(port) {
    const std::string host = "127.0.0.1:" + std::to_string(port);
    socket.send("GET /ws HTTP/1.1\r\nHost: " + host + "\r\nOrigin: http://" + host +
                "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
                "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n");
    bool closed = false;
    handshake = socket.recvAll(300, &closed);
  }
  std::string handshake;
  bool upgraded() const { return handshake.find(" 101 ") != std::string::npos; }
};

}  // namespace

// ---- accounts ------------------------------------------------------------------------------

TEST(ReviewUserDb, ForeignPasswordChangeIsReportedOwnChangeIsNot) {
  TempDir dir;
  UserDb core(dir / "cfg/users.json");
  ASSERT_TRUE(core.load().ok);
  ASSERT_TRUE(core.add("eng1", "engineer-pw", Role::Engineer).ok);
  ASSERT_TRUE(core.add("op1", "operator-pw", Role::Operator).ok);
  EXPECT_TRUE(core.takeCredentialChanges().empty());

  // a change through THIS object: its caller deals with the sessions
  ASSERT_TRUE(core.setPassword("op1", "operator-pw2").ok);
  EXPECT_TRUE(core.takeCredentialChanges().empty());

  UserDb tool(core.path());
  ASSERT_TRUE(tool.load().ok);
  // not a credential change
  ASSERT_TRUE(tool.setRole("op1", Role::Viewer).ok);
  EXPECT_TRUE(core.takeCredentialChanges().empty());
  // the tool sets a new password
  ASSERT_TRUE(tool.setPassword("op1", "operator-pw3").ok);
  EXPECT_EQ(core.takeCredentialChanges(), std::vector<std::string>{"op1"});
  EXPECT_TRUE(core.takeCredentialChanges().empty());  // each name once
  EXPECT_EQ(core.verify("op1", "operator-pw3"), Role::Viewer);
  EXPECT_EQ(core.verify("op1", "operator-pw2"), Role::None);
  // the tool itself sees nothing foreign in its own change
  EXPECT_TRUE(tool.takeCredentialChanges().empty());
}

TEST(ReviewSessions, PasswordChangedWithTheToolEndsOldSessions) {
  ServerEnv env;
  env.config.local_role = Role::None;
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  env.addUser("op1", "operator-pw", Role::Operator);
  ASSERT_TRUE(env.start().ok);

  const std::string old_cookie = loginCookie(env.port, "op1", "operator-pw");
  const std::string eng_cookie = loginCookie(env.port, "eng1", "engineer-pw");
  ASSERT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", old_cookie}}).status, 200);
  WsClient ws;
  ASSERT_TRUE(ws.connect(env.port, opts(old_cookie)));

  UserDb tool(env.users->path());
  ASSERT_TRUE(tool.load().ok);
  ASSERT_TRUE(tool.setPassword("op1", "operator-new").ok);

  // the WebSocket of the old session is closed by the server's 1 s sweep
  // (ws_session_check_ms is 5 s: it is not that check which closes it)
  ASSERT_TRUE(ws.waitClosed(3000));
  EXPECT_EQ(ws.closeText(), "account_changed");
  // the old cookie is worth nothing
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", old_cookie}}).status, 401);
  EXPECT_EQ(httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})").status, 401);
  // other accounts are not touched
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", eng_cookie}}).status, 200);

  // a second change, noticed only by the login itself: the session made
  // with the NEW password survives, also the next sweeps
  ASSERT_TRUE(tool.setPassword("op1", "operator-new2").ok);
  const std::string new_cookie = loginCookie(env.port, "op1", "operator-new2");
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", new_cookie}}).status, 200);
  std::this_thread::sleep_for(Ms(1300));
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", new_cookie}}).status, 200);
}

// ---- login -----------------------------------------------------------------------------------

TEST(ReviewLogin, ParallelGuessesGetNoMoreThanMaxFailuresChecks) {
  ServerEnv env;
  env.config.local_role = Role::None;
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  ASSERT_TRUE(env.start().ok);  // max_failures 5, login_queue 8

  constexpr int kAttempts = 8;
  std::vector<int> status(kAttempts, 0);
  std::vector<std::thread> threads;
  for (int i = 0; i < kAttempts; ++i) {
    threads.emplace_back([&, i] {
      // a proxy header makes the loopback peer "remote": the limiter applies
      const HttpResult r = httpRequest(env.port, http::verb::post, "/api/login",
                                       {{"Content-Type", "application/json"},
                                        {"Origin", "http://127.0.0.1:" + std::to_string(env.port)},
                                        {"X-Forwarded-For", "10.0.0.9"}},
                                       json{{"user", "eng1"}, {"password", "guess-" + std::to_string(i)}}.dump(), "",
                                       60000);
      status[static_cast<size_t>(i)] = r.status;
    });
  }
  for (std::thread& t : threads) t.join();
  int checked = 0, limited = 0;
  for (int s : status) {
    if (s == 401) ++checked;
    if (s == 429) ++limited;
  }
  EXPECT_EQ(checked + limited, kAttempts);
  EXPECT_LE(checked, 5) << "attempts in flight together must not all reach the password check";
  EXPECT_GE(limited, kAttempts - 5);
  EXPECT_LE(env.auditOf("http.login", "unauthenticated").size(), 5u);
}

// ---- queued commands of a connection the server gave up on -------------------------------------

TEST(ReviewCommands, QueuedCommandsOfAKickedConnectionAreNotExecuted) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts()));
  ASSERT_TRUE(c.sendJson({{"id", 1}, {"cmd", "slow"}, {"args", {{"ms", 400}}}}));
  ASSERT_TRUE(c.sendJson({{"id", 2}, {"cmd", "echo"}}));
  ASSERT_TRUE(c.sendJson({{"id", 3}, {"cmd", "echo"}}));
  std::this_thread::sleep_for(Ms(150));  // "slow" is executing, the two others wait behind it
  const auto clients = env.server->hub().clients();
  ASSERT_EQ(clients.size(), 1u);
  env.server->hub().disconnect(clients[0].conn_id, "kicked");
  // The client does not answer the close frame (nobody runs its I/O): the
  // closing handshake stays open for ws_close_grace_ms (1 s), longer than
  // the slow command needs. What was queued must not run in that window.
  ASSERT_TRUE(waitFor([&] { return execsOf(env.handler, "slow") == 1; }, 3000));
  EXPECT_TRUE(env.waitAudit("echo", "aborted"));
  ASSERT_TRUE(waitFor([&] { return env.handler.disconnectCount() == 1; }, 3000));
  EXPECT_EQ(execsOf(env.handler, "echo"), 0u);
}

TEST(ReviewCommands, QueuedCommandsOfAnEndedSessionAreNotExecuted) {
  ServerEnv env;
  env.config.local_role = Role::None;
  env.addUser("op1", "operator-pw", Role::Operator);
  ASSERT_TRUE(env.start().ok);  // ws_session_check_ms 5 s: the periodic check plays no part here
  const std::string cookie = loginCookie(env.port, "op1", "operator-pw");
  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts(cookie)));
  ASSERT_TRUE(c.sendJson({{"id", 1}, {"cmd", "slow"}, {"args", {{"ms", 400}}}}));
  ASSERT_TRUE(c.sendJson({{"id", 2}, {"cmd", "echo"}}));
  std::this_thread::sleep_for(Ms(150));
  // the session ends while "echo" waits (no WebSocket is closed by this call)
  EXPECT_EQ(env.sessions->revokeUser("op1").size(), 1u);
  ASSERT_TRUE(c.waitClosed(3000));
  EXPECT_EQ(c.closeText(), "session_expired");
  EXPECT_TRUE(env.waitAudit("echo", "aborted"));
  EXPECT_EQ(execsOf(env.handler, "echo"), 0u);
  // an urgent command of that connection would still have been carried out: see test_ws.cpp
}

// ---- hostile HTTP shapes --------------------------------------------------------------------------

TEST(ReviewHttp, ConflictingFramingAndRepeatedHeadersAreRefused) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  const std::string host = "Host: " + env.host() + "\r\n";
  const std::string post = "POST /api/stop HTTP/1.1\r\n" + host + "Content-Type: application/json\r\n";
  const std::string smuggled = "GET /api/version HTTP/1.1\r\n" + host + "\r\n";

  // Content-Length together with Transfer-Encoding: never two requests out of one
  {
    const std::string reply =
        rawExchange(env.port, post + "Content-Length: 4\r\nTransfer-Encoding: chunked\r\n\r\n0\r\n\r\n" + smuggled);
    EXPECT_EQ(countOf(reply, "HTTP/1.1 400"), 1u) << reply;
    EXPECT_EQ(countOf(reply, "HTTP/1.1 "), 1u) << reply;
  }
  // two different Content-Length values
  {
    const std::string reply = rawExchange(env.port, post + "Content-Length: 2\r\nContent-Length: 40\r\n\r\n{}" + smuggled);
    EXPECT_EQ(countOf(reply, "HTTP/1.1 400"), 1u) << reply;
    EXPECT_EQ(countOf(reply, "HTTP/1.1 "), 1u) << reply;
  }
  // a chunked body over the limit (max_body_bytes 4096)
  {
    std::string body;
    for (int i = 0; i < 6; ++i) body += "400\r\n" + std::string(1024, 'x') + "\r\n";
    const std::string reply = rawExchange(env.port, post + "Transfer-Encoding: chunked\r\n\r\n" + body + "0\r\n\r\n");
    EXPECT_EQ(countOf(reply, "HTTP/1.1 413"), 1u) << reply.substr(0, 200);
  }
  // a bare LF / a control character / a blank before the colon in the header block
  for (const std::string& bad : {std::string("GET /api/version HTTP/1.1\n") + host + "\r\n",
                                 "GET /api/version HTTP/1.1\r\n" + host + "X-A: a\x01" "b\r\n\r\n",
                                 "GET /api/version HTTP/1.1\r\n" + host + "X-A : a\r\n\r\n"}) {
    const std::string reply = rawExchange(env.port, bad);
    EXPECT_EQ(countOf(reply, "HTTP/1.1 200"), 0u) << reply;
  }
  // an absolute-form target and an encoded traversal are not files
  for (const char* target : {"http://evil.example/index.html", "/%2e%2e/secret.txt", "/..%2fsecret.txt",
                                    "/out_link.txt", "//etc/passwd", "/vendor/%2e%2e/%2e%2e/secret.txt",
                                    "/robot/meshes/%2e%2e/secret.txt", "/robot/meshes/..%5csecret.txt",
                                    "/index.html%00.js", "/js/mock/mock.js", "/JS/../js/mock/mock.js"}) {
    const std::string reply =
        rawExchange(env.port, std::string("GET ") + target + " HTTP/1.1\r\n" + host + "Connection: close\r\n\r\n");
    EXPECT_EQ(countOf(reply, "HTTP/1.1 200"), 0u) << target;
    EXPECT_EQ(reply.find("SECRET"), std::string::npos) << target;
  }
  // no error reply names a path of the file system
  const std::string reply = rawExchange(env.port, "GET /nope/../x HTTP/1.1\r\n" + host + "Connection: close\r\n\r\n");
  EXPECT_EQ(reply.find(env.dir.path()), std::string::npos) << reply;
  // loopback names that are not this server: rebinding and friends
  for (const std::string& h : {"evil.example:" + std::to_string(env.port), "localhost.evil.example:" + std::to_string(env.port),
                               "127.0.0.1.evil.example:" + std::to_string(env.port), std::string("127.0.0.1"),
                               "127.0.0.2:" + std::to_string(env.port), "[::1]:" + std::to_string(env.port),
                               "2130706433:" + std::to_string(env.port), "0x7f.1:" + std::to_string(env.port),
                               "localhost:" + std::to_string(env.port) + "@evil.example"}) {
    const std::string r2 = rawExchange(env.port, "GET /api/session HTTP/1.1\r\nHost: " + h + "\r\nConnection: close\r\n\r\n");
    EXPECT_EQ(countOf(r2, "HTTP/1.1 200"), 0u) << h;
  }
}

TEST(ReviewHttp, CookieIsDeadAfterLogoutAndForgedIdentitiesGetNothing) {
  ServerEnv env;
  env.config.local_role = Role::None;
  env.addUser("op1", "operator-pw", Role::Operator);
  ASSERT_TRUE(env.start().ok);
  const HttpResult login = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})");
  ASSERT_EQ(login.status, 200);
  const std::string set_cookie = login.header("set-cookie");
  EXPECT_NE(set_cookie.find("HttpOnly"), std::string::npos);
  EXPECT_NE(set_cookie.find("SameSite=Strict"), std::string::npos);
  EXPECT_NE(set_cookie.find("Path=/"), std::string::npos);
  EXPECT_EQ(login.body.find(cookieOf(login).substr(cookieOf(login).find('=') + 1)), std::string::npos)
      << "the token is in the cookie only";
  const std::string cookie = cookieOf(login);

  // fixation: a token chosen by the client is never adopted by a login
  const HttpResult fixed = httpPost(env.port, "/api/login", R"({"user":"op1","password":"operator-pw"})",
                                    {{"Cookie", "rmc_session=attacker-chosen-token"}});
  ASSERT_EQ(fixed.status, 200);
  EXPECT_EQ(cookieOf(fixed).find("attacker-chosen-token"), std::string::npos);
  EXPECT_NE(cookieOf(fixed), cookie);
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", "rmc_session=attacker-chosen-token"}}).status, 401);

  // logout: the cookie is revoked on the server, not only cleared in the browser
  ASSERT_EQ(httpPost(env.port, "/api/logout", "{}", {{"Cookie", cookie}}).status, 200);
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", cookie}}).status, 401);
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {{"Cookie", cookie}}).status, 401);
  WsClient ws;
  int status = 0;
  EXPECT_FALSE(ws.connect(env.port, opts(cookie), &status));
  EXPECT_EQ(status, 401);
  EXPECT_EQ(execsOf(env.handler, "stop"), 0u);

  // a cross-site POST (browser: Origin of the other site) with a valid cookie
  const std::string cookie2 = cookieOf(fixed);
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {{"Cookie", cookie2}, {"Origin", "http://evil.example"}}).status, 403);
  EXPECT_EQ(httpPost(env.port, "/api/logout", "{}", {{"Cookie", cookie2}, {"Origin", "null"}}).status, 403);
  // ... and a form post (no JSON content type) is not accepted either
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}", {{"Cookie", cookie2}, {"Content-Type", "text/plain"}}).status, 415);
  EXPECT_EQ(httpGet(env.port, "/robot/urdf", {{"Cookie", cookie2}}).status, 200);  // still logged in
}

// ---- hostile WebSocket shapes ---------------------------------------------------------------------

TEST(ReviewWs, FragmentsControlFramesAndUnmaskedFrames) {
  ServerEnv env;
  env.config.max_ws_message_bytes = 1024;
  ASSERT_TRUE(env.start().ok);

  {  // a message in three fragments with a ping in between is one command
    RawWs ws(env.port);
    ASSERT_TRUE(ws.upgraded()) << ws.handshake;
    const std::string text = R"({"id":7,"cmd":"echo","args":{"a":1}})";
    ws.socket.send(wsFrame(0x01, text.substr(0, 5)));      // text, FIN clear
    ws.socket.send(wsFrame(0x89, "hi"));                   // ping
    ws.socket.send(wsFrame(0x00, text.substr(5, 10)));     // continuation
    ws.socket.send(wsFrame(0x80, text.substr(15)));        // continuation, FIN
    bool closed = false;
    const std::string reply = ws.socket.recvAll(400, &closed);
    EXPECT_FALSE(closed);
    EXPECT_NE(reply.find("\"id\":7"), std::string::npos);
    EXPECT_NE(reply.find(std::string("\x8a\x02hi", 4)), std::string::npos) << "pong with the ping's payload";
  }
  {  // fragments without end: cut off at max_ws_message_bytes, nothing executed
    RawWs ws(env.port);
    ASSERT_TRUE(ws.upgraded());
    ws.socket.send(wsFrame(0x01, std::string(100, 'a')));
    bool sent = true;
    for (int i = 0; i < 30 && sent; ++i) sent = ws.socket.send(wsFrame(0x00, std::string(100, 'a')));
    bool closed = false;
    (void)ws.socket.recvAll(2000, &closed);
    EXPECT_TRUE(closed);
    EXPECT_TRUE(env.waitAudit("ws.close", "frame_too_large"));
  }
  {  // an unmasked client frame is a protocol error
    RawWs ws(env.port);
    ASSERT_TRUE(ws.upgraded());
    ws.socket.send(wsFrame(0x81, R"({"id":1,"cmd":"echo"})", false));
    bool closed = false;
    const std::string reply = ws.socket.recvAll(2000, &closed);
    EXPECT_TRUE(closed);
    EXPECT_EQ(reply.find("\"id\":1"), std::string::npos);
  }
  {  // a fragmented control frame, a reserved opcode, a reserved bit
    for (const std::string& bad : {wsFrame(0x09, "x"), wsFrame(0x83, "x"), wsFrame(0xC1, "{}")}) {
      RawWs ws(env.port);
      ASSERT_TRUE(ws.upgraded());
      ws.socket.send(bad);
      bool closed = false;
      (void)ws.socket.recvAll(2000, &closed);
      EXPECT_TRUE(closed);
    }
  }
  {  // a flood of pings neither kills the server nor counts as commands
    RawWs ws(env.port);
    ASSERT_TRUE(ws.upgraded());
    std::string burst;
    for (int i = 0; i < 2000; ++i) burst += wsFrame(0x89, "p");
    ws.socket.send(burst);
    ws.socket.send(wsFrame(0x81, R"({"id":9,"cmd":"echo"})"));
    bool closed = false;
    const std::string reply = ws.socket.recvAll(1500, &closed);
    EXPECT_NE(reply.find("\"id\":9"), std::string::npos);
  }
  EXPECT_EQ(execsOf(env.handler, "echo"), 2u);
  ASSERT_TRUE(waitFor([&] { return env.server->hub().clientCount() == 0; }, 3000));
  EXPECT_EQ(env.handler.connectCount(), env.handler.disconnectCount());
  // the server is still healthy
  EXPECT_EQ(httpGet(env.port, "/api/version").status, 200);
}

// ---- close during write, many connections ----------------------------------------------------------

TEST(ReviewWs, ClientsVanishingUnderBroadcastLoad) {
  ServerEnv env;
  env.config.hub.max_clients = 16;
  env.config.cmd_rate_per_s = 0;  // no command rate limit in this test
  ASSERT_TRUE(env.start().ok);
  std::atomic<bool> run{true};
  std::thread broadcaster([&] {
    const auto big = std::make_shared<const std::string>("{\"type\":\"event\",\"pad\":\"" + std::string(20000, 'x') + "\"}");
    while (run.load()) {
      env.server->broadcaster().broadcastState(big);
      env.server->broadcaster().broadcast(big);
      std::this_thread::sleep_for(Ms(1));
    }
  });
  for (int round = 0; round < 25; ++round) {
    std::vector<std::unique_ptr<WsClient>> clients;
    for (int i = 0; i < 6; ++i) {
      auto c = std::make_unique<WsClient>();
      WsClient::Options o = opts();
      o.rcvbuf = 4096;
      if (c->connect(env.port, o)) {
        (void)c->sendJson({{"id", i}, {"cmd", i % 2 ? "echo" : "stop"}});
        clients.push_back(std::move(c));
      }
    }
    // drop them mid-write, in different ways
    for (size_t i = 0; i < clients.size(); ++i) {
      if (i % 3 == 0) clients[i]->closeNow();
      if (i % 3 == 1) (void)clients[i]->read(5);
    }
    if (round % 5 == 0) {
      for (const ClientInfo& info : env.server->hub().clients()) env.server->hub().disconnect(info.conn_id, "kicked");
    }
    clients.clear();
  }
  run.store(false);
  broadcaster.join();
  ASSERT_TRUE(waitFor([&] { return env.server->hub().clientCount() == 0; }, 5000));
  ASSERT_TRUE(waitFor([&] { return env.handler.connectCount() == env.handler.disconnectCount(); }, 3000));
  EXPECT_EQ(httpGet(env.port, "/api/version").status, 200);
  env.server->stop();
  EXPECT_EQ(env.handler.connectCount(), env.handler.disconnectCount());
}

// ---- a STOP that reached the server is never dropped -------------------------------------------

TEST(ReviewUrgent, StopOverTheRateLimitIsStillCarriedOut) {
  ServerEnv env;
  env.config.cmd_rate_per_s = 0.5;  // practically no refill during the test
  env.config.cmd_burst = 2;
  ASSERT_TRUE(env.start().ok);
  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts()));
  ASSERT_TRUE(c.command(1, "echo"));
  ASSERT_TRUE(c.command(2, "echo"));
  // the bucket is empty: this frame closes the socket (rate_limited) ...
  ASSERT_TRUE(c.sendJson({{"id", 3}, {"cmd", "stop"}}));
  ASSERT_TRUE(c.waitClosed(3000));
  EXPECT_EQ(c.closeText(), "rate_limited");
  // ... but the STOP in it was executed (and audited) all the same
  EXPECT_TRUE(waitFor([&] { return execsOf(env.handler, "stop") == 1; }, 3000));
  EXPECT_TRUE(env.waitAudit("stop"));
  // an ordinary command over the limit is not
  WsClient d;
  ASSERT_TRUE(d.connect(env.port, opts()));
  ASSERT_TRUE(d.command(1, "echo"));
  ASSERT_TRUE(d.command(2, "echo"));
  ASSERT_TRUE(d.sendJson({{"id", 3}, {"cmd", "echo"}, {"args", {{"third", true}}}}));
  ASSERT_TRUE(d.waitClosed(3000));
  std::this_thread::sleep_for(Ms(100));
  EXPECT_EQ(execsOf(env.handler, "echo"), 4u);
}

// (A frame that arrives AFTER the server sent its close frame is discarded
// by Beast itself - the read is suspended and the close operation drains the
// socket. That window is one round trip; see OPEN_ISSUES "server review 2".)

// ---- connection limits of remote peers -------------------------------------------------------------

namespace {

/// A non-loopback IPv4 address of this machine, or "".
std::string lanAddress() {
  ifaddrs* list = nullptr;
  if (::getifaddrs(&list) != 0) return "";
  std::string out;
  for (const ifaddrs* a = list; a != nullptr && out.empty(); a = a->ifa_next) {
    if (a->ifa_addr == nullptr || a->ifa_addr->sa_family != AF_INET || (a->ifa_flags & IFF_UP) == 0 ||
        (a->ifa_flags & IFF_LOOPBACK) != 0)
      continue;
    char text[INET_ADDRSTRLEN];
    const auto* in = reinterpret_cast<const sockaddr_in*>(a->ifa_addr);
    if (::inet_ntop(AF_INET, &in->sin_addr, text, sizeof text) != nullptr) out = text;
  }
  ::freeifaddrs(list);
  return out;
}

/// A TCP connection to `ip`:`port` that sends one GET /api/version and
/// tells whether the server answered or closed it at once.
struct RemoteConn {
  int fd{-1};
  RemoteConn(const std::string& ip, uint16_t port) {
    fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    ::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0) {
      ::close(fd);
      fd = -1;
    }
  }
  ~RemoteConn() {
    if (fd >= 0) ::close(fd);
  }
  RemoteConn(const RemoteConn&) = delete;
  RemoteConn& operator=(const RemoteConn&) = delete;
  /// true: a 200 came back on this (kept-alive) connection.
  bool served(const std::string& host) {
    if (fd < 0) return false;
    const std::string req = "GET /api/version HTTP/1.1\r\nHost: " + host + "\r\n\r\n";
    if (::send(fd, req.data(), req.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(req.size())) return false;
    timeval tv{};
    tv.tv_sec = 2;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    char buf[4096];
    const ssize_t n = ::recv(fd, buf, sizeof buf, 0);
    return n > 0 && std::string(buf, static_cast<size_t>(n)).find("HTTP/1.1 200") != std::string::npos;
  }
};

}  // namespace

TEST(ReviewLimits, PerAddressAndRemoteConnectionLimits) {
  const std::string ip = lanAddress();
  if (ip.empty()) GTEST_SKIP() << "no non-loopback IPv4 address on this machine";
  {
    ServerEnv env;
    env.config.bind_address = ip;  // listens on that address only, for the length of the test
    env.config.allow_insecure_remote = true;
    env.config.local_role = Role::None;
    env.config.max_http_connections = 16;
    env.config.reserved_loopback_connections = 2;
    env.config.max_connections_per_ip = 3;
    env.addUser("eng1", "engineer-pw", Role::Engineer);
    ASSERT_TRUE(env.start().ok);
    const std::string host = ip + ":" + std::to_string(env.port);
    std::vector<std::unique_ptr<RemoteConn>> conns;
    for (int i = 0; i < 3; ++i) {
      conns.push_back(std::make_unique<RemoteConn>(ip, env.port));
      EXPECT_TRUE(conns.back()->served(host)) << "connection " << i;
    }
    RemoteConn fourth(ip, env.port);
    EXPECT_FALSE(fourth.served(host)) << "the 4th connection of one address is closed at once";
    // a slot comes free when a connection closes
    conns.pop_back();
    bool again = false;
    for (int attempt = 0; attempt < 20 && !again; ++attempt) {
      RemoteConn next(ip, env.port);
      again = next.served(host);
      if (!again) std::this_thread::sleep_for(Ms(50));
    }
    EXPECT_TRUE(again);
  }
  {
    ServerEnv env;
    env.config.bind_address = ip;
    env.config.allow_insecure_remote = true;
    env.config.local_role = Role::None;
    env.config.max_http_connections = 4;
    env.config.reserved_loopback_connections = 2;  // remote peers get 2 of the 4
    env.config.max_connections_per_ip = 10;
    env.addUser("eng1", "engineer-pw", Role::Engineer);
    ASSERT_TRUE(env.start().ok);
    const std::string host = ip + ":" + std::to_string(env.port);
    RemoteConn a(ip, env.port), b(ip, env.port), c(ip, env.port);
    EXPECT_TRUE(a.served(host));
    EXPECT_TRUE(b.served(host));
    EXPECT_FALSE(c.served(host)) << "the slots reserved for loopback peers are not given to a remote one";
  }
}

// ---- a protected directory inside the web root -------------------------------------------------------

TEST(ReviewHttp, MountInsideTheWebRootIsNotServedAsAUiFile) {
  ServerEnv env;
  env.config.local_role = Role::None;
  const std::string priv = env.config.web_root + "/private";
  makeDir(priv);
  writeFile(priv + "/x.txt", "PRIVATE\n");
  writeFile(env.config.web_root + "/urdf.xml", "<robot name=\"inside\"/>\n");
  env.config.mounts.push_back({"/private/", priv, Role::Engineer, false});
  env.config.file_routes.push_back({"/robot/inside", env.config.web_root + "/urdf.xml", "", Role::Viewer});
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  ASSERT_TRUE(env.start().ok);
  // the canonical URLs ask for a login
  EXPECT_EQ(httpGet(env.port, "/private/x.txt").status, 401);
  EXPECT_EQ(httpGet(env.port, "/robot/inside").status, 401);
  // other spellings of the same files reach the UI branch: not served there
  for (const char* target : {"/%70rivate/x.txt", "/private%2Fx.txt", "/urdf.xml", "/%75rdf.xml"}) {
    const HttpResult r = httpGet(env.port, target);
    EXPECT_EQ(r.status, 404) << target;
    EXPECT_EQ(r.body.find("PRIVATE"), std::string::npos) << target;
    EXPECT_EQ(r.body.find("inside"), std::string::npos) << target;
  }
  // with a login the canonical URL works
  const std::string cookie = loginCookie(env.port, "eng1", "engineer-pw");
  EXPECT_EQ(httpGet(env.port, "/private/x.txt", {{"Cookie", cookie}}).status, 200);
  EXPECT_EQ(httpGet(env.port, "/index.html").status, 200);  // the UI itself is untouched
}
