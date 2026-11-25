// WebSocket side of the real server: upgrade checks, identity, command round
// trip, frame limits, rate limit, urgent lane, broadcast, slow consumers,
// slot limits, session expiry, logout, kick, shutdown.
#include "server_test_util.hpp"

using namespace rmc::server;
using namespace rmc::server::test;

namespace {

WsClient::Options opts(const std::string& cookie = "") {
  WsClient::Options o;
  o.cookie = cookie;
  return o;
}

std::string loginCookie(uint16_t port, const std::string& user, const std::string& pw, const Headers& extra = {}) {
  const HttpResult r = httpPost(port, "/api/login", json{{"user", user}, {"password", pw}}.dump(), extra);
  EXPECT_EQ(r.status, 200) << r.body;
  return cookieOf(r);
}

}  // namespace

TEST(WsUpgrade, ChecksAndIdentity) {
  ServerEnv env;
  env.config.local_role = Role::None;
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  ASSERT_TRUE(env.start().ok);

  int status = 0;
  {  // no session, local_role none
    WsClient c;
    EXPECT_FALSE(c.connect(env.port, opts(), &status));
    EXPECT_EQ(status, 401);
  }
  const std::string cookie = loginCookie(env.port, "eng1", "engineer-pw");
  {  // wrong Origin
    WsClient c;
    WsClient::Options o = opts(cookie);
    o.origin = "http://evil.example:" + std::to_string(env.port);
    EXPECT_FALSE(c.connect(env.port, o, &status));
    EXPECT_EQ(status, 403);
  }
  {  // missing Origin from a "remote" (proxied) client
    WsClient c;
    WsClient::Options o = opts(cookie);
    o.origin = "-";
    o.extra = {{"X-Forwarded-For", "10.1.1.1"}};
    EXPECT_FALSE(c.connect(env.port, o, &status));
    EXPECT_EQ(status, 403);
  }
  {  // wrong Host (DNS rebinding: Host and Origin agree, both hostile)
    WsClient c;
    WsClient::Options o = opts(cookie);
    o.host = "evil.example:" + std::to_string(env.port);
    o.origin = "http://evil.example:" + std::to_string(env.port);
    EXPECT_FALSE(c.connect(env.port, o, &status));
    EXPECT_EQ(status, 421);
  }
  EXPECT_TRUE(env.waitAudit("ws.connect", "unauthenticated"));
  EXPECT_TRUE(env.waitAudit("ws.connect", "forbidden"));
  EXPECT_EQ(env.handler.connectCount(), 0u);

  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts(cookie), &status));
  EXPECT_EQ(status, 101);
  EXPECT_EQ(c.response()[http::field::x_frame_options], "DENY");
  EXPECT_TRUE(c.response()[http::field::sec_websocket_extensions].empty());  // no permessage-deflate
  ASSERT_TRUE(waitFor([&] { return env.handler.connectCount() == 1; }, 2000));
  const ClientInfo info = env.handler.connects[0];
  EXPECT_EQ(info.user, "eng1");
  EXPECT_EQ(info.role, Role::Engineer);
  EXPECT_TRUE(info.loopback);  // decided from the TCP peer, whatever local_role is
  EXPECT_GT(info.conn_id, 0u);
  EXPECT_EQ(info.session_id.size(), 8u);
  EXPECT_EQ(info.remote_addr.rfind("127.0.0.1:", 0), 0u);
  c.closeNow();
  ASSERT_TRUE(waitFor([&] { return env.handler.disconnectCount() == 1; }, 3000));
  EXPECT_EQ(env.handler.disconnects[0].conn_id, info.conn_id);
}

TEST(WsCommands, RoundTripAndFrameLimits) {
  ServerEnv env;
  env.config.max_ws_message_bytes = 4096;
  ASSERT_TRUE(env.start().ok);
  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts()));
  ASSERT_TRUE(waitFor([&] { return env.handler.connectCount() == 1; }, 2000));
  EXPECT_EQ(env.handler.connects[0].user, "local");
  EXPECT_TRUE(env.handler.connects[0].loopback);

  auto r = c.command(17, "echo", {{"a", 1}, {"password", "pw-secret"}});
  ASSERT_TRUE(r);
  EXPECT_EQ((*r)["ok"], true);
  EXPECT_EQ((*r)["data"]["a"], 1);
  r = c.command("s-id", "fail");
  ASSERT_TRUE(r);
  EXPECT_EQ((*r)["ok"], false);
  EXPECT_EQ((*r)["error"]["code"], "bad_state");
  r = c.command(3, "throw");
  ASSERT_TRUE(r);
  EXPECT_EQ((*r)["error"]["code"], "internal");
  r = c.command(4, "quiet");
  ASSERT_TRUE(r);
  EXPECT_EQ((*r)["data"], json::object());
  ASSERT_TRUE(c.sendJson({{"id", 5}, {"cmd", "echo"}}));  // args absent = {}
  r = c.reply(5);
  ASSERT_TRUE(r);
  EXPECT_EQ((*r)["data"], json::object());

  auto badRequest = [&](const std::string& text, bool binary = false) -> json {
    EXPECT_TRUE(c.send(text, binary));
    for (int i = 0; i < 20; ++i) {
      auto f = c.read(2000);
      if (!f) return json();
      json j = json::parse(*f, nullptr, false);
      if (j.is_object() && j.value("type", "") == "reply") return j;
    }
    return json();
  };
  json j = badRequest("not json");
  EXPECT_EQ(j["error"]["code"], "bad_request");
  EXPECT_TRUE(j["id"].is_null());
  j = badRequest("[1,2]");
  EXPECT_EQ(j["error"]["code"], "bad_request");
  j = badRequest(R"({"id":9,"cmd":"echo","args":)" + std::string(20, '[') + std::string(20, ']') + "}");
  EXPECT_EQ(j["error"]["code"], "bad_request");
  EXPECT_EQ(j["id"], 9);
  EXPECT_NE(j["error"]["text"].get<std::string>().find("deeper"), std::string::npos);
  j = badRequest(R"({"id":10,"cmd":"Bad Cmd!\u0001","args":{}})");
  EXPECT_EQ(j["error"]["code"], "bad_request");
  EXPECT_EQ(j["error"]["text"].get<std::string>().find('\x01'), std::string::npos);
  j = badRequest(R"({"id":11,"cmd":"echo","args":[1]})");
  EXPECT_EQ(j["error"]["code"], "bad_request");
  j = badRequest(R"({"id":12,"cmd":"echo","extra":1})");
  EXPECT_EQ(j["error"]["code"], "bad_request");
  j = badRequest(R"({"id":")" + std::string(65, 'x') + R"(","cmd":"echo"})");
  EXPECT_EQ(j["error"]["code"], "bad_request");
  EXPECT_TRUE(j["id"].is_null());
  j = badRequest(R"({"id":13,"cmd":")" + std::string(65, 'a') + R"("})");
  EXPECT_EQ(j["error"]["code"], "bad_request");
  j = badRequest(R"({"id":14,"cmd":"echo"})", /*binary=*/true);
  EXPECT_EQ(j["error"]["code"], "bad_request");
  // a deep frame never reached the handler
  for (const auto& e : env.handler.execs()) EXPECT_TRUE(e.cmd == "echo" || e.cmd == "fail" || e.cmd == "throw" || e.cmd == "quiet");

  // audit: accepted + refused commands, no password, no args of a refused frame
  ASSERT_TRUE(env.waitAudit("echo"));
  const auto echo = env.auditOf("echo");
  EXPECT_EQ(echo[0]["args"]["password"], "***");
  EXPECT_EQ(echo[0]["user"], "local");
  EXPECT_EQ(echo[0]["conn"], env.handler.connects[0].conn_id);
  EXPECT_FALSE(env.auditOf("fail", "bad_state").empty());
  EXPECT_FALSE(env.auditOf("throw", "internal").empty());
  EXPECT_TRUE(env.auditOf("quiet").empty());  // ok && !audit
  EXPECT_FALSE(env.auditOf("<invalid>", "bad_request").empty());
  EXPECT_EQ(readFile(env.audit->currentFile()).find("pw-secret"), std::string::npos);

  // oversized frame: close 1009
  ASSERT_TRUE(c.send(R"({"id":1,"cmd":"echo","args":{"x":")" + std::string(5000, 'a') + "\"}}"));
  ASSERT_TRUE(c.waitClosed(3000));
  EXPECT_EQ(c.closeReason().code, websocket::close_code::too_big);
  EXPECT_TRUE(env.waitAudit("ws.close", "frame_too_large"));
  ASSERT_TRUE(waitFor([&] { return env.handler.disconnectCount() == 1; }, 3000));
}

TEST(WsCommands, RateLimitClosesTheSocket) {
  ServerEnv env;
  env.config.cmd_rate_per_s = 10;
  env.config.cmd_burst = 20;
  ASSERT_TRUE(env.start().ok);
  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts()));
  for (int i = 0; i < 40; ++i)
    if (!c.sendJson({{"id", i}, {"cmd", "quiet"}})) break;
  ASSERT_TRUE(c.waitClosed(3000));
  EXPECT_EQ(c.closeReason().code, websocket::close_code::policy_error);
  EXPECT_EQ(c.closeText(), "rate_limited");
  EXPECT_TRUE(env.waitAudit("ws.close", "rate_limited"));
}

TEST(WsCommands, UrgentStopOvertakesASlowCommand) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  WsClient c;
  ASSERT_TRUE(c.connect(env.port, opts()));
  WsClient other;
  ASSERT_TRUE(other.connect(env.port, opts()));

  ASSERT_TRUE(c.sendJson({{"id", 1}, {"cmd", "slow"}, {"args", {{"ms", 1500}}}}));
  ASSERT_TRUE(c.sendJson({{"id", 2}, {"cmd", "echo"}}));  // ordinary: waits behind the slow one
  std::this_thread::sleep_for(Ms(100));
  const double sent = nowS();
  ASSERT_TRUE(c.sendJson({{"id", 3}, {"cmd", "stop"}}));
  // the first reply on the wire is the STOP's
  std::vector<int> order;
  double stop_reply_s = 0;
  while (order.size() < 3) {
    auto f = c.read(4000);
    ASSERT_TRUE(f);
    const json j = json::parse(*f);
    if (j.value("type", "") != "reply") continue;
    order.push_back(j["id"].get<int>());
    if (j["id"] == 3) stop_reply_s = nowS();
  }
  EXPECT_EQ(order, (std::vector<int>{3, 1, 2}));
  const double latency = stop_reply_s - sent;
  std::printf("[ measure ] STOP reply while a 1.5 s command runs: %.1f ms\n", latency * 1000);
  EXPECT_LT(latency, 0.5);

  // other connections are not held up by the slow command either
  ASSERT_TRUE(c.sendJson({{"id", 4}, {"cmd", "slow"}, {"args", {{"ms", 1000}}}}));
  std::this_thread::sleep_for(Ms(50));
  const double t0 = nowS();
  auto r = other.command(1, "echo");
  ASSERT_TRUE(r);
  EXPECT_LT(nowS() - t0, 0.5);
  ASSERT_TRUE(c.reply(4, 3000));

  // urgent commands ran on another thread than the pool command, while it ran
  const auto execs = env.handler.execs();
  const FakeHandler::Exec* slow = nullptr;
  const FakeHandler::Exec* stop = nullptr;
  for (const auto& e : execs) {
    if (e.cmd == "slow" && !slow) slow = &e;
    if (e.cmd == "stop") stop = &e;
  }
  ASSERT_TRUE(slow && stop);
  EXPECT_LT(stop->start_s, slow->end_s);
  EXPECT_NE(stop->thread, slow->thread);
  EXPECT_FALSE(env.auditOf("stop").empty());
}

TEST(WsBroadcast, ManyClientsRolesSendToKick) {
  ServerEnv env;
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  env.config.hub.max_clients = 16;
  ASSERT_TRUE(env.start().ok);
  const std::string cookie = loginCookie(env.port, "eng1", "engineer-pw");
  std::vector<std::unique_ptr<WsClient>> clients;
  for (int i = 0; i < 10; ++i) {
    clients.push_back(std::make_unique<WsClient>());
    ASSERT_TRUE(clients.back()->connect(env.port, opts(i == 0 ? cookie : "")));
  }
  ASSERT_TRUE(waitFor([&] { return env.server->hub().clientCount() == 10; }, 3000));
  env.server->broadcaster().broadcast(std::make_shared<const std::string>(R"({"type":"event","n":1})"));
  for (auto& c : clients) {
    auto f = c->read(2000);
    ASSERT_TRUE(f);
    EXPECT_EQ(*f, R"({"type":"event","n":1})");
  }
  env.server->broadcaster().broadcastMinRole(Role::Engineer, std::make_shared<const std::string>("auth-event"));
  auto f = clients[0]->read(2000);
  ASSERT_TRUE(f);
  EXPECT_EQ(*f, "auth-event");
  EXPECT_FALSE(clients[1]->read(200));  // an operator ("local") does not get it

  // latest wins for state frames
  for (int i = 0; i < 100; ++i)
    env.server->broadcaster().broadcastState(std::make_shared<const std::string>("state " + std::to_string(i)));
  int states = 0;
  std::string last;
  while (auto s = clients[2]->read(300)) {
    ++states;
    last = *s;
  }
  EXPECT_EQ(last, "state 99");
  EXPECT_LE(states, 100);

  const auto list = env.server->broadcaster().clients();
  ASSERT_EQ(list.size(), 10u);
  uint64_t engineer_conn = 0;
  for (const auto& ci : list)
    if (ci.user == "eng1") engineer_conn = ci.conn_id;
  ASSERT_NE(engineer_conn, 0u);
  env.server->broadcaster().sendTo(engineer_conn, std::make_shared<const std::string>("just you"));
  do {
    f = clients[0]->read(2000);  // the state frames that were waiting come first
  } while (f && f->rfind("state ", 0) == 0);
  ASSERT_TRUE(f);
  EXPECT_EQ(*f, "just you");
  env.server->broadcaster().disconnect(engineer_conn, "kicked");
  ASSERT_TRUE(clients[0]->waitClosed(3000));
  EXPECT_EQ(clients[0]->closeText(), "kicked");
  EXPECT_EQ(clients[0]->closeReason().code, websocket::close_code::policy_error);
  ASSERT_TRUE(waitFor([&] { return env.server->hub().clientCount() == 9; }, 3000));
}

TEST(WsBroadcast, SlowReaderDoesNotDelayOthers) {
  ServerEnv env;
  env.config.hub.max_queue_bytes = 1u << 20;
  env.config.hub.max_queue_frames = 256;
  env.config.write_timeout_ms = 2000;
  ASSERT_TRUE(env.start().ok);

  WsClient slow;
  WsClient::Options so = opts();
  so.rcvbuf = 4096;
  ASSERT_TRUE(slow.connect(env.port, so));  // never reads

  constexpr int kFast = 3;
  constexpr int kFrames = 400;
  struct Stats {
    std::atomic<int> got{0};
    std::atomic<double> max_latency{0};
  };
  std::vector<std::unique_ptr<WsClient>> fast;
  for (int i = 0; i < kFast; ++i) {
    fast.push_back(std::make_unique<WsClient>());
    ASSERT_TRUE(fast.back()->connect(env.port, opts()));
  }
  ASSERT_TRUE(waitFor([&] { return env.server->hub().clientCount() == kFast + 1; }, 3000));
  std::vector<Stats> stats(kFast);
  std::vector<std::thread> readers;
  for (int i = 0; i < kFast; ++i) {
    readers.emplace_back([&, i] {
      while (stats[i].got < kFrames) {
        auto f = fast[i]->read(5000);
        if (!f) return;
        if (f->size() < 30 || f->compare(0, 4, "{\"t\"") != 0) continue;
        const double sent = json::parse(f->substr(0, f->find(',')) + "}")["t"].get<double>();
        const double lat = nowS() - sent;
        if (lat > stats[i].max_latency) stats[i].max_latency = lat;
        ++stats[i].got;
      }
    });
  }
  const std::string pad(16 * 1024, 'p');
  double max_call = 0;
  for (int i = 0; i < kFrames; ++i) {
    char head[64];
    std::snprintf(head, sizeof head, "{\"t\":%.6f,\"pad\":\"", nowS());
    const double c0 = nowS();
    env.server->broadcaster().broadcast(std::make_shared<const std::string>(std::string(head) + pad + "\"}"));
    env.server->broadcaster().broadcastState(std::make_shared<const std::string>("state"));
    max_call = std::max(max_call, nowS() - c0);
    std::this_thread::sleep_for(Ms(2));
  }
  for (auto& t : readers) t.join();
  double worst = 0;
  for (int i = 0; i < kFast; ++i) {
    EXPECT_EQ(stats[i].got.load(), kFrames) << "fast client " << i;
    worst = std::max(worst, stats[i].max_latency.load());
  }
  std::printf("[ measure ] %d x 16 KiB events to %d readers + 1 stalled reader: worst latency %.1f ms, "
              "longest broadcast call %.2f ms\n",
              kFrames, kFast, worst * 1000, max_call * 1000);
  EXPECT_LT(worst, 1.0);
  EXPECT_LT(max_call, 0.05);
  // the stalled reader was dropped (queue limit or write time-out)
  ASSERT_TRUE(waitFor([&] { return env.server->hub().clientCount() == kFast; }, 5000));
  EXPECT_TRUE(env.waitAudit("ws.close", "slow_consumer"));
}

TEST(WsSlots, LimitsLeaveRoomForThePanel) {
  ServerEnv env;
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  env.config.hub.max_clients = 4;
  env.config.hub.reserved_loopback = 1;
  env.config.hub.max_per_user = 2;
  ASSERT_TRUE(env.start().ok);
  // "remote" clients (proxy header + session): at most 3, at most 2 per account
  const Headers remote = {{"X-Forwarded-For", "10.0.0.5"}};
  const std::string cookie = loginCookie(env.port, "eng1", "engineer-pw", remote);
  WsClient::Options ro = opts(cookie);
  ro.extra = remote;
  std::vector<std::unique_ptr<WsClient>> held;
  int status = 0;
  for (int i = 0; i < 2; ++i) {
    held.push_back(std::make_unique<WsClient>());
    ASSERT_TRUE(held.back()->connect(env.port, ro, &status)) << i << " " << status;
  }
  WsClient third;
  EXPECT_FALSE(third.connect(env.port, ro, &status));
  EXPECT_EQ(status, 503);  // per account
  const std::string cookie2 = loginCookie(env.port, "eng1", "engineer-pw", remote);
  // a local client takes slot 3
  held.push_back(std::make_unique<WsClient>());
  ASSERT_TRUE(held.back()->connect(env.port, opts()));
  // remote limit reached (4 - 1 reserved)
  WsClient::Options ro2 = opts(cookie2);
  ro2.extra = remote;
  WsClient refused;
  EXPECT_FALSE(refused.connect(env.port, ro2, &status));
  EXPECT_EQ(status, 503);
  // the panel still gets the reserved slot
  held.push_back(std::make_unique<WsClient>());
  ASSERT_TRUE(held.back()->connect(env.port, opts()));
  WsClient full;
  EXPECT_FALSE(full.connect(env.port, opts(), &status));
  EXPECT_EQ(status, 503);
  EXPECT_TRUE(env.waitAudit("ws.connect", "busy"));
  // and STOP works without a slot
  EXPECT_EQ(httpPost(env.port, "/api/stop", "{}").status, 200);
}

TEST(WsSessions, ExpiryLogoutAccountChange) {
  ServerEnv env;
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  env.addUser("op1", "operator-pw", Role::Operator);
  env.config.ws_session_check_ms = 100;
  SessionConfig sc;
  sc.idle_s = 100;
  ASSERT_TRUE(env.start(sc).ok);

  {  // idle expiry: only audited commands count as activity
    const std::string cookie = loginCookie(env.port, "op1", "operator-pw");
    WsClient c;
    ASSERT_TRUE(c.connect(env.port, opts(cookie)));
    env.sessions->advanceClock(60);
    ASSERT_TRUE(c.command(1, "echo"));  // audited: refreshes
    env.sessions->advanceClock(60);
    ASSERT_TRUE(c.command(2, "quiet"));  // not audited: does not
    EXPECT_FALSE(c.closed());
    env.sessions->advanceClock(45);
    ASSERT_TRUE(c.waitClosed(3000));
    EXPECT_EQ(c.closeText(), "session_expired");
    ASSERT_TRUE(waitFor(
        [&] {
          for (const auto& e : env.handler.authEvents())
            if (e.kind == AuthEvent::Kind::SessionExpired && e.user == "op1") return true;
          return false;
        },
        2000));
    EXPECT_TRUE(env.waitAudit("ws.close", "session_expired"));
  }
  {  // logout closes the session's sockets
    const std::string cookie = loginCookie(env.port, "eng1", "engineer-pw");
    WsClient c;
    ASSERT_TRUE(c.connect(env.port, opts(cookie)));
    ASSERT_EQ(httpPost(env.port, "/api/logout", "{}", {{"Cookie", cookie}}).status, 200);
    ASSERT_TRUE(c.waitClosed(3000));
    EXPECT_EQ(c.closeText(), "logged_out");
  }
  {  // the account is changed with the tool while connected
    const std::string cookie = loginCookie(env.port, "op1", "operator-pw");
    WsClient c;
    ASSERT_TRUE(c.connect(env.port, opts(cookie)));
    UserDb tool(env.users->path());
    ASSERT_TRUE(tool.load().ok);
    ASSERT_TRUE(tool.setRole("op1", Role::Viewer).ok);
    ASSERT_TRUE(c.waitClosed(3000));
    EXPECT_EQ(c.closeText(), "account_changed");
  }
}

TEST(WsShutdown, StopClosesWithGoingAwayAndReportsDisconnects) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  WsClient a, b;
  ASSERT_TRUE(a.connect(env.port, opts()));
  ASSERT_TRUE(b.connect(env.port, opts()));
  ASSERT_TRUE(waitFor([&] { return env.handler.connectCount() == 2; }, 2000));
  ASSERT_TRUE(a.sendJson({{"id", 1}, {"cmd", "slow"}, {"args", {{"ms", 300}}}}));
  std::this_thread::sleep_for(Ms(50));
  std::thread stopper([&] { env.server->stop(); });
  const bool closed_a = a.waitClosed(4000);
  const bool closed_b = b.waitClosed(4000);
  stopper.join();
  EXPECT_TRUE(closed_a);
  EXPECT_TRUE(closed_b);
  EXPECT_EQ(b.closeReason().code, websocket::close_code::going_away);
  EXPECT_EQ(env.handler.disconnectCount(), 2u);
  EXPECT_FALSE(env.server->running());
  EXPECT_FALSE(env.server->postUrgent([] {}));
}

TEST(WsUrgent, PostUrgentRunsOnTheLane) {
  ServerEnv env;
  ASSERT_TRUE(env.start().ok);
  std::atomic<bool> ran{false};
  ASSERT_TRUE(env.server->postUrgent([&] { ran = true; }));
  ASSERT_TRUE(env.server->postUrgent([] { throw std::runtime_error("reported, not fatal"); }));
  EXPECT_TRUE(waitFor([&] { return ran.load(); }, 2000));
}
