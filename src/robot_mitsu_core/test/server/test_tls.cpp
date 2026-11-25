// TLS: a self-signed certificate is generated at test time (OpenSSL API),
// the server is started with it, and HTTPS / WSS are exercised.
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/x509.h>

#include "server_test_util.hpp"

using namespace rmc::server;
using namespace rmc::server::test;

namespace {

/// EC P-256 key + self-signed certificate (CN and SAN 127.0.0.1) as PEM files.
bool makeSelfSigned(const std::string& cert_path, const std::string& key_path) {
  EVP_PKEY* key = EVP_EC_gen("P-256");
  if (key == nullptr) return false;
  X509* cert = X509_new();
  bool ok = cert != nullptr;
  if (ok) {
    X509_set_version(cert, 2);
    ASN1_INTEGER_set(X509_get_serialNumber(cert), 1);
    X509_gmtime_adj(X509_getm_notBefore(cert), -60);
    X509_gmtime_adj(X509_getm_notAfter(cert), 3600);
    X509_set_pubkey(cert, key);
    X509_NAME* name = X509_get_subject_name(cert);
    X509_NAME_add_entry_by_txt(name, "CN", MBSTRING_ASC, reinterpret_cast<const unsigned char*>("127.0.0.1"), -1, -1, 0);
    X509_set_issuer_name(cert, name);
    ok = X509_sign(cert, key, EVP_sha256()) > 0;
  }
  if (ok) {
    FILE* f = std::fopen(cert_path.c_str(), "w");
    ok = f != nullptr && PEM_write_X509(f, cert) == 1;
    if (f) std::fclose(f);
  }
  if (ok) {
    FILE* f = std::fopen(key_path.c_str(), "w");
    ok = f != nullptr && PEM_write_PrivateKey(f, key, nullptr, nullptr, 0, nullptr, nullptr) == 1;
    if (f) std::fclose(f);
  }
  X509_free(cert);
  EVP_PKEY_free(key);
  return ok;
}

using TlsStream = beast::ssl_stream<beast::tcp_stream>;

/// One HTTPS request; `version` receives the negotiated protocol.
HttpResult httpsRequest(net::ssl::context& ctx, uint16_t port, http::verb method, const std::string& target,
                        const Headers& headers = {}, const std::string& body = "", std::string* version = nullptr) {
  net::io_context ioc;
  TlsStream stream(ioc, ctx);
  HttpResult result;
  bool ready = false;
  beast::get_lowest_layer(stream).expires_after(Ms(5000));
  beast::get_lowest_layer(stream).async_connect(
      tcp::endpoint(net::ip::make_address("127.0.0.1"), port), [&](beast::error_code ec) {
        if (ec) {
          result.error = "connect: " + ec.message();
          return;
        }
        stream.async_handshake(net::ssl::stream_base::client, [&](beast::error_code hec) {
          if (hec) {
            result.error = "handshake: " + hec.message();
            return;
          }
          ready = true;
        });
      });
  ioc.run();
  if (!ready) return result;
  if (version) *version = SSL_get_version(stream.native_handle());
  auto req = makeRequest(method, target, "127.0.0.1:" + std::to_string(port), headers, body);
  return exchange(ioc, stream, req, 5000);
}

struct TlsEnv : ServerEnv {
  TlsEnv() {
    ok = makeSelfSigned(dir / "cert.pem", dir / "key.pem");
    config.tls.enabled = true;
    config.tls.cert_file = dir / "cert.pem";
    config.tls.key_file = dir / "key.pem";
  }
  bool ok{false};
};

}  // namespace

TEST(Tls, HttpsLoginAndWss) {
  TlsEnv env;
  ASSERT_TRUE(env.ok);
  env.addUser("eng1", "engineer-pw", Role::Engineer);
  const ServerStatus st = env.start();
  ASSERT_TRUE(st.ok) << st.text;

  net::ssl::context client(net::ssl::context::tls_client);
  client.load_verify_file(env.dir / "cert.pem");
  client.set_verify_mode(net::ssl::verify_peer);

  std::string version;
  HttpResult r = httpsRequest(client, env.port, http::verb::get, "/api/version", {}, "", &version);
  ASSERT_TRUE(r.ok) << r.error;
  EXPECT_EQ(r.bodyJson()["tls"], true);
  // (final round, SEC-5) every response over TLS carries HSTS
  EXPECT_EQ(r.header("strict-transport-security"), "max-age=31536000");
  EXPECT_EQ(httpsRequest(client, env.port, http::verb::get, "/").header("strict-transport-security"), "max-age=31536000");
  EXPECT_EQ(httpsRequest(client, env.port, http::verb::get, "/no/such/file").header("strict-transport-security"),
            "max-age=31536000");
  std::printf("[ measure ] negotiated %s\n", version.c_str());
  EXPECT_TRUE(version == "TLSv1.2" || version == "TLSv1.3") << version;

  const std::string origin = "https://127.0.0.1:" + std::to_string(env.port);
  r = httpsRequest(client, env.port, http::verb::post, "/api/login",
                   {{"Content-Type", "application/json"}, {"Origin", origin}},
                   R"({"user":"eng1","password":"engineer-pw"})");
  ASSERT_EQ(r.status, 200) << r.body;
  EXPECT_EQ(r.header("strict-transport-security"), "max-age=31536000");
  const std::string sc = r.header("set-cookie");
  EXPECT_EQ(sc.rfind("__Host-rmc_session=", 0), 0u) << sc;
  EXPECT_NE(sc.find("; Secure"), std::string::npos);
  EXPECT_NE(sc.find("; Path=/"), std::string::npos);
  EXPECT_EQ(sc.find("Domain"), std::string::npos);
  const std::string cookie = sc.substr(0, sc.find(';'));
  // an http:// Origin is not the origin of a TLS server
  r = httpsRequest(client, env.port, http::verb::post, "/api/stop",
                   {{"Content-Type", "application/json"}, {"Origin", "http://127.0.0.1:" + std::to_string(env.port)},
                    {"Cookie", cookie}},
                   "{}");
  EXPECT_EQ(r.status, 403);

  WssClient ws(client);
  WssClient::Options o;
  o.cookie = cookie;
  int status = 0;
  ASSERT_TRUE(ws.connect(env.port, o, &status)) << status;
  auto reply = ws.command(1, "echo", {{"over", "tls"}});
  ASSERT_TRUE(reply);
  EXPECT_EQ((*reply)["data"]["over"], "tls");
  env.server->broadcaster().broadcast(std::make_shared<const std::string>("hello tls"));
  auto f = ws.read(2000);
  ASSERT_TRUE(f);
  EXPECT_EQ(*f, "hello tls");
}

TEST(Tls, OldProtocolsAndPlainTextAreRefused) {
  TlsEnv env;
  ASSERT_TRUE(env.ok);
  ASSERT_TRUE(env.start().ok);
  {
    net::ssl::context old(net::ssl::context::tls_client);
    SSL_CTX_set_security_level(old.native_handle(), 0);  // let the CLIENT offer TLS 1.1
    SSL_CTX_set_min_proto_version(old.native_handle(), TLS1_VERSION);
    SSL_CTX_set_max_proto_version(old.native_handle(), TLS1_1_VERSION);
    SSL_CTX_set_cipher_list(old.native_handle(), "ALL:@SECLEVEL=0");
    old.set_verify_mode(net::ssl::verify_none);
    const HttpResult r = httpsRequest(old, env.port, http::verb::get, "/api/version");
    EXPECT_FALSE(r.ok);
    EXPECT_NE(r.error.find("handshake"), std::string::npos) << r.error;
  }
  {  // plain HTTP on the TLS port gets no HTTP answer
    RawSocket raw(env.port);
    raw.send("GET /api/version HTTP/1.1\r\nHost: " + env.host() + "\r\n\r\n");
    bool closed = false;
    const std::string got = raw.recvAll(3000, &closed);
    EXPECT_EQ(got.find("HTTP/1.1 200"), std::string::npos);
  }
  {  // a client that never completes the handshake is dropped
    TlsEnv slow;
    slow.config.tls_handshake_timeout_ms = 300;
    ASSERT_TRUE(slow.start().ok);
    RawSocket raw(slow.port);
    const double t0 = nowS();
    bool closed = false;
    raw.recvAll(3000, &closed);
    EXPECT_TRUE(closed);
    EXPECT_LT(nowS() - t0, 1.5);
  }
}
