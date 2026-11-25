// robot_mitsu_core/server/static_files.hpp
//
// Pure helpers of the HTTP side, separated so they can be unit-tested
// without sockets: URL path -> file, MIME types, Host / Origin / loopback
// checks, cookie parsing.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rmc::server {

/// Map a request target to a file under `root` (static files of web/, the
/// mesh directory, the motion-log directory):
///   * the query string and fragment are cut off;
///   * the path is percent-decoded ONCE; a NUL byte, a backslash, an invalid
///     escape, a path that does not start with '/' -> nullopt;
///   * any segment equal to ".." or starting with '.' (dot files) -> nullopt;
///   * "" or a path ending in '/' -> index.html in that directory;
///   * the result is resolved with realpath and must lie INSIDE realpath(root)
///     (so a symlink pointing out of the root is refused);
///   * it must be a regular file.
/// `url_path` is the part of the target after the mount prefix, starting
/// with '/'. -> absolute file path or nullopt (-> 404).
std::optional<std::string> resolveStaticPath(const std::string& root, const std::string& url_path);

/// Content-Type by extension (case-insensitive):
///   .html text/html; charset=utf-8      .js .mjs text/javascript; charset=utf-8
///   .css  text/css; charset=utf-8       .json .map application/json
///   .svg  image/svg+xml                 .png image/png   .jpg .jpeg image/jpeg
///   .ico  image/x-icon                  .woff2 font/woff2  .woff font/woff
///   .stl  model/stl                     .urdf .xml application/xml
///   .csv  text/csv; charset=utf-8       .txt .md text/plain; charset=utf-8
///   .wasm application/wasm              anything else application/octet-stream
std::string mimeType(const std::string& path);

/// true for 127.0.0.0/8, ::1 and ::ffff:127.x.x.x (textual address without
/// the port). Anything that does not parse as an IP address is false.
bool isLoopbackAddress(const std::string& ip);

/// LISTEN RULE helper: true only when `listen_address` PARSES as an IP
/// address that isLoopbackAddress(). The wildcards "0.0.0.0" / "::", any
/// other address and every host name ("localhost" included - it is not
/// resolved) are NON-loopback.
bool isLoopbackListenAddress(const std::string& listen_address);

/// HOST ALLOW-LIST - the defence against DNS rebinding (a hostile page whose
/// name resolves to 127.0.0.1 sends "Host: evil.example:8080", and an Origin
/// that MATCHES it). Applied to EVERY request before routing; a refused
/// request is answered 421. The Host header (host[:port], IPv6 in brackets)
/// is accepted only when
///   * its port equals `port` (an absent port means 80 without TLS, 443 with), AND
///   * its host is
///       - an IP literal equal to `local_ip`, the address THIS connection was
///         accepted on (so a wildcard listen works with every interface
///         address; an IP literal cannot be rebound), or
///       - "localhost" (case-insensitive) while `local_ip` is loopback, or
///       - one of the names in `allowed_names_csv` (config server.hostnames;
///         case-insensitive, exact, no wildcards).
/// A missing / empty / malformed Host header is refused.
bool hostAllowed(const std::string& host_header, const std::string& local_ip, uint16_t port, bool tls,
                 const std::string& allowed_names_csv);

/// ORIGIN CHECK for the WebSocket upgrade and every POST. The Origin header
/// is compared with the ALLOW-LIST above - never with the request's own Host
/// header:
///   * "http://<host>[:port]" (without TLS) / "https://<host>[:port]" (with
///     TLS) whose host[:port] passes hostAllowed(), or
///   * exactly one of the origins in `extra_origins_csv` (config
///     server.extra_origins, e.g. "http://panel.local:8080").
/// "null" is refused. A missing Origin is accepted ONLY when
/// `peer_is_loopback` (kiosk tools, curl); browsers always send Origin on a
/// WebSocket upgrade and on a POST.
bool originAllowed(const std::string& origin_header, const std::string& local_ip, uint16_t port, bool tls,
                   const std::string& allowed_names_csv, const std::string& extra_origins_csv,
                   bool peer_is_loopback);

/// true when the request carries a header that only a proxy adds:
/// Forwarded, X-Forwarded-For, X-Forwarded-Host, X-Real-IP or Via (names
/// case-insensitive). `header_names_csv` = the request's header names. Such
/// a request is NEVER treated as loopback (http_server.hpp IDENTITY).
bool hasProxyHeader(const std::string& header_names_csv);

/// Value of the FIRST cookie `name` in a Cookie header, or nullopt.
std::optional<std::string> cookieValue(const std::string& cookie_header, const std::string& name);

/// (final round, SEC-6) EVERY value of cookie `name` in a Cookie header, in
/// the order sent. A browser sends several cookies of one name when they
/// were set with different Path / Domain attributes (cookies are not
/// isolated by port: another web service on the same host can plant one).
/// The HTTP server therefore never lets the first one win - see IDENTITY in
/// http_server.hpp.
std::vector<std::string> cookieValues(const std::string& cookie_header, const std::string& name);

/// Percent-decode; nullopt on an invalid escape.
std::optional<std::string> percentDecode(const std::string& text);

/// Weak validator for static files: W/"<size>-<mtime seconds>".
std::string etagFor(uint64_t size_bytes, int64_t mtime_s);

}  // namespace rmc::server
