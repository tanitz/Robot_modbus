// server/static_files.hpp - pure helpers of the HTTP side (no sockets).
//
// Everything here is called with attacker-controlled text (request targets,
// Host / Origin / Cookie headers): every function is total, allocates a
// bounded amount and never throws anything but std::bad_alloc.
#include "robot_mitsu_core/server/static_files.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/stat.h>

#include <algorithm>
#include <array>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <string_view>
#include <vector>

namespace rmc::server {

namespace {

char lowerAscii(char c) { return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c; }

std::string lowerCopy(std::string_view text) {
  std::string out(text);
  std::transform(out.begin(), out.end(), out.begin(), lowerAscii);
  return out;
}

bool equalsIgnoreCase(std::string_view a, std::string_view b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i)
    if (lowerAscii(a[i]) != lowerAscii(b[i])) return false;
  return true;
}

std::string_view trim(std::string_view text) {
  while (!text.empty() && (text.front() == ' ' || text.front() == '\t')) text.remove_prefix(1);
  while (!text.empty() && (text.back() == ' ' || text.back() == '\t')) text.remove_suffix(1);
  return text;
}

/// Split a comma-separated list; items are trimmed, empty items dropped.
std::vector<std::string_view> splitCsv(std::string_view csv) {
  std::vector<std::string_view> out;
  size_t start = 0;
  while (start <= csv.size()) {
    size_t comma = csv.find(',', start);
    if (comma == std::string_view::npos) comma = csv.size();
    std::string_view item = trim(csv.substr(start, comma - start));
    if (!item.empty()) out.push_back(item);
    start = comma + 1;
  }
  return out;
}

int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

/// An IP address in a comparable form: 4 bytes (IPv4, also for an
/// IPv4-mapped IPv6 address) or 16 bytes (IPv6).
struct IpBytes {
  std::array<uint8_t, 16> bytes{};
  int len{0};  // 0 = not an address
  bool operator==(const IpBytes& o) const {
    return len != 0 && len == o.len && std::memcmp(bytes.data(), o.bytes.data(), static_cast<size_t>(len)) == 0;
  }
};

IpBytes parseIp(const std::string& text, bool allow_v4 = true, bool allow_v6 = true) {
  IpBytes out;
  if (text.empty() || text.size() > 64 || text.find('\0') != std::string::npos) return out;
  in_addr v4{};
  if (allow_v4 && inet_pton(AF_INET, text.c_str(), &v4) == 1) {
    std::memcpy(out.bytes.data(), &v4, 4);
    out.len = 4;
    return out;
  }
  in6_addr v6{};
  if (allow_v6 && inet_pton(AF_INET6, text.c_str(), &v6) == 1) {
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

bool isLoopbackBytes(const IpBytes& ip) {
  if (ip.len == 4) return ip.bytes[0] == 127;
  if (ip.len == 16) {
    for (int i = 0; i < 15; ++i)
      if (ip.bytes[static_cast<size_t>(i)] != 0) return false;
    return ip.bytes[15] == 1;
  }
  return false;
}

/// host[:port] -> (host text without brackets, bracketed?, port or -1 when
/// absent). false when malformed.
bool splitHostPort(std::string_view text, std::string* host, bool* bracketed, int* port) {
  if (text.empty() || text.size() > 255) return false;
  for (char c : text) {
    const auto u = static_cast<unsigned char>(c);
    if (u <= 0x20 || u >= 0x7f) return false;  // no blanks, controls or non-ASCII
    if (c == '/' || c == '@' || c == '\\' || c == '?' || c == '#' || c == ',') return false;
  }
  std::string_view host_part;
  std::string_view port_part;
  bool has_port = false;
  if (text.front() == '[') {
    const size_t close = text.find(']');
    if (close == std::string_view::npos) return false;
    host_part = text.substr(1, close - 1);
    std::string_view rest = text.substr(close + 1);
    if (!rest.empty()) {
      if (rest.front() != ':') return false;
      port_part = rest.substr(1);
      has_port = true;
    }
    *bracketed = true;
  } else {
    const size_t colon = text.find(':');
    if (colon != std::string_view::npos) {
      if (text.find(':', colon + 1) != std::string_view::npos) return false;  // bare IPv6 is not a Host value
      host_part = text.substr(0, colon);
      port_part = text.substr(colon + 1);
      has_port = true;
    } else {
      host_part = text;
    }
    *bracketed = false;
  }
  if (host_part.empty()) return false;
  *port = -1;
  if (has_port) {
    if (port_part.empty() || port_part.size() > 5) return false;
    int value = 0;
    for (char c : port_part) {
      if (c < '0' || c > '9') return false;
      value = value * 10 + (c - '0');
    }
    if (value < 1 || value > 65535) return false;
    *port = value;
  }
  host->assign(host_part);
  return true;
}

}  // namespace

std::optional<std::string> percentDecode(const std::string& text) {
  std::string out;
  out.reserve(text.size());
  for (size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (c != '%') {
      out.push_back(c);
      continue;
    }
    if (i + 2 >= text.size()) return std::nullopt;  // "%", "%4" at the end
    const int hi = hexValue(text[i + 1]);
    const int lo = hexValue(text[i + 2]);
    if (hi < 0 || lo < 0) return std::nullopt;
    out.push_back(static_cast<char>((hi << 4) | lo));
    i += 2;
  }
  return out;
}

std::optional<std::string> resolveStaticPath(const std::string& root, const std::string& url_path) {
  if (root.empty()) return std::nullopt;
  // query string and fragment are not part of the path
  std::string raw = url_path.substr(0, url_path.find_first_of("?#"));
  if (raw.empty()) raw = "/";
  if (raw.front() != '/') return std::nullopt;
  if (raw.size() > 1024) return std::nullopt;

  const std::optional<std::string> decoded = percentDecode(raw);  // exactly once
  if (!decoded) return std::nullopt;
  const std::string& path = *decoded;
  for (char c : path) {
    const auto u = static_cast<unsigned char>(c);
    if (u < 0x20 || u == 0x7f || c == '\\') return std::nullopt;  // NUL, controls, backslash
  }

  // segments: no "..", no dot files, no empty segment except the trailing one
  std::string relative;
  size_t pos = 1;
  bool directory = path.back() == '/';
  while (pos < path.size()) {
    size_t slash = path.find('/', pos);
    if (slash == std::string::npos) slash = path.size();
    const std::string_view segment(path.data() + pos, slash - pos);
    if (segment.empty()) return std::nullopt;        // "//"
    if (segment.front() == '.') return std::nullopt;  // ".", "..", dot files
    if (!relative.empty()) relative.push_back('/');
    relative.append(segment);
    pos = slash + 1;
  }
  if (directory) {
    if (!relative.empty()) relative.push_back('/');
    relative += "index.html";
  }

  char root_real[PATH_MAX];
  if (::realpath(root.c_str(), root_real) == nullptr) return std::nullopt;
  std::string root_dir(root_real);
  const std::string candidate = root_dir + "/" + relative;
  if (candidate.size() >= PATH_MAX) return std::nullopt;
  char file_real[PATH_MAX];
  if (::realpath(candidate.c_str(), file_real) == nullptr) return std::nullopt;  // missing, loop, ...
  const std::string resolved(file_real);

  // must lie INSIDE the root (a symlink out of it resolves elsewhere)
  if (root_dir != "/") root_dir.push_back('/');
  if (resolved.size() <= root_dir.size() || resolved.compare(0, root_dir.size(), root_dir) != 0) return std::nullopt;

  struct stat st {};
  if (::stat(resolved.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) return std::nullopt;
  return resolved;
}

std::string mimeType(const std::string& path) {
  const size_t slash = path.find_last_of('/');
  const size_t dot = path.find_last_of('.');
  if (dot == std::string::npos || (slash != std::string::npos && dot < slash)) return "application/octet-stream";
  const std::string ext = lowerCopy(std::string_view(path).substr(dot + 1));
  struct Entry {
    const char* ext;
    const char* type;
  };
  static const Entry kTable[] = {
      {"html", "text/html; charset=utf-8"},
      {"js", "text/javascript; charset=utf-8"},
      {"mjs", "text/javascript; charset=utf-8"},
      {"css", "text/css; charset=utf-8"},
      {"json", "application/json"},
      {"map", "application/json"},
      {"svg", "image/svg+xml"},
      {"png", "image/png"},
      {"jpg", "image/jpeg"},
      {"jpeg", "image/jpeg"},
      {"ico", "image/x-icon"},
      {"woff2", "font/woff2"},
      {"woff", "font/woff"},
      {"stl", "model/stl"},
      {"urdf", "application/xml"},
      {"xml", "application/xml"},
      {"csv", "text/csv; charset=utf-8"},
      {"txt", "text/plain; charset=utf-8"},
      {"md", "text/plain; charset=utf-8"},
      {"wasm", "application/wasm"},
  };
  for (const Entry& e : kTable)
    if (ext == e.ext) return e.type;
  return "application/octet-stream";
}

bool isLoopbackAddress(const std::string& ip) { return isLoopbackBytes(parseIp(ip)); }

bool isLoopbackListenAddress(const std::string& listen_address) {
  // Only a literal loopback IP: wildcards, other addresses and every host
  // name (also "localhost" - it is not resolved) are non-loopback.
  return isLoopbackBytes(parseIp(listen_address));
}

bool hostAllowed(const std::string& host_header, const std::string& local_ip, uint16_t port, bool tls,
                 const std::string& allowed_names_csv) {
  std::string host;
  bool bracketed = false;
  int host_port = -1;
  if (!splitHostPort(host_header, &host, &bracketed, &host_port)) return false;
  if (host_port < 0) host_port = tls ? 443 : 80;
  if (host_port != static_cast<int>(port)) return false;

  const IpBytes local = parseIp(local_ip);
  // An IP literal can not be rebound: it is accepted when it is the address
  // this connection was accepted on. "[...]" must be IPv6, a bare literal IPv4.
  const IpBytes literal = bracketed ? parseIp(host, false, true) : parseIp(host, true, false);
  if (literal.len != 0 && literal == local) return true;
  if (bracketed && literal.len == 0) return false;  // "[garbage]"

  if (!bracketed && equalsIgnoreCase(host, "localhost") && isLoopbackBytes(local)) return true;

  for (std::string_view name : splitCsv(allowed_names_csv)) {
    // an entry may be written with brackets for an IPv6 literal
    if (name.size() >= 2 && name.front() == '[' && name.back() == ']') name = name.substr(1, name.size() - 2);
    if (equalsIgnoreCase(name, host)) return true;
  }
  return false;
}

bool originAllowed(const std::string& origin_header, const std::string& local_ip, uint16_t port, bool tls,
                   const std::string& allowed_names_csv, const std::string& extra_origins_csv,
                   bool peer_is_loopback) {
  const std::string_view origin = trim(origin_header);
  if (origin.empty()) return peer_is_loopback;  // no browser omits it on a WebSocket upgrade or a POST
  if (origin == "null") return false;
  for (std::string_view extra : splitCsv(extra_origins_csv))
    if (equalsIgnoreCase(extra, origin)) return true;

  const std::string_view scheme = tls ? "https://" : "http://";
  if (origin.size() <= scheme.size() || !equalsIgnoreCase(origin.substr(0, scheme.size()), scheme)) return false;
  // the rest must be exactly host[:port] - hostAllowed refuses '/', '@', '?', '#', blanks
  return hostAllowed(std::string(origin.substr(scheme.size())), local_ip, port, tls, allowed_names_csv);
}

bool hasProxyHeader(const std::string& header_names_csv) {
  for (std::string_view name : splitCsv(header_names_csv)) {
    const std::string lower = lowerCopy(name);
    if (lower == "forwarded" || lower == "x-real-ip" || lower == "via") return true;
    // X-Forwarded-For, X-Forwarded-Host - and the rest of that family
    // (-Proto, -Port, -Server), which likewise only a proxy adds.
    if (lower.compare(0, 12, "x-forwarded-") == 0) return true;
  }
  return false;
}

std::vector<std::string> cookieValues(const std::string& cookie_header, const std::string& name) {
  std::vector<std::string> out;
  if (name.empty()) return out;
  const std::string_view header(cookie_header);
  size_t start = 0;
  while (start <= header.size()) {
    size_t semi = header.find(';', start);
    if (semi == std::string_view::npos) semi = header.size();
    const std::string_view pair = trim(header.substr(start, semi - start));
    const size_t eq = pair.find('=');
    if (eq != std::string_view::npos && trim(pair.substr(0, eq)) == name) {
      std::string_view value = trim(pair.substr(eq + 1));
      if (value.size() >= 2 && value.front() == '"' && value.back() == '"') value = value.substr(1, value.size() - 2);
      out.emplace_back(value);
    }
    start = semi + 1;
  }
  return out;
}

std::optional<std::string> cookieValue(const std::string& cookie_header, const std::string& name) {
  std::vector<std::string> all = cookieValues(cookie_header, name);
  if (all.empty()) return std::nullopt;
  return std::move(all.front());
}

std::string etagFor(uint64_t size_bytes, int64_t mtime_s) {
  return "W/\"" + std::to_string(size_bytes) + "-" + std::to_string(mtime_s) + "\"";
}

}  // namespace rmc::server
