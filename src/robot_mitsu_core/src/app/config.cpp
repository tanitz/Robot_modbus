// app/config.hpp - configuration: JSON file with defaults and validation,
// run-time settings, the command line and the config -> module mappings.
#include <arpa/inet.h>
#include <pwd.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <set>
#include <sstream>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/command_table.hpp"
#include "robot_mitsu_core/app/config.hpp"
#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"

namespace rmc::app {

namespace {

using nlohmann::json;
namespace fs = std::filesystem;

constexpr int kSettingsFileVersion = 1;

Status invalid(const std::string& key, const std::string& what) {
  return Status::Error(err::kInvalidFile, key + ": " + what);
}

std::string numText(double v) {
  char buf[40];
  std::snprintf(buf, sizeof(buf), "%g", v);
  return buf;
}

/// Reads the keys of ONE JSON object into struct fields. The first problem
/// wins; finish() reports a key nobody asked for (a typo must not silently
/// fall back to a default).
class Section {
 public:
  Section(const json& obj, std::string prefix) : obj_(obj), prefix_(std::move(prefix)) {
    if (!obj_.is_object()) status_ = invalid(prefix_.empty() ? "config" : prefix_, "must be an object");
  }

  const json* find(const char* key) {
    seen_.insert(key);
    if (!status_.ok() || !obj_.is_object()) return nullptr;
    const auto it = obj_.find(key);
    return it == obj_.end() ? nullptr : &*it;
  }
  std::string path(const char* key) const { return prefix_.empty() ? std::string(key) : prefix_ + "." + key; }
  void fail(const char* key, const std::string& what) {
    if (status_.ok()) status_ = invalid(path(key), what);
  }

  void integer(const char* key, int& out, long long lo, long long hi) {
    const json* v = find(key);
    if (v == nullptr) return;
    const std::string what = "must be a whole number " + std::to_string(lo) + ".." + std::to_string(hi);
    if (!v->is_number_integer()) return fail(key, what);
    long long n = 0;
    if (v->is_number_unsigned()) {
      const auto u = v->get<unsigned long long>();
      if (u > static_cast<unsigned long long>(hi)) return fail(key, what);
      n = static_cast<long long>(u);
    } else {
      n = v->get<long long>();
    }
    if (n < lo || n > hi) return fail(key, what);
    out = static_cast<int>(n);
  }
  void number(const char* key, double& out, double lo, double hi) {
    const json* v = find(key);
    if (v == nullptr) return;
    const std::string what = "must be a number " + numText(lo) + ".." + numText(hi);
    if (!v->is_number()) return fail(key, what);
    const double d = v->get<double>();
    if (!std::isfinite(d) || d < lo || d > hi) return fail(key, what);
    out = d;
  }
  void boolean(const char* key, bool& out) {
    const json* v = find(key);
    if (v == nullptr) return;
    if (!v->is_boolean()) return fail(key, "must be true or false");
    out = v->get<bool>();
  }
  void text(const char* key, std::string& out, bool allow_empty = true, size_t max_len = 4096) {
    const json* v = find(key);
    if (v == nullptr) return;
    if (!v->is_string()) return fail(key, "must be a text");
    const std::string s = v->get<std::string>();
    if (!allow_empty && s.empty()) return fail(key, "must not be empty");
    if (s.size() > max_len) return fail(key, "is too long (more than " + std::to_string(max_len) + " bytes)");
    if (s.find('\0') != std::string::npos) return fail(key, "must not contain a NUL byte");
    out = s;
  }
  void boolArray6(const char* key, std::array<bool, kNumJoints>& out) {
    const json* v = find(key);
    if (v == nullptr) return;
    const char* what = "must be a list of 6 true / false values (J1..J6)";
    if (!v->is_array() || v->size() != kNumJoints) return fail(key, what);
    std::array<bool, kNumJoints> tmp{};
    for (size_t i = 0; i < kNumJoints; ++i) {
      if (!(*v)[i].is_boolean()) return fail(key, what);
      tmp[i] = (*v)[i].get<bool>();
    }
    out = tmp;
  }
  /// A sub-object; returns nullptr when absent.
  const json* object(const char* key) {
    const json* v = find(key);
    if (v == nullptr) return nullptr;
    if (!v->is_object()) {
      fail(key, "must be an object");
      return nullptr;
    }
    return v;
  }

  Status finish() {
    if (!status_.ok()) return status_;
    for (auto it = obj_.begin(); it != obj_.end(); ++it)
      if (seen_.count(it.key()) == 0) return invalid(prefix_.empty() ? it.key() : prefix_ + "." + it.key(), "unknown key");
    return Status::Ok();
  }

 private:
  const json& obj_;
  std::string prefix_;
  std::set<std::string> seen_;
  Status status_;
};

bool validRoleName(const std::string& s) {
  return s == "none" || s == "viewer" || s == "operator" || s == "engineer";
}

bool validNodeName(const std::string& s) {
  if (s.empty() || s.size() > 128) return false;
  if (!(std::isalpha(static_cast<unsigned char>(s[0])) || s[0] == '_')) return false;
  return std::all_of(s.begin(), s.end(),
                     [](char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; });
}

/// An IP address or a host name: letters, digits, '.', '-', ':' (IPv6), max 253.
bool validHostText(const std::string& s) {
  if (s.empty() || s.size() > 253) return false;
  return std::all_of(s.begin(), s.end(), [](char c) {
    return std::isalnum(static_cast<unsigned char>(c)) || c == '.' || c == '-' || c == ':';
  });
}

/// true for 127.0.0.0/8, ::1 and ::ffff:127.x.x.x. Anything that does not
/// parse as an IP address (also "localhost") is false - the LISTEN RULE.
bool isLoopbackIp(const std::string& address) {
  in_addr a4{};
  if (inet_pton(AF_INET, address.c_str(), &a4) == 1) return (ntohl(a4.s_addr) >> 24) == 127;
  in6_addr a6{};
  if (inet_pton(AF_INET6, address.c_str(), &a6) == 1) {
    if (IN6_IS_ADDR_LOOPBACK(&a6)) return true;
    if (IN6_IS_ADDR_V4MAPPED(&a6)) return a6.s6_addr[12] == 127;
  }
  return false;
}

Status readConfig(const json& root, CoreConfig& c) {
  Section top(root, "");
  if (const json* o = top.object("plc")) {
    Section s(*o, "plc");
    s.text("ip", c.plc.ip, false, 253);
    s.integer("port", c.plc.port, 1, 65535);
    s.integer("unit_id", c.plc.unit_id, 0, 255);
    s.boolean("auto_connect", c.plc.auto_connect);
    s.boolArray6("invert", c.plc.invert);
    // 1..100 deg/s as the old GUI's "CT max spd" (PAR-4): the real ceiling is
    // the module's [Pr.8]; a typo like 333 must not scale every CT pace by 10
    s.number("servo_max_dps", c.plc.servo_max_dps, 1.0, 100.0);
    s.integer("connect_timeout_ms", c.plc.connect_timeout_ms, 100, 60000);
    s.integer("response_timeout_ms", c.plc.response_timeout_ms, 50, 10000);
    s.integer("status_period_ms", c.plc.status_period_ms, 2, 1000);
    s.integer("status_period_busy_ms", c.plc.status_period_busy_ms, 2, 1000);
    s.integer("heartbeat_period_ms", c.plc.heartbeat_period_ms, 10, 250);
    s.integer("lost_after_ms", c.plc.lost_after_ms, 100, 10000);
    s.boolean("ack_trip_on_connect", c.plc.ack_trip_on_connect);
    s.boolean("ct_single_write", c.plc.ct_single_write);
    s.boolean("ct_shape_zero_travel", c.plc.ct_shape_zero_travel);
    s.integer("scan_frozen_ms", c.plc.scan_frozen_ms, 0, 10000);
    if (Status st = s.finish(); !st.ok()) return st;
    if (!validHostText(c.plc.ip)) return invalid("plc.ip", "must be an IP address or a host name");
  }
  if (const json* o = top.object("sim")) {
    Section s(*o, "sim");
    s.boolean("enabled", c.sim.enabled);
    s.text("host", c.sim.host, false, 253);
    s.integer("port", c.sim.port, 1, 65535);
    s.integer("unit_id", c.sim.unit_id, 0, 255);
    if (Status st = s.finish(); !st.ok()) return st;
    if (!validHostText(c.sim.host)) return invalid("sim.host", "must be an IP address or a host name");
  }
  if (const json* o = top.object("server")) {
    Section s(*o, "server");
    s.text("listen_address", c.server.listen_address, false, 253);
    s.integer("port", c.server.port, 1, 65535);
    s.boolean("tls", c.server.tls);
    s.text("tls_cert", c.server.tls_cert);
    s.text("tls_key", c.server.tls_key);
    s.boolean("allow_insecure_remote", c.server.allow_insecure_remote);
    s.text("users_file", c.server.users_file);
    s.text("local_role", c.server.local_role, false, 16);
    s.text("web_root", c.server.web_root);
    s.text("hostnames", c.server.hostnames);
    s.text("extra_origins", c.server.extra_origins);
    s.integer("session_ttl_s", c.server.session_ttl_s, 60, 30 * 24 * 3600);
    s.integer("session_idle_s", c.server.session_idle_s, 30, 30 * 24 * 3600);
    s.integer("threads", c.server.threads, 1, 32);
    s.integer("command_threads", c.server.command_threads, 2, 32);
    s.integer("max_clients", c.server.max_clients, 2, 256);
    s.integer("max_clients_per_user", c.server.max_clients_per_user, 1, 256);
    s.integer("audit_keep_days", c.server.audit_keep_days, 0, 36500);
    if (Status st = s.finish(); !st.ok()) return st;
  }
  if (const json* o = top.object("paths")) {
    Section s(*o, "paths");
    s.text("data_dir", c.paths.data_dir, false);
    s.text("programs_dir", c.paths.programs_dir);
    s.text("variable_dir", c.paths.variable_dir);
    s.text("logs_dir", c.paths.logs_dir);
    s.text("motion_logs_dir", c.paths.motion_logs_dir);
    s.text("urdf_file", c.paths.urdf_file);
    s.text("meshes_dir", c.paths.meshes_dir);
    if (Status st = s.finish(); !st.ok()) return st;
  }
  if (const json* o = top.object("motion")) {
    Section s(*o, "motion");
    s.integer("default_speed_pct", c.motion.default_speed_pct, 1, 100);
    s.integer("max_speed_pct", c.motion.max_speed_pct, 1, 100);
    s.number("cart_speed_mms_default", c.motion.cart_speed_mms_default, 1.0, 250.0);
    s.number("cart_speed_mms_max", c.motion.cart_speed_mms_max, 1.0, 250.0);
    s.number("bend_speed_dps_default", c.motion.bend_speed_dps_default, 0.1, 15.0);
    s.number("bend_speed_dps_max", c.motion.bend_speed_dps_max, 0.1, 15.0);
    s.integer("jog_keepalive_timeout_ms", c.motion.jog_keepalive_timeout_ms, 150, 2000);
    s.integer("movel_prefill", c.motion.movel_prefill, 1, 98);
    s.integer("cart_jog_prefill", c.motion.cart_jog_prefill, 1, 98);
    s.integer("motion_log_rate_hz", c.motion.motion_log_rate_hz, 1, 100);
    s.integer("motion_log_keep", c.motion.motion_log_keep, 0, 100000);
    s.integer("motion_log_max_mb", c.motion.motion_log_max_mb, 0, 1000000);
    s.integer("motion_log_max_minutes", c.motion.motion_log_max_minutes, 0, 100000);
    if (Status st = s.finish(); !st.ok()) return st;
  }
  if (const json* o = top.object("app")) {
    Section s(*o, "app");
    s.text("on_control_lost", c.app.on_control_lost, false, 16);
    if (Status st = s.finish(); !st.ok()) return st;
  }
  if (const json* o = top.object("ros")) {
    Section s(*o, "ros");
    s.text("node_name", c.ros.node_name, false, 128);
    s.number("joint_state_rate_hz", c.ros.joint_state_rate_hz, 1.0, 500.0);
    s.integer("cartesian_timeout_ms", c.ros.cartesian_timeout_ms, 100, 120000);
    s.integer("ik_timeout_ms", c.ros.ik_timeout_ms, 100, 60000);
    s.integer("fk_timeout_ms", c.ros.fk_timeout_ms, 100, 60000);
    if (Status st = s.finish(); !st.ok()) return st;
  }
  top.integer("state_rate_hz", c.state_rate_hz, 1, 100);
  return top.finish();
}

std::string homeDir() {
  const char* home = std::getenv("HOME");
  if (home != nullptr && home[0] != '\0') return home;
  if (const passwd* pw = getpwuid(getuid()); pw != nullptr && pw->pw_dir != nullptr) return pw->pw_dir;
  return "";
}

/// "~" and "~/x" -> the home directory. "~user" is not supported (left as is).
std::string expandTilde(const std::string& path) {
  if (path == "~") return homeDir();
  if (path.rfind("~/", 0) == 0) return homeDir() + path.substr(1);
  return path;
}

std::string stripTrailingSlash(std::string path) {
  while (path.size() > 1 && path.back() == '/') path.pop_back();
  return path;
}

std::string shareDir(const std::string& package) {
  try {
    return ament_index_cpp::get_package_share_directory(package);
  } catch (const std::exception&) {
    return "";
  }
}

Status parseIntText(const std::string& key, const std::string& text, long long lo, long long hi, int& out) {
  errno = 0;
  char* end = nullptr;
  const long long v = std::strtoll(text.c_str(), &end, 10);
  if (text.empty() || end == nullptr || *end != '\0' || errno != 0 || v < lo || v > hi)
    return Status::Error(err::kBadArgs,
                         key + ": must be a whole number " + std::to_string(lo) + ".." + std::to_string(hi) +
                             ", not '" + text + "'");
  out = static_cast<int>(v);
  return Status::Ok();
}

std::string settingsPath(const CoreConfig& config) {
  return stripTrailingSlash(expandTilde(config.paths.data_dir)) + "/settings.json";
}

/// Write `text` so that `path` holds either the old or the complete new
/// content (temp file in the same directory, fsync, rename).
Status atomicWriteText(const std::string& path, const std::string& text) {
  std::error_code ec;
  const fs::path target(path);
  if (target.has_parent_path()) {
    fs::create_directories(target.parent_path(), ec);
    if (ec) return Status::Error(err::kIo, "cannot create " + target.parent_path().string() + " (" + ec.message() + ")");
  }
  const std::string tmp =
      (target.parent_path() / ("." + target.filename().string() + ".tmp-" + std::to_string(getpid()))).string();
  std::FILE* f = std::fopen(tmp.c_str(), "wb");
  if (f == nullptr) return Status::Error(err::kIo, "cannot write " + tmp + " (" + std::strerror(errno) + ")");
  bool ok = std::fwrite(text.data(), 1, text.size(), f) == text.size();
  ok = ok && std::fflush(f) == 0 && ::fsync(::fileno(f)) == 0;
  const int write_errno = errno;
  ok = (std::fclose(f) == 0) && ok;
  if (!ok) {
    ::unlink(tmp.c_str());
    return Status::Error(err::kIo, "cannot write " + tmp + " (" + std::strerror(write_errno) + ")");
  }
  if (std::rename(tmp.c_str(), path.c_str()) != 0) {
    const std::string why = std::strerror(errno);
    ::unlink(tmp.c_str());
    return Status::Error(err::kIo, "cannot replace " + path + " (" + why + ")");
  }
  return Status::Ok();
}

uint64_t fnv1a(uint64_t h, const std::string& text) {
  for (unsigned char c : text) {
    h ^= c;
    h *= 1099511628211ull;
  }
  return h;
}

}  // namespace

CoreConfig defaultConfig() { return CoreConfig{}; }

bool listenIsLoopback(const CoreConfig& config) { return isLoopbackIp(config.server.listen_address); }

Result<CoreConfig> parseConfig(const std::string& json_text) {
  json root;
  try {
    root = json::parse(json_text, nullptr, true, /*ignore_comments=*/true);
  } catch (const json::exception& e) {
    return Status::Error(err::kInvalidFile, std::string("not valid JSON (") + e.what() + ")");
  }
  if (!root.is_object()) return Status::Error(err::kInvalidFile, "the top level must be an object { ... }");
  CoreConfig config = defaultConfig();
  if (Status st = readConfig(root, config); !st.ok()) return st;
  if (!validRoleName(config.server.local_role))
    return invalid("server.local_role", "must be one of none, viewer, operator, engineer");
  if (!validNodeName(config.ros.node_name))
    return invalid("ros.node_name", "must be a ROS node name (letters, digits, '_', not starting with a digit)");
  return config;
}

Result<CoreConfig> loadConfigFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return Status::Error(err::kIo, path + ": cannot read (" + std::strerror(errno) + ")");
  std::stringstream ss;
  ss << in.rdbuf();
  if (in.bad()) return Status::Error(err::kIo, path + ": cannot read (" + std::strerror(errno) + ")");
  Result<CoreConfig> parsed = parseConfig(ss.str());
  if (!parsed.ok()) return Status::Error(parsed.code(), path + ": " + parsed.message());
  parsed.value().config_file = path;
  return parsed;
}

nlohmann::json configToJson(const CoreConfig& c) {
  json j = json::object();
  j["plc"] = {
      {"ip", c.plc.ip},
      {"port", c.plc.port},
      {"unit_id", c.plc.unit_id},
      {"auto_connect", c.plc.auto_connect},
      {"invert", c.plc.invert},
      {"servo_max_dps", c.plc.servo_max_dps},
      {"connect_timeout_ms", c.plc.connect_timeout_ms},
      {"response_timeout_ms", c.plc.response_timeout_ms},
      {"status_period_ms", c.plc.status_period_ms},
      {"status_period_busy_ms", c.plc.status_period_busy_ms},
      {"heartbeat_period_ms", c.plc.heartbeat_period_ms},
      {"lost_after_ms", c.plc.lost_after_ms},
      {"ack_trip_on_connect", c.plc.ack_trip_on_connect},
      {"ct_single_write", c.plc.ct_single_write},
      {"ct_shape_zero_travel", c.plc.ct_shape_zero_travel},
      {"scan_frozen_ms", c.plc.scan_frozen_ms},
  };
  j["sim"] = {{"enabled", c.sim.enabled}, {"host", c.sim.host}, {"port", c.sim.port}, {"unit_id", c.sim.unit_id}};
  j["server"] = {
      {"listen_address", c.server.listen_address},
      {"port", c.server.port},
      {"tls", c.server.tls},
      {"tls_cert", c.server.tls_cert},
      {"tls_key", c.server.tls_key},
      {"allow_insecure_remote", c.server.allow_insecure_remote},
      {"users_file", c.server.users_file},
      {"local_role", c.server.local_role},
      {"web_root", c.server.web_root},
      {"hostnames", c.server.hostnames},
      {"extra_origins", c.server.extra_origins},
      {"session_ttl_s", c.server.session_ttl_s},
      {"session_idle_s", c.server.session_idle_s},
      {"threads", c.server.threads},
      {"command_threads", c.server.command_threads},
      {"max_clients", c.server.max_clients},
      {"max_clients_per_user", c.server.max_clients_per_user},
      {"audit_keep_days", c.server.audit_keep_days},
  };
  j["paths"] = {
      {"data_dir", c.paths.data_dir},
      {"programs_dir", c.paths.programs_dir},
      {"variable_dir", c.paths.variable_dir},
      {"logs_dir", c.paths.logs_dir},
      {"motion_logs_dir", c.paths.motion_logs_dir},
      {"urdf_file", c.paths.urdf_file},
      {"meshes_dir", c.paths.meshes_dir},
  };
  j["motion"] = {
      {"default_speed_pct", c.motion.default_speed_pct},
      {"max_speed_pct", c.motion.max_speed_pct},
      {"cart_speed_mms_default", c.motion.cart_speed_mms_default},
      {"cart_speed_mms_max", c.motion.cart_speed_mms_max},
      {"bend_speed_dps_default", c.motion.bend_speed_dps_default},
      {"bend_speed_dps_max", c.motion.bend_speed_dps_max},
      {"jog_keepalive_timeout_ms", c.motion.jog_keepalive_timeout_ms},
      {"movel_prefill", c.motion.movel_prefill},
      {"cart_jog_prefill", c.motion.cart_jog_prefill},
      {"motion_log_rate_hz", c.motion.motion_log_rate_hz},
      {"motion_log_keep", c.motion.motion_log_keep},
      {"motion_log_max_mb", c.motion.motion_log_max_mb},
      {"motion_log_max_minutes", c.motion.motion_log_max_minutes},
  };
  j["app"] = {{"on_control_lost", c.app.on_control_lost}};
  j["ros"] = {
      {"node_name", c.ros.node_name},
      {"joint_state_rate_hz", c.ros.joint_state_rate_hz},
      {"cartesian_timeout_ms", c.ros.cartesian_timeout_ms},
      {"ik_timeout_ms", c.ros.ik_timeout_ms},
      {"fk_timeout_ms", c.ros.fk_timeout_ms},
  };
  j["state_rate_hz"] = c.state_rate_hz;
  return j;
}

Status resolveConfig(CoreConfig& c) {
  // ---- paths ----
  if (c.paths.data_dir.empty()) return invalid("paths.data_dir", "must not be empty");
  c.paths.data_dir = stripTrailingSlash(expandTilde(c.paths.data_dir));
  if (c.paths.data_dir.empty() || c.paths.data_dir[0] != '/') {
    // a relative data_dir is taken from the current directory, once, here
    std::error_code ec;
    const fs::path abs = fs::absolute(c.paths.data_dir, ec);
    if (ec) return invalid("paths.data_dir", "cannot be resolved (" + ec.message() + ")");
    c.paths.data_dir = stripTrailingSlash(abs.lexically_normal().string());
  }
  const auto derive = [&c](std::string& field, const char* sub) {
    field = field.empty() ? c.paths.data_dir + "/" + sub : stripTrailingSlash(expandTilde(field));
  };
  derive(c.paths.programs_dir, "programs");
  derive(c.paths.variable_dir, "variable");
  derive(c.paths.logs_dir, "logs");
  derive(c.paths.motion_logs_dir, "motion_logs");

  if (c.paths.urdf_file.empty() || c.paths.meshes_dir.empty()) {
    const std::string description = shareDir("robot_mitsu_description");
    if (!description.empty()) {
      if (c.paths.urdf_file.empty()) c.paths.urdf_file = description + "/urdf/robot_mitsu_szgh_2.urdf";
      if (c.paths.meshes_dir.empty()) c.paths.meshes_dir = description + "/meshes";
    }
  }
  c.paths.urdf_file = expandTilde(c.paths.urdf_file);
  c.paths.meshes_dir = stripTrailingSlash(expandTilde(c.paths.meshes_dir));

  // ---- server ----
  if (c.server.users_file.empty()) {
    // ONE place knows the default (server/auth.hpp): $ROBOT_MITSU_USERS when
    // set, else ~/.config/robot_mitsu_core/users.json - the same file
    // robot_mitsu_passwd edits (DEP-14).
    c.server.users_file = expandTilde(server::defaultUsersFile());
    if (c.server.users_file.empty() || c.server.users_file[0] != '/')
      return invalid("server.users_file", "no home directory - set the path explicitly");
  } else {
    c.server.users_file = expandTilde(c.server.users_file);
  }
  if (c.server.web_root.empty()) {
    const std::string share = shareDir("robot_mitsu_core");
    if (!share.empty()) c.server.web_root = share + "/web";
  } else {
    c.server.web_root = stripTrailingSlash(expandTilde(c.server.web_root));
  }
  c.server.tls_cert = expandTilde(c.server.tls_cert);
  c.server.tls_key = expandTilde(c.server.tls_key);

  if (c.server.listen_address.empty()) return invalid("server.listen_address", "must not be empty");
  if (!validRoleName(c.server.local_role))
    return invalid("server.local_role", "must be one of none, viewer, operator, engineer");
  if (c.server.tls && (c.server.tls_cert.empty() || c.server.tls_key.empty()))
    return invalid("server.tls", "needs server.tls_cert and server.tls_key (PEM files)");
  if (!isLoopbackIp(c.server.listen_address) && !c.server.tls && !c.server.allow_insecure_remote)
    return invalid("server.listen_address",
                   "'" + c.server.listen_address +
                       "' is not a loopback IP address: listening beyond loopback needs server.tls (or "
                       "server.allow_insecure_remote, which sends passwords in clear text)");
  // port 0 = "pick a free port" is accepted here for tests; a config FILE needs 1..65535
  if (c.server.port < 0 || c.server.port > 65535) return invalid("server.port", "must be a whole number 1..65535");
  if (c.server.threads < 1 || c.server.threads > 32) return invalid("server.threads", "must be a whole number 1..32");
  if (c.server.command_threads < 2 || c.server.command_threads > 32)
    return invalid("server.command_threads", "must be a whole number 2..32");
  if (c.server.max_clients < 2 || c.server.max_clients > 256)
    return invalid("server.max_clients", "must be a whole number 2..256");
  if (c.server.max_clients_per_user < 1 || c.server.max_clients_per_user > c.server.max_clients)
    return invalid("server.max_clients_per_user", "must be a whole number 1..server.max_clients");
  if (c.server.session_idle_s > c.server.session_ttl_s)
    return invalid("server.session_idle_s", "must not be longer than server.session_ttl_s");

  // ---- plc / sim ----
  if (c.plc.port < 1 || c.plc.port > 65535) return invalid("plc.port", "must be a whole number 1..65535");
  if (c.sim.port < 1 || c.sim.port > 65535) return invalid("sim.port", "must be a whole number 1..65535");
  if (c.plc.unit_id < 0 || c.plc.unit_id > 255) return invalid("plc.unit_id", "must be a whole number 0..255");
  if (!validHostText(c.plc.ip)) return invalid("plc.ip", "must be an IP address or a host name");
  if (!validHostText(c.sim.host)) return invalid("sim.host", "must be an IP address or a host name");
  if (!(c.plc.servo_max_dps >= 1.0 && c.plc.servo_max_dps <= 100.0))
    return invalid("plc.servo_max_dps", "must be a number 1..100");
  if (c.plc.scan_frozen_ms != 0 && (c.plc.scan_frozen_ms < 100 || c.plc.scan_frozen_ms > 10000))
    return invalid("plc.scan_frozen_ms", "must be 0 (check off) or a whole number 100..10000");
  if (c.app.on_control_lost != "continue" && c.app.on_control_lost != "pause" && c.app.on_control_lost != "stop")
    return invalid("app.on_control_lost", "must be one of continue, pause, stop");
  if (c.plc.status_period_busy_ms < c.plc.status_period_ms)
    return invalid("plc.status_period_busy_ms", "must not be shorter than plc.status_period_ms");
  if (c.plc.lost_after_ms < 2 * c.plc.status_period_busy_ms)
    return invalid("plc.lost_after_ms", "must be at least twice plc.status_period_busy_ms");

  // ---- motion ----
  if (c.motion.default_speed_pct > c.motion.max_speed_pct)
    return invalid("motion.default_speed_pct", "must not be above motion.max_speed_pct");
  if (c.motion.cart_speed_mms_default > c.motion.cart_speed_mms_max)
    return invalid("motion.cart_speed_mms_default", "must not be above motion.cart_speed_mms_max");
  if (c.motion.bend_speed_dps_default > c.motion.bend_speed_dps_max)
    return invalid("motion.bend_speed_dps_default", "must not be above motion.bend_speed_dps_max");
  if (c.state_rate_hz < 1 || c.state_rate_hz > 100) return invalid("state_rate_hz", "must be a whole number 1..100");
  return Status::Ok();
}

Result<CliOptions> parseCli(const std::vector<std::string>& args) {
  CliOptions out;
  for (size_t i = 0; i < args.size(); ++i) {
    std::string flag = args[i];
    std::optional<std::string> inline_value;
    if (flag.rfind("--", 0) == 0) {
      const size_t eq = flag.find('=');
      if (eq != std::string::npos) {
        inline_value = flag.substr(eq + 1);
        flag = flag.substr(0, eq);
      }
    }
    const auto value = [&]() -> Result<std::string> {
      if (inline_value) return *inline_value;
      if (i + 1 >= args.size()) return Status::Error(err::kBadArgs, flag + " needs a value");
      return args[++i];
    };
    const auto no_value = [&]() -> Status {
      if (inline_value) return Status::Error(err::kBadArgs, flag + " takes no value");
      return Status::Ok();
    };
    const auto keyed = [&](const char* key) -> Status {
      Result<std::string> v = value();
      if (!v.ok()) return v.status();
      out.overrides.push_back(std::string(key) + "=" + v.value());
      return Status::Ok();
    };
    Status st;
    if (flag == "--help" || flag == "-h") {
      st = no_value();
      out.help = true;
    } else if (flag == "--print-config") {
      st = no_value();
      out.print_config = true;
    } else if (flag == "--config") {
      Result<std::string> v = value();
      if (!v.ok()) return v.status();
      if (v.value().empty()) return Status::Error(err::kBadArgs, "--config needs a file name");
      out.config_path = v.value();
    } else if (flag == "--sim") {
      st = no_value();
      out.overrides.emplace_back("sim.enabled=true");
    } else if (flag == "--no-sim") {
      st = no_value();
      out.overrides.emplace_back("sim.enabled=false");
    } else if (flag == "--auto-connect") {
      st = no_value();
      out.overrides.emplace_back("plc.auto_connect=true");
    } else if (flag == "--sim-port") {
      st = keyed("sim.port");
    } else if (flag == "--listen") {
      st = keyed("server.listen_address");
    } else if (flag == "--port") {
      st = keyed("server.port");
    } else if (flag == "--data-dir") {
      st = keyed("paths.data_dir");
    } else if (flag == "--plc-ip") {
      st = keyed("plc.ip");
    } else if (flag == "--plc-port") {
      st = keyed("plc.port");
    } else {
      return Status::Error(err::kBadArgs, "unknown option '" + args[i] + "' (see --help)");
    }
    if (!st.ok()) return st;
  }
  return out;
}

Status applyCli(CoreConfig& config, const CliOptions& options) {
  CoreConfig c = config;  // all-or-nothing
  for (const std::string& item : options.overrides) {
    const size_t eq = item.find('=');
    if (eq == std::string::npos) return Status::Error(err::kBadArgs, "malformed override '" + item + "'");
    const std::string key = item.substr(0, eq);
    const std::string value = item.substr(eq + 1);
    Status st;
    if (key == "sim.enabled") {
      c.sim.enabled = value == "true";
    } else if (key == "plc.auto_connect") {
      c.plc.auto_connect = value == "true";
    } else if (key == "sim.port") {
      st = parseIntText("--sim-port", value, 1, 65535, c.sim.port);
    } else if (key == "server.port") {
      st = parseIntText("--port", value, 1, 65535, c.server.port);
    } else if (key == "plc.port") {
      st = parseIntText("--plc-port", value, 1, 65535, c.plc.port);
    } else if (key == "server.listen_address") {
      if (value.empty()) st = Status::Error(err::kBadArgs, "--listen needs an address");
      c.server.listen_address = value;
    } else if (key == "paths.data_dir") {
      if (value.empty()) st = Status::Error(err::kBadArgs, "--data-dir needs a directory");
      if (st.ok() && c.paths.data_dir != value) {
        // the directories derived from the old data_dir follow the new one
        const std::string old_dir = stripTrailingSlash(expandTilde(c.paths.data_dir));
        const auto follow = [&old_dir](std::string& field, const char* sub) {
          if (field == old_dir + "/" + sub) field.clear();
        };
        follow(c.paths.programs_dir, "programs");
        follow(c.paths.variable_dir, "variable");
        follow(c.paths.logs_dir, "logs");
        follow(c.paths.motion_logs_dir, "motion_logs");
        c.paths.data_dir = value;
      }
    } else if (key == "plc.ip") {
      if (!validHostText(value)) st = Status::Error(err::kBadArgs, "--plc-ip: '" + value + "' is not an address");
      c.plc.ip = value;
    } else {
      st = Status::Error(err::kBadArgs, "unknown override '" + key + "'");
    }
    if (!st.ok()) return st;
  }
  config = c;
  return Status::Ok();
}

RuntimeSettings runtimeSettingsOf(const CoreConfig& config) {
  RuntimeSettings s;
  s.plc_ip = config.plc.ip;
  s.plc_port = config.plc.port;
  s.plc_unit_id = config.plc.unit_id;
  s.plc_auto_connect = config.plc.auto_connect;
  s.servo_max_dps = config.plc.servo_max_dps;
  s.default_speed_pct = config.motion.default_speed_pct;
  s.cart_speed_mms_default = config.motion.cart_speed_mms_default;
  return s;
}

void applyRuntimeSettings(CoreConfig& config, const RuntimeSettings& settings) {
  config.plc.ip = settings.plc_ip;
  config.plc.port = settings.plc_port;
  config.plc.unit_id = settings.plc_unit_id;
  config.plc.auto_connect = settings.plc_auto_connect;
  config.plc.servo_max_dps = settings.servo_max_dps;
  config.motion.default_speed_pct = settings.default_speed_pct;
  config.motion.cart_speed_mms_default = settings.cart_speed_mms_default;
}

nlohmann::json runtimeSettingsToJson(const RuntimeSettings& s) {
  return json{
      {"plc_ip", s.plc_ip},
      {"plc_port", s.plc_port},
      {"plc_unit_id", s.plc_unit_id},
      {"plc_auto_connect", s.plc_auto_connect},
      {"servo_max_dps", s.servo_max_dps},
      {"default_speed_pct", s.default_speed_pct},
      {"cart_speed_mms_default", s.cart_speed_mms_default},
  };
}

Status patchRuntimeSettings(RuntimeSettings& settings, const nlohmann::json& patch) {
  const auto bad = [](const std::string& key, const std::string& what) {
    return Status::Error(err::kBadArgs, key + ": " + what);
  };
  if (!patch.is_object()) return Status::Error(err::kBadArgs, "settings must be an object");
  RuntimeSettings s = settings;
  const auto whole = [&](const json& v, const std::string& key, long long lo, long long hi, int& out) -> Status {
    const std::string what = "must be a whole number " + std::to_string(lo) + ".." + std::to_string(hi);
    if (!v.is_number_integer()) return bad(key, what);
    if (v.is_number_unsigned() && v.get<unsigned long long>() > static_cast<unsigned long long>(hi))
      return bad(key, what);
    const long long n = v.get<long long>();
    if (n < lo || n > hi) return bad(key, what);
    out = static_cast<int>(n);
    return Status::Ok();
  };
  const auto real = [&](const json& v, const std::string& key, double lo, double hi, double& out) -> Status {
    const std::string what = "must be a number " + numText(lo) + ".." + numText(hi);
    if (!v.is_number()) return bad(key, what);
    const double d = v.get<double>();
    if (!std::isfinite(d) || d < lo || d > hi) return bad(key, what);
    out = d;
    return Status::Ok();
  };
  for (auto it = patch.begin(); it != patch.end(); ++it) {
    const std::string& key = it.key();
    const json& v = it.value();
    Status st;
    if (key == "plc_ip") {
      if (!v.is_string() || !validHostText(v.get<std::string>()))
        st = bad(key, "must be an IP address or a host name");
      else
        s.plc_ip = v.get<std::string>();
    } else if (key == "plc_port") {
      st = whole(v, key, 1, 65535, s.plc_port);
    } else if (key == "plc_unit_id") {
      st = whole(v, key, 0, 255, s.plc_unit_id);
    } else if (key == "plc_auto_connect") {
      if (!v.is_boolean()) st = bad(key, "must be true or false");
      else s.plc_auto_connect = v.get<bool>();
    } else if (key == "servo_max_dps") {
      st = real(v, key, 1.0, 100.0, s.servo_max_dps);  // as the old GUI (PAR-4)
    } else if (key == "default_speed_pct") {
      st = whole(v, key, 1, 100, s.default_speed_pct);
    } else if (key == "cart_speed_mms_default") {
      st = real(v, key, 1.0, 250.0, s.cart_speed_mms_default);
    } else {
      st = bad(key.size() > 64 ? key.substr(0, 64) : key, "unknown setting");
    }
    if (!st.ok()) return st;
  }
  settings = s;
  return Status::Ok();
}

Status loadRuntimeSettings(CoreConfig& config) {
  const std::string path = settingsPath(config);
  std::error_code exists_ec;
  if (!fs::exists(path, exists_ec)) return Status::Ok();  // first run
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    const std::string why = std::string("cannot read (") + std::strerror(errno) + ")";
    return Status{"", "settings.json is not usable: " + why +
                          "\nThe settings of the configuration file are used."};
  }
  std::stringstream ss;
  ss << in.rdbuf();
  std::string why;
  try {
    json root = json::parse(ss.str());
    if (!root.is_object()) {
      why = "the top level must be an object";
    } else {
      if (root.contains("version")) {
        if (!root["version"].is_number_integer()) why = "version: must be a whole number";
        root.erase("version");
      }
      if (why.empty()) {
        RuntimeSettings s = runtimeSettingsOf(config);
        const Status st = patchRuntimeSettings(s, root);
        if (st.ok()) {
          applyRuntimeSettings(config, s);
          return Status::Ok();
        }
        why = st.message;
      }
    }
  } catch (const json::exception& e) {
    why = std::string("not valid JSON (") + e.what() + ")";
  }
  // Corrupt: keep a copy, carry on with the configuration file's values.
  const std::string text = store::corruptFileWarning(
      path, why, "The run-time settings (PLC address, speeds) of the configuration file are used - check them "
                 "(Connection page) before connecting.");
  return Status{"", text};
}

std::string describeSettingsOverride(const RuntimeSettings& lower, const RuntimeSettings& effective) {
  std::string out;
  const auto add = [&out](const char* key, const std::string& now, const std::string& was) {
    if (now == was) return;
    out += (out.empty() ? "" : ", ") + std::string(key) + " " + now + " (configuration file: " + was + ")";
  };
  const auto flag = [](bool b) { return std::string(b ? "true" : "false"); };
  add("plc.ip", effective.plc_ip, lower.plc_ip);
  add("plc.port", std::to_string(effective.plc_port), std::to_string(lower.plc_port));
  add("plc.unit_id", std::to_string(effective.plc_unit_id), std::to_string(lower.plc_unit_id));
  add("plc.auto_connect", flag(effective.plc_auto_connect), flag(lower.plc_auto_connect));
  add("plc.servo_max_dps", numText(effective.servo_max_dps), numText(lower.servo_max_dps));
  add("motion.default_speed_pct", std::to_string(effective.default_speed_pct), std::to_string(lower.default_speed_pct));
  add("motion.cart_speed_mms_default", numText(effective.cart_speed_mms_default),
      numText(lower.cart_speed_mms_default));
  return out;
}

std::string plcEndpointText(const CoreConfig& config, const std::string& source) {
  if (config.sim.enabled)
    return "PLC simulator " + config.sim.host + ":" + std::to_string(config.sim.port) + " unit " +
           std::to_string(config.sim.unit_id) + " (SIM mode)";
  return "PLC " + config.plc.ip + ":" + std::to_string(config.plc.port) + " unit " +
         std::to_string(config.plc.unit_id) + (config.plc.auto_connect ? ", auto-connect" : "") + " (from " + source +
         ")";
}

Status saveRuntimeSettings(const CoreConfig& config) {
  json j = runtimeSettingsToJson(runtimeSettingsOf(config));
  j["version"] = kSettingsFileVersion;
  const Status st = atomicWriteText(settingsPath(config), j.dump(1) + "\n");
  if (!st.ok()) return Status::Error(err::kIo, "Settings were NOT saved (" + st.message + ")");
  return Status::Ok();
}

plc::PlcConfig plcConfigOf(const CoreConfig& config) {
  plc::PlcConfig p;
  if (config.sim.enabled) {
    p.ip = config.sim.host;
    p.port = config.sim.port;
    p.unit_id = config.sim.unit_id;
  } else {
    p.ip = config.plc.ip;
    p.port = config.plc.port;
    p.unit_id = config.plc.unit_id;
  }
  p.invert = config.plc.invert;
  p.servo_max_dps = config.plc.servo_max_dps;
  p.connect_timeout_ms = config.plc.connect_timeout_ms;
  p.response_timeout_ms = config.plc.response_timeout_ms;
  p.status_period_ms = config.plc.status_period_ms;
  p.status_period_busy_ms = config.plc.status_period_busy_ms;
  p.heartbeat_period_ms = config.plc.heartbeat_period_ms;
  p.lost_after_ms = config.plc.lost_after_ms;
  p.ack_trip_on_connect = config.plc.ack_trip_on_connect;
  p.ct_single_write = config.plc.ct_single_write;
  p.ct_shape_zero_travel = config.plc.ct_shape_zero_travel;
  p.scan_frozen_ms = config.plc.scan_frozen_ms;
  return p;
}

motion::JogOptions jogOptionsOf(const CoreConfig& config) {
  motion::JogOptions o;
  o.keepalive_timeout_ms = config.motion.jog_keepalive_timeout_ms;
  o.prefill = config.motion.cart_jog_prefill;
  return o;
}

motion::LadderOptions ladderOptionsOf(const CoreConfig& config) {
  motion::LadderOptions o;
  o.prefill = config.motion.movel_prefill;
  return o;
}

motion::PlannerTimeouts plannerTimeoutsOf(const CoreConfig& config) {
  motion::PlannerTimeouts t;
  t.cartesian_ms = config.ros.cartesian_timeout_ms;
  t.ik_ms = config.ros.ik_timeout_ms;
  t.fk_ms = config.ros.fk_timeout_ms;
  return t;
}

server::SessionConfig sessionConfigOf(const CoreConfig& config) {
  server::SessionConfig s;
  s.ttl_s = config.server.session_ttl_s;
  s.idle_s = config.server.session_idle_s;
  return s;
}

server::ServerConfig serverConfigOf(const CoreConfig& config) {
  server::ServerConfig s;
  s.bind_address = config.server.listen_address;
  s.port = static_cast<uint16_t>(config.server.port);
  s.tls.enabled = config.server.tls;
  s.tls.cert_file = config.server.tls_cert;
  s.tls.key_file = config.server.tls_key;
  s.allow_insecure_remote = config.server.allow_insecure_remote;
  s.web_root = config.server.web_root;
  s.local_role = server::roleFromName(config.server.local_role);
  s.hostnames_csv = config.server.hostnames;
  s.extra_origins_csv = config.server.extra_origins;
  s.threads = config.server.threads;
  s.command_threads = config.server.command_threads;
  s.urgent_cmds.clear();
  for (const auto& name : kUrgentCommands) s.urgent_cmds.emplace_back(name);
  s.hub.max_clients = static_cast<size_t>(config.server.max_clients);
  s.hub.max_per_user = static_cast<size_t>(config.server.max_clients_per_user);
  // the slots only loopback peers may use: 4 of the default 16, always fewer than the total
  s.hub.reserved_loopback = std::min<size_t>(4, s.hub.max_clients > 0 ? s.hub.max_clients / 4 : 0);
  s.sim = config.sim.enabled;
  return s;
}

std::string uiBuildId(const std::string& web_root) {
  std::error_code ec;
  if (web_root.empty() || !fs::is_directory(web_root, ec)) return "";
  std::vector<std::string> entries;
  const fs::path root(web_root);
  for (auto it = fs::recursive_directory_iterator(root, fs::directory_options::skip_permission_denied, ec);
       !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
    std::error_code fec;
    if (!it->is_regular_file(fec)) continue;
    struct stat st {};
    if (::stat(it->path().c_str(), &st) != 0) continue;
    entries.push_back(fs::relative(it->path(), root, fec).generic_string() + "|" + std::to_string(st.st_size) + "|" +
                      std::to_string(static_cast<long long>(st.st_mtime)));
  }
  std::sort(entries.begin(), entries.end());
  uint64_t h = 1469598103934665603ull;
  for (const auto& e : entries) h = fnv1a(h, e + "\n");
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%08x", static_cast<unsigned>((h >> 32) ^ (h & 0xFFFFFFFFull)));
  return buf;
}

}  // namespace rmc::app
