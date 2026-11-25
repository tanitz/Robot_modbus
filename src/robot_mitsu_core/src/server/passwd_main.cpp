// robot_mitsu_passwd - account tool for the users file (server/auth.hpp).
//
// CLI CONTRACT (binding):
//   robot_mitsu_passwd --file <users.json> list
//   robot_mitsu_passwd --file <users.json> add <name> --role viewer|operator|engineer
//   robot_mitsu_passwd --file <users.json> passwd <name>
//   robot_mitsu_passwd --file <users.json> role <name> viewer|operator|engineer
//   robot_mitsu_passwd --file <users.json> disable|enable <name>
//   robot_mitsu_passwd --file <users.json> remove <name>
//   robot_mitsu_passwd --file <users.json> verify <name>     (exit 0 = password ok)
// The password is read from the terminal without echo (twice for add /
// passwd), or from stdin (one line) when --password-stdin is given. It is
// NEVER taken from argv. Without --file the default is $ROBOT_MITSU_USERS,
// else ~/.config/robot_mitsu_core/users.json - rmc::server::defaultUsersFile(),
// the core's default for an empty server.users_file. The directory is created with mode 0700, the file is
// written with mode 0600 (UserDb does both, with the same code the core uses).
// Exit codes: 0 ok, 1 refused (message on stderr), 2 usage error.
// Options may stand anywhere on the command line.
#include <fcntl.h>
#include <pwd.h>
#include <signal.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

#include <openssl/crypto.h>

#include "robot_mitsu_core/server/auth.hpp"

namespace {

using rmc::server::AuthStatus;
using rmc::server::Role;
using rmc::server::UserDb;

constexpr int kOk = 0;
constexpr int kRefused = 1;
constexpr int kUsage = 2;

// terminal state to restore when the user presses Ctrl-C at the prompt
int g_tty_fd = -1;
struct termios g_tty_saved {};
volatile sig_atomic_t g_tty_echo_off = 0;

void restoreTerminalOnSignal(int sig) {
  if (g_tty_echo_off) tcsetattr(g_tty_fd, TCSANOW, &g_tty_saved);
  const char nl = '\n';
  if (g_tty_fd >= 0) (void)!::write(g_tty_fd, &nl, 1);
  _exit(128 + sig);
}

int usage(const char* why) {
  if (why != nullptr && *why != '\0') std::fprintf(stderr, "robot_mitsu_passwd: %s\n", why);
  std::fprintf(stderr,
               "usage: robot_mitsu_passwd [--file <users.json>] [--password-stdin] <command>\n"
               "  list\n"
               "  add <name> --role viewer|operator|engineer\n"
               "  passwd <name>\n"
               "  role <name> viewer|operator|engineer\n"
               "  disable <name> | enable <name>\n"
               "  remove <name>\n"
               "  verify <name>            exit 0 = password ok\n"
               "Default file: $ROBOT_MITSU_USERS, else ~/.config/robot_mitsu_core/users.json\n");
  return kUsage;
}

/// The same default the core uses (auth.hpp defaultUsersFile()).
std::string defaultFile() { return rmc::server::defaultUsersFile(); }

void wipe(std::string& secret) {
  if (!secret.empty()) OPENSSL_cleanse(secret.data(), secret.size());
  secret.clear();
}

/// One line from `fd` (without the line end). nullopt on EOF before any byte
/// or a read error. Bounded: more than 4 KiB is refused.
std::optional<std::string> readLine(int fd) {
  std::string line;
  for (;;) {
    char c = 0;
    const ssize_t n = ::read(fd, &c, 1);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) {
      if (line.empty()) return std::nullopt;
      break;
    }
    if (c == '\n') break;
    line.push_back(c);
    if (line.size() > 4096) {
      wipe(line);
      return std::nullopt;
    }
  }
  if (!line.empty() && line.back() == '\r') line.pop_back();
  return line;
}

/// Prompt on the terminal, read without echo.
std::optional<std::string> readHidden(const char* prompt) {
  const int fd = ::open("/dev/tty", O_RDWR | O_CLOEXEC | O_NOCTTY);
  if (fd < 0) {
    std::fprintf(stderr, "robot_mitsu_passwd: no terminal to read the password from (use --password-stdin)\n");
    return std::nullopt;
  }
  (void)!::write(fd, prompt, std::strlen(prompt));
  struct termios saved {};
  const bool have_termios = tcgetattr(fd, &saved) == 0;
  if (have_termios) {
    g_tty_fd = fd;
    g_tty_saved = saved;
    struct termios quiet = saved;
    quiet.c_lflag &= static_cast<tcflag_t>(~(ECHO | ECHONL));
    quiet.c_lflag |= ICANON;
    g_tty_echo_off = 1;
    if (tcsetattr(fd, TCSAFLUSH, &quiet) != 0) {
      g_tty_echo_off = 0;
      ::close(fd);
      std::fprintf(stderr, "robot_mitsu_passwd: can not switch the terminal echo off\n");
      return std::nullopt;
    }
  }
  std::optional<std::string> line = readLine(fd);
  if (have_termios) {
    tcsetattr(fd, TCSAFLUSH, &saved);
    g_tty_echo_off = 0;
  }
  (void)!::write(fd, "\n", 1);
  g_tty_fd = -1;
  ::close(fd);
  return line;
}

/// The password: one line of stdin, or the terminal (twice when `confirm`).
std::optional<std::string> readPassword(bool from_stdin, bool confirm, const char* prompt) {
  if (from_stdin) {
    std::optional<std::string> line = readLine(STDIN_FILENO);
    if (!line) std::fprintf(stderr, "robot_mitsu_passwd: no password on stdin\n");
    return line;
  }
  std::optional<std::string> first = readHidden(prompt);
  if (!first) return std::nullopt;
  if (!confirm) return first;
  std::optional<std::string> second = readHidden("Repeat the password: ");
  if (!second) {
    wipe(*first);
    return std::nullopt;
  }
  const bool same = first->size() == second->size() &&
                    CRYPTO_memcmp(first->data(), second->data(), first->size()) == 0;
  wipe(*second);
  if (!same) {
    wipe(*first);
    std::fprintf(stderr, "robot_mitsu_passwd: the two passwords differ - nothing changed\n");
    return std::nullopt;
  }
  return first;
}

int report(const AuthStatus& status, const std::string& done) {
  if (!status.ok) {
    std::fprintf(stderr, "robot_mitsu_passwd: %s (%s)\n", status.text.c_str(), status.code.c_str());
    return kRefused;
  }
  std::printf("%s\n", done.c_str());
  return kOk;
}

Role parseRole(const std::string& text) { return rmc::server::roleFromName(text); }

}  // namespace

int main(int argc, char** argv) {
  std::string file;
  std::string role_option;
  bool password_stdin = false;
  std::vector<std::string> positional;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--file" || arg == "--role") {
      if (i + 1 >= argc) return usage((arg + " needs a value").c_str());
      (arg == "--file" ? file : role_option) = argv[++i];
    } else if (arg.rfind("--file=", 0) == 0) {
      file = arg.substr(7);
    } else if (arg.rfind("--role=", 0) == 0) {
      role_option = arg.substr(7);
    } else if (arg == "--password-stdin") {
      password_stdin = true;
    } else if (arg == "-h" || arg == "--help") {
      usage(nullptr);
      return kOk;
    } else if (arg.size() > 1 && arg[0] == '-') {
      return usage(("unknown option " + arg + " (a password is never taken from the command line)").c_str());
    } else {
      positional.push_back(arg);
    }
  }
  if (positional.empty()) return usage("no command");
  const std::string command = positional[0];
  if (file.empty()) file = defaultFile();
  if (file.empty()) return usage("no users file: pass --file or set ROBOT_MITSU_USERS");

  struct sigaction sa {};
  sa.sa_handler = restoreTerminalOnSignal;
  sigemptyset(&sa.sa_mask);
  for (int sig : {SIGINT, SIGTERM, SIGHUP, SIGQUIT}) sigaction(sig, &sa, nullptr);

  auto needArgs = [&](size_t n) { return positional.size() == n; };
  if (command == "list") {
    if (!needArgs(1)) return usage("list takes no argument");
  } else if (command == "add" || command == "passwd" || command == "disable" || command == "enable" ||
             command == "remove" || command == "verify") {
    if (!needArgs(2)) return usage((command + " takes exactly one user name").c_str());
  } else if (command == "role") {
    if (!needArgs(3)) return usage("role takes a user name and a role");
  } else {
    return usage(("unknown command '" + command + "'").c_str());
  }
  if (!role_option.empty() && command != "add") return usage("--role belongs to add");

  UserDb db(file);
  const AuthStatus loaded = db.load();
  if (!loaded.ok) {
    std::fprintf(stderr, "robot_mitsu_passwd: %s (%s)\n", loaded.text.c_str(), loaded.code.c_str());
    return kRefused;
  }

  if (command == "list") {
    const auto users = db.list();
    if (users.empty()) std::printf("(no accounts in %s)\n", file.c_str());
    for (const auto& u : users)
      std::printf("%-32s %-9s%s\n", u.name.c_str(), rmc::server::roleName(u.role), u.disabled ? " disabled" : "");
    return kOk;
  }

  const std::string name = positional[1];
  if (command == "add") {
    if (role_option.empty()) return usage("add needs --role viewer|operator|engineer");
    const Role role = parseRole(role_option);
    if (role == Role::None) return usage("--role must be viewer, operator or engineer");
    const AuthStatus valid = rmc::server::checkUserName(name);
    if (!valid.ok) return report(valid, "");
    if (db.find(name)) return report(AuthStatus::Error("exists", "user \"" + name + "\" already exists"), "");
    std::optional<std::string> password = readPassword(password_stdin, true, "New password: ");
    if (!password) return kRefused;
    const AuthStatus status = db.add(name, *password, role);
    wipe(*password);
    return report(status, "added " + name + " (" + rmc::server::roleName(role) + ") to " + file);
  }
  if (command == "passwd") {
    if (!db.find(name)) return report(AuthStatus::Error("not_found", "user \"" + name + "\" does not exist"), "");
    std::optional<std::string> password = readPassword(password_stdin, true, "New password: ");
    if (!password) return kRefused;
    const AuthStatus status = db.setPassword(name, *password);
    wipe(*password);
    return report(status, "password of " + name + " changed (the core closes its sessions within 5 s)");
  }
  if (command == "verify") {
    std::optional<std::string> password = readPassword(password_stdin, false, "Password: ");
    if (!password) return kRefused;
    const Role role = db.verify(name, *password);
    wipe(*password);
    if (role == Role::None) {
      std::fprintf(stderr, "robot_mitsu_passwd: wrong user or password\n");
      return kRefused;
    }
    std::printf("ok: %s (%s)\n", name.c_str(), rmc::server::roleName(role));
    return kOk;
  }
  if (command == "role") {
    const Role role = parseRole(positional[2]);
    if (role == Role::None) return usage("the role must be viewer, operator or engineer");
    return report(db.setRole(name, role), "role of " + name + " is now " + rmc::server::roleName(role));
  }
  if (command == "disable" || command == "enable") {
    const bool disable = command == "disable";
    return report(db.setDisabled(name, disable), name + (disable ? " disabled" : " enabled"));
  }
  // remove
  return report(db.remove(name), "removed " + name);
}
