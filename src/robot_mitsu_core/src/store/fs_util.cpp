// store/fs_util.hpp - strict JSON reading, atomic writing, corrupt-file backup.
// Ports gui/points.py load_json_strict, atomic_write_json, backup_corrupt and
// corrupt_file_warning.
#include "robot_mitsu_core/store/fs_util.hpp"

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <string_view>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/py_compat.hpp"

namespace rmc::store {

namespace {

std::string errnoText(int e) {
  char buf[256];
  buf[0] = '\0';
  // GNU strerror_r returns the text (it may or may not use buf)
  const char* text = ::strerror_r(e, buf, sizeof(buf));
  return text != nullptr ? std::string(text) : std::string("error ") + std::to_string(e);
}

/// RAII file descriptor.
class Fd {
 public:
  explicit Fd(int fd = -1) : fd_(fd) {}
  ~Fd() { reset(); }
  Fd(const Fd&) = delete;
  Fd& operator=(const Fd&) = delete;
  int get() const { return fd_; }
  bool ok() const { return fd_ >= 0; }
  /// close and report the result (0 / errno); the descriptor is gone either way.
  int close() {
    if (fd_ < 0) return 0;
    const int rc = ::close(fd_);
    const int e = errno;
    fd_ = -1;
    return rc == 0 ? 0 : e;
  }
  void reset() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }

 private:
  int fd_;
};

int openRetry(const char* path, int flags, mode_t mode = 0) {
  for (;;) {
    const int fd = ::open(path, flags, mode);
    if (fd >= 0 || errno != EINTR) return fd;
  }
}

/// Read a regular file completely. -> 0 or errno; `too_big` when the file
/// has more than `max_bytes`. Never blocks on a FIFO / device (O_NONBLOCK +
/// "regular file" check).
int readRegularFile(const std::string& path, long long max_bytes, std::string& out, bool& too_big) {
  too_big = false;
  Fd fd(openRetry(path.c_str(), O_RDONLY | O_CLOEXEC | O_NONBLOCK));
  if (!fd.ok()) return errno;
  struct stat st {};
  if (::fstat(fd.get(), &st) != 0) return errno;
  if (S_ISDIR(st.st_mode)) return EISDIR;
  if (!S_ISREG(st.st_mode)) return EINVAL;
  if (static_cast<long long>(st.st_size) > max_bytes) {
    too_big = true;
    return 0;
  }
  out.clear();
  out.reserve(static_cast<size_t>(st.st_size));
  char buf[65536];
  for (;;) {
    const ssize_t n = ::read(fd.get(), buf, sizeof(buf));
    if (n < 0) {
      if (errno == EINTR) continue;
      return errno;
    }
    if (n == 0) break;
    out.append(buf, static_cast<size_t>(n));
    if (static_cast<long long>(out.size()) > max_bytes) {  // grew while we read
      too_big = true;
      return 0;
    }
  }
  return 0;
}

/// What one pass over a JSON text finds out before the parser is let loose on
/// it (brackets and colons inside strings do not count). Works on any byte
/// sequence; a malformed text just gives some answer and is refused by the
/// parser afterwards.
struct ShapeScan {
  bool too_deep{false};       ///< containers nested deeper than kJsonMaxDepth
  bool too_many_keys{false};  ///< one object with more than kJsonMaxObjectKeys members
};

ShapeScan scanShape(std::string_view text) {
  ShapeScan out;
  // members seen so far in each open container; -1 marks an array. Never
  // grows beyond kJsonMaxDepth + 1 entries: the scan stops there.
  std::vector<int> open;
  open.reserve(static_cast<size_t>(kJsonMaxDepth) + 1);
  bool in_string = false;
  bool escaped = false;
  for (const char c : text) {
    if (in_string) {
      if (escaped) {
        escaped = false;
      } else if (c == '\\') {
        escaped = true;
      } else if (c == '"') {
        in_string = false;
      }
      continue;
    }
    if (c == '"') {
      in_string = true;
    } else if (c == '[' || c == '{') {
      if (static_cast<int>(open.size()) >= kJsonMaxDepth) {
        out.too_deep = true;
        return out;
      }
      open.push_back(c == '{' ? 0 : -1);
    } else if (c == ']' || c == '}') {
      if (!open.empty()) open.pop_back();
    } else if (c == ':') {  // one per member of the innermost object
      if (!open.empty() && open.back() >= 0 && ++open.back() > kJsonMaxObjectKeys) {
        out.too_many_keys = true;
        return out;
      }
    }
  }
  return out;
}

/// "[json.exception.parse_error.101] parse error at ..." -> "parse error at ..."
std::string parserDetail(const char* what) {
  std::string text = what != nullptr ? what : "";
  if (!text.empty() && text.front() == '[') {
    const size_t close = text.find("] ");
    if (close != std::string::npos) text.erase(0, close + 2);
  }
  return text;
}

template <class J>
Result<J> loadImpl(const std::string& path) {
  std::string text;
  bool too_big = false;
  try {
    const int e = readRegularFile(path, kJsonMaxBytes, text, too_big);
    if (e == EINVAL) return Status::Error(err::kIo, "cannot read (not a regular file)");
    if (e != 0) return Status::Error(err::kIo, "cannot read (" + errnoText(e) + ")");
  } catch (const std::exception& ex) {  // std::bad_alloc
    return Status::Error(err::kIo, std::string("cannot read (") + ex.what() + ")");
  }
  if (too_big)
    return Status::Error(err::kInvalidFile, "not valid JSON (file is larger than " +
                                                std::to_string(kJsonMaxBytes / (1024 * 1024)) + " MiB)");
  if (text.size() >= 3 && static_cast<unsigned char>(text[0]) == 0xEF &&
      static_cast<unsigned char>(text[1]) == 0xBB && static_cast<unsigned char>(text[2]) == 0xBF)
    return Status::Error(err::kInvalidFile, "not valid JSON (unexpected UTF-8 byte order mark)");
  // a NUL byte is never valid JSON text (not even inside a string), but the
  // parser below takes it for the end of the input: "{...}\0garbage" would load
  if (const size_t nul = text.find('\0'); nul != std::string::npos)
    return Status::Error(err::kInvalidFile,
                         "not valid JSON (NUL byte at offset " + std::to_string(nul) + ")");
  const ShapeScan shape = scanShape(text);
  if (shape.too_deep)
    return Status::Error(err::kInvalidFile,
                         "not valid JSON (nested deeper than " + std::to_string(kJsonMaxDepth) + " levels)");
  // the order-preserving document finds a key by a linear search: without
  // this limit one object with a million members takes hours to build
  if (shape.too_many_keys)
    return Status::Error(err::kInvalidFile, "not valid JSON (an object with more than " +
                                                std::to_string(kJsonMaxObjectKeys) + " members)");
  try {
    // exceptions on; comments off; NaN / Infinity are not JSON for this
    // parser, and a number that overflows a double is out_of_range.406
    J doc = J::parse(text.begin(), text.end(), nullptr, true, false);
    return doc;
  } catch (const nlohmann::json::exception& ex) {
    return Status::Error(err::kInvalidFile, "not valid JSON (" + parserDetail(ex.what()) + ")");
  } catch (const std::exception& ex) {  // std::bad_alloc
    return Status::Error(err::kInvalidFile, std::string("not valid JSON (") + ex.what() + ")");
  }
}

std::string dirName(const std::string& path) {
  const size_t slash = path.rfind('/');
  if (slash == std::string::npos) return ".";
  if (slash == 0) return "/";
  return path.substr(0, slash);
}

std::string baseName(const std::string& path) {
  const size_t slash = path.rfind('/');
  return slash == std::string::npos ? path : path.substr(slash + 1);
}

/// os.makedirs(folder, exist_ok=True). -> 0 or errno.
int makeDirs(const std::string& folder) {
  struct stat st {};
  if (::stat(folder.c_str(), &st) == 0) return S_ISDIR(st.st_mode) ? 0 : ENOTDIR;
  if (errno != ENOENT) return errno;
  const std::string parent = dirName(folder);
  if (parent != folder && parent != ".") {
    const int e = makeDirs(parent);  // depth = number of missing components (bounded by PATH_MAX)
    if (e != 0) return e;
  }
  if (::mkdir(folder.c_str(), 0777) != 0 && errno != EEXIST) return errno;
  return 0;
}

/// write() everything. -> 0 or errno.
int writeAll(int fd, const char* data, size_t size) {
  size_t done = 0;
  while (done < size) {
    const ssize_t n = ::write(fd, data + done, size - done);
    if (n < 0) {
      if (errno == EINTR) continue;
      return errno;
    }
    if (n == 0) return EIO;
    done += static_cast<size_t>(n);
  }
  return 0;
}

int fsyncRetry(int fd) {
  for (;;) {
    if (::fsync(fd) == 0) return 0;
    if (errno != EINTR) return errno;
  }
}

/// filecmp.cmp(a, b, shallow=False): same size and same bytes.
bool filesIdentical(const std::string& a, const std::string& b) {
  Fd fa(openRetry(a.c_str(), O_RDONLY | O_CLOEXEC | O_NONBLOCK));
  Fd fb(openRetry(b.c_str(), O_RDONLY | O_CLOEXEC | O_NONBLOCK));
  if (!fa.ok() || !fb.ok()) return false;
  struct stat sa {};
  struct stat sb {};
  if (::fstat(fa.get(), &sa) != 0 || ::fstat(fb.get(), &sb) != 0) return false;
  if (!S_ISREG(sa.st_mode) || !S_ISREG(sb.st_mode) || sa.st_size != sb.st_size) return false;
  std::vector<char> ba(65536);
  std::vector<char> bb(65536);
  for (;;) {
    ssize_t na;
    do {
      na = ::read(fa.get(), ba.data(), ba.size());
    } while (na < 0 && errno == EINTR);
    if (na < 0) return false;
    size_t got = 0;  // the same number of bytes from b
    while (got < static_cast<size_t>(na)) {
      const ssize_t nb = ::read(fb.get(), bb.data() + got, static_cast<size_t>(na) - got);
      if (nb < 0) {
        if (errno == EINTR) continue;
        return false;
      }
      if (nb == 0) return false;
      got += static_cast<size_t>(nb);
    }
    if (na == 0) {  // a is at its end: b must be too
      char extra;
      ssize_t nb;
      do {
        nb = ::read(fb.get(), &extra, 1);
      } while (nb < 0 && errno == EINTR);
      return nb == 0;
    }
    if (std::memcmp(ba.data(), bb.data(), static_cast<size_t>(na)) != 0) return false;
  }
}

/// shutil.copy2(src, dst) into a NEW file. -> 0, EEXIST (dst appeared
/// meanwhile) or another errno; a partial copy is removed.
int copyToNewFile(const std::string& src, const std::string& dst) {
  Fd in(openRetry(src.c_str(), O_RDONLY | O_CLOEXEC | O_NONBLOCK));
  if (!in.ok()) return errno;
  struct stat st {};
  if (::fstat(in.get(), &st) != 0) return errno;
  if (!S_ISREG(st.st_mode)) return S_ISDIR(st.st_mode) ? EISDIR : EINVAL;
  Fd out(openRetry(dst.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600));
  if (!out.ok()) return errno;
  int e = 0;
  std::vector<char> buf(65536);
  for (;;) {
    const ssize_t n = ::read(in.get(), buf.data(), buf.size());
    if (n < 0) {
      if (errno == EINTR) continue;
      e = errno;
      break;
    }
    if (n == 0) break;
    e = writeAll(out.get(), buf.data(), static_cast<size_t>(n));
    if (e != 0) break;
  }
  if (e == 0 && ::fchmod(out.get(), st.st_mode & 07777) != 0) e = errno;
  if (e == 0) {
    const struct timespec times[2] = {st.st_atim, st.st_mtim};
    ::futimens(out.get(), times);  // best effort, like copystat
    e = fsyncRetry(out.get());
  }
  const int ce = out.close();
  if (e == 0) e = ce;
  if (e != 0) ::unlink(dst.c_str());
  return e;
}

bool pathExists(const std::string& path) {  // os.path.exists: follows links
  struct stat st {};
  return ::stat(path.c_str(), &st) == 0;
}

template <class J>
Status writeJsonImpl(const std::string& path, const J& data) {
  Result<std::string> text = py::dumpIndent1(data);  // refuses NaN / Infinity BEFORE anything is written
  if (!text.ok()) return text.status();
  return atomicWriteText(path, text.value());
}

}  // namespace

Result<nlohmann::json> loadJsonStrict(const std::string& path) { return loadImpl<nlohmann::json>(path); }

Result<nlohmann::ordered_json> loadJsonStrictOrdered(const std::string& path) {
  return loadImpl<nlohmann::ordered_json>(path);
}

Result<std::string> resolvePath(const std::string& path) {
  if (path.empty()) return Status::Error(err::kIo, "empty path");
  if (path.find('\0') != std::string::npos) return Status::Error(err::kIo, "path contains a NUL byte");
  std::deque<std::string> todo;
  const auto pushFront = [&todo](const std::string& text) {
    std::vector<std::string> parts;
    size_t start = 0;
    while (start <= text.size()) {
      const size_t slash = text.find('/', start);
      const size_t end = slash == std::string::npos ? text.size() : slash;
      if (end > start) parts.emplace_back(text, start, end - start);
      if (slash == std::string::npos) break;
      start = slash + 1;
    }
    todo.insert(todo.begin(), parts.begin(), parts.end());
  };
  std::string resolved;  // "" stands for "/"
  if (path.front() != '/') {
    std::vector<char> cwd(4096);
    for (;;) {
      if (::getcwd(cwd.data(), cwd.size()) != nullptr) break;
      if (errno != ERANGE || cwd.size() > (1u << 20))
        return Status::Error(err::kIo, "cannot resolve " + path + " (current directory: " + errnoText(errno) + ")");
      cwd.resize(cwd.size() * 2);
    }
    pushFront(path);
    pushFront(cwd.data());
  } else {
    pushFront(path);
  }
  int links = 0;
  while (!todo.empty()) {
    const std::string part = std::move(todo.front());
    todo.pop_front();
    if (part == ".") continue;
    if (part == "..") {
      const size_t slash = resolved.rfind('/');
      if (slash != std::string::npos) resolved.erase(slash);
      continue;
    }
    const std::string candidate = resolved + "/" + part;
    struct stat st {};
    if (::lstat(candidate.c_str(), &st) != 0 || !S_ISLNK(st.st_mode)) {
      resolved = candidate;  // a real entry, or one that does not exist (yet)
      continue;
    }
    if (++links > 40)
      return Status::Error(err::kIo, "cannot resolve " + path + " (" + errnoText(ELOOP) + ")");
    std::vector<char> target(static_cast<size_t>(st.st_size > 0 ? st.st_size : 256) + 1);
    ssize_t n = 0;
    for (;;) {
      n = ::readlink(candidate.c_str(), target.data(), target.size());
      if (n < 0) return Status::Error(err::kIo, "cannot resolve " + path + " (" + errnoText(errno) + ")");
      if (static_cast<size_t>(n) < target.size()) break;
      if (target.size() > (1u << 20)) return Status::Error(err::kIo, "cannot resolve " + path + " (link too long)");
      target.resize(target.size() * 2);
    }
    const std::string link(target.data(), static_cast<size_t>(n));
    if (!link.empty() && link.front() == '/') resolved.clear();
    pushFront(link);
  }
  return resolved.empty() ? std::string("/") : resolved;
}

Status atomicWriteText(const std::string& path_in, const std::string& text) {
  Result<std::string> real = resolvePath(path_in);
  if (!real.ok()) return Status::Error(err::kIo, "cannot write " + path_in + ": " + real.message());
  const std::string& path = real.value();
  const std::string folder = dirName(path);
  if (const int e = makeDirs(folder); e != 0)
    return Status::Error(err::kIo, "cannot create the directory " + folder + " (" + errnoText(e) + ")");
  const std::string tmp = folder + (folder == "/" ? "" : "/") + "." + baseName(path) + ".tmp-" +
                          std::to_string(static_cast<long long>(::getpid()));

  const auto fail = [&tmp](const std::string& what, int e) {
    ::unlink(tmp.c_str());
    return Status::Error(err::kIo, what + " (" + errnoText(e) + ")");
  };

  // a left-over temp file of a crashed run is truncated; a link planted under
  // that name is not followed
  constexpr int kTmpFlags = O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW;
  int raw = openRetry(tmp.c_str(), kTmpFlags, 0666);
  if (raw < 0 && errno == ELOOP && ::unlink(tmp.c_str()) == 0) raw = openRetry(tmp.c_str(), kTmpFlags, 0666);
  if (raw < 0) return Status::Error(err::kIo, "cannot create " + tmp + " (" + errnoText(errno) + ")");
  Fd fd(raw);
  if (const int e = writeAll(fd.get(), text.data(), text.size()); e != 0) return fail("cannot write " + tmp, e);
  if (const int e = fsyncRetry(fd.get()); e != 0) return fail("cannot flush " + tmp + " to the disk", e);
  struct stat old {};
  if (::stat(path.c_str(), &old) == 0) {  // keep the file's permission bits; no old file = keep the default
    if (::fchmod(fd.get(), old.st_mode & 07777) != 0) return fail("cannot set the permissions of " + tmp, errno);
  }
  if (const int e = fd.close(); e != 0) return fail("cannot close " + tmp, e);
  if (::rename(tmp.c_str(), path.c_str()) != 0) return fail("cannot replace " + path, errno);

  // make the rename itself durable; the new content is in place either way
  // (the reference ignores a failure here as well)
  Fd dir(openRetry(folder.c_str(), O_RDONLY | O_CLOEXEC | O_DIRECTORY));
  if (dir.ok()) (void)fsyncRetry(dir.get());
  return Status::Ok();
}

Status atomicWriteJson(const std::string& path, const nlohmann::json& data) { return writeJsonImpl(path, data); }

Status atomicWriteJsonOrdered(const std::string& path, const nlohmann::ordered_json& data) {
  return writeJsonImpl(path, data);
}

std::string backupCorrupt(const std::string& path) {
  constexpr int kMaxCopies = 9999;  // bounded: beyond this "could not be written"
  for (int n = 1; n <= kMaxCopies; ++n) {
    const std::string candidate = path + ".corrupt-" + std::to_string(n);
    if (pathExists(candidate)) {
      if (filesIdentical(path, candidate)) return candidate;  // the same bad file again: no second copy
      continue;
    }
    const int e = copyToNewFile(path, candidate);
    if (e == 0) return candidate;
    if (e == EEXIST) continue;  // somebody created it meanwhile (or a dangling link sits there): next number
    return "";
  }
  return "";
}

std::string corruptFileWarning(const std::string& path, const std::string& why, const std::string& what_now) {
  const std::string kept = backupCorrupt(path);
  std::string text = baseName(path) + " is not usable: " + why + "\n";
  if (!kept.empty())
    text += "A copy was kept as " + baseName(kept) + ".\n";
  else
    text += "A backup copy could NOT be written.\n";
  text += what_now;
  return text;
}

}  // namespace rmc::store
