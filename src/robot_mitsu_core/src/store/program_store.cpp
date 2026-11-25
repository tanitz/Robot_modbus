// store/program_store.hpp - the programs directory. Ports gui/program_ui.py
// program_path, load_program_file, ProgramPanel._program_names /
// _save_program and the delete of ProgramPickDialog.
#include "robot_mitsu_core/store/program_store.hpp"

#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <utility>

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/store/fs_util.hpp"
#include "robot_mitsu_core/store/json_file.hpp"
#include "robot_mitsu_core/store/py_compat.hpp"
#include "robot_mitsu_core/store/validate.hpp"

namespace rmc::store {

namespace {

constexpr std::string_view kSuffix = ".json";

std::string errnoText(int e) {
  char buf[256];
  buf[0] = '\0';
  const char* text = ::strerror_r(e, buf, sizeof(buf));
  return text != nullptr ? std::string(text) : std::string("error ") + std::to_string(e);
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

/// program_path(name) for the directory `dir`.
Result<std::string> pathIn(const std::string& dir, const std::string& name) {
  if (Status st = checkProgramName(name); !st.ok()) return st;
  const Result<std::string> root = resolvePath(dir);
  if (!root.ok())
    return Status::Error(err::kBadName, "program " + py::reprStr(name) + ": the programs directory " + dir +
                                            " cannot be resolved (" + root.message() + ")");
  const std::string joined = root.value() + (root.value() == "/" ? "" : "/") + name + std::string(kSuffix);
  const Result<std::string> path = resolvePath(joined);
  // the resolved file must sit directly in that folder: no '../x', no
  // absolute path, no link pointing elsewhere
  if (!path.ok() || dirName(path.value()) != root.value())
    return Status::Error(err::kBadName,
                         "program " + py::reprStr(name) + " is not a file inside " + root.value());
  return path.value();
}

}  // namespace

namespace {

/// A FIFO (ticket) lock. Integration round: with a plain std::mutex a thread
/// that unlocks and locks again at once (a reader / lister in a loop) wins
/// against the waiters every time on glibc - two `save` calls starved for
/// more than 10 minutes behind two readers, a lister and a deleter
/// (ProgramStore.ConcurrentUseIsSafe hung on the integration PC). Every call
/// is served in arrival order now, so a save waits at most for the calls that
/// came before it.
class FairMutex {
 public:
  void lock() {
    std::unique_lock<std::mutex> lk(m_);
    const uint64_t mine = next_++;
    cv_.wait(lk, [&] { return serving_ == mine; });
  }
  void unlock() {
    {
      std::lock_guard<std::mutex> lk(m_);
      ++serving_;
    }
    cv_.notify_all();
  }

 private:
  std::mutex m_;
  std::condition_variable cv_;
  uint64_t next_{0};
  uint64_t serving_{0};
};

}  // namespace

struct ProgramStore::Impl {
  explicit Impl(std::string d) : dir(std::move(d)) {}
  const std::string dir;
  mutable FairMutex mutex;  // one critical section per call, served in arrival order
};

ProgramStore::ProgramStore(std::string dir) : impl_(new Impl(std::move(dir))) {}
ProgramStore::~ProgramStore() = default;

const std::string& ProgramStore::dir() const { return impl_->dir; }

Result<std::string> ProgramStore::pathFor(const std::string& name) const {
  std::lock_guard<FairMutex> lock(impl_->mutex);
  return pathIn(impl_->dir, name);
}

std::vector<ProgramInfo> ProgramStore::list() const {
  std::lock_guard<FairMutex> lock(impl_->mutex);
  std::vector<ProgramInfo> out;
  DIR* d = ::opendir(impl_->dir.c_str());
  if (d == nullptr) return out;  // unreadable / missing directory = no programs
  for (;;) {
    errno = 0;
    const struct dirent* entry = ::readdir(d);
    if (entry == nullptr) break;
    const std::string_view file(entry->d_name);
    if (file.size() <= kSuffix.size() || file.substr(file.size() - kSuffix.size()) != kSuffix) continue;
    std::string name(file.substr(0, file.size() - kSuffix.size()));
    if (!checkProgramName(name).ok()) continue;
    struct stat st {};
    if (::fstatat(::dirfd(d), entry->d_name, &st, 0) != 0 || !S_ISREG(st.st_mode)) continue;  // dangling link, folder
    ProgramInfo info;
    info.name = std::move(name);
    info.mtime_s = static_cast<int64_t>(st.st_mtime);
    info.size_bytes = static_cast<int64_t>(st.st_size);
    out.push_back(std::move(info));
  }
  ::closedir(d);
  std::sort(out.begin(), out.end(), [](const ProgramInfo& a, const ProgramInfo& b) { return a.name < b.name; });
  return out;
}

bool ProgramStore::exists(const std::string& name) const {
  std::lock_guard<FairMutex> lock(impl_->mutex);
  const Result<std::string> path = pathIn(impl_->dir, name);
  if (!path.ok()) return false;
  struct stat st {};
  return ::stat(path.value().c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

Result<Program> ProgramStore::load(const std::string& name) const {
  std::lock_guard<FairMutex> lock(impl_->mutex);
  const Result<std::string> path = pathIn(impl_->dir, name);
  if (!path.ok()) return path.status();
  const std::string fname = baseName(path.value());
  struct stat st {};
  if (::stat(path.value().c_str(), &st) != 0 && (errno == ENOENT || errno == ENOTDIR))
    return Status::Error(err::kNotFound, fname + ": cannot read (" + errnoText(ENOENT) + ")");
  Result<nlohmann::ordered_json> data = loadJsonStrictOrdered(path.value());
  if (!data.ok()) return Status::Error(data.code(), fname + ": " + data.message());
  Result<ParsedProgram> parsed = parseProgramOrdered(data.value());
  if (!parsed.ok()) return Status::Error(parsed.code(), fname + ": " + parsed.message());
  Program program;
  program.name = name;
  program.version = parsed.value().version;
  program.steps = std::move(parsed.value().steps);
  program.extra_json = std::move(parsed.value().extra_json);
  program.warnings = std::move(parsed.value().warnings);
  return program;
}

Status ProgramStore::save(const std::string& name, const Program& program, bool overwrite) {
  std::lock_guard<FairMutex> lock(impl_->mutex);
  const Result<std::string> path = pathIn(impl_->dir, name);
  if (!path.ok()) return path.status();

  // never write a file the loader would refuse: parse_program is the one
  // definition of a valid program, so a bad step is found NOW, while it can
  // still be edited, not at the next load
  if (const std::string why = checkExtraJson(program.extra_json); !why.empty())
    return Status::Error(err::kInvalidFile, "Not saved: the unknown top-level fields kept with the program " + why);
  for (size_t i = 0; i < program.steps.size(); ++i)
    if (const std::string why = checkExtraJson(program.steps[i].extra_json); !why.empty())
      return Status::Error(err::kInvalidFile, "Not saved: step " + std::to_string(i + 1) +
                                                  ": the unknown fields kept with this step " + why);
  nlohmann::ordered_json doc;
  try {
    doc = programToFileJsonOrdered(program);
  } catch (const std::exception& ex) {
    return Status::Error(err::kInvalidFile, std::string("Not saved: the program cannot be serialised (") +
                                                ex.what() + ")");
  }
  if (const Result<ParsedProgram> check = parseProgramOrdered(doc); !check.ok())
    return Status::Error(err::kInvalidFile, "Not saved: " + check.message());

  if (!overwrite) {
    struct stat st {};
    if (::lstat(path.value().c_str(), &st) == 0)
      return Status::Error(err::kExists, "'" + name + "' already exists");
  }
  const Status written = atomicWriteJsonOrdered(path.value(), doc);
  if (!written.ok()) {
    if (written.code == err::kInvalidFile) return Status::Error(err::kInvalidFile, "Not saved: " + written.message);
    return Status::Error(err::kIo, "'" + name + "' was NOT saved: " + written.message);
  }
  return Status::Ok();
}

Status ProgramStore::remove(const std::string& name) {
  std::lock_guard<FairMutex> lock(impl_->mutex);
  const Result<std::string> path = pathIn(impl_->dir, name);
  if (!path.ok()) return path.status();
  // the entry of THIS directory is removed (a link inside the folder goes,
  // the file it points to stays), as os.remove(PROGRAMS_DIR/name.json) did
  const std::string entry = dirName(path.value()) + (dirName(path.value()) == "/" ? "" : "/") + name +
                            std::string(kSuffix);
  if (::unlink(entry.c_str()) != 0) {
    const int e = errno;
    if (e == ENOENT || e == ENOTDIR)
      return Status::Error(err::kNotFound, "program '" + name + "' does not exist");
    return Status::Error(err::kIo, "program '" + name + "' was NOT deleted (" + errnoText(e) + ")");
  }
  // make the removal durable (best effort, like the directory fsync of a save)
  const int dfd = ::open(dirName(entry).c_str(), O_RDONLY | O_CLOEXEC | O_DIRECTORY);
  if (dfd >= 0) {
    (void)::fsync(dfd);
    ::close(dfd);
  }
  return Status::Ok();
}

}  // namespace rmc::store
