// robot_mitsu_core/store/fs_util.hpp
//
// Strict JSON reading, atomic writing and corrupt-file backup. Ports
// gui/points.py load_json_strict, atomic_write_json, backup_corrupt,
// corrupt_file_warning. Thread-safe (no shared state); callers serialise
// writes to the same path.
#pragma once

#include <string>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/result.hpp"

namespace rmc::store {

/// Read a JSON file. Refuses NaN / Infinity / -Infinity literals, numbers
/// that overflow a double (1e999) and anything that is not one JSON document.
/// Errors: io_error "cannot read (<strerror>)", invalid_file "not valid JSON
/// (<detail>)". The messages do NOT contain the file name - the caller
/// prefixes it.
Result<nlohmann::json> loadJsonStrict(const std::string& path);

/// Write `data` so that `path` always holds either the old or the complete
/// new content: temp file ".<name>.tmp-<pid>" in the SAME directory, write
/// with indent 1 (like json.dump(indent=1)), flush, fsync, keep the old
/// file's permission bits, rename over the target, fsync the directory.
/// Creates the directory when missing. A `path` that is a symbolic link is
/// followed (the link target is replaced). Non-finite numbers in `data` are
/// refused (invalid_file) before anything is written. On any error the old
/// file is untouched and the temp file removed (io_error).
Status atomicWriteJson(const std::string& path, const nlohmann::json& data);

/// Keep a copy of an unusable file as "<path>.corrupt-<n>" (first free n; an
/// identical earlier copy is reused). -> the backup path, or "" when it could
/// not be written.
std::string backupCorrupt(const std::string& path);

/// backupCorrupt() + the operator message:
///   "<basename> is not usable: <why>\nA copy was kept as <backup basename>.\n<what_now>"
/// (or "A backup copy could NOT be written.").
std::string corruptFileWarning(const std::string& path, const std::string& why, const std::string& what_now);

// ---- additions of the store implementer (nothing above was changed) -----------
//
// WHAT loadJsonStrict REFUSES beyond "not one JSON document" (all as
// invalid_file "not valid JSON (...)"): a UTF-8 byte order mark (the Python
// reader refuses it too), bytes that are not UTF-8, containers nested deeper
// than kJsonMaxDepth, a file larger than kJsonMaxBytes. A path that is not a
// regular file (directory, FIFO, device) is io_error "cannot read (...)" and
// never blocks.
inline constexpr int kJsonMaxDepth = 200;
inline constexpr long long kJsonMaxBytes = 32LL * 1024 * 1024;
// (added by the store reviewer) ... and an object with more than
// kJsonMaxObjectKeys members: the order-preserving document the stores read
// with looks a key up by a linear search, so one object with a million
// members (a 32 MiB file can hold several) would keep the loader - and the
// store's lock - busy for hours. A step has 23 members.
inline constexpr int kJsonMaxObjectKeys = 256;

/// loadJsonStrict keeping the ORDER of the object keys of the file (the plain
/// nlohmann::json sorts them). The stores read with this one, so that unknown
/// fields of a newer file go back to disk in their original order.
Result<nlohmann::ordered_json> loadJsonStrictOrdered(const std::string& path);

/// atomicWriteJson for an order-preserving document: the keys are written in
/// the order they were inserted (the Python key order of the data files).
/// Same steps, same errors.
Status atomicWriteJsonOrdered(const std::string& path, const nlohmann::ordered_json& data);

/// The primitive below both: replace `path` by `text` atomically (temp file
/// ".<name>.tmp-<pid>" in the same directory, fsync, permission bits kept,
/// rename, directory fsync). Errors: io_error, message names the step and the
/// file ("cannot write /dir/.x.json.tmp-12 (No space left on device)").
Status atomicWriteText(const std::string& path, const std::string& text);

/// os.path.realpath(path): absolute, every symbolic link followed, "." / ".."
/// removed. Components that do not exist are kept as written (the file may
/// still have to be created); a dangling link resolves to its target path.
/// Errors: io_error for a link loop (more than 40 links) or an unusable
/// current directory.
Result<std::string> resolvePath(const std::string& path);

}  // namespace rmc::store
