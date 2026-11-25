// robot_mitsu_core/store/program_store.hpp
//
// Programs directory: name -> path rule, list, load, save (atomic), delete.
// Ports gui/program_ui.py program_path, load_program_file,
// ProgramPanel._program_names / _save_program and the delete of
// ProgramPickDialog.
//
// THREADING: thread-safe (one internal mutex; each call is one critical
// section). Calls do file I/O: fine on a server thread (files are small), not
// on the PLC I/O thread.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "robot_mitsu_core/common/result.hpp"
#include "robot_mitsu_core/store/types.hpp"

namespace rmc::store {

struct ProgramInfo {
  std::string name;        ///< without ".json"
  int64_t mtime_s{0};      ///< modification time, seconds since the epoch
  int64_t size_bytes{0};
};

class ProgramStore {
 public:
  /// `dir` = the programs directory (<data_dir>/programs). It is created on
  /// the first save, not here.
  explicit ProgramStore(std::string dir);
  ~ProgramStore();
  ProgramStore(const ProgramStore&) = delete;
  ProgramStore& operator=(const ProgramStore&) = delete;

  const std::string& dir() const;

  /// Absolute path of saved program `name` (program_path): checkProgramName(),
  /// then the RESOLVED path (realpath of the directory + "<name>.json", links
  /// followed) must sit directly inside the resolved programs directory - no
  /// "../x", no absolute path, no link pointing elsewhere. Errors: bad_name.
  /// EVERY name that comes from a client or from a file (CALL target) goes
  /// through here before it touches the file system.
  Result<std::string> pathFor(const std::string& name) const;

  /// Names of all "*.json" files in the directory (extension stripped), sorted
  /// by name; files whose name fails checkProgramName() are left out. An
  /// unreadable / missing directory is an empty list.
  std::vector<ProgramInfo> list() const;
  bool exists(const std::string& name) const;

  /// Read + validate (load_program_file). The whole file loads or nothing.
  /// Errors: bad_name; not_found; io_error "<file>.json: cannot read (...)";
  /// invalid_file "<file>.json: not valid JSON (...)" or
  /// "<file>.json: step 3 (...): field ...". Program.name = `name`;
  /// version / extra_json / warnings come from parseProgram() (unknown
  /// fields of a newer file are kept, see store/types.hpp).
  Result<Program> load(const std::string& name) const;

  /// Validate (the same parseProgram the loader uses, on the file JSON about
  /// to be written) and write atomically as programToFileJson(program):
  /// {"version": max(program.version, 21), "steps": [...], <extra keys>}.
  /// `overwrite` false + existing file -> exists. Errors: bad_name,
  /// invalid_file ("Not saved: ..."), exists, io_error.
  Status save(const std::string& name, const Program& program, bool overwrite);

  /// Delete the file. Errors: bad_name, not_found, io_error.
  Status remove(const std::string& name);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::store
