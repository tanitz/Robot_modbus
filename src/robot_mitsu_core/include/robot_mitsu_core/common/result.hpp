// robot_mitsu_core/common/result.hpp
//
// Error reporting used by plc/, store/, motion/, seq/ and app/ (NOT by
// server/, which is self-contained). HEADER-ONLY, complete.
//
// No exceptions cross a module boundary: every fallible public function
// returns Status or Result<T>. `code` is one of the stable strings in
// common/error_codes.hpp (it is what the network API puts in error.code);
// `message` is the English text for the operator and should name the joint /
// step / field / register concerned, like the reference Python messages do.
#pragma once

#include <optional>
#include <string>
#include <utility>

namespace rmc {

struct Status {
  std::string code;     ///< empty = success
  std::string message;  ///< operator text; may also carry a note on success

  bool ok() const { return code.empty(); }
  explicit operator bool() const { return ok(); }

  static Status Ok() { return Status{}; }
  static Status Error(std::string code, std::string message) {
    return Status{std::move(code), std::move(message)};
  }
};

/// Value or error. `value()` may only be called when ok().
template <class T>
class Result {
 public:
  Result(T value) : value_(std::move(value)) {}                  // NOLINT(google-explicit-constructor)
  Result(Status error) : status_(std::move(error)) {             // NOLINT(google-explicit-constructor)
    if (status_.ok()) status_ = Status::Error("internal", "Result built from an OK status without a value");
  }
  static Result Error(std::string code, std::string message) {
    return Result(Status::Error(std::move(code), std::move(message)));
  }

  bool ok() const { return value_.has_value(); }
  explicit operator bool() const { return ok(); }

  const Status& status() const { return status_; }
  const std::string& code() const { return status_.code; }
  const std::string& message() const { return status_.message; }

  T& value() & { return *value_; }
  const T& value() const& { return *value_; }
  T&& value() && { return std::move(*value_); }
  T valueOr(T fallback) const { return value_ ? *value_ : std::move(fallback); }

 private:
  Status status_{};
  std::optional<T> value_{};
};

}  // namespace rmc
