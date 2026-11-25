// robot_mitsu_core/app/event_history.hpp
//
// The event HISTORY of core_app.hpp EVENTS: two rings, `capacity` events of
// level warn / error and `capacity` of level info, so that a looping program
// cannot push the reason of a stop out. Debug events are not kept (they only
// go to the motion log). `log.history` reads it. (Added by the app
// implementer; pure container, thread-safe, non-blocking.)
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include "robot_mitsu_core/common/events.hpp"

namespace rmc::app {

inline constexpr size_t kEventHistoryCapacity = 500;

struct HistoryEvent {
  uint64_t seq{0};
  double time_s{0.0};  ///< wall clock, seconds since the epoch
  Event event;
  std::shared_ptr<const nlohmann::json> data;  ///< the event's `data` object, or null
};

class EventHistory {
 public:
  explicit EventHistory(size_t capacity = kEventHistoryCapacity);
  ~EventHistory();
  EventHistory(const EventHistory&) = delete;
  EventHistory& operator=(const EventHistory&) = delete;

  /// Info -> the info ring; Warn / Error -> the warn ring; Debug -> dropped.
  void add(HistoryEvent event);
  /// The newest `limit` events of both rings merged by seq, OLDEST FIRST.
  /// `warn_only`: only the warn / error ring. `include_auth` false: events of
  /// source "auth" are left out (they are for engineers).
  std::vector<HistoryEvent> query(size_t limit, bool warn_only, bool include_auth) const;
  size_t size() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rmc::app
