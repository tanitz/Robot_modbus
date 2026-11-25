// app/event_history.hpp - the two event rings behind `log.history`.
#include <algorithm>
#include <deque>
#include <mutex>

#include <nlohmann/json.hpp>

#include "robot_mitsu_core/app/event_history.hpp"

namespace rmc::app {

struct EventHistory::Impl {
  size_t capacity;
  mutable std::mutex mu;
  std::deque<HistoryEvent> info;
  std::deque<HistoryEvent> warn;
};

EventHistory::EventHistory(size_t capacity) : impl_(new Impl{capacity == 0 ? 1 : capacity, {}, {}, {}}) {}
EventHistory::~EventHistory() = default;

void EventHistory::add(HistoryEvent event) {
  if (event.event.level == Level::Debug) return;
  std::lock_guard<std::mutex> lock(impl_->mu);
  std::deque<HistoryEvent>& ring = event.event.level == Level::Info ? impl_->info : impl_->warn;
  ring.push_back(std::move(event));
  while (ring.size() > impl_->capacity) ring.pop_front();
}

std::vector<HistoryEvent> EventHistory::query(size_t limit, bool warn_only, bool include_auth) const {
  std::vector<HistoryEvent> all;
  {
    std::lock_guard<std::mutex> lock(impl_->mu);
    all.reserve(impl_->warn.size() + (warn_only ? 0 : impl_->info.size()));
    const auto take = [&](const std::deque<HistoryEvent>& ring) {
      for (const auto& e : ring)
        if (include_auth || e.event.source != "auth") all.push_back(e);
    };
    take(impl_->warn);
    if (!warn_only) take(impl_->info);
  }
  std::sort(all.begin(), all.end(), [](const HistoryEvent& a, const HistoryEvent& b) { return a.seq < b.seq; });
  if (all.size() > limit) all.erase(all.begin(), all.end() - static_cast<std::ptrdiff_t>(limit));
  return all;
}

size_t EventHistory::size() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  return impl_->info.size() + impl_->warn.size();
}

}  // namespace rmc::app
