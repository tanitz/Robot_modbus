// motion/joint_state_publisher.hpp - /joint_states from the PLC actuals.
// Port of GuiNode.publish_real_joints (gui/gui_main.py), plus the check that
// the core is the ONLY publisher of the topic (ARCHITECTURE 2.4).
//
// Two wall timers on the node (executor thread): publish at rate_hz, count
// the publishers once a second. The destructor waits for a callback that is
// in flight, so the source callback is never called after it returned.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <sensor_msgs/msg/joint_state.hpp>

#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/joint_state_publisher.hpp"

namespace rmc::motion {

namespace {

struct State {
  rclcpp::Node::SharedPtr node;
  JointStatePublisher::Source source;
  EventSink events;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher;

  std::atomic<uint64_t> published{0};
  std::atomic<bool> conflict{false};
  // executor thread only
  std::optional<Joints6> last_rad;

  // life cycle: callbacks in flight / stopped
  std::mutex mutex;
  std::condition_variable idle;
  int in_callback{0};
  bool stopped{false};

  bool enter() {
    std::lock_guard<std::mutex> lock(mutex);
    if (stopped) return false;
    ++in_callback;
    return true;
  }
  void leave() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      --in_callback;
    }
    idle.notify_all();
  }

  void publish() {
    std::optional<Joints6> joints;
    try {
      if (source) joints = source();
    } catch (const std::exception&) {
      joints.reset();  // a throwing source counts as "no value": keep the last one
    }
    if (joints.has_value()) {
      bool finite = true;
      for (double v : *joints)
        if (!std::isfinite(v)) finite = false;
      if (finite) last_rad = joints;
    }
    // nothing before the first value; afterwards the LAST value keeps being
    // published while the source has none (PLC lost: the arm is where it was)
    if (!last_rad.has_value()) return;
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = node->get_clock()->now();
    msg.name.assign(kJointNames.begin(), kJointNames.end());
    msg.position.assign(last_rad->begin(), last_rad->end());
    publisher->publish(msg);
    published.fetch_add(1, std::memory_order_relaxed);
  }

  void checkConflict() {
    std::vector<std::string> others;
    try {
      const rmw_gid_t& own = publisher->get_gid();
      const auto infos = node->get_publishers_info_by_topic(publisher->get_topic_name());
      bool own_seen = false;
      std::vector<std::string> all;
      for (const auto& info : infos) {
        std::string name = info.node_namespace();
        if (name.empty() || name.back() != '/') name += '/';
        name += info.node_name();
        const auto& gid = info.endpoint_gid();
        const bool is_own = !own_seen && std::memcmp(gid.data(), own.data, std::min(gid.size(), sizeof(own.data))) == 0;
        if (is_own) {
          own_seen = true;
        } else {
          others.push_back(name);
        }
        all.push_back(std::move(name));
      }
      if (!own_seen && !infos.empty()) {
        // our own endpoint was not recognisable by its gid: fall back to
        // "everything beyond one publisher is foreign"
        others.assign(all.begin(), all.end());
        std::string self = node->get_namespace();
        if (self.empty() || self.back() != '/') self += '/';
        self += node->get_name();
        const auto it = std::find(others.begin(), others.end(), self);
        if (it != others.end()) others.erase(it);
        else if (!others.empty()) others.pop_back();
      }
    } catch (const std::exception&) {
      return;  // graph not available right now (shutdown): keep the last answer
    }

    const bool now_conflict = !others.empty();
    const bool was_conflict = conflict.exchange(now_conflict, std::memory_order_acq_rel);
    if (now_conflict && !was_conflict && events) {  // ONE event per appearance
      std::string names;
      for (const std::string& n : others) {
        if (!names.empty()) names += ", ";
        names += n;
      }
      events(Event{Level::Error, "motion", "joint_states_conflict",
                   "another node also publishes /joint_states (" + names +
                       ") - the tool pose cannot be trusted; is the old GUI running?"});
    }
  }
};

}  // namespace

struct JointStatePublisher::Impl {
  std::shared_ptr<State> state;
  rclcpp::TimerBase::SharedPtr publish_timer;
  rclcpp::TimerBase::SharedPtr conflict_timer;
};

JointStatePublisher::JointStatePublisher(rclcpp::Node::SharedPtr node, Source joints_rad, double rate_hz,
                                         EventSink events)
    : impl_(new Impl) {
  auto state = std::make_shared<State>();
  state->node = std::move(node);
  state->source = std::move(joints_rad);
  state->events = std::move(events);
  state->publisher = state->node->create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::QoS(10));
  impl_->state = state;

  const double hz = (std::isfinite(rate_hz) && rate_hz > 0.0) ? std::min(rate_hz, 1000.0) : 50.0;
  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / hz));
  std::weak_ptr<State> weak = state;
  impl_->publish_timer = state->node->create_wall_timer(period, [weak] {
    const std::shared_ptr<State> s = weak.lock();
    if (!s || !s->enter()) return;
    s->publish();
    s->leave();
  });
  impl_->conflict_timer = state->node->create_wall_timer(std::chrono::seconds(1), [weak] {
    const std::shared_ptr<State> s = weak.lock();
    if (!s || !s->enter()) return;
    s->checkConflict();
    s->leave();
  });
  // at start-up too (a publisher that is already there is usually discovered
  // within the first second; the timer catches it then)
  state->checkConflict();
}

JointStatePublisher::~JointStatePublisher() {
  if (impl_->publish_timer) impl_->publish_timer->cancel();
  if (impl_->conflict_timer) impl_->conflict_timer->cancel();
  State& s = *impl_->state;
  std::unique_lock<std::mutex> lock(s.mutex);
  s.stopped = true;
  // A callback in flight only copies a snapshot and publishes: it ends within
  // milliseconds. Bounded anyway; the State itself is shared with the timer
  // callbacks, so even a callback that outlives this wait touches no freed
  // memory (only the source may then be called once more).
  if (!s.idle.wait_for(lock, std::chrono::seconds(2), [&s] { return s.in_callback == 0; })) {
    std::fprintf(stderr, "[robot_mitsu_core] JointStatePublisher: a timer callback did not finish within 2 s\n");
  }
}

uint64_t JointStatePublisher::published() const { return impl_->state->published.load(std::memory_order_relaxed); }

bool JointStatePublisher::conflict() const { return impl_->state->conflict.load(std::memory_order_acquire); }

}  // namespace rmc::motion
