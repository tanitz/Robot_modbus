// The ROS side of motion/: MoveItClient against FAKE move_group services in
// this process, JointStatePublisher (/joint_states from the PLC actuals,
// the conflict check) and TcpPoseProvider (TF world -> link6) - no
// move_group, no other process (docs/BUILD.md).
//
// ISOLATION: every node of this file lives in the namespace
// /rmc_motion_test_<pid>, and /tf, /tf_static are remapped into it, so that
// nothing else on the machine (the old GUI, another test run) can disturb a
// test and nothing here can disturb them. ROS_LOCALHOST_ONLY defaults to 1.
//
// MoveItSmoke.* talk to a REAL move_group (robot_mitsu_moveit_config) in the
// default namespace; they are SKIPPED unless RMC_MOVEIT_SMOKE=1 is set. How
// to run them is in the comment above the first of them.
#include <gtest/gtest.h>

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/srv/get_cartesian_path.hpp>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "null_plc.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/joint_state_publisher.hpp"
#include "robot_mitsu_core/motion/motion_jobs.hpp"
#include "robot_mitsu_core/motion/moveit_client.hpp"
#include "robot_mitsu_core/motion/tcp_pose_provider.hpp"

using namespace rmc;
using namespace rmc::motion;
using GetCartesianPath = moveit_msgs::srv::GetCartesianPath;
using GetPositionIK = moveit_msgs::srv::GetPositionIK;
using GetPositionFK = moveit_msgs::srv::GetPositionFK;

namespace {

class RosEnvironment : public ::testing::Environment {
 public:
  void SetUp() override {
    setenv("ROS_LOCALHOST_ONLY", "1", 0);  // keep the user's value when set
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  void TearDown() override {
    if (rclcpp::ok()) rclcpp::shutdown();
  }
};
[[maybe_unused]] ::testing::Environment* const kRosEnv = ::testing::AddGlobalTestEnvironment(new RosEnvironment);

std::string testNamespace() { return "/rmc_motion_test_" + std::to_string(static_cast<long>(getpid())); }

rclcpp::Node::SharedPtr makeNode(const std::string& name) {
  rclcpp::NodeOptions options;
  const std::string ns = testNamespace();
  options.arguments({"--ros-args", "-r", "/tf:=" + ns + "/tf", "-r", "/tf_static:=" + ns + "/tf_static"});
  options.use_global_arguments(false);
  return std::make_shared<rclcpp::Node>(name, ns, options);
}

/// An executor spinning on its own thread (the core's executor thread).
class Spinner {
 public:
  explicit Spinner(std::vector<rclcpp::Node::SharedPtr> nodes) {
    for (auto& n : nodes) exec_.add_node(n);
    thread_ = std::thread([this] { exec_.spin(); });
  }
  ~Spinner() {
    exec_.cancel();
    thread_.join();
  }

 private:
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::thread thread_;
};

template <class Pred>
bool waitFor(Pred pred, int timeout_ms) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return pred();
}

std::vector<std::string> armNames() { return {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}; }

/// A fake move_group: the three services, answers built from the request.
struct FakeMoveGroup {
  rclcpp::Node::SharedPtr node;
  std::mutex mu;
  GetCartesianPath::Request last_cart;
  GetPositionIK::Request last_ik;
  GetPositionFK::Request last_fk;
  int cart_code{moveit_msgs::msg::MoveItErrorCodes::SUCCESS};
  int ik_code{moveit_msgs::msg::MoveItErrorCodes::SUCCESS};
  double fraction{1.0};
  bool drop_joint{false};           ///< leave joint4 out of the trajectory
  bool flip_at_2{false};            ///< joint6 jumps 30 deg into point 3
  std::string fk_frame{"world"};
  std::atomic<int> fk_delay_ms{0};  ///< FK answers this late (own executor thread)
  rclcpp::Service<GetCartesianPath>::SharedPtr cart;
  rclcpp::Service<GetPositionIK>::SharedPtr ik;
  rclcpp::Service<GetPositionFK>::SharedPtr fk;

  FakeMoveGroup() : node(makeNode("fake_move_group")) {
    cart = node->create_service<GetCartesianPath>(
        "compute_cartesian_path", [this](const std::shared_ptr<GetCartesianPath::Request> req,
                                         std::shared_ptr<GetCartesianPath::Response> res) {
          std::lock_guard<std::mutex> lock(mu);
          last_cart = *req;
          res->error_code.val = cart_code;
          res->fraction = fraction;
          // joint names in a scrambled order plus a foreign joint
          auto& jt = res->solution.joint_trajectory;
          jt.joint_names = {"joint6", "gripper", "joint1", "joint5", "joint2", "joint4", "joint3"};
          if (drop_joint) jt.joint_names[5] = "joint9";
          const auto& start = req->start_state.joint_state.position;
          for (int k = 0; k < 4; ++k) {
            trajectory_msgs::msg::JointTrajectoryPoint p;
            double j[6];
            for (int i = 0; i < 6; ++i) j[i] = (i < static_cast<int>(start.size()) ? start[i] : 0.0) + 0.01 * k * (i + 1);
            if (flip_at_2 && k >= 2) j[5] += degToRad(30.0);
            p.positions = {j[5], 0.123, j[0], j[4], j[1], j[3], j[2]};
            jt.points.push_back(p);
          }
        });
    ik = node->create_service<GetPositionIK>(
        "compute_ik", [this](const std::shared_ptr<GetPositionIK::Request> req,
                             std::shared_ptr<GetPositionIK::Response> res) {
          std::lock_guard<std::mutex> lock(mu);
          last_ik = *req;
          res->error_code.val = ik_code;
          res->solution.joint_state.name = {"joint3", "joint1", "joint2", "joint6", "joint5", "joint4"};
          const auto& p = req->ik_request.pose_stamped.pose.position;
          res->solution.joint_state.position = {p.z, p.x, p.y, 0.6, 0.5, 0.4};
        });
    fk = node->create_service<GetPositionFK>(
        "compute_fk", [this](const std::shared_ptr<GetPositionFK::Request> req,
                             std::shared_ptr<GetPositionFK::Response> res) {
          const int delay = fk_delay_ms.load();
          if (delay > 0) std::this_thread::sleep_for(std::chrono::milliseconds(delay));
          std::lock_guard<std::mutex> lock(mu);
          last_fk = *req;
          res->error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
          geometry_msgs::msg::PoseStamped ps;
          ps.header.frame_id = fk_frame;
          const auto& j = req->robot_state.joint_state.position;
          // a pose that encodes the request: x = j1, y = j2, z = j3
          ps.pose.position.x = j.size() > 0 ? j[0] : -1;
          ps.pose.position.y = j.size() > 1 ? j[1] : -1;
          ps.pose.position.z = j.size() > 2 ? j[2] : -1;
          ps.pose.orientation.w = 2.0;  // not normalised on purpose
          res->pose_stamped.push_back(ps);
          res->fk_link_names = req->fk_link_names;
        });
  }
};

/// The client node and the fake: client on the "core executor", the fake on
/// its own executor (so a slow fake does not block the client's responses).
struct ClientRig {
  rclcpp::Node::SharedPtr client_node{makeNode("core")};
  FakeMoveGroup fake;
  std::unique_ptr<MoveItClient> client;
  std::unique_ptr<Spinner> core_exec;
  std::unique_ptr<Spinner> fake_exec;
  ClientRig() {
    client = std::make_unique<MoveItClient>(client_node, PlannerTimeouts{3000, 3000, 3000});
    core_exec = std::make_unique<Spinner>(std::vector<rclcpp::Node::SharedPtr>{client_node});
    fake_exec = std::make_unique<Spinner>(std::vector<rclcpp::Node::SharedPtr>{fake.node});
  }
  ~ClientRig() {
    fake_exec.reset();
    core_exec.reset();
    client.reset();
  }
};

const Joints6 kJ{0.1, -0.2, 0.3, 0.4, 0.5, 0.6};

}  // namespace

// ============================== MoveItClient ==============================

TEST(MoveItClient, NoMoveGroupIsPlannerUnavailableWithinTheServiceWait) {
  auto node = makeNode("lonely");
  MoveItClient client(node);
  Spinner spin({node});
  EXPECT_FALSE(client.ready());
  const double t0 = steadyNowS();
  const Result<Pose> fk = client.computeFk(kJ);
  const double dt = steadyNowS() - t0;
  ASSERT_FALSE(fk.ok());
  EXPECT_EQ(fk.code(), err::kPlannerUnavailable);
  EXPECT_EQ(fk.message(), "compute_fk service not available");
  EXPECT_LT(dt, kServiceWaitMs / 1000.0 + 0.5);
  const auto cart = client.computeCartesianPath(kJ, {Pose{}}, 0.01);
  EXPECT_EQ(cart.code(), err::kPlannerUnavailable);
  EXPECT_EQ(cart.message(), "compute_cartesian_path service not available");
}

TEST(MoveItClient, CartesianRequestIsTheReferenceRequestAndTheAnswerIsMappedByName) {
  ClientRig rig;
  ASSERT_TRUE(waitFor([&] { return rig.client->ready(); }, 5000)) << "fake services not discovered";
  Pose wp = makePose({0.4, 0.1, 0.5}, {3.0, 0.1, -0.2});
  wp.q = {2.0 * wp.q.w, 2.0 * wp.q.x, 2.0 * wp.q.y, 2.0 * wp.q.z};  // not normalised: the client normalises
  rig.fake.fraction = 0.8;
  const Result<CartesianPath> path = rig.client->computeCartesianPath(kJ, {wp, wp}, 0.0075);
  ASSERT_TRUE(path.ok()) << path.message();
  {
    std::lock_guard<std::mutex> lock(rig.fake.mu);
    const GetCartesianPath::Request& q = rig.fake.last_cart;
    EXPECT_EQ(q.header.frame_id, "world");
    EXPECT_EQ(q.group_name, "arm_group");
    EXPECT_EQ(q.link_name, "link6");
    EXPECT_DOUBLE_EQ(q.max_step, 0.0075);
    EXPECT_DOUBLE_EQ(q.jump_threshold, 0.0);
    EXPECT_TRUE(q.avoid_collisions);
    EXPECT_EQ(q.start_state.joint_state.name, armNames());
    ASSERT_EQ(q.start_state.joint_state.position.size(), 6u);
    for (size_t i = 0; i < 6; ++i) EXPECT_DOUBLE_EQ(q.start_state.joint_state.position[i], kJ[i]);
    ASSERT_EQ(q.waypoints.size(), 2u);
    EXPECT_DOUBLE_EQ(q.waypoints[0].position.x, 0.4);
    const auto& o = q.waypoints[0].orientation;
    EXPECT_NEAR(o.w * o.w + o.x * o.x + o.y * o.y + o.z * o.z, 1.0, 1e-12);
  }
  // Integration round: the answer is re-sampled to even tip steps of
  // max_step (resampleByTipProgress; the fake FK puts the tip at (j1, j2, j3)
  // m): 3 answer segments of |(0.01, 0.02, 0.03)| = 37.4 mm at 7.5 mm per
  // step = 15 segments, 16 points on the same joint line, ends exact.
  ASSERT_EQ(path.value().points_rad.size(), 16u);
  for (size_t k = 0; k < 16; ++k)
    for (size_t i = 0; i < 6; ++i)
      EXPECT_NEAR(path.value().points_rad[k][i], kJ[i] + 0.03 / 15.0 * k * (i + 1), 1e-12) << "point " << k;
  for (size_t i = 0; i < 6; ++i) EXPECT_NEAR(path.value().points_rad.back()[i], kJ[i] + 0.03 * (i + 1), 1e-12);
  EXPECT_DOUBLE_EQ(path.value().fraction, 0.8);
  EXPECT_EQ(path.value().message, "fraction 80%");
}

TEST(MoveItClient, CartesianFailuresHaveTheReferenceTexts) {
  ClientRig rig;
  ASSERT_TRUE(waitFor([&] { return rig.client->ready(); }, 5000));
  rig.fake.flip_at_2 = true;  // the flip guard runs on the answer
  Result<CartesianPath> p = rig.client->computeCartesianPath(kJ, {Pose{}}, 0.01);
  ASSERT_TRUE(p.ok()) << p.message();
  // the guard cut the answer after point 2 (37.4 mm), which is then re-sampled
  // to 10 mm steps: 4 segments, 5 points, ending where the cut path ended
  ASSERT_EQ(p.value().points_rad.size(), 5u);
  for (size_t i = 0; i < 6; ++i) EXPECT_NEAR(p.value().points_rad.back()[i], kJ[i] + 0.01 * (i + 1), 1e-12);
  EXPECT_EQ(p.value().message, "fraction 33% (flip-guard cut 2/4)");
  rig.fake.flip_at_2 = false;

  rig.fake.drop_joint = true;
  p = rig.client->computeCartesianPath(kJ, {Pose{}}, 0.01);
  EXPECT_EQ(p.code(), err::kPlanFailed);
  EXPECT_EQ(p.message(), "cartesian path missing arm joints");
  rig.fake.drop_joint = false;

  rig.fake.cart_code = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
  p = rig.client->computeCartesianPath(kJ, {Pose{}}, 0.01);
  EXPECT_EQ(p.code(), err::kPlanFailed);
  EXPECT_EQ(p.message(), "cartesian path failed (code -31)");

  // refused before anything is sent
  EXPECT_EQ(rig.client->computeCartesianPath(kJ, {}, 0.01).code(), err::kPlanFailed);
  EXPECT_EQ(rig.client->computeCartesianPath(kJ, {Pose{}}, 0.0).code(), err::kPlanFailed);
  Joints6 bad = kJ;
  bad[2] = std::nan("");
  EXPECT_EQ(rig.client->computeCartesianPath(bad, {Pose{}}, 0.01).code(), err::kPlanFailed);
}

TEST(MoveItClient, IkRequestAndAnswer) {
  ClientRig rig;
  ASSERT_TRUE(waitFor([&] { return rig.client->ready(); }, 5000));
  const Pose target = makePose({0.31, 0.12, 0.45}, {3.1, 0.0, 0.2});
  const Result<Joints6> ik = rig.client->computeIk(target, kJ);
  ASSERT_TRUE(ik.ok()) << ik.message();
  const Joints6 expect{0.31, 0.12, 0.45, 0.4, 0.5, 0.6};
  for (size_t i = 0; i < 6; ++i) EXPECT_DOUBLE_EQ(ik.value()[i], expect[i]);
  {
    std::lock_guard<std::mutex> lock(rig.fake.mu);
    const auto& r = rig.fake.last_ik.ik_request;
    EXPECT_EQ(r.group_name, "arm_group");
    EXPECT_EQ(r.ik_link_name, "link6");
    EXPECT_EQ(r.pose_stamped.header.frame_id, "world");
    EXPECT_EQ(r.timeout.sec, 0);
    EXPECT_EQ(r.timeout.nanosec, 200000000u);
    EXPECT_TRUE(r.avoid_collisions);
    EXPECT_EQ(r.robot_state.joint_state.name, armNames());
    EXPECT_DOUBLE_EQ(r.robot_state.joint_state.position[5], kJ[5]);
  }
  ASSERT_TRUE(rig.client->computeIk(target, kJ, false).ok());
  {
    std::lock_guard<std::mutex> lock(rig.fake.mu);
    EXPECT_FALSE(rig.fake.last_ik.ik_request.avoid_collisions);
  }
  rig.fake.ik_code = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
  const Result<Joints6> fail = rig.client->computeIk(target, kJ);
  EXPECT_EQ(fail.code(), err::kPlanFailed);
  EXPECT_EQ(fail.message(), "IK failed (code -31) - target unreachable");
}

TEST(MoveItClient, FkRequestAnswerAndFrameCheck) {
  ClientRig rig;
  ASSERT_TRUE(waitFor([&] { return rig.client->ready(); }, 5000));
  const Result<Pose> fk = rig.client->computeFk(kJ);
  ASSERT_TRUE(fk.ok()) << fk.message();
  EXPECT_DOUBLE_EQ(fk.value().pos_m[0], 0.1);
  EXPECT_DOUBLE_EQ(fk.value().pos_m[2], 0.3);
  EXPECT_DOUBLE_EQ(fk.value().q.w, 1.0) << "normalised";
  {
    std::lock_guard<std::mutex> lock(rig.fake.mu);
    EXPECT_EQ(rig.fake.last_fk.header.frame_id, "world");
    ASSERT_EQ(rig.fake.last_fk.fk_link_names.size(), 1u);
    EXPECT_EQ(rig.fake.last_fk.fk_link_names[0], "link6");
    EXPECT_EQ(rig.fake.last_fk.robot_state.joint_state.name, armNames());
  }
  rig.fake.fk_frame = "base_link";
  const Result<Pose> wrong = rig.client->computeFk(kJ);
  EXPECT_EQ(wrong.code(), err::kPlanFailed);
  EXPECT_EQ(wrong.message(), "FK answered in frame 'base_link', not 'world'");
}

TEST(MoveItClient, ALateAnswerIsATimeoutAndIsDroppedThenTheNextCallWorks) {
  ClientRig rig;
  ASSERT_TRUE(waitFor([&] { return rig.client->ready(); }, 5000));
  rig.fake.fk_delay_ms = 800;
  const double t0 = steadyNowS();
  const Result<Pose> late = rig.client->computeFk(kJ, 200);
  const double dt = steadyNowS() - t0;
  EXPECT_EQ(late.code(), err::kTimeout);
  EXPECT_EQ(late.message(), "compute_fk did not answer within 200 ms");
  EXPECT_GE(dt, 0.19);
  EXPECT_LT(dt, 0.5);
  rig.fake.fk_delay_ms = 0;
  std::this_thread::sleep_for(std::chrono::milliseconds(900));  // the late answer arrives and is dropped
  Joints6 j2 = kJ;
  j2[0] = 0.7;
  const Result<Pose> next = rig.client->computeFk(j2);
  ASSERT_TRUE(next.ok()) << next.message();
  EXPECT_DOUBLE_EQ(next.value().pos_m[0], 0.7) << "the answer to THIS request, not the late one";
}

TEST(MoveItClient, ConcurrentCallersFromWorkerThreadsEachGetTheirOwnAnswer) {
  ClientRig rig;
  ASSERT_TRUE(waitFor([&] { return rig.client->ready(); }, 5000));
  std::atomic<int> good{0};
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([&, t] {
      for (int k = 0; k < 10; ++k) {
        Joints6 j = kJ;
        j[0] = t * 100 + k;
        const Result<Pose> fk = rig.client->computeFk(j);
        if (fk.ok() && fk.value().pos_m[0] == j[0]) ++good;
      }
    });
  }
  for (auto& th : threads) th.join();
  EXPECT_EQ(good.load(), 40);
}

// ============================== JointStatePublisher ==============================

namespace {
struct JsListener {
  std::mutex mu;
  std::vector<sensor_msgs::msg::JointState> msgs;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub;
  explicit JsListener(const rclcpp::Node::SharedPtr& node) {
    sub = node->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 50, [this](const sensor_msgs::msg::JointState& m) {
          std::lock_guard<std::mutex> lock(mu);
          msgs.push_back(m);
        });
  }
  size_t count() {
    std::lock_guard<std::mutex> lock(mu);
    return msgs.size();
  }
  sensor_msgs::msg::JointState last() {
    std::lock_guard<std::mutex> lock(mu);
    return msgs.back();
  }
};
}  // namespace

TEST(JointStatePublisher, PublishesTheActualsKeepsTheLastValueAndNothingBeforeTheFirst) {
  auto node = makeNode("core_js");
  auto listen_node = makeNode("listener");
  JsListener listener(listen_node);
  std::mutex mu;
  std::optional<Joints6> value;
  std::atomic<int> source_calls{0};
  auto pub = std::make_unique<JointStatePublisher>(
      node,
      [&]() -> std::optional<Joints6> {
        ++source_calls;
        std::lock_guard<std::mutex> lock(mu);
        return value;
      },
      50.0);
  Spinner spin({node, listen_node});
  ASSERT_TRUE(waitFor([&] { return source_calls.load() >= 10; }, 3000));
  EXPECT_EQ(pub->published(), 0u) << "nothing before the first value";
  EXPECT_EQ(listener.count(), 0u);

  {
    std::lock_guard<std::mutex> lock(mu);
    value = kJ;
  }
  ASSERT_TRUE(waitFor([&] { return listener.count() >= 5; }, 3000));
  const auto m = listener.last();
  EXPECT_EQ(m.name, armNames());
  ASSERT_EQ(m.position.size(), 6u);
  for (size_t i = 0; i < 6; ++i) EXPECT_DOUBLE_EQ(m.position[i], kJ[i]);
  EXPECT_TRUE(m.header.stamp.sec != 0 || m.header.stamp.nanosec != 0);

  // rate: ~50 Hz
  const uint64_t n0 = pub->published();
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  const uint64_t per_s = pub->published() - n0;
  EXPECT_GE(per_s, 40u);
  EXPECT_LE(per_s, 55u);

  // PLC lost: the last value goes on (the arm is where it was)
  {
    std::lock_guard<std::mutex> lock(mu);
    value.reset();
  }
  const size_t c0 = listener.count();
  ASSERT_TRUE(waitFor([&] { return listener.count() >= c0 + 5; }, 3000));
  EXPECT_DOUBLE_EQ(listener.last().position[2], kJ[2]);

  // after the destructor the source is never called again
  pub.reset();
  const int calls = source_calls.load();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(source_calls.load(), calls);
}

TEST(JointStatePublisher, ASecondPublisherIsAConflictWithOneEventPerAppearance) {
  auto node = makeNode("core_js2");
  std::mutex mu;
  std::vector<Event> events;
  JointStatePublisher pub(
      node, [] { return std::optional<Joints6>(kJ); }, 50.0,
      [&](const Event& e) {
        std::lock_guard<std::mutex> lock(mu);
        events.push_back(e);
      });
  Spinner spin({node});
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  EXPECT_FALSE(pub.conflict()) << "our own publisher is not a conflict";

  auto other = makeNode("old_gui");
  auto other_pub = other->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
  ASSERT_TRUE(waitFor([&] { return pub.conflict(); }, 4000));
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));  // one more check: still ONE event
  {
    std::lock_guard<std::mutex> lock(mu);
    ASSERT_EQ(events.size(), 1u);
    EXPECT_EQ(events[0].code, "joint_states_conflict");
    EXPECT_EQ(events[0].level, Level::Error);
    EXPECT_NE(events[0].text.find("old_gui"), std::string::npos) << events[0].text;
  }
  other_pub.reset();
  other.reset();
  ASSERT_TRUE(waitFor([&] { return !pub.conflict(); }, 4000)) << "clears when the other publisher is gone";
}

// ============================== TcpPoseProvider ==============================

TEST(TcpPoseProvider, TipFromTfWithAgeCheck) {
  auto node = makeNode("core_tf");
  auto tf_node = makeNode("tf_source");
  TcpPoseProvider provider(node);
  auto tf_pub = tf_node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100));
  Spinner spin({node, tf_node});
  EXPECT_FALSE(provider.tipPose().has_value()) << "no TF yet";

  const auto send = [&](double age_s, const char* parent, const char* child) {
    tf2_msgs::msg::TFMessage msg;
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = rclcpp::Time(node->get_clock()->now().nanoseconds() - static_cast<int64_t>(age_s * 1e9));
    t.header.frame_id = parent;
    t.child_frame_id = child;
    t.transform.translation.x = 0.5;
    t.transform.translation.y = -0.1;
    t.transform.translation.z = 0.7;
    t.transform.rotation.w = 0.0;
    t.transform.rotation.x = 2.0;  // not normalised on purpose
    msg.transforms.push_back(t);
    tf_pub->publish(msg);
  };
  // fresh
  ASSERT_TRUE(waitFor(
      [&] {
        send(0.0, "world", "link6");
        return provider.tipPose().has_value();
      },
      4000));
  const std::optional<Pose> p = provider.tipPose();
  ASSERT_TRUE(p.has_value());
  EXPECT_DOUBLE_EQ(p->pos_m[0], 0.5);
  EXPECT_DOUBLE_EQ(p->pos_m[2], 0.7);
  EXPECT_DOUBLE_EQ(p->q.x, 1.0) << "normalised";

  // the publisher stopped: the newest transform gets older than max_age
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_FALSE(provider.tipPose(200.0).has_value());
  EXPECT_TRUE(provider.tipPose(2000.0).has_value());
}

// ============================== MoveIt smoke (real move_group) ==============================
//
// Skipped unless RMC_MOVEIT_SMOKE=1. Run (default namespace, one domain for
// everything; stop the nodes afterwards):
//   export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=41
//   source /home/it/Robot_mitsu/install/setup.bash
//   ros2 launch robot_mitsu_moveit_config rsp.launch.py &
//   ros2 launch robot_mitsu_moveit_config move_group.launch.py &
//   RMC_MOVEIT_SMOKE=1 rmc_test_motion --gtest_filter='MoveItSmoke.*'
// This process is the /joint_states publisher (JointStatePublisher) and the
// MoveItClient, exactly as in the core.

namespace {
bool smokeWanted() {
  const char* v = std::getenv("RMC_MOVEIT_SMOKE");
  return v != nullptr && std::string(v) == "1";
}
class SmokePlc : public test::NullPlc {
 public:
  explicit SmokePlc(const Joints6& deg) { snap.actual_model_deg = deg; }
};
}  // namespace

TEST(MoveItSmoke, CartesianIkFkThroughTheRealMoveGroup) {
  if (!smokeWanted()) GTEST_SKIP() << "set RMC_MOVEIT_SMOKE=1 with move_group running";
  auto node = std::make_shared<rclcpp::Node>("rmc_motion_smoke");
  const Joints6 home_deg{0.0, 4.4, 89.8, -0.1, -93.9, 16.4};  // a taught working pose (global_points.json)
  JointStatePublisher js(node, [&] { return std::optional<Joints6>(degToRad(home_deg)); });
  MoveItClient client(node);
  TcpPoseProvider tf(node);
  Spinner spin({node});
  ASSERT_TRUE(waitFor([&] { return client.ready(); }, 30000)) << "move_group services not found";

  const auto timed = [](const char* what, auto&& fn) {
    const double t0 = steadyNowS();
    auto r = fn();
    std::printf("[smoke] %s: %.1f ms\n", what, (steadyNowS() - t0) * 1000.0);
    return r;
  };
  const Joints6 home = degToRad(home_deg);
  const Result<Pose> fk = timed("compute_fk", [&] { return client.computeFk(home); });
  ASSERT_TRUE(fk.ok()) << fk.message();
  std::printf("[smoke] FK(home) = %.4f %.4f %.4f m\n", fk.value().pos_m[0], fk.value().pos_m[1], fk.value().pos_m[2]);

  Joints6 seed = home;
  seed[1] += 0.05;
  const Result<Joints6> ik = timed("compute_ik", [&] { return client.computeIk(fk.value(), seed); });
  ASSERT_TRUE(ik.ok()) << ik.message();
  const Result<Pose> back = client.computeFk(ik.value());
  ASSERT_TRUE(back.ok());
  double d = 0;
  for (int i = 0; i < 3; ++i) d = std::max(d, std::fabs(back.value().pos_m[i] - fk.value().pos_m[i]));
  EXPECT_LT(d, 0.001) << "FK(IK(p)) == p";

  Pose down = fk.value();
  down.pos_m[2] -= 0.05;
  const Result<CartesianPath> path =
      timed("compute_cartesian_path 50 mm", [&] { return client.computeCartesianPath(home, {down}, kCartStepM); });
  ASSERT_TRUE(path.ok()) << path.message();
  std::printf("[smoke] cartesian: %zu points, %s\n", path.value().points_rad.size(), path.value().message.c_str());
  EXPECT_GE(path.value().points_rad.size(), 2u);
  for (size_t i = 0; i < 6; ++i) EXPECT_NEAR(path.value().points_rad.front()[i], home[i], 1e-6) << "explicit start state";

  // TF from robot_state_publisher fed by OUR /joint_states agrees with FK
  SmokePlc plc(home_deg);
  ASSERT_TRUE(waitFor([&] { return tf.tipPose().has_value(); }, 5000)) << "no TF world -> link6";
  const Result<Pose> verified = timed("verifiedTipPose", [&] { return verifiedTipPose(plc, client, tf); });
  EXPECT_TRUE(verified.ok()) << verified.message();
}

// Final round (FW2): every tap size against the REAL move_group. Its own
// answer for 0.1 / 1 mm is a single point and its end points are off by its IK
// tolerance; MoveItClient must return a path that ends ON the target.
TEST(MoveItSmoke, ShortLinesAndRotationsEndOnTheirTarget) {
  if (!smokeWanted()) GTEST_SKIP() << "set RMC_MOVEIT_SMOKE=1 with move_group running";
  auto node = std::make_shared<rclcpp::Node>("rmc_motion_smoke_taps");
  const Joints6 work_deg{0.0, 35.0, 87.0, 0.0, -94.0, 16.0};
  JointStatePublisher js(node, [&] { return std::optional<Joints6>(degToRad(work_deg)); });
  MoveItClient client(node);
  Spinner spin({node});
  ASSERT_TRUE(waitFor([&] { return client.ready(); }, 30000)) << "move_group services not found";
  const Joints6 start = degToRad(work_deg);
  const Result<Pose> tip0 = client.computeFk(start);
  ASSERT_TRUE(tip0.ok()) << tip0.message();

  const auto check = [&](const char* what, const Pose& goal, size_t max_points) {
    const double t0 = steadyNowS();
    const Result<CartesianPath> path = client.computeCartesianPath(start, {goal}, kCartStepM);
    ASSERT_TRUE(path.ok()) << what << ": " << path.message();
    ASSERT_GE(path.value().points_rad.size(), 2u) << what;
    EXPECT_LE(path.value().points_rad.size(), max_points) << what;
    const Result<Pose> end = client.computeFk(path.value().points_rad.back());
    ASSERT_TRUE(end.ok());
    const double dx = end.value().pos_m[0] - goal.pos_m[0], dy = end.value().pos_m[1] - goal.pos_m[1],
                 dz = end.value().pos_m[2] - goal.pos_m[2];
    const double miss_mm = std::sqrt(dx * dx + dy * dy + dz * dz) * 1000.0;
    const double miss_deg = rotationAngleBetween(quatToMat(end.value().q), quatToMat(goal.q)) * kRadToDeg;
    std::printf("[smoke] %s: %zu points, end off by %.4f mm / %.4f deg, %.0f ms\n", what,
                path.value().points_rad.size(), miss_mm, miss_deg, (steadyNowS() - t0) * 1000.0);
    EXPECT_LT(miss_mm, 0.02) << what << " must end ON the commanded point";
    EXPECT_LT(miss_deg, 0.005) << what;
    for (int j = 0; j < kNumJoints; ++j)
      EXPECT_DOUBLE_EQ(path.value().points_rad.front()[static_cast<size_t>(j)], start[static_cast<size_t>(j)]);
  };
  for (int axis = 0; axis < 3; ++axis) {
    for (double mm : {0.1, 1.0, 10.0, 50.0}) {
      for (double sign : {1.0, -1.0}) {
        Pose goal = tip0.value();
        goal.pos_m[static_cast<size_t>(axis)] += sign * mm / 1000.0;
        char what[64];
        std::snprintf(what, sizeof(what), "%c%+g mm", "xyz"[axis], sign * mm);
        check(what, goal, static_cast<size_t>(std::ceil(mm / 10.0)) + 3);
      }
    }
  }
  for (double mm : {5.0, 9.99, 10.01, 25.0}) {
    Pose goal = tip0.value();
    goal.pos_m[2] -= mm / 1000.0;
    char what[64];
    std::snprintf(what, sizeof(what), "z-%g mm", mm);
    check(what, goal, static_cast<size_t>(std::ceil(mm / 10.0)) + 3);
  }
  for (int axis = 0; axis < 3; ++axis) {
    for (double deg : {0.1, 1.0, 5.0}) {
      Vec3 a{0, 0, 0};
      a[static_cast<size_t>(axis)] = 1.0;
      Pose goal = tip0.value();
      goal.q = quatMul(axisAngleToQuat(a, degToRad(deg)), tip0.value().q);
      char what[64];
      std::snprintf(what, sizeof(what), "r%c +%g deg", "xyz"[axis], deg);
      check(what, goal, 8);
    }
  }
}
