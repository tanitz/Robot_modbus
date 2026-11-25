// motion/tcp_pose_provider.hpp - the tool tip from TF (world -> link6).
// Port of GuiNode.current_tip_pose (gui/gui_main.py).
//
// The listener subscribes /tf and /tf_static ON THE GIVEN NODE (no thread of
// its own), so the buffer is fed by the core's executor thread. tipPose()
// only reads the (internally locked) buffer: any thread, never blocks.
#include <cmath>
#include <exception>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/motion/tcp_pose_provider.hpp"

namespace rmc::motion {

struct TcpPoseProvider::Impl {
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> buffer;
  std::shared_ptr<tf2_ros::TransformListener> listener;
};

TcpPoseProvider::TcpPoseProvider(rclcpp::Node::SharedPtr node) : impl_(new Impl) {
  impl_->node = std::move(node);
  impl_->buffer = std::make_shared<tf2_ros::Buffer>(impl_->node->get_clock());
  impl_->listener = std::make_shared<tf2_ros::TransformListener>(*impl_->buffer, impl_->node, /*spin_thread=*/false);
}

TcpPoseProvider::~TcpPoseProvider() = default;

std::optional<Pose> TcpPoseProvider::tipPose(double max_age_ms) const {
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = impl_->buffer->lookupTransform(kBaseFrame, kTipLink, tf2::TimePointZero);
  } catch (const tf2::TransformException&) {
    return std::nullopt;  // no world -> link6 yet
  } catch (const std::exception&) {
    return std::nullopt;
  }

  // Age of the newest transform of the chain. A zero stamp means "only static
  // transforms": nothing says the joints are being published - no pose.
  if (tf.header.stamp.sec == 0 && tf.header.stamp.nanosec == 0) return std::nullopt;
  double age_ms = 0.0;
  try {
    const rclcpp::Clock::SharedPtr clock = impl_->node->get_clock();
    const rclcpp::Time stamp(tf.header.stamp, clock->get_clock_type());
    age_ms = (clock->now() - stamp).seconds() * 1000.0;
  } catch (const std::exception&) {
    return std::nullopt;
  }
  if (!(age_ms <= max_age_ms)) return std::nullopt;   // the publisher stopped (also for NaN)
  if (age_ms < -max_age_ms) return std::nullopt;      // stamped in the future: not our clock

  Pose out;
  out.pos_m = {tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z};
  const Quat q{tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z};
  if (!std::isfinite(out.pos_m[0]) || !std::isfinite(out.pos_m[1]) || !std::isfinite(out.pos_m[2]) ||
      !std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)) {
    return std::nullopt;
  }
  const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (!(norm > 1e-6)) return std::nullopt;
  out.q = quatNormalized(q);
  return out;
}

}  // namespace rmc::motion
