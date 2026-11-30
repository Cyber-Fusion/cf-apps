// A thin node over a Rust library. The node moves messages: it reads the
// robot's IMU, hands each sample to the rule in libs/tilt, and says when the
// answer changes. It decides nothing itself, so everything worth testing is
// tested in the library, with no ROS.
//
// It only reads the robot. What it publishes is a topic of its own.
#include <chrono>
#include <memory>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

#include "tilt.h" // written by cbindgen from libs/tilt when this package builds

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("tilt_watch");

  // The rule's limits start from the library's own and are parameters of the
  // node. The rule takes them once, here, so they are read-only afterwards: a
  // later `set` is refused instead of accepted and ignored.
  rcl_interfaces::msg::ParameterDescriptor fixed;
  fixed.read_only = true;
  TiltLimits limits = tilt_default_limits();
  limits.tilted_rad =
      node->declare_parameter("tilted_rad", limits.tilted_rad, fixed);
  limits.over_rad = node->declare_parameter("over_rad", limits.over_rad, fixed);
  limits.back_rad = node->declare_parameter("back_rad", limits.back_rad, fixed);
  limits.hold_s = node->declare_parameter("hold_s", limits.hold_s, fixed);
  Tilt *tilt = tilt_new(limits);
  if (tilt == nullptr) {
    RCLCPP_FATAL(
        node->get_logger(),
        "these limits cannot be judged by: tilted_rad %.3f, over_rad %.3f, "
        "back_rad %.3f, hold_s %.3f",
        limits.tilted_rad, limits.over_rad, limits.back_rad, limits.hold_s);
    rclcpp::shutdown();
    return 1;
  }

  // Latched: a reader that joins later is given the last state, not only the
  // next change.
  auto state_pub = node->create_publisher<std_msgs::msg::String>(
      "/tilt_watch/state", rclcpp::QoS(1).transient_local());
  size_t unused = 0;
  // Sensor data for a latest-value reader: best effort, newest only, the 100 Hz
  // companion.
  auto imu = node->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/throttled", rclcpp::SensorDataQoS().keep_last(1),
      [&](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        // A message says it carries no orientation by a covariance of -1: its
        // quaternion is then whatever was left in the fields.
        if (m->orientation_covariance[0] < 0.0) {
          ++unused;
          return;
        }
        // The stamp as plain seconds (rclcpp::Time would throw on a negative
        // one): the rule judges whether it can use it.
        const double stamp_s =
            static_cast<double>(m->header.stamp.sec) +
            1e-9 * static_cast<double>(m->header.stamp.nanosec);
        const auto &q = m->orientation;
        const TiltReading r = tilt_feed(tilt, stamp_s, q.w, q.x, q.y, q.z);
        if (!r.used) {
          ++unused;
          return;
        }
        if (r.changed) {
          std_msgs::msg::String said;
          said.data = tilt_state_name(r.state);
          state_pub->publish(said);
          RCLCPP_INFO(node->get_logger(), "%s (tilt %.2f rad)",
                      said.data.c_str(), r.tilt_rad);
        }
      });
  auto timer = node->create_wall_timer(std::chrono::seconds(10), [&]() {
    if (unused > 0) {
      RCLCPP_WARN(node->get_logger(),
                  "%zu IMU samples could not be used in 10 s", unused);
      unused = 0;
    }
  });

  rclcpp::spin(node);
  tilt_free(tilt);
  rclcpp::shutdown();
  return 0;
}
