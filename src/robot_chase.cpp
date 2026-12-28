#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

class RobotChase : public rclcpp::Node {
public:
  RobotChase() : Node("robot_chase"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    publisher_ = create_publisher<geometry_msgs::msg::Twist>("/rick/cmd_vel", 10);
    timer_ = create_wall_timer(100ms, std::bind(&RobotChase::timer_callback, this));
  }

private:
  void timer_callback() {
    geometry_msgs::msg::Twist cmd;  // starts at zero: robot stopped

    geometry_msgs::msg::TransformStamped tf;
    try {
      // Where is Morty, seen from Rick? TimePointZero = latest available
      tf = tf_buffer_.lookupTransform("rick/base_link", "morty/base_link", tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No transform yet: %s", ex.what());
      publisher_->publish(cmd);
      return;
    }

    const double x = tf.transform.translation.x;  // ahead of Rick
    const double y = tf.transform.translation.y;  // to the left of Rick

    const double error_distance = std::hypot(x, y) - SAFE_DISTANCE;
    const double error_yaw = std::atan2(y, x);

    cmd.angular.z = std::clamp(KP_YAW * error_yaw, -MAX_ANGULAR, MAX_ANGULAR);

    // Move forward only if Morty is far enough and roughly ahead
    if (error_distance > 0.0 && std::abs(error_yaw) < 1.0) {
      cmd.linear.x = std::min(KP_DISTANCE * error_distance, MAX_LINEAR);
    }

    publisher_->publish(cmd);
  }

  static constexpr double KP_DISTANCE = 1.0;
  static constexpr double KP_YAW = 1.5;
  static constexpr double SAFE_DISTANCE = 0.6;  // center to center, robots are 0.36 m wide
  static constexpr double MAX_LINEAR = 0.8;     // m/s
  static constexpr double MAX_ANGULAR = 1.5;    // rad/s

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotChase>());
  rclcpp::shutdown();
  return 0;
}