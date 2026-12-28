#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class Patrol : public rclcpp::Node {
  using Scan = sensor_msgs::msg::LaserScan;
  using Twist = geometry_msgs::msg::Twist;
  using Clock = std::chrono::steady_clock;

public:
  Patrol() : Node("patrol") {
    cmd_pub_ = create_publisher<Twist>("/cmd_vel", 1);
    scan_sub_ = create_subscription<Scan>(
        "/scan", rclcpp::SensorDataQoS().keep_last(1),
        [this](Scan::ConstSharedPtr scan) {
          latest_scan_ = scan;
          last_received_ = Clock::now();
        });
    control_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                       [this]() { control_tick(); });
    RCLCPP_INFO(get_logger(), "Patrol node started (10 Hz control)");
  }

private:
  void control_tick() {
    Twist cmd;
    if (!latest_scan_) {
      cmd_pub_->publish(cmd);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "STOP: waiting for the first /scan");
      return;
    }
    const auto &scan = latest_scan_;
    constexpr std::chrono::seconds scan_timeout{1};
    const auto receive_age = Clock::now() - last_received_;
    if (receive_age > scan_timeout) {
      cmd_pub_->publish(cmd);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "STOP: no new /scan for %.2f s",
                           std::chrono::duration<double>(receive_age).count());
      return;
    }

    // A delayed scan can have a recent callback time. Check acquisition time
    // separately, allowing one control period of clock skew between hosts.
    const auto &stamp = scan->header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
        (stamp.sec == 0 && stamp.nanosec == 0)) {
      cmd_pub_->publish(cmd);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "STOP: /scan has no valid timestamp");
      return;
    }
    const auto scan_time = rclcpp::Time(stamp, get_clock()->get_clock_type());
    const std::chrono::nanoseconds source_age{(now() - scan_time).nanoseconds()};
    if (source_age > scan_timeout || source_age < -std::chrono::milliseconds(100)) {
      cmd_pub_->publish(cmd);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "STOP: /scan timestamp age %.2f s; check transport and clock alignment",
                           std::chrono::duration<double>(source_age).count());
      return;
    }

    constexpr double pi = 3.14159265358979323846;
    constexpr double front_angle = pi / 9.0;  // 20 degrees
    constexpr double search_angle = pi / 2.0; // 90 degrees
    constexpr float turn_distance = 0.35f;

    float nearest = std::numeric_limits<float>::infinity();
    float left = -1.0f;
    float right = -1.0f;

    for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
      const float distance = scan->ranges[i];
      if (!std::isfinite(distance) ||
          distance < scan->range_min || distance > scan->range_max) {
        continue;
      }

      const double raw_angle = scan->angle_min + i * scan->angle_increment;
      const double angle = std::remainder(raw_angle, 2.0 * pi);

      if (std::abs(angle) <= front_angle && distance < nearest) {
        nearest = distance;
      }
      if (angle > 0.0 && angle <= search_angle && distance > left) {
        left = distance;
      }
      if (angle < 0.0 && angle >= -search_angle && distance > right) {
        right = distance;
      }
    }

    if (!std::isfinite(nearest)) {
      cmd_pub_->publish(cmd);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "No valid range ahead");
      return;
    }

    const char *decision = "NO VALID TURN";
    if (nearest >= turn_distance) {
      cmd.linear.x = 0.10;
      decision = "FORWARD";
    } else if (left >= 0.0f || right >= 0.0f) {
      const bool turn_left = left >= right;
      cmd.linear.x = 0.05;
      cmd.angular.z = turn_left ? 0.5 : -0.5;
      decision = turn_left ? "LEFT" : "RIGHT";
    }
    cmd_pub_->publish(cmd);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Ahead: %.2f m | Left max: %.2f | Right max: %.2f | Decision: %s",
                         nearest, left, right, decision);
  }

  Scan::ConstSharedPtr latest_scan_;
  Clock::time_point last_received_{};
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Patrol>());
  rclcpp::shutdown();
  return 0;
}
