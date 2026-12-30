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
    cmd_pub_ = create_publisher<Twist>("/fastbot_1/cmd_vel", 10);
    scan_sub_ = create_subscription<Scan>(
        "/fastbot_1/scan", rclcpp::SensorDataQoS(),
        [this](Scan::ConstSharedPtr scan) {
          // Time the arrival locally so scan freshness is independent of simulation time.
          latest_scan_ = scan;
          last_received_ = Clock::now();
        });
    control_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                       [this]() { control_tick(); });
    RCLCPP_INFO(get_logger(), "Patrol node started (10 Hz control)");
  }

private:
  struct Clearance {
    // Infinity means no valid front ray. A negative side maximum means no usable turn ray.
    float nearest_ahead = std::numeric_limits<float>::infinity();
    float left_max = -1.0f;
    float right_max = -1.0f;
  };

  static Clearance measure_clearance(const Scan &scan) {
    constexpr double pi = 3.14159265358979323846;
    constexpr double front_angle = pi / 9.0;
    constexpr double search_angle = pi / 2.0;
    Clearance clearance;

    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float distance = scan.ranges[i];
      if (!std::isfinite(distance) ||
          distance < scan.range_min || distance > scan.range_max) {
        continue;
      }

      // Wrap bearings around straight ahead so a scan starting at zero still has a right side.
      const double raw_angle = scan.angle_min + i * scan.angle_increment;
      const double angle = std::remainder(raw_angle, 2.0 * pi);

      // The nearest ray within 20 degrees guards forward motion. For turns, compare the
      // farthest ray on each side out to 90 degrees. A straight-ahead ray favors neither side.
      if (std::abs(angle) <= front_angle && distance < clearance.nearest_ahead) {
        clearance.nearest_ahead = distance;
      }
      if (angle > 0.0 && angle <= search_angle && distance > clearance.left_max) {
        clearance.left_max = distance;
      }
      if (angle < 0.0 && angle >= -search_angle && distance > clearance.right_max) {
        clearance.right_max = distance;
      }
    }
    return clearance;
  }

  // Fill the command and return its log label from the same decision.
  static const char *choose_motion(const Clearance &clearance, Twist &cmd) {
    constexpr float turn_distance = 0.35f;
    if (clearance.nearest_ahead >= turn_distance) {
      cmd.linear.x = 0.10;
      return "FORWARD";
    }
    if (clearance.left_max >= 0.0f || clearance.right_max >= 0.0f) {
      // Equal clearance favors left. Keep a slow forward crawl through the turn.
      const bool turn_left = clearance.left_max >= clearance.right_max;
      cmd.linear.x = 0.05;
      cmd.angular.z = turn_left ? 0.5 : -0.5;
      return turn_left ? "LEFT" : "RIGHT";
    }
    return "NO VALID TURN";
  }

  void control_tick() {
    // Start each tick stopped so missing or unusable data cannot repeat the last velocity.
    Twist cmd;
    if (!latest_scan_ || Clock::now() - last_received_ > std::chrono::seconds(1)) {
      cmd_pub_->publish(cmd);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "STOP: waiting for a fresh scan");
      return;
    }

    const Clearance clearance = measure_clearance(*latest_scan_);
    if (!std::isfinite(clearance.nearest_ahead)) {
      cmd_pub_->publish(cmd);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "No valid range ahead");
      return;
    }

    const char *decision = choose_motion(clearance, cmd);
    cmd_pub_->publish(cmd);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Ahead: %.2f m | Left max: %.2f | Right max: %.2f | Decision: %s",
                         clearance.nearest_ahead, clearance.left_max, clearance.right_max, decision);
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
