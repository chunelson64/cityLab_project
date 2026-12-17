#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol") {
    RCLCPP_INFO(get_logger(), "Patrol node started");
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/fastbot_1/scan", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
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
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "No valid range ahead");
            return;
          }

          const char *decision = "FORWARD";
          if (nearest < turn_distance) {
            if (left < 0.0f && right < 0.0f) {
              decision = "NO VALID TURN";
            } else {
              decision = left >= right ? "LEFT" : "RIGHT";
            }
          }

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                     "Ahead: %.2f m | Left max: %.2f | Right max: %.2f | Decision: %s",
                     nearest, left, right, decision);
        });
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Patrol>());
  rclcpp::shutdown();
  return 0;
}
