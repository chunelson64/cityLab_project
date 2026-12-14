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
          constexpr double front_angle = 0.3491; // 20 degrees
          float nearest = std::numeric_limits<float>::infinity();
          for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
            const double angle = scan->angle_min + i * scan->angle_increment;
            const float distance = scan->ranges[i];
            if (std::abs(angle) <= front_angle && std::isfinite(distance) &&
                distance >= scan->range_min && distance <= scan->range_max &&
                distance < nearest) {
              nearest = distance;
            }
          }
          if (std::isfinite(nearest)) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Nearest ahead: %.2f m | Decision: %s",
                                 nearest, nearest < 0.35f ? "TURN" : "FORWARD");
          } else {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "No valid range ahead");
          }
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