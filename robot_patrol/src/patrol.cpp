#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <memory>
class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol") {
    RCLCPP_INFO(get_logger(), "Patrol node started");
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/fastbot_1/scan", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                               "Scan readings: %zu", scan->ranges.size());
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