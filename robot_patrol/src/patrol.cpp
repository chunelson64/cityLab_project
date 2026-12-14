#include "rclcpp/rclcpp.hpp"
#include <memory>

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol") {
    RCLCPP_INFO(get_logger(), "Patrol node started");
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Patrol>());
  rclcpp::shutdown();
  return 0;
}