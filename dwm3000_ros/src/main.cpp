#include <memory>

#include "dwm3000_ros/dwm3000_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dwm3000::Dwm3000Node>());
  rclcpp::shutdown();
  return 0;
}
