#include <memory>

#include "antdroid_bringup/teleop_intent_shim.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<antdroid_bringup::TeleopIntentShimNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
