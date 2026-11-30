#ifndef ANTDROID_BRINGUP__TELEOP_INTENT_SHIM_HPP_
#define ANTDROID_BRINGUP__TELEOP_INTENT_SHIM_HPP_

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "antdroid_interfaces/msg/motion_intent.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

namespace antdroid_bringup
{

struct TeleopShimConfig
{
  double publish_rate_hz{20.0};        // Matches 20 Hz cognitive loop rate
  double valid_for_s{0.500};           // 500 ms expiry horizon
  double default_body_height_m{0.110};
  double min_body_height_m{0.080};
  double max_body_height_m{0.150};
  double height_step_m{0.010};
  uint8_t default_gait_type{antdroid_interfaces::msg::MotionIntent::GAIT_TRIPOD};

  // PS4 DualShock 4 button indices (Linux hid-playstation mapping)
  int btn_tripod_gait{1};              // Circle: switch to GAIT_TRIPOD
  int btn_ripple_gait{3};              // Square: switch to GAIT_RIPPLE
  int btn_raise_height{2};             // Triangle: raise body height (+10 mm)
  int btn_lower_height{0};             // Cross (X): lower body height (-10 mm)
};

// Replaces the legacy ROS 1 antdroid_control_interpreter package:
// Converts holonomic geometry_msgs/msg/Twist (/cmd_vel) + optional PS4 DualShock 4 (/joy)
// into a continuous 20 Hz stream of antdroid_interfaces/msg/MotionIntent (/edge/motion_intent).
class TeleopIntentShimNode final : public rclcpp::Node
{
public:
  explicit TeleopIntentShimNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // Direct handlers (exposed for unit testing)
  void onTwist(const geometry_msgs::msg::Twist & msg);
  void onJoy(const sensor_msgs::msg::Joy & msg);
  antdroid_interfaces::msg::MotionIntent buildAndPublishNextIntent();

  uint32_t lastPublishedSequenceId() const noexcept;
  double currentBodyHeightM() const noexcept;
  uint8_t currentGaitType() const noexcept;

private:
  TeleopShimConfig cfg_{};
  mutable std::mutex mutex_;
  geometry_msgs::msg::Twist current_twist_{};
  double current_body_height_m_{0.110};
  double current_body_pitch_rad_{0.0};
  double current_body_roll_rad_{0.0};
  uint8_t current_gait_type_{antdroid_interfaces::msg::MotionIntent::GAIT_TRIPOD};
  uint32_t sequence_id_{0};
  std::vector<int32_t> prev_joy_buttons_{};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_{};
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_{};
  rclcpp::Publisher<antdroid_interfaces::msg::MotionIntent>::SharedPtr intent_pub_{};
  rclcpp::TimerBase::SharedPtr publish_timer_{};
};

}  // namespace antdroid_bringup

#endif  // ANTDROID_BRINGUP__TELEOP_INTENT_SHIM_HPP_
