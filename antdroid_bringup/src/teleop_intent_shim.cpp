#include "antdroid_bringup/teleop_intent_shim.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace antdroid_bringup
{

TeleopIntentShimNode::TeleopIntentShimNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("teleop_intent_shim", options)
{
  this->declare_parameter<double>("publish_rate_hz", 20.0);
  this->declare_parameter<double>("valid_for_s", 0.500);
  this->declare_parameter<double>("default_body_height_m", 0.110);
  this->declare_parameter<double>("min_body_height_m", 0.080);
  this->declare_parameter<double>("max_body_height_m", 0.150);
  this->declare_parameter<double>("height_step_m", 0.010);
  this->declare_parameter<int>("default_gait_type", 0);
  this->declare_parameter<bool>("enable_periodic_timer", true);

  cfg_.publish_rate_hz = std::max(1.0, this->get_parameter("publish_rate_hz").as_double());
  cfg_.valid_for_s = std::max(0.050, this->get_parameter("valid_for_s").as_double());
  cfg_.default_body_height_m = this->get_parameter("default_body_height_m").as_double();
  cfg_.min_body_height_m = this->get_parameter("min_body_height_m").as_double();
  cfg_.max_body_height_m = this->get_parameter("max_body_height_m").as_double();
  cfg_.height_step_m = this->get_parameter("height_step_m").as_double();
  cfg_.default_gait_type = static_cast<uint8_t>(this->get_parameter("default_gait_type").as_int());

  current_body_height_m_ = std::clamp(
    cfg_.default_body_height_m, cfg_.min_body_height_m, cfg_.max_body_height_m);
  current_gait_type_ = cfg_.default_gait_type;

  const auto sensor_qos = rclcpp::SensorDataQoS();
  intent_pub_ = this->create_publisher<antdroid_interfaces::msg::MotionIntent>(
    "/edge/motion_intent", sensor_qos);

  twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel",
    rclcpp::QoS(10),
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
      onTwist(*msg);
    });

  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    "/joy",
    sensor_qos,
    [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
      onJoy(*msg);
    });

  if (this->get_parameter("enable_periodic_timer").as_bool()) {
    const double period_s = 1.0 / cfg_.publish_rate_hz;
    publish_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(period_s)),
      [this]() {
        (void)buildAndPublishNextIntent();
      });
  }
}

void TeleopIntentShimNode::onTwist(const geometry_msgs::msg::Twist & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  current_twist_ = msg;
  current_body_pitch_rad_ = msg.angular.y;
  current_body_roll_rad_ = msg.angular.x;
}

void TeleopIntentShimNode::onJoy(const sensor_msgs::msg::Joy & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto is_rising_edge = [&](int btn_idx) -> bool {
    if (btn_idx < 0 || static_cast<std::size_t>(btn_idx) >= msg.buttons.size()) {
      return false;
    }
    const bool cur_pressed = (msg.buttons[static_cast<std::size_t>(btn_idx)] != 0);
    const bool prev_pressed =
      (static_cast<std::size_t>(btn_idx) < prev_joy_buttons_.size()) &&
      (prev_joy_buttons_[static_cast<std::size_t>(btn_idx)] != 0);
    return cur_pressed && !prev_pressed;
  };

  if (is_rising_edge(cfg_.btn_tripod_gait)) {
    current_gait_type_ = antdroid_interfaces::msg::MotionIntent::GAIT_TRIPOD;
  }
  if (is_rising_edge(cfg_.btn_ripple_gait)) {
    current_gait_type_ = antdroid_interfaces::msg::MotionIntent::GAIT_RIPPLE;
  }
  if (is_rising_edge(cfg_.btn_raise_height)) {
    current_body_height_m_ = std::min(
      cfg_.max_body_height_m, current_body_height_m_ + cfg_.height_step_m);
  }
  if (is_rising_edge(cfg_.btn_lower_height)) {
    current_body_height_m_ = std::max(
      cfg_.min_body_height_m, current_body_height_m_ - cfg_.height_step_m);
  }

  prev_joy_buttons_ = msg.buttons;
}

antdroid_interfaces::msg::MotionIntent TeleopIntentShimNode::buildAndPublishNextIntent()
{
  antdroid_interfaces::msg::MotionIntent intent{};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++sequence_id_;
    if (sequence_id_ == 0U) {
      sequence_id_ = 1U;
    }
    intent.header.stamp = this->get_clock()->now();
    intent.header.frame_id = "base_link";
    intent.sequence_id = sequence_id_;
    intent.velocity = current_twist_;
    intent.body_height = static_cast<float>(current_body_height_m_);
    intent.body_pitch = static_cast<float>(current_body_pitch_rad_);
    intent.body_roll = static_cast<float>(current_body_roll_rad_);
    intent.gait_type = current_gait_type_;
    intent.confidence = 1.0f;
    intent.valid_for = static_cast<float>(cfg_.valid_for_s);
  }

  intent_pub_->publish(intent);
  return intent;
}

uint32_t TeleopIntentShimNode::lastPublishedSequenceId() const noexcept
{
  std::lock_guard<std::mutex> lock(mutex_);
  return sequence_id_;
}

double TeleopIntentShimNode::currentBodyHeightM() const noexcept
{
  std::lock_guard<std::mutex> lock(mutex_);
  return current_body_height_m_;
}

uint8_t TeleopIntentShimNode::currentGaitType() const noexcept
{
  std::lock_guard<std::mutex> lock(mutex_);
  return current_gait_type_;
}

}  // namespace antdroid_bringup
