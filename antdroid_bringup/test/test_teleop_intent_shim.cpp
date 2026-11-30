#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "antdroid_bringup/teleop_intent_shim.hpp"
#include "antdroid_edge/antdroid_servo_system.hpp"
#include "antdroid_edge/gait_controller.hpp"
#include "antdroid_interfaces/msg/edge_telemetry.hpp"
#include "antdroid_interfaces/msg/motion_intent.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

namespace antdroid_bringup
{
namespace
{

TEST(TeleopIntentShimTest, ConvertsHolonomicTwistAndJoystickButtonsIntoMotionIntent)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("enable_periodic_timer", false);
  auto shim = std::make_shared<TeleopIntentShimNode>(opts);

  // 1. Verify full holonomic Twist (vx, vy, wz simultaneously + pitch/roll posture)
  geometry_msgs::msg::Twist twist{};
  twist.linear.x = 0.08;
  twist.linear.y = -0.04;
  twist.angular.z = 0.35;
  twist.angular.y = 0.05;   // pitch
  twist.angular.x = -0.03;  // roll
  shim->onTwist(twist);

  const auto intent1 = shim->buildAndPublishNextIntent();
  EXPECT_EQ(intent1.sequence_id, 1U);
  EXPECT_DOUBLE_EQ(intent1.velocity.linear.x, 0.08);
  EXPECT_DOUBLE_EQ(intent1.velocity.linear.y, -0.04);
  EXPECT_DOUBLE_EQ(intent1.velocity.angular.z, 0.35);
  EXPECT_NEAR(intent1.body_pitch, 0.05f, 1e-6f);
  EXPECT_NEAR(intent1.body_roll, -0.03f, 1e-6f);
  EXPECT_NEAR(intent1.body_height, 0.110f, 1e-6f);
  EXPECT_EQ(intent1.gait_type, antdroid_interfaces::msg::MotionIntent::GAIT_TRIPOD);
  EXPECT_FLOAT_EQ(intent1.confidence, 1.0f);
  EXPECT_FLOAT_EQ(intent1.valid_for, 0.500f);

  // 2. Press Square (button 3 -> GAIT_RIPPLE) and Triangle (button 2 -> +10 mm height)
  sensor_msgs::msg::Joy joy_msg{};
  joy_msg.buttons = {0, 0, 1, 1, 0, 0};
  shim->onJoy(joy_msg);

  const auto intent2 = shim->buildAndPublishNextIntent();
  EXPECT_EQ(intent2.sequence_id, 2U);
  EXPECT_EQ(intent2.gait_type, antdroid_interfaces::msg::MotionIntent::GAIT_RIPPLE);
  EXPECT_NEAR(intent2.body_height, 0.120f, 1e-6f);

  // Holding buttons down must not re-trigger on the next frame (rising-edge only)
  shim->onJoy(joy_msg);
  const auto intent3 = shim->buildAndPublishNextIntent();
  EXPECT_NEAR(intent3.body_height, 0.120f, 1e-6f);

  // Press Cross (button 0 -> -10 mm height) and Circle (button 1 -> GAIT_TRIPOD)
  joy_msg.buttons = {1, 1, 0, 0, 0, 0};
  shim->onJoy(joy_msg);
  const auto intent4 = shim->buildAndPublishNextIntent();
  EXPECT_EQ(intent4.gait_type, antdroid_interfaces::msg::MotionIntent::GAIT_TRIPOD);
  EXPECT_NEAR(intent4.body_height, 0.110f, 1e-6f);
}

TEST(TeleopIntentShimTest, EndToEndCmdVelThroughShimDrivesGaitControllerAndReportsJitter)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("enable_periodic_timer", false);
  auto shim_node = std::make_shared<TeleopIntentShimNode>(opts);

  antdroid_edge::ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  antdroid_edge::AntdroidServoSystem system{};
  ASSERT_TRUE(system.onInit(sys_cfg));
  ASSERT_TRUE(system.onConfigure());
  ASSERT_TRUE(system.onActivate());

  antdroid_edge::GaitController controller(system);
  auto edge_node = std::make_shared<rclcpp::Node>("test_bringup_edge_node");
  controller.attachToRosNode(edge_node.get());

  auto teleop_pub_node = std::make_shared<rclcpp::Node>("test_cmd_vel_publisher");
  auto cmd_vel_pub = teleop_pub_node->create_publisher<geometry_msgs::msg::Twist>(
    "/cmd_vel", rclcpp::QoS(10));

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(shim_node);
  exec.add_node(edge_node);
  exec.add_node(teleop_pub_node);

  geometry_msgs::msg::Twist cmd{};
  cmd.linear.x = 0.06;
  cmd.linear.y = 0.02;
  cmd.angular.z = 0.20;
  cmd_vel_pub->publish(cmd);
  exec.spin_some();

  double now_s = edge_node->get_clock()->now().seconds();
  for (int tick = 0; tick < 250; ++tick) {
    if (tick % 25 == 0) {
      // Publish MotionIntent at 20 Hz (every 25 ticks of 500 Hz)
      (void)shim_node->buildAndPublishNextIntent();
      exec.spin_some();
    }
    now_s += 0.002;
    (void)controller.update(now_s, 0.002);
  }

  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
  EXPECT_GT(controller.lastIntentId(), 0U);
  EXPECT_FALSE(controller.isStationary());

  const auto jitter = controller.computeJitterStats();
  EXPECT_EQ(jitter.sample_count, 250U);
  EXPECT_LT(jitter.p99_jitter_ms, 1.0);
}

}  // namespace
}  // namespace antdroid_bringup
