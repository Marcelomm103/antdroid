#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include "antdroid_edge/antdroid_servo_system.hpp"
#include "antdroid_edge/edge_safety_supervisor.hpp"
#include "antdroid_edge/gait_controller.hpp"
#include "antdroid_interfaces/msg/edge_telemetry.hpp"
#include "antdroid_interfaces/msg/motion_intent.hpp"
#include "antdroid_interfaces/msg/symbolic_veto.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_edge
{
namespace
{

TEST(EdgeSafetySupervisorTest, Rule1IntentTimeoutTransitionsToFailsafeAndEmitsSymbolicVeto)
{
  ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  AntdroidServoSystem system{};
  ASSERT_TRUE(system.onInit(sys_cfg));
  ASSERT_TRUE(system.onConfigure());
  ASSERT_TRUE(system.onActivate());

  GaitControllerConfig ctrl_cfg{};
  ctrl_cfg.default_valid_for_s = 0.500;
  ctrl_cfg.failsafe_crouch_height_m = 0.080;
  GaitController controller(system, ctrl_cfg);

  const double dt_s = 0.002;
  double now_s = 10.0;

  // Send valid MotionIntent at t = 10.0 s with valid_for = 0.500 s
  antdroid_interfaces::msg::MotionIntent intent{};
  intent.sequence_id = 101U;
  intent.velocity.linear.x = 0.05;
  intent.body_height = 0.110f;
  intent.valid_for = 0.500f;
  controller.onMotionIntent(intent, now_s);

  // At t = 10.500 s (exactly 250 ticks), still within valid_for
  for (int i = 0; i < 250; ++i) {
    now_s += dt_s;
    const auto & telem = controller.update(now_s, dt_s);
    EXPECT_EQ(telem.edge_state, antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
    EXPECT_TRUE(controller.lastEmittedVetoes().empty());
  }

  // Next tick (t = 10.502 s > 10.500 s): must enter STATE_FAILSAFE and emit edge.intent_timeout veto
  now_s += dt_s;
  const auto & timeout_telem = controller.update(now_s, dt_s);
  EXPECT_EQ(timeout_telem.edge_state, antdroid_interfaces::msg::EdgeTelemetry::STATE_FAILSAFE);
  ASSERT_EQ(controller.lastEmittedVetoes().size(), 1U);
  EXPECT_EQ(controller.lastEmittedVetoes()[0].rule_id, "edge.intent_timeout");
  EXPECT_EQ(
    controller.lastEmittedVetoes()[0].severity,
    antdroid_interfaces::msg::SymbolicVeto::SEVERITY_HARD_VETO);
  EXPECT_EQ(controller.lastEmittedVetoes()[0].intent_sequence_id, 101U);

  // Verify foot Z positions converged to crouch height (-0.080 m)
  for (const auto & foot : controller.lastFootPositionsLegFrame()) {
    EXPECT_NEAR(foot.z, -0.080, 1e-3);
  }
}

TEST(EdgeSafetySupervisorTest, Rule2CriticalTiltFiresUnder20MsAndRequiresStableHoldPlusFreshIntent)
{
  ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  AntdroidServoSystem system{};
  ASSERT_TRUE(system.onInit(sys_cfg));
  ASSERT_TRUE(system.onConfigure());
  ASSERT_TRUE(system.onActivate());

  GaitController controller(system);
  const double dt_s = 0.002;
  double now_s = 0.0;

  antdroid_interfaces::msg::MotionIntent intent{};
  intent.sequence_id = 202U;
  intent.velocity.linear.x = 0.06;
  intent.body_height = 0.110f;
  intent.valid_for = 10.0f;
  controller.onMotionIntent(intent, now_s);

  now_s += dt_s;
  (void)controller.update(now_s, dt_s);
  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);

  // Inject 35 deg roll tilt (> 30 deg limit)
  ImuMeasurement extreme_tilt{};
  extreme_tilt.rpy_rad = {antdroid_locomotion::degToRad(35.0), 0.0, 0.0};
  controller.setImuMeasurement(extreme_tilt);

  // Must fire on the 5th consecutive tick (10 ms elapsed, well under the 50 ms budget)
  bool fired = false;
  int ticks_to_fire = 0;
  for (int i = 1; i <= 10; ++i) {
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
    if (controller.edgeState() == antdroid_interfaces::msg::EdgeTelemetry::STATE_FAILSAFE) {
      fired = true;
      ticks_to_fire = i;
      break;
    }
  }

  ASSERT_TRUE(fired);
  EXPECT_EQ(ticks_to_fire, 5);  // 5 * 2 ms = 10 ms < 20 ms
  ASSERT_EQ(controller.lastEmittedVetoes().size(), 1U);
  EXPECT_EQ(controller.lastEmittedVetoes()[0].rule_id, "edge.critical_tilt");
  EXPECT_TRUE(controller.balanceReflex().isIntegralFrozen());

  // Return IMU to level (0 deg), but before 1.0 s hold or without fresh post-fault intent,
  // tilt latch must remain active in STATE_FAILSAFE
  ImuMeasurement level_imu{};
  controller.setImuMeasurement(level_imu);
  for (int i = 0; i < 600; ++i) {
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
  }
  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_FAILSAFE);

  // Now send a fresh MotionIntent after the 1.0 s stable level hold: must recover to STATE_OK
  intent.sequence_id = 203U;
  controller.onMotionIntent(intent, now_s);
  now_s += dt_s;
  (void)controller.update(now_s, dt_s);
  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
  EXPECT_FALSE(controller.safetySupervisor().isTiltLatched());
}

TEST(EdgeSafetySupervisorTest, Rule3AndRule4AndRule5EnvelopeBatteryAndKinectInterlock)
{
  ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  AntdroidServoSystem system{};
  ASSERT_TRUE(system.onInit(sys_cfg));
  ASSERT_TRUE(system.onConfigure());
  ASSERT_TRUE(system.onActivate());

  GaitController controller(system);
  const double dt_s = 0.002;
  double now_s = 0.0;

  // Rule 3: Command excessive velocity (1.5 m/s > 0.15 m/s limit) -> warns & clamps, stays STATE_OK
  antdroid_interfaces::msg::MotionIntent fast_intent{};
  fast_intent.sequence_id = 301U;
  fast_intent.velocity.linear.x = 1.50;
  fast_intent.valid_for = 5.0f;
  controller.onMotionIntent(fast_intent, now_s);

  now_s += dt_s;
  (void)controller.update(now_s, dt_s);
  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
  ASSERT_EQ(controller.lastEmittedVetoes().size(), 1U);
  EXPECT_EQ(controller.lastEmittedVetoes()[0].rule_id, "edge.kinematic_envelope");
  EXPECT_EQ(
    controller.lastEmittedVetoes()[0].severity,
    antdroid_interfaces::msg::SymbolicVeto::SEVERITY_WARN);

  // Rule 5: Request Kinect tilt while walking (not stationary) -> blocked by interlock
  controller.requestKinectTilt(antdroid_locomotion::degToRad(-15.0));
  now_s += dt_s;
  (void)controller.update(now_s, dt_s);
  EXPECT_FALSE(controller.isKinectTiltAllowed());
  EXPECT_DOUBLE_EQ(controller.approvedKinectTiltRad(), 0.0);
  ASSERT_EQ(controller.lastEmittedVetoes().size(), 1U);
  EXPECT_EQ(controller.lastEmittedVetoes()[0].rule_id, "edge.kinect_tilt_interlock");

  // Rule 4: Battery drops to 10.2 V (< 10.5 V warning) -> STATE_DEGRADED + warning veto
  system.setBatteryVoltage(10.2);
  now_s += dt_s;
  (void)controller.update(now_s, dt_s);
  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_DEGRADED);
  ASSERT_EQ(controller.lastEmittedVetoes().size(), 1U);
  EXPECT_EQ(controller.lastEmittedVetoes()[0].rule_id, "edge.battery_undervoltage");
  EXPECT_EQ(
    controller.lastEmittedVetoes()[0].severity,
    antdroid_interfaces::msg::SymbolicVeto::SEVERITY_WARN);

  // Battery drops to 9.6 V (< 9.9 V critical) -> STATE_FAILSAFE + hard veto
  system.setBatteryVoltage(9.6);
  now_s += dt_s;
  (void)controller.update(now_s, dt_s);
  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_FAILSAFE);
  ASSERT_EQ(controller.lastEmittedVetoes().size(), 1U);
  EXPECT_EQ(controller.lastEmittedVetoes()[0].rule_id, "edge.battery_undervoltage");
  EXPECT_EQ(
    controller.lastEmittedVetoes()[0].severity,
    antdroid_interfaces::msg::SymbolicVeto::SEVERITY_HARD_VETO);

  // Battery recovers with hysteresis (11.2 V >= 10.5 + 0.4 V) and robot settles to stationary:
  // Kinect tilt request must now be approved!
  system.setBatteryVoltage(11.2);
  antdroid_interfaces::msg::MotionIntent stop_intent{};
  stop_intent.sequence_id = 302U;
  stop_intent.valid_for = 5.0f;
  controller.onMotionIntent(stop_intent, now_s);
  for (int i = 0; i < 600; ++i) {
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
  }
  EXPECT_TRUE(controller.isStationary());
  controller.requestKinectTilt(antdroid_locomotion::degToRad(-15.0));
  now_s += dt_s;
  (void)controller.update(now_s, dt_s);
  EXPECT_TRUE(controller.isKinectTiltAllowed());
  EXPECT_NEAR(controller.approvedKinectTiltRad(), antdroid_locomotion::degToRad(-15.0), 1e-9);
}

TEST(EdgeSafetySupervisorTest, PublishesSymbolicVetoOverRosTopicWithReliableQos)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  AntdroidServoSystem system{};
  ASSERT_TRUE(system.onInit(sys_cfg));
  ASSERT_TRUE(system.onConfigure());
  ASSERT_TRUE(system.onActivate());

  GaitController controller(system);
  auto edge_node = std::make_shared<rclcpp::Node>("test_safety_edge_node");
  controller.attachToRosNode(edge_node.get());

  auto listener_node = std::make_shared<rclcpp::Node>("test_veto_listener_node");
  std::vector<antdroid_interfaces::msg::SymbolicVeto> received_vetoes;
  auto veto_sub = listener_node->create_subscription<antdroid_interfaces::msg::SymbolicVeto>(
    "/edge/symbolic_veto",
    rclcpp::QoS(10).reliable(),
    [&](const antdroid_interfaces::msg::SymbolicVeto::SharedPtr msg) {
      received_vetoes.push_back(*msg);
    });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(edge_node);
  exec.add_node(listener_node);

  // Trigger critical tilt reflex
  ImuMeasurement tilt_imu{};
  tilt_imu.rpy_rad = {0.0, antdroid_locomotion::degToRad(-34.0), 0.0};
  controller.setImuMeasurement(tilt_imu);

  double now_s = 1.0;
  for (int i = 0; i < 15; ++i) {
    now_s += 0.002;
    (void)controller.update(now_s, 0.002);
    exec.spin_some();
  }

  ASSERT_FALSE(received_vetoes.empty());
  EXPECT_EQ(received_vetoes[0].rule_id, "edge.critical_tilt");
  EXPECT_EQ(
    received_vetoes[0].severity,
    antdroid_interfaces::msg::SymbolicVeto::SEVERITY_HARD_VETO);
}

}  // namespace
}  // namespace antdroid_edge
