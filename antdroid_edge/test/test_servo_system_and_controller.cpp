#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "antdroid_edge/antdroid_servo_system.hpp"
#include "antdroid_edge/gait_controller.hpp"
#include "antdroid_interfaces/msg/edge_telemetry.hpp"
#include "antdroid_interfaces/msg/motion_intent.hpp"

namespace antdroid_edge
{
namespace
{

TEST(ServoSystemAndControllerTest, LifecycleTransitionsAndDecimatedPwmWritesAt50Hz)
{
  auto mock_bus = std::make_shared<LoopbackMockI2cBus>();
  ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  sys_cfg.pwm_update_rate_hz = 50.0;
  sys_cfg.nominal_battery_voltage_v = 11.4;

  AntdroidServoSystem system{};
  EXPECT_EQ(system.lifecycleState(), HardwareLifecycleState::kUnconfigured);

  ASSERT_TRUE(system.onInit(sys_cfg, mock_bus));
  ASSERT_TRUE(system.onConfigure());
  EXPECT_EQ(system.lifecycleState(), HardwareLifecycleState::kInactive);
  // While inactive, outputs must be inhibited (ALL_LED_OFF_H = 0x10)
  EXPECT_EQ(mock_bus->getRegister(0x40, pca9685_reg::kAllLedOffH), pca9685_reg::kFullOffBit);

  ASSERT_TRUE(system.onActivate());
  EXPECT_EQ(system.lifecycleState(), HardwareLifecycleState::kActive);
  EXPECT_EQ(system.pwmWriteCount(), 1U);  // Initial neutral write on activation

  // Simulate 1.0 second at 500 Hz (500 ticks of dt = 0.002 s)
  const double dt_s = 0.002;
  for (int tick = 0; tick < 500; ++tick) {
    system.read(dt_s);
    ASSERT_TRUE(system.write(dt_s));
  }

  // 1 initial write + 50 writes over 1.0 s @ 50 Hz = 51 batched writes
  EXPECT_EQ(system.pwmWriteCount(), 51U);
  EXPECT_NEAR(system.measuredLoopFrequencyHz(), 500.0, 1e-3);
  EXPECT_DOUBLE_EQ(system.batteryVoltage(), 11.4);

  ASSERT_TRUE(system.onDeactivate());
  EXPECT_EQ(system.lifecycleState(), HardwareLifecycleState::kInactive);
  EXPECT_EQ(mock_bus->getRegister(0x40, pca9685_reg::kAllLedOffH), pca9685_reg::kFullOffBit);
  EXPECT_EQ(mock_bus->getRegister(0x41, pca9685_reg::kAllLedOffH), pca9685_reg::kFullOffBit);
}

TEST(ServoSystemAndControllerTest, ClosedLoopMotionIntentToTelemetryEchoAndFailsafeTransition)
{
  ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  sys_cfg.pwm_update_rate_hz = 50.0;
  sys_cfg.nominal_battery_voltage_v = 11.1;

  AntdroidServoSystem system{};
  ASSERT_TRUE(system.onInit(sys_cfg));
  ASSERT_TRUE(system.onConfigure());
  ASSERT_TRUE(system.onActivate());

  GaitControllerConfig ctrl_cfg{};
  ctrl_cfg.control_rate_hz = 500.0;
  ctrl_cfg.telemetry_rate_hz = 50.0;
  ctrl_cfg.default_valid_for_s = 0.500;
  ctrl_cfg.failsafe_crouch_height_m = 0.080;

  GaitController controller(system, ctrl_cfg);

  const double dt_s = 0.002;
  double now_s = 1.000;

  // 1. Before any MotionIntent arrives, edge_state must be STATE_DEGRADED
  const auto & initial_telem = controller.update(now_s, dt_s);
  EXPECT_EQ(initial_telem.edge_state, antdroid_interfaces::msg::EdgeTelemetry::STATE_DEGRADED);
  EXPECT_EQ(initial_telem.last_intent_id, 0U);
  EXPECT_TRUE(controller.isStationary());

  // 2. Send a valid walking MotionIntent (sequence_id = 42, valid_for = 0.500 s)
  antdroid_interfaces::msg::MotionIntent intent{};
  intent.sequence_id = 42U;
  intent.velocity.linear.x = 0.06;
  intent.velocity.angular.z = 0.15;
  intent.body_height = 0.110f;
  intent.gait_type = antdroid_interfaces::msg::MotionIntent::GAIT_TRIPOD;
  intent.confidence = 0.95f;
  intent.valid_for = 0.500f;

  controller.onMotionIntent(intent, now_s);

  const auto neutral_positions = system.statePositions();
  double max_joint_excursion = 0.0;

  // Advance 200 ticks (0.400 s < 0.500 s valid_for)
  for (int i = 0; i < 200; ++i) {
    now_s += dt_s;
    const auto & telem = controller.update(now_s, dt_s);
    EXPECT_EQ(telem.edge_state, antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
    EXPECT_EQ(telem.last_intent_id, 42U);
    EXPECT_NEAR(telem.loop_frequency, 500.0f, 1.0f);

    for (std::size_t j = 0; j < antdroid_locomotion::kNumJoints; ++j) {
      const double excursion =
        std::abs(static_cast<double>(telem.joint_positions[j]) - neutral_positions[j]);
      if (excursion > max_joint_excursion) {
        max_joint_excursion = excursion;
      }
    }
  }

  // Verify the legs actually moved and telemetry published at 50 Hz (1 initial + 20 in 0.4 s = 21)
  EXPECT_GT(max_joint_excursion, 0.02);
  EXPECT_FALSE(controller.isStationary());
  EXPECT_EQ(controller.telemetryPublishCount(), 21U);

  // 3. Let the intent expire (> 0.500 s without new intent): must transition to STATE_FAILSAFE
  for (int i = 0; i < 100; ++i) {
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
  }
  const auto & failsafe_telem = controller.lastTelemetryMsg();
  EXPECT_EQ(failsafe_telem.edge_state, antdroid_interfaces::msg::EdgeTelemetry::STATE_FAILSAFE);
  EXPECT_EQ(failsafe_telem.last_intent_id, 42U);

  // 4. Send a fresh MotionIntent (sequence_id = 43): must recover immediately to STATE_OK
  intent.sequence_id = 43U;
  controller.onMotionIntent(intent, now_s);
  now_s += dt_s;
  const auto & recovered_telem = controller.update(now_s, dt_s);
  EXPECT_EQ(recovered_telem.edge_state, antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
  EXPECT_EQ(recovered_telem.last_intent_id, 43U);
}

TEST(ServoSystemAndControllerTest, RosNodePubSubRoundTripIntegration)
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

  auto edge_node = std::make_shared<rclcpp::Node>("test_edge_node");
  controller.attachToRosNode(edge_node.get());

  auto tester_node = std::make_shared<rclcpp::Node>("test_pc_node");
  auto intent_pub = tester_node->create_publisher<antdroid_interfaces::msg::MotionIntent>(
    "/edge/motion_intent", rclcpp::SensorDataQoS());

  antdroid_interfaces::msg::EdgeTelemetry received_telem{};
  bool got_echo = false;
  auto telem_sub = tester_node->create_subscription<antdroid_interfaces::msg::EdgeTelemetry>(
    "/edge/telemetry",
    rclcpp::SensorDataQoS(),
    [&](const antdroid_interfaces::msg::EdgeTelemetry::SharedPtr msg) {
      received_telem = *msg;
      if (msg->last_intent_id == 777U) {
        got_echo = true;
      }
    });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(edge_node);
  exec.add_node(tester_node);

  antdroid_interfaces::msg::MotionIntent cmd{};
  cmd.sequence_id = 777U;
  cmd.velocity.linear.x = 0.04;
  cmd.body_height = 0.110f;
  cmd.valid_for = 1.0f;

  double sim_time_s = edge_node->get_clock()->now().seconds();
  for (int i = 0; i < 40 && !got_echo; ++i) {
    intent_pub->publish(cmd);
    exec.spin_some();
    sim_time_s += 0.002;
    (void)controller.update(sim_time_s, 0.002);
    exec.spin_some();
  }

  EXPECT_TRUE(got_echo);
  EXPECT_EQ(received_telem.last_intent_id, 777U);
  EXPECT_EQ(received_telem.edge_state, antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
}

}  // namespace
}  // namespace antdroid_edge
