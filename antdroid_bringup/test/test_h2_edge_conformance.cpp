#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "antdroid_edge/antdroid_servo_system.hpp"
#include "antdroid_edge/gait_controller.hpp"
#include "antdroid_interfaces/msg/edge_telemetry.hpp"
#include "antdroid_interfaces/msg/motion_intent.hpp"
#include "antdroid_interfaces/msg/symbolic_veto.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace antdroid_bringup
{
namespace
{

TEST(H2EdgeConformanceTest, FullH2ContractParityAnd20PercentPacketLossResilience)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  antdroid_edge::ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  sys_cfg.pwm_update_rate_hz = 50.0;
  sys_cfg.nominal_battery_voltage_v = 11.4;

  antdroid_edge::AntdroidServoSystem system{};
  ASSERT_TRUE(system.onInit(sys_cfg));
  ASSERT_TRUE(system.onConfigure());
  ASSERT_TRUE(system.onActivate());

  antdroid_edge::GaitControllerConfig ctrl_cfg{};
  ctrl_cfg.control_rate_hz = 500.0;
  ctrl_cfg.telemetry_rate_hz = 50.0;
  ctrl_cfg.default_valid_for_s = 0.500;
  ctrl_cfg.failsafe_crouch_height_m = 0.080;

  antdroid_edge::GaitController controller(system, ctrl_cfg);
  auto edge_node = std::make_shared<rclcpp::Node>("h2_edge_node");
  controller.attachToRosNode(edge_node.get());

  auto pc_node = std::make_shared<rclcpp::Node>("h2_cognitive_pc_node");
  const auto sensor_qos = rclcpp::SensorDataQoS();
  const auto reliable_qos = rclcpp::QoS(10).reliable();

  auto intent_pub = pc_node->create_publisher<antdroid_interfaces::msg::MotionIntent>(
    "/edge/motion_intent", sensor_qos);
  auto imu_pub = pc_node->create_publisher<sensor_msgs::msg::Imu>(
    "/imu/data", sensor_qos);

  std::vector<antdroid_interfaces::msg::EdgeTelemetry> received_telemetry;
  std::vector<sensor_msgs::msg::JointState> received_joint_states;
  std::vector<antdroid_interfaces::msg::SymbolicVeto> received_vetoes;

  auto telem_sub = pc_node->create_subscription<antdroid_interfaces::msg::EdgeTelemetry>(
    "/edge/telemetry",
    sensor_qos,
    [&](const antdroid_interfaces::msg::EdgeTelemetry::SharedPtr msg) {
      received_telemetry.push_back(*msg);
    });

  auto js_sub = pc_node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states",
    sensor_qos,
    [&](const sensor_msgs::msg::JointState::SharedPtr msg) {
      received_joint_states.push_back(*msg);
    });

  auto veto_sub = pc_node->create_subscription<antdroid_interfaces::msg::SymbolicVeto>(
    "/edge/symbolic_veto",
    reliable_qos,
    [&](const antdroid_interfaces::msg::SymbolicVeto::SharedPtr msg) {
      received_vetoes.push_back(*msg);
    });

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(edge_node);
  exec.add_node(pc_node);

  const double dt_s = 0.002;  // 500 Hz
  double now_s = edge_node->get_clock()->now().seconds();

  // ==========================================================================
  // Step 1: Verify initial STATE_DEGRADED before any MotionIntent arrives
  // ==========================================================================
  for (int i = 0; i < 15; ++i) {
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
    exec.spin_some();
  }
  ASSERT_FALSE(received_telemetry.empty());
  EXPECT_EQ(
    received_telemetry.back().edge_state,
    antdroid_interfaces::msg::EdgeTelemetry::STATE_DEGRADED);
  EXPECT_EQ(received_telemetry.back().last_intent_id, 0U);
  ASSERT_FALSE(received_joint_states.empty());
  EXPECT_EQ(received_joint_states.back().name.size(), 19U);  // 18 leg joints + kinect_tilt_joint
  EXPECT_EQ(received_joint_states.back().name[18], "kinect_tilt_joint");

  // ==========================================================================
  // Step 2: 20 Hz MotionIntent stream under 20% simulated Wi-Fi packet loss
  // With 20% packet loss at 20 Hz (50 ms interval), valid_for = 500 ms (10 packets)
  // keeps the robot smoothly in STATE_OK without false failsafe trips.
  // ==========================================================================
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  uint32_t seq_id = 0;
  std::size_t sent_intents = 0;

  for (int tick = 0; tick < 1000; ++tick) {  // 2.0 seconds @ 500 Hz
    if (tick % 25 == 0) {  // 20 Hz cognitive loop
      ++seq_id;
      const bool drop_packet = (uni(rng) < 0.20);  // 20% injected loss
      if (!drop_packet) {
        antdroid_interfaces::msg::MotionIntent intent{};
        intent.sequence_id = seq_id;
        intent.velocity.linear.x = 0.06;
        intent.velocity.linear.y = 0.02;
        intent.velocity.angular.z = 0.20;
        intent.body_height = 0.110f;
        intent.gait_type = antdroid_interfaces::msg::MotionIntent::GAIT_TRIPOD;
        intent.confidence = 0.92f;
        intent.valid_for = 0.500f;
        controller.onMotionIntent(intent, now_s);
        ++sent_intents;
      }
    }
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
    exec.spin_some();
  }

  EXPECT_GT(sent_intents, 25U);
  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
  EXPECT_FALSE(controller.isStationary());
  EXPECT_TRUE(received_vetoes.empty());

  // ==========================================================================
  // Step 3: Total Wi-Fi blackout (> 500 ms) -> STATE_FAILSAFE + low_crouch + Veto
  // ==========================================================================
  for (int tick = 0; tick < 300; ++tick) {  // 0.600 s blackout
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
    exec.spin_some();
  }

  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_FAILSAFE);
  ASSERT_FALSE(received_vetoes.empty());
  EXPECT_EQ(received_vetoes.back().rule_id, "edge.intent_timeout");
  for (const auto & foot : controller.lastFootPositionsLegFrame()) {
    EXPECT_NEAR(foot.z, -0.080, 1e-3);
  }

  // ==========================================================================
  // Step 4: Link recovery -> automatic transition back to STATE_OK
  // ==========================================================================
  ++seq_id;
  antdroid_interfaces::msg::MotionIntent recovery_intent{};
  recovery_intent.sequence_id = seq_id;
  recovery_intent.velocity.linear.x = 0.04;
  recovery_intent.body_height = 0.110f;
  recovery_intent.valid_for = 1.0f;
  controller.onMotionIntent(recovery_intent, now_s);

  now_s += dt_s;
  (void)controller.update(now_s, dt_s);
  exec.spin_some();
  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_OK);
  EXPECT_EQ(controller.lastIntentId(), seq_id);

  // ==========================================================================
  // Step 5: Sim IMU publishes 35 deg roll tilt on /imu/data -> STATE_FAILSAFE < 50 ms
  // ==========================================================================
  sensor_msgs::msg::Imu sim_imu{};
  const double half_roll = 0.5 * antdroid_locomotion::degToRad(35.0);
  sim_imu.orientation.w = std::cos(half_roll);
  sim_imu.orientation.x = std::sin(half_roll);
  sim_imu.orientation.y = 0.0;
  sim_imu.orientation.z = 0.0;
  imu_pub->publish(sim_imu);
  exec.spin_some();

  for (int tick = 0; tick < 10; ++tick) {  // 20 ms total
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
    exec.spin_some();
  }

  EXPECT_EQ(controller.edgeState(), antdroid_interfaces::msg::EdgeTelemetry::STATE_FAILSAFE);
  EXPECT_EQ(received_vetoes.back().rule_id, "edge.critical_tilt");
}

}  // namespace
}  // namespace antdroid_bringup
