#ifndef ANTDROID_EDGE__GAIT_CONTROLLER_HPP_
#define ANTDROID_EDGE__GAIT_CONTROLLER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "antdroid_edge/antdroid_servo_system.hpp"
#include "antdroid_edge/balance_reflex.hpp"
#include "antdroid_edge/edge_safety_supervisor.hpp"
#include "antdroid_interfaces/msg/edge_telemetry.hpp"
#include "antdroid_interfaces/msg/motion_intent.hpp"
#include "antdroid_interfaces/msg/symbolic_veto.hpp"
#include "antdroid_locomotion/gait_generator.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace antdroid_edge
{

struct ImuMeasurement
{
  antdroid_locomotion::Vec3d rpy_rad{0.0, 0.0, 0.0};
  antdroid_locomotion::Vec3d linear_accel_m_s2{0.0, 0.0, 9.81};
  antdroid_locomotion::Vec3d angular_vel_rad_s{0.0, 0.0, 0.0};
};

struct LoopJitterStats
{
  std::size_t sample_count{0};
  double min_jitter_ms{0.0};
  double mean_jitter_ms{0.0};
  double p95_jitter_ms{0.0};
  double p99_jitter_ms{0.0};
  double max_jitter_ms{0.0};
};

struct GaitControllerConfig
{
  double control_rate_hz{500.0};
  double telemetry_rate_hz{50.0};
  double default_valid_for_s{0.500};
  double failsafe_crouch_height_m{0.080};
  bool enable_balance_reflex{true};
  BalanceReflexConfig balance_reflex_cfg{};
  SafetySupervisorConfig safety_cfg{};
};

// Deterministic 500 Hz GaitController core + ROS 2 node integration.
// Subscribes /edge/motion_intent (SensorData QoS), drives AntdroidServoSystem at 500 Hz,
// and publishes /edge/telemetry (SensorData QoS) + /joint_states at 50 Hz.
class GaitController
{
public:
  explicit GaitController(
    AntdroidServoSystem & servo_system,
    const GaitControllerConfig & ctrl_cfg = GaitControllerConfig{});

  // Attaches ROS 2 publishers/subscriptions onto the provided Node
  void attachToRosNode(rclcpp::Node * node);

  // Injects a new MotionIntent directly (also called by the ROS 2 subscription callback)
  void onMotionIntent(const antdroid_interfaces::msg::MotionIntent & msg, double receive_time_s);

  // Updates latest IMU state (fed by Mpu6050Driver/MadgwickFilter or simulation IMU in Subphase 2.5)
  void setImuMeasurement(const ImuMeasurement & imu) noexcept;
  void onSimImuMsg(const sensor_msgs::msg::Imu & msg) noexcept;

  // Updates active IMU balance reflex compensation (or overrides when auto balance reflex is disabled)
  void setBalanceCompensation(const antdroid_locomotion::BalanceCompensation & comp) noexcept;
  BalanceReflex & balanceReflex() noexcept;
  const BalanceReflex & balanceReflex() const noexcept;
  EdgeSafetySupervisor & safetySupervisor() noexcept;
  const EdgeSafetySupervisor & safetySupervisor() const noexcept;

  // Requests a Kinect V1 tilt motor angle [rad]; gated by stationary interlock (Rule 5)
  void requestKinectTilt(double tilt_angle_rad) noexcept;
  bool isKinectTiltAllowed() const noexcept;
  double approvedKinectTiltRad() const noexcept;

  const std::array<antdroid_locomotion::Vec3d, antdroid_locomotion::kNumLegs> &
  lastFootPositionsLegFrame() const noexcept;
  const std::vector<antdroid_interfaces::msg::SymbolicVeto> & lastEmittedVetoes() const noexcept;
  LoopJitterStats computeJitterStats() const;
  void resetJitterStats() noexcept;

  // Executes one deterministic 500 Hz control cycle at time now_s with step dt_s:
  //   1. servo_system_.read(dt_s)
  //   2. Evaluates intent staleness (DEGRADED -> OK -> FAILSAFE)
  //   3. Steps antdroid_locomotion::GaitGenerator at 500 Hz
  //   4. Writes 18 joint commands to servo_system_ and calls servo_system_.write(dt_s)
  //   5. Every telemetry period (50 Hz), assembles EdgeTelemetry & JointState (and publishes if attached)
  const antdroid_interfaces::msg::EdgeTelemetry & update(double now_s, double dt_s);

  uint8_t edgeState() const noexcept;
  uint32_t lastIntentId() const noexcept;
  bool isStationary() const noexcept;
  std::size_t telemetryPublishCount() const noexcept;
  const antdroid_interfaces::msg::EdgeTelemetry & lastTelemetryMsg() const noexcept;
  const sensor_msgs::msg::JointState & lastJointStateMsg() const noexcept;

private:
  AntdroidServoSystem & servo_system_;
  GaitControllerConfig cfg_;
  antdroid_locomotion::GaitGenerator gait_generator_;
  BalanceReflex balance_reflex_;
  EdgeSafetySupervisor safety_supervisor_;

  mutable std::mutex intent_mutex_;
  bool has_received_intent_{false};
  antdroid_interfaces::msg::MotionIntent latest_intent_{};
  double latest_intent_stamp_s_{0.0};

  mutable std::mutex imu_mutex_;
  ImuMeasurement imu_{};
  antdroid_locomotion::BalanceCompensation balance_comp_{};
  std::array<antdroid_locomotion::Vec3d, antdroid_locomotion::kNumLegs> last_foot_positions_{};

  bool last_step_amplitude_clamped_{false};
  bool last_step_all_ik_reachable_{true};
  bool kinect_tilt_requested_{false};
  double requested_kinect_tilt_rad_{0.0};
  bool kinect_tilt_allowed_{true};
  double approved_kinect_tilt_rad_{0.0};
  std::vector<antdroid_interfaces::msg::SymbolicVeto> last_emitted_vetoes_{};

  static constexpr std::size_t kJitterRingSize = 1000;
  std::array<double, kJitterRingSize> jitter_samples_ms_{};
  std::size_t jitter_write_idx_{0};
  std::size_t jitter_sample_count_{0};

  uint8_t edge_state_{antdroid_interfaces::msg::EdgeTelemetry::STATE_DEGRADED};
  uint32_t last_intent_id_{0};
  double telemetry_accumulator_s_{0.0};
  double telemetry_period_s_{0.020};
  std::size_t telemetry_publish_count_{0};

  antdroid_interfaces::msg::EdgeTelemetry last_telemetry_msg_{};
  sensor_msgs::msg::JointState last_joint_state_msg_{};

  rclcpp::Node * ros_node_{nullptr};
  rclcpp::Subscription<antdroid_interfaces::msg::MotionIntent>::SharedPtr intent_sub_{};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sim_imu_sub_{};
  rclcpp::Publisher<antdroid_interfaces::msg::EdgeTelemetry>::SharedPtr telemetry_pub_{};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_{};
  rclcpp::Publisher<antdroid_interfaces::msg::SymbolicVeto>::SharedPtr veto_pub_{};

  void assembleTelemetry(double now_s);
};

}  // namespace antdroid_edge

#endif  // ANTDROID_EDGE__GAIT_CONTROLLER_HPP_
