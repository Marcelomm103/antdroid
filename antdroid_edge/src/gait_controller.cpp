#include "antdroid_edge/gait_controller.hpp"

#include <algorithm>
#include <cmath>

namespace antdroid_edge
{

GaitController::GaitController(
  AntdroidServoSystem & servo_system,
  const GaitControllerConfig & ctrl_cfg)
: servo_system_(servo_system),
  cfg_(ctrl_cfg),
  gait_generator_(servo_system.hexapodConfig()),
  balance_reflex_(ctrl_cfg.balance_reflex_cfg),
  safety_supervisor_(ctrl_cfg.safety_cfg, servo_system.hexapodConfig())
{
  SafetySupervisorConfig synced_safety = cfg_.safety_cfg;
  synced_safety.default_valid_for_s = cfg_.default_valid_for_s;
  synced_safety.failsafe_crouch_height_m = cfg_.failsafe_crouch_height_m;
  safety_supervisor_.setConfig(synced_safety);
  const double telem_rate = (cfg_.telemetry_rate_hz > 0.1) ? cfg_.telemetry_rate_hz : 50.0;
  telemetry_period_s_ = 1.0 / telem_rate;

  last_joint_state_msg_.name.resize(antdroid_locomotion::kNumJoints + 1U);
  last_joint_state_msg_.position.resize(antdroid_locomotion::kNumJoints + 1U, 0.0);
  last_joint_state_msg_.velocity.resize(antdroid_locomotion::kNumJoints + 1U, 0.0);
  for (std::size_t leg = 0; leg < antdroid_locomotion::kNumLegs; ++leg) {
    for (std::size_t j = 0; j < antdroid_locomotion::kJointsPerLeg; ++j) {
      last_joint_state_msg_.name[3U * leg + j] =
        antdroid_locomotion::HexapodConfig::jointName(leg, j);
    }
  }
  last_joint_state_msg_.name[antdroid_locomotion::kNumJoints] = "kinect_tilt_joint";
}

void GaitController::attachToRosNode(rclcpp::Node * node)
{
  ros_node_ = node;
  if (ros_node_ == nullptr) {
    return;
  }

  const auto sensor_qos = rclcpp::SensorDataQoS();
  const auto reliable_qos = rclcpp::QoS(10).reliable();

  telemetry_pub_ = ros_node_->create_publisher<antdroid_interfaces::msg::EdgeTelemetry>(
    "/edge/telemetry", sensor_qos);
  joint_state_pub_ = ros_node_->create_publisher<sensor_msgs::msg::JointState>(
    "/joint_states", sensor_qos);
  veto_pub_ = ros_node_->create_publisher<antdroid_interfaces::msg::SymbolicVeto>(
    "/edge/symbolic_veto", reliable_qos);

  intent_sub_ = ros_node_->create_subscription<antdroid_interfaces::msg::MotionIntent>(
    "/edge/motion_intent",
    sensor_qos,
    [this](const antdroid_interfaces::msg::MotionIntent::SharedPtr msg) {
      const double now_s = ros_node_->get_clock()->now().seconds();
      onMotionIntent(*msg, now_s);
    });

  sim_imu_sub_ = ros_node_->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/data",
    sensor_qos,
    [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
      onSimImuMsg(*msg);
    });
}

void GaitController::onMotionIntent(
  const antdroid_interfaces::msg::MotionIntent & msg,
  double receive_time_s)
{
  std::lock_guard<std::mutex> lock(intent_mutex_);
  latest_intent_ = msg;
  latest_intent_stamp_s_ = receive_time_s;
  has_received_intent_ = true;
}

void GaitController::setImuMeasurement(const ImuMeasurement & imu) noexcept
{
  std::lock_guard<std::mutex> lock(imu_mutex_);
  imu_ = imu;
}

void GaitController::onSimImuMsg(const sensor_msgs::msg::Imu & msg) noexcept
{
  const double qw = msg.orientation.w;
  const double qx = msg.orientation.x;
  const double qy = msg.orientation.y;
  const double qz = msg.orientation.z;

  const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
  const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
  const double pitch = std::asin(sinp);

  const double siny_cosp = 2.0 * (qw * qz + qx * qy);
  const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);

  ImuMeasurement meas{};
  meas.rpy_rad = {roll, pitch, yaw};
  meas.linear_accel_m_s2 = {
    msg.linear_acceleration.x,
    msg.linear_acceleration.y,
    msg.linear_acceleration.z
  };
  meas.angular_vel_rad_s = {
    msg.angular_velocity.x,
    msg.angular_velocity.y,
    msg.angular_velocity.z
  };
  setImuMeasurement(meas);
}

void GaitController::setBalanceCompensation(
  const antdroid_locomotion::BalanceCompensation & comp) noexcept
{
  balance_comp_ = comp;
}

BalanceReflex & GaitController::balanceReflex() noexcept
{
  return balance_reflex_;
}

const BalanceReflex & GaitController::balanceReflex() const noexcept
{
  return balance_reflex_;
}

EdgeSafetySupervisor & GaitController::safetySupervisor() noexcept
{
  return safety_supervisor_;
}

const EdgeSafetySupervisor & GaitController::safetySupervisor() const noexcept
{
  return safety_supervisor_;
}

void GaitController::requestKinectTilt(double tilt_angle_rad) noexcept
{
  kinect_tilt_requested_ = true;
  requested_kinect_tilt_rad_ = tilt_angle_rad;
}

bool GaitController::isKinectTiltAllowed() const noexcept
{
  return kinect_tilt_allowed_;
}

double GaitController::approvedKinectTiltRad() const noexcept
{
  return approved_kinect_tilt_rad_;
}

const std::array<antdroid_locomotion::Vec3d, antdroid_locomotion::kNumLegs> &
GaitController::lastFootPositionsLegFrame() const noexcept
{
  return last_foot_positions_;
}

const std::vector<antdroid_interfaces::msg::SymbolicVeto> &
GaitController::lastEmittedVetoes() const noexcept
{
  return last_emitted_vetoes_;
}

LoopJitterStats GaitController::computeJitterStats() const
{
  LoopJitterStats stats{};
  stats.sample_count = jitter_sample_count_;
  if (jitter_sample_count_ == 0U) {
    return stats;
  }

  std::vector<double> sorted(
    jitter_samples_ms_.begin(),
    jitter_samples_ms_.begin() + static_cast<std::ptrdiff_t>(jitter_sample_count_));
  std::sort(sorted.begin(), sorted.end());

  double sum = 0.0;
  for (const double v : sorted) {
    sum += v;
  }

  const auto percentile_at = [&sorted](double q) -> double {
    const double pos = static_cast<double>(sorted.size() - 1U) * (q / 100.0);
    const auto lo = static_cast<std::size_t>(std::floor(pos));
    const auto hi = static_cast<std::size_t>(std::ceil(pos));
    if (lo == hi) {
      return sorted[lo];
    }
    return sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - static_cast<double>(lo));
  };

  stats.min_jitter_ms = sorted.front();
  stats.mean_jitter_ms = sum / static_cast<double>(sorted.size());
  stats.p95_jitter_ms = percentile_at(95.0);
  stats.p99_jitter_ms = percentile_at(99.0);
  stats.max_jitter_ms = sorted.back();
  return stats;
}

void GaitController::resetJitterStats() noexcept
{
  jitter_write_idx_ = 0U;
  jitter_sample_count_ = 0U;
  jitter_samples_ms_.fill(0.0);
}

const antdroid_interfaces::msg::EdgeTelemetry & GaitController::update(
  double now_s,
  double dt_s)
{
  // Record loop period jitter relative to nominal period (1 / control_rate_hz)
  const double nominal_dt_s = 1.0 / std::max(1.0, cfg_.control_rate_hz);
  const double jitter_ms = std::abs(dt_s - nominal_dt_s) * 1000.0;
  jitter_samples_ms_[jitter_write_idx_] = jitter_ms;
  jitter_write_idx_ = (jitter_write_idx_ + 1U) % kJitterRingSize;
  if (jitter_sample_count_ < kJitterRingSize) {
    ++jitter_sample_count_;
  }

  // 1. Update hardware state estimates (slew-rate model + loop frequency)
  servo_system_.read(dt_s);

  // 2. Snapshot latest intent and IMU state
  SafetyContext safety_ctx{};
  safety_ctx.now_s = now_s;
  safety_ctx.dt_s = dt_s;
  {
    std::lock_guard<std::mutex> lock(intent_mutex_);
    safety_ctx.has_received_intent = has_received_intent_;
    if (safety_ctx.has_received_intent) {
      safety_ctx.latest_intent = latest_intent_;
      safety_ctx.latest_intent_stamp_s = latest_intent_stamp_s_;
    }
  }

  ImuMeasurement imu_snapshot{};
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_snapshot = imu_;
  }
  safety_ctx.imu_rpy_rad = imu_snapshot.rpy_rad;
  safety_ctx.battery_voltage_v = servo_system_.batteryVoltage();
  safety_ctx.is_gait_stationary = gait_generator_.isStationary();
  safety_ctx.last_step_amplitude_clamped = last_step_amplitude_clamped_;
  safety_ctx.last_step_all_ik_reachable = last_step_all_ik_reachable_;
  safety_ctx.kinect_tilt_requested = kinect_tilt_requested_;
  safety_ctx.requested_kinect_tilt_rad = requested_kinect_tilt_rad_;
  kinect_tilt_requested_ = false;

  // 3. Evaluate 5 symbolic survival rules via EdgeSafetySupervisor
  SafetyDecision safety_dec = safety_supervisor_.evaluate(safety_ctx);
  edge_state_ = safety_dec.edge_state;
  last_intent_id_ = safety_ctx.has_received_intent ? safety_ctx.latest_intent.sequence_id : 0U;
  kinect_tilt_allowed_ = safety_dec.kinect_tilt_allowed;
  approved_kinect_tilt_rad_ = safety_dec.approved_kinect_tilt_rad;
  last_emitted_vetoes_ = safety_dec.new_vetoes;

  if (veto_pub_) {
    for (const auto & veto_msg : safety_dec.new_vetoes) {
      veto_pub_->publish(veto_msg);
    }
  }

  // 4. Execute 500 Hz IMU autonomous balance reflex and advance continuous gait + IK
  if (cfg_.enable_balance_reflex) {
    balance_reflex_.setFreezeIntegral(safety_dec.freeze_balance_integral);
    balance_comp_ = balance_reflex_.update(
      safety_dec.safe_motion_command.body_roll_rad,
      safety_dec.safe_motion_command.body_pitch_rad,
      imu_snapshot.rpy_rad.x,
      imu_snapshot.rpy_rad.y,
      imu_snapshot.angular_vel_rad_s.x,
      imu_snapshot.angular_vel_rad_s.y,
      dt_s);
  }

  const auto step_out = gait_generator_.step(
    safety_dec.safe_motion_command,
    dt_s,
    balance_comp_,
    safety_dec.speed_scale);
  last_foot_positions_ = step_out.foot_positions_leg_frame;
  last_step_amplitude_clamped_ = step_out.step_amplitude_clamped;
  last_step_all_ik_reachable_ = step_out.all_ik_reachable;
  servo_system_.setCommandPositions(step_out.joint_positions_rad);

  // 5. Write decimated PWM commands to PCA9685 hardware interface
  (void)servo_system_.write(dt_s);

  // 6. Keep in-memory telemetry snapshot current at 500 Hz and decimate ROS publication to 50 Hz
  assembleTelemetry(now_s);
  telemetry_accumulator_s_ += std::max(0.0, dt_s);
  if (telemetry_accumulator_s_ + 1e-4 >= telemetry_period_s_ || telemetry_publish_count_ == 0U) {
    telemetry_accumulator_s_ = std::fmod(telemetry_accumulator_s_, telemetry_period_s_);
    ++telemetry_publish_count_;
    if (telemetry_pub_) {
      telemetry_pub_->publish(last_telemetry_msg_);
    }
    if (joint_state_pub_) {
      joint_state_pub_->publish(last_joint_state_msg_);
    }
  }

  return last_telemetry_msg_;
}

void GaitController::assembleTelemetry(double now_s)
{
  const int64_t total_ns = static_cast<int64_t>(std::llround(now_s * 1e9));
  builtin_interfaces::msg::Time stamp_msg{};
  stamp_msg.sec = static_cast<int32_t>(total_ns / 1000000000LL);
  stamp_msg.nanosec = static_cast<uint32_t>(total_ns % 1000000000LL);

  last_telemetry_msg_.header.stamp = stamp_msg;
  last_telemetry_msg_.header.frame_id = "base_link";
  last_telemetry_msg_.last_intent_id = last_intent_id_;

  ImuMeasurement imu_snapshot{};
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_snapshot = imu_;
  }

  last_telemetry_msg_.imu_rpy.x = imu_snapshot.rpy_rad.x;
  last_telemetry_msg_.imu_rpy.y = imu_snapshot.rpy_rad.y;
  last_telemetry_msg_.imu_rpy.z = imu_snapshot.rpy_rad.z;

  last_telemetry_msg_.imu_accel.x = imu_snapshot.linear_accel_m_s2.x;
  last_telemetry_msg_.imu_accel.y = imu_snapshot.linear_accel_m_s2.y;
  last_telemetry_msg_.imu_accel.z = imu_snapshot.linear_accel_m_s2.z;

  const auto & state_pos = servo_system_.statePositions();
  const auto & state_vel = servo_system_.stateVelocities();
  for (std::size_t i = 0; i < antdroid_locomotion::kNumJoints; ++i) {
    last_telemetry_msg_.joint_positions[i] = static_cast<float>(state_pos[i]);
    last_joint_state_msg_.position[i] = state_pos[i];
    last_joint_state_msg_.velocity[i] = state_vel[i];
  }
  last_joint_state_msg_.position[antdroid_locomotion::kNumJoints] = approved_kinect_tilt_rad_;
  last_joint_state_msg_.velocity[antdroid_locomotion::kNumJoints] = 0.0;

  last_telemetry_msg_.battery_voltage = static_cast<float>(servo_system_.batteryVoltage());
  last_telemetry_msg_.edge_state = edge_state_;
  last_telemetry_msg_.loop_frequency = static_cast<float>(servo_system_.measuredLoopFrequencyHz());

  last_joint_state_msg_.header.stamp = stamp_msg;
  last_joint_state_msg_.header.frame_id = "base_link";
}

uint8_t GaitController::edgeState() const noexcept
{
  return edge_state_;
}

uint32_t GaitController::lastIntentId() const noexcept
{
  return last_intent_id_;
}

bool GaitController::isStationary() const noexcept
{
  return gait_generator_.isStationary();
}

std::size_t GaitController::telemetryPublishCount() const noexcept
{
  return telemetry_publish_count_;
}

const antdroid_interfaces::msg::EdgeTelemetry &
GaitController::lastTelemetryMsg() const noexcept
{
  return last_telemetry_msg_;
}

const sensor_msgs::msg::JointState &
GaitController::lastJointStateMsg() const noexcept
{
  return last_joint_state_msg_;
}

}  // namespace antdroid_edge
