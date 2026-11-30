#include "antdroid_edge/antdroid_servo_system.hpp"

#include <algorithm>
#include <cmath>

#include "antdroid_locomotion/leg_kinematics.hpp"

namespace antdroid_edge
{

AntdroidServoSystem::~AntdroidServoSystem()
{
  if (state_ == HardwareLifecycleState::kActive) {
    (void)onDeactivate();
  }
}

std::array<double, antdroid_locomotion::kNumJoints>
AntdroidServoSystem::computeNeutralStandingAngles() const noexcept
{
  std::array<double, antdroid_locomotion::kNumJoints> neutral{};
  const auto stance = hexapod_cfg_.getActiveStance();
  for (std::size_t leg = 0; leg < antdroid_locomotion::kNumLegs; ++leg) {
    const auto foot = antdroid_locomotion::LegKinematics::defaultFootPosition(
      leg, stance.foot_distance_m, stance.body_height_m, hexapod_cfg_);
    const auto ik = antdroid_locomotion::LegKinematics::solveLegIK(leg, foot, hexapod_cfg_);
    if (ik.reachable) {
      neutral[3U * leg + 0U] = ik.angles.coxa_rad;
      neutral[3U * leg + 1U] = ik.angles.femur_rad;
      neutral[3U * leg + 2U] = ik.angles.tibia_rad;
    }
  }
  return neutral;
}

bool AntdroidServoSystem::onInit(
  const ServoSystemConfig & config,
  std::shared_ptr<II2cBus> custom_i2c_bus)
{
  try {
    config_ = config;
    if (!config_.geometry_yaml_path.empty()) {
      hexapod_cfg_ = antdroid_locomotion::HexapodConfig::fromYamlFile(config_.geometry_yaml_path);
    } else {
      hexapod_cfg_ = antdroid_locomotion::HexapodConfig{};
    }

    if (!config_.calibration_yaml_path.empty()) {
      calibration_map_ = ServoCalibrationMap::fromYamlFile(config_.calibration_yaml_path);
    } else {
      calibration_map_ = ServoCalibrationMap::createDefault();
    }
    if (!config_.i2c_device.empty()) {
      calibration_map_.i2c_device = config_.i2c_device;
    }

    const double pwm_rate = (config_.pwm_update_rate_hz > 1.0)
      ? std::min(config_.pwm_update_rate_hz, hexapod_cfg_.control_loop_frequency_hz)
      : hexapod_cfg_.pwm_update_frequency_hz;
    pwm_write_period_s_ = 1.0 / pwm_rate;

    battery_voltage_v_ = config_.nominal_battery_voltage_v;
    measured_loop_freq_hz_ = hexapod_cfg_.control_loop_frequency_hz;
    slew_limiter_.setMaxVelocity(hexapod_cfg_.max_joint_velocity_rad_s);

    if (custom_i2c_bus) {
      i2c_bus_ = std::move(custom_i2c_bus);
    } else if (config_.use_mock_hardware) {
      i2c_bus_ = std::make_shared<LoopbackMockI2cBus>();
    } else {
      i2c_bus_ = std::make_shared<LinuxI2cBus>();
    }

    pca_driver_ = std::make_unique<Pca9685Driver>(i2c_bus_, calibration_map_);

    const auto neutral = computeNeutralStandingAngles();
    command_positions_rad_ = neutral;
    state_positions_rad_ = neutral;
    state_velocities_rad_s_.fill(0.0);
    slew_limiter_.reset(neutral);

    pwm_write_accumulator_s_ = 0.0;
    pwm_write_count_ = 0;
    state_ = HardwareLifecycleState::kUnconfigured;
    return true;
  } catch (const std::exception &) {
    state_ = HardwareLifecycleState::kError;
    return false;
  }
}

bool AntdroidServoSystem::onConfigure()
{
  if (!pca_driver_) {
    state_ = HardwareLifecycleState::kError;
    return false;
  }
  if (!pca_driver_->initialize()) {
    state_ = HardwareLifecycleState::kError;
    return false;
  }
  // Keep outputs inhibited while in Inactive state
  (void)pca_driver_->disableAllOutputs();
  state_ = HardwareLifecycleState::kInactive;
  return true;
}

bool AntdroidServoSystem::onActivate()
{
  if (state_ != HardwareLifecycleState::kInactive || !pca_driver_) {
    return false;
  }

  const auto neutral = computeNeutralStandingAngles();
  command_positions_rad_ = neutral;
  state_positions_rad_ = neutral;
  state_velocities_rad_s_.fill(0.0);
  slew_limiter_.reset(neutral);

  // Force an immediate write of the neutral stance on activation
  pwm_write_accumulator_s_ = pwm_write_period_s_;
  if (!pca_driver_->writeAllJointAnglesBatch(command_positions_rad_)) {
    state_ = HardwareLifecycleState::kError;
    return false;
  }
  pwm_write_accumulator_s_ = 0.0;
  ++pwm_write_count_;
  state_ = HardwareLifecycleState::kActive;
  return true;
}

bool AntdroidServoSystem::onDeactivate() noexcept
{
  if (pca_driver_) {
    (void)pca_driver_->disableAllOutputs();
  }
  state_velocities_rad_s_.fill(0.0);
  state_ = HardwareLifecycleState::kInactive;
  return true;
}

bool AntdroidServoSystem::onError() noexcept
{
  if (pca_driver_) {
    (void)pca_driver_->disableAllOutputs();
  }
  state_ = HardwareLifecycleState::kError;
  return true;
}

void AntdroidServoSystem::read(double dt_s) noexcept
{
  if (dt_s > 1e-6 && std::isfinite(dt_s)) {
    const double inst_freq = 1.0 / dt_s;
    // Exponential moving average (alpha = 0.05) for smooth telemetry reporting
    measured_loop_freq_hz_ = 0.95 * measured_loop_freq_hz_ + 0.05 * inst_freq;
  }

  if (state_ == HardwareLifecycleState::kActive) {
    state_positions_rad_ = slew_limiter_.step(command_positions_rad_, dt_s);
    state_velocities_rad_s_ = slew_limiter_.velocities();
  } else {
    state_velocities_rad_s_.fill(0.0);
  }
}

bool AntdroidServoSystem::write(double dt_s) noexcept
{
  if (state_ != HardwareLifecycleState::kActive || !pca_driver_) {
    return false;
  }

  pwm_write_accumulator_s_ += std::max(0.0, dt_s);
  // Allow 100 us tolerance so 10 x 0.002 s = 0.020 s triggers reliably every 10th tick
  if (pwm_write_accumulator_s_ + 1e-4 >= pwm_write_period_s_) {
    pwm_write_accumulator_s_ = std::fmod(pwm_write_accumulator_s_, pwm_write_period_s_);
    if (!pca_driver_->writeAllJointAnglesBatch(command_positions_rad_)) {
      return false;
    }
    ++pwm_write_count_;
  }
  return true;
}

void AntdroidServoSystem::setCommandPositions(
  const std::array<double, antdroid_locomotion::kNumJoints> & cmd_positions_rad) noexcept
{
  command_positions_rad_ = cmd_positions_rad;
}

void AntdroidServoSystem::setJointCommand(std::size_t joint_index, double angle_rad) noexcept
{
  if (joint_index < antdroid_locomotion::kNumJoints && std::isfinite(angle_rad)) {
    command_positions_rad_[joint_index] = angle_rad;
  }
}

const std::array<double, antdroid_locomotion::kNumJoints> &
AntdroidServoSystem::commandPositions() const noexcept
{
  return command_positions_rad_;
}

const std::array<double, antdroid_locomotion::kNumJoints> &
AntdroidServoSystem::statePositions() const noexcept
{
  return state_positions_rad_;
}

const std::array<double, antdroid_locomotion::kNumJoints> &
AntdroidServoSystem::stateVelocities() const noexcept
{
  return state_velocities_rad_s_;
}

double AntdroidServoSystem::batteryVoltage() const noexcept
{
  return battery_voltage_v_;
}

void AntdroidServoSystem::setBatteryVoltage(double voltage_v) noexcept
{
  if (std::isfinite(voltage_v) && voltage_v >= 0.0) {
    battery_voltage_v_ = voltage_v;
  }
}

double AntdroidServoSystem::measuredLoopFrequencyHz() const noexcept
{
  return measured_loop_freq_hz_;
}

HardwareLifecycleState AntdroidServoSystem::lifecycleState() const noexcept
{
  return state_;
}

std::size_t AntdroidServoSystem::pwmWriteCount() const noexcept
{
  return pwm_write_count_;
}

std::size_t AntdroidServoSystem::i2cErrorCount() const noexcept
{
  return pca_driver_ ? pca_driver_->errorCount() : 0U;
}

const antdroid_locomotion::HexapodConfig & AntdroidServoSystem::hexapodConfig() const noexcept
{
  return hexapod_cfg_;
}

const Pca9685Driver * AntdroidServoSystem::pcaDriver() const noexcept
{
  return pca_driver_.get();
}

}  // namespace antdroid_edge
