#ifndef ANTDROID_EDGE__ANTDROID_SERVO_SYSTEM_HPP_
#define ANTDROID_EDGE__ANTDROID_SERVO_SYSTEM_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "antdroid_edge/pca9685_driver.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"
#include "antdroid_locomotion/slew_rate_limiter.hpp"

namespace antdroid_edge
{

enum class HardwareLifecycleState : std::uint8_t
{
  kUnconfigured = 0,
  kInactive = 1,
  kActive = 2,
  kError = 3
};

struct ServoSystemConfig
{
  bool use_mock_hardware{false};
  std::string i2c_device{"/dev/i2c-1"};
  std::string calibration_yaml_path{};
  std::string geometry_yaml_path{};
  double pwm_update_rate_hz{50.0};
  double nominal_battery_voltage_v{11.1};
};

class AntdroidServoSystem
{
public:
  AntdroidServoSystem() = default;
  ~AntdroidServoSystem();

  // Lifecycle transitions (mirrors ros2_control hardware_interface::SystemInterface)
  bool onInit(
    const ServoSystemConfig & config,
    std::shared_ptr<II2cBus> custom_i2c_bus = nullptr);
  bool onConfigure();
  bool onActivate();
  bool onDeactivate() noexcept;
  bool onError() noexcept;

  // Executed at 500 Hz BEFORE controller update:
  // Advances the 370 deg/s slew-rate model to estimate current open-loop joint positions/velocities
  // and updates the exponentially smoothed loop frequency measurement.
  void read(double dt_s) noexcept;

  // Executed at 500 Hz AFTER controller update:
  // Accumulates dt_s and decimates batched I2C writes to pwm_update_rate_hz (50-100 Hz)
  // onto the two PCA9685 boards (0x40 and 0x41).
  bool write(double dt_s) noexcept;

  // Command interface access (18 joints in URDF order: leg0..leg5 x coxa/femur/tibia [rad])
  void setCommandPositions(
    const std::array<double, antdroid_locomotion::kNumJoints> & cmd_positions_rad) noexcept;
  void setJointCommand(std::size_t joint_index, double angle_rad) noexcept;
  const std::array<double, antdroid_locomotion::kNumJoints> & commandPositions() const noexcept;

  // State interface access (18 joints in URDF order [rad] and [rad/s])
  const std::array<double, antdroid_locomotion::kNumJoints> & statePositions() const noexcept;
  const std::array<double, antdroid_locomotion::kNumJoints> & stateVelocities() const noexcept;

  double batteryVoltage() const noexcept;
  void setBatteryVoltage(double voltage_v) noexcept;
  double measuredLoopFrequencyHz() const noexcept;
  HardwareLifecycleState lifecycleState() const noexcept;
  std::size_t pwmWriteCount() const noexcept;
  std::size_t i2cErrorCount() const noexcept;

  const antdroid_locomotion::HexapodConfig & hexapodConfig() const noexcept;
  const Pca9685Driver * pcaDriver() const noexcept;

private:
  ServoSystemConfig config_{};
  antdroid_locomotion::HexapodConfig hexapod_cfg_{};
  ServoCalibrationMap calibration_map_{ServoCalibrationMap::createDefault()};
  std::shared_ptr<II2cBus> i2c_bus_{};
  std::unique_ptr<Pca9685Driver> pca_driver_{};
  antdroid_locomotion::SlewRateLimiter slew_limiter_{};

  HardwareLifecycleState state_{HardwareLifecycleState::kUnconfigured};
  std::array<double, antdroid_locomotion::kNumJoints> command_positions_rad_{};
  std::array<double, antdroid_locomotion::kNumJoints> state_positions_rad_{};
  std::array<double, antdroid_locomotion::kNumJoints> state_velocities_rad_s_{};

  double battery_voltage_v_{11.1};
  double measured_loop_freq_hz_{500.0};
  double pwm_write_accumulator_s_{0.0};
  double pwm_write_period_s_{0.020};
  std::size_t pwm_write_count_{0};

  std::array<double, antdroid_locomotion::kNumJoints> computeNeutralStandingAngles() const noexcept;
};

}  // namespace antdroid_edge

#endif  // ANTDROID_EDGE__ANTDROID_SERVO_SYSTEM_HPP_
