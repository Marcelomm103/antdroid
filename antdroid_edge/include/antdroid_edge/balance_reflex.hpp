#ifndef ANTDROID_EDGE__BALANCE_REFLEX_HPP_
#define ANTDROID_EDGE__BALANCE_REFLEX_HPP_

#include "antdroid_locomotion/gait_generator.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_edge
{

struct BalanceReflexConfig
{
  bool enabled{true};
  double kp{0.65};
  double ki{1.20};
  double kd{0.02};
  double deadband_rad{antdroid_locomotion::degToRad(1.0)};        // 1.0 deg deadband
  double max_authority_rad{antdroid_locomotion::degToRad(12.0)};  // +/- 12.0 deg clamp
  double gyro_lpf_cutoff_hz{25.0};                                // 1st-order LPF on gyro rate
  double max_rate_rad_s{
    0.85 * antdroid_locomotion::degToRad(370.0)};                 // BalanceSpeedProportion * MaxRealSpeed
};

class BalanceReflex
{
public:
  explicit BalanceReflex(const BalanceReflexConfig & cfg = BalanceReflexConfig{}) noexcept;

  void setConfig(const BalanceReflexConfig & cfg) noexcept;
  const BalanceReflexConfig & config() const noexcept;

  void reset() noexcept;
  void setFreezeIntegral(bool freeze) noexcept;
  bool isIntegralFrozen() const noexcept;

  // Executes one 500 Hz step of the active leveling PI-D loop.
  // Returns the compensatory (roll_offset_rad, pitch_offset_rad) fed to BodyPostureSolver.
  antdroid_locomotion::BalanceCompensation update(
    double target_roll_rad,
    double target_pitch_rad,
    double measured_roll_rad,
    double measured_pitch_rad,
    double gyro_roll_rate_rad_s,
    double gyro_pitch_rate_rad_s,
    double dt_s) noexcept;

  antdroid_locomotion::BalanceCompensation currentCompensation() const noexcept;
  double integralRoll() const noexcept;
  double integralPitch() const noexcept;

private:
  BalanceReflexConfig cfg_{};
  bool freeze_integral_{false};
  double integral_roll_{0.0};
  double integral_pitch_{0.0};
  double filtered_gyro_roll_{0.0};
  double filtered_gyro_pitch_{0.0};
  antdroid_locomotion::BalanceCompensation output_{0.0, 0.0};

  double applyDeadband(double error_rad) const noexcept;
};

}  // namespace antdroid_edge

#endif  // ANTDROID_EDGE__BALANCE_REFLEX_HPP_
