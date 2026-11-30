#include "antdroid_edge/balance_reflex.hpp"

#include <algorithm>
#include <cmath>

namespace antdroid_edge
{

BalanceReflex::BalanceReflex(const BalanceReflexConfig & cfg) noexcept
: cfg_(cfg)
{
}

void BalanceReflex::setConfig(const BalanceReflexConfig & cfg) noexcept
{
  cfg_ = cfg;
}

const BalanceReflexConfig & BalanceReflex::config() const noexcept
{
  return cfg_;
}

void BalanceReflex::reset() noexcept
{
  integral_roll_ = 0.0;
  integral_pitch_ = 0.0;
  filtered_gyro_roll_ = 0.0;
  filtered_gyro_pitch_ = 0.0;
  output_ = {0.0, 0.0};
}

void BalanceReflex::setFreezeIntegral(bool freeze) noexcept
{
  freeze_integral_ = freeze;
}

bool BalanceReflex::isIntegralFrozen() const noexcept
{
  return freeze_integral_;
}

double BalanceReflex::applyDeadband(double error_rad) const noexcept
{
  const double db = std::max(0.0, cfg_.deadband_rad);
  if (std::abs(error_rad) <= db) {
    return 0.0;
  }
  return (error_rad > 0.0) ? (error_rad - db) : (error_rad + db);
}

antdroid_locomotion::BalanceCompensation BalanceReflex::update(
  double target_roll_rad,
  double target_pitch_rad,
  double measured_roll_rad,
  double measured_pitch_rad,
  double gyro_roll_rate_rad_s,
  double gyro_pitch_rate_rad_s,
  double dt_s) noexcept
{
  if (!cfg_.enabled || dt_s <= 0.0 || !std::isfinite(dt_s)) {
    return output_;
  }

  // 1. Continuous deadband on orientation error
  const double err_roll = applyDeadband(target_roll_rad - measured_roll_rad);
  const double err_pitch = applyDeadband(target_pitch_rad - measured_pitch_rad);

  // 2. First-order low-pass filter on angular velocity to reject servo gear chatter
  const double rc = 1.0 / (2.0 * antdroid_locomotion::kPi * std::max(1.0, cfg_.gyro_lpf_cutoff_hz));
  const double alpha = std::clamp(dt_s / (rc + dt_s), 0.0, 1.0);
  filtered_gyro_roll_ += alpha * (gyro_roll_rate_rad_s - filtered_gyro_roll_);
  filtered_gyro_pitch_ += alpha * (gyro_pitch_rate_rad_s - filtered_gyro_pitch_);

  const double max_auth = std::max(0.0, cfg_.max_authority_rad);

  // 3. Conditional integration with anti-windup clamping
  if (!freeze_integral_ && cfg_.ki > 0.0) {
    const double candidate_i_roll = integral_roll_ + cfg_.ki * err_roll * dt_s;
    const double candidate_i_pitch = integral_pitch_ + cfg_.ki * err_pitch * dt_s;
    integral_roll_ = std::clamp(candidate_i_roll, -max_auth, max_auth);
    integral_pitch_ = std::clamp(candidate_i_pitch, -max_auth, max_auth);
  }

  // 4. PI-D output computation with authority saturation
  const double raw_u_roll = std::clamp(
    cfg_.kp * err_roll + integral_roll_ - cfg_.kd * filtered_gyro_roll_,
    -max_auth,
    max_auth);
  const double raw_u_pitch = std::clamp(
    cfg_.kp * err_pitch + integral_pitch_ - cfg_.kd * filtered_gyro_pitch_,
    -max_auth,
    max_auth);

  // 5. Rate-limit posture compensation changes (BalanceSpeedProportion * MaxRealSpeed)
  const double max_step = std::max(1e-6, cfg_.max_rate_rad_s * dt_s);
  output_.roll_offset_rad += std::clamp(raw_u_roll - output_.roll_offset_rad, -max_step, max_step);
  output_.pitch_offset_rad +=
    std::clamp(raw_u_pitch - output_.pitch_offset_rad, -max_step, max_step);

  output_.roll_offset_rad = std::clamp(output_.roll_offset_rad, -max_auth, max_auth);
  output_.pitch_offset_rad = std::clamp(output_.pitch_offset_rad, -max_auth, max_auth);

  return output_;
}

antdroid_locomotion::BalanceCompensation BalanceReflex::currentCompensation() const noexcept
{
  return output_;
}

double BalanceReflex::integralRoll() const noexcept
{
  return integral_roll_;
}

double BalanceReflex::integralPitch() const noexcept
{
  return integral_pitch_;
}

}  // namespace antdroid_edge
