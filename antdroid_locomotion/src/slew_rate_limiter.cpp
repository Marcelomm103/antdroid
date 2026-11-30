#include "antdroid_locomotion/slew_rate_limiter.hpp"

#include <algorithm>
#include <cmath>

namespace antdroid_locomotion
{

SlewRateLimiter::SlewRateLimiter(double max_velocity_rad_s) noexcept
: max_velocity_rad_s_(std::max(0.0, max_velocity_rad_s))
{
}

void SlewRateLimiter::setMaxVelocity(double max_velocity_rad_s) noexcept
{
  max_velocity_rad_s_ = std::max(0.0, max_velocity_rad_s);
}

double SlewRateLimiter::maxVelocity() const noexcept
{
  return max_velocity_rad_s_;
}

void SlewRateLimiter::reset(const std::array<double, kNumJoints> & initial_positions_rad) noexcept
{
  positions_ = initial_positions_rad;
  velocities_.fill(0.0);
  initialized_ = true;
}

const std::array<double, kNumJoints> & SlewRateLimiter::step(
  const std::array<double, kNumJoints> & target_positions_rad,
  double dt_s,
  double speed_scale) noexcept
{
  if (!initialized_) {
    reset(target_positions_rad);
    return positions_;
  }

  if (dt_s <= 0.0) {
    velocities_.fill(0.0);
    return positions_;
  }

  const double clamped_scale = std::clamp(speed_scale, 0.0, 1.0);
  const double max_delta = max_velocity_rad_s_ * clamped_scale * dt_s;

  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const double diff = target_positions_rad[i] - positions_[i];
    const double applied_delta = std::clamp(diff, -max_delta, max_delta);
    positions_[i] += applied_delta;
    velocities_[i] = applied_delta / dt_s;
  }

  return positions_;
}

const std::array<double, kNumJoints> & SlewRateLimiter::positions() const noexcept
{
  return positions_;
}

const std::array<double, kNumJoints> & SlewRateLimiter::velocities() const noexcept
{
  return velocities_;
}

bool SlewRateLimiter::isInitialized() const noexcept
{
  return initialized_;
}

double SlewRateLimiter::calculateLegMoveTimeS(
  const JointAngles & current_angles,
  const JointAngles & target_angles,
  double max_velocity_rad_s,
  double speed_ratio) noexcept
{
  const double effective_speed = max_velocity_rad_s * std::clamp(speed_ratio, 1e-3, 1.0);
  if (effective_speed <= 0.0) {
    return 0.0;
  }

  const double d_coxa = std::abs(target_angles.coxa_rad - current_angles.coxa_rad);
  const double d_femur = std::abs(target_angles.femur_rad - current_angles.femur_rad);
  const double d_tibia = std::abs(target_angles.tibia_rad - current_angles.tibia_rad);
  const double max_diff = std::max({d_coxa, d_femur, d_tibia});

  return max_diff / effective_speed;
}

}  // namespace antdroid_locomotion
