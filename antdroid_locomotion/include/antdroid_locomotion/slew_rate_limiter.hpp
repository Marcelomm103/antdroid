#ifndef ANTDROID_LOCOMOTION__SLEW_RATE_LIMITER_HPP_
#define ANTDROID_LOCOMOTION__SLEW_RATE_LIMITER_HPP_

#include <array>

#include "antdroid_locomotion/hexapod_config.hpp"
#include "antdroid_locomotion/leg_kinematics.hpp"

namespace antdroid_locomotion
{

class SlewRateLimiter
{
public:
  explicit SlewRateLimiter(double max_velocity_rad_s = degToRad(370.0)) noexcept;

  void setMaxVelocity(double max_velocity_rad_s) noexcept;
  double maxVelocity() const noexcept;

  void reset(const std::array<double, kNumJoints> & initial_positions_rad) noexcept;

  // Advances the internal joint states toward target_positions_rad over time step dt_s,
  // enforcing |dq/dt| <= max_velocity_rad_s * speed_scale for each of the 18 joints.
  const std::array<double, kNumJoints> & step(
    const std::array<double, kNumJoints> & target_positions_rad,
    double dt_s,
    double speed_scale = 1.0) noexcept;

  const std::array<double, kNumJoints> & positions() const noexcept;
  const std::array<double, kNumJoints> & velocities() const noexcept;
  bool isInitialized() const noexcept;

  // Mirrors Leg::CalculateTimeMove(speed) from legacy firmware/leg.cpp:
  // computes the minimum synchronized duration [s] required for a leg to move from
  // current_angles to target_angles at max_velocity_rad_s * speed_ratio.
  static double calculateLegMoveTimeS(
    const JointAngles & current_angles,
    const JointAngles & target_angles,
    double max_velocity_rad_s,
    double speed_ratio = 1.0) noexcept;

private:
  double max_velocity_rad_s_;
  bool initialized_{false};
  std::array<double, kNumJoints> positions_{};
  std::array<double, kNumJoints> velocities_{};
};

}  // namespace antdroid_locomotion

#endif  // ANTDROID_LOCOMOTION__SLEW_RATE_LIMITER_HPP_
