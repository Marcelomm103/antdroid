#ifndef ANTDROID_LOCOMOTION__GAIT_GENERATOR_HPP_
#define ANTDROID_LOCOMOTION__GAIT_GENERATOR_HPP_

#include <array>
#include <cstdint>

#include "antdroid_locomotion/body_posture_solver.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"
#include "antdroid_locomotion/leg_kinematics.hpp"
#include "antdroid_locomotion/slew_rate_limiter.hpp"

namespace antdroid_locomotion
{

enum class GaitType : std::uint8_t
{
  kTripod = 0,  // Matches MotionIntent::GAIT_TRIPOD = 0
  kRipple = 1,  // Matches MotionIntent::GAIT_RIPPLE = 1
  kWave = 2     // Heavy-payload wave gait (5 legs on ground, duty factor 5/6)
};

struct MotionCommand
{
  double vx_m_s{0.0};
  double vy_m_s{0.0};
  double wz_rad_s{0.0};
  double body_height_m{0.110};
  double body_pitch_rad{0.0};
  double body_roll_rad{0.0};
  GaitType gait_type{GaitType::kTripod};
  bool force_ground_stance{false};
};

struct BalanceCompensation
{
  double roll_offset_rad{0.0};
  double pitch_offset_rad{0.0};
};

struct GaitStepOutput
{
  // 18 joint positions in URDF convention (rad): leg0..leg5 x (coxa, femur, tibia)
  std::array<double, kNumJoints> joint_positions_rad{};
  // 18 joint velocities (rad/s)
  std::array<double, kNumJoints> joint_velocities_rad_s{};
  // 18 joint positions in legacy physical servo sign convention (rad)
  std::array<double, kNumJoints> legacy_servo_positions_rad{};
  // 6 foot positions in each leg's local frame [m]
  std::array<Vec3d, kNumLegs> foot_positions_leg_frame{};
  // True when leg i is in ground contact (stance phase)
  std::array<bool, kNumLegs> leg_in_stance{{true, true, true, true, true, true}};
  // Current global gait phase in [0, 1)
  double global_phase{0.0};
  // True when robot has zero velocity command and all 6 legs are settled on the ground
  bool is_stationary{true};
  // True when requested velocity step amplitude was clamped by anti-collision bounds
  bool step_amplitude_clamped{false};
  // True when all 6 leg IKs succeeded on this tick
  bool all_ik_reachable{true};
};

struct GaitSchedule
{
  double duty_factor{0.5};                     // Fraction of cycle spent in stance (0, 1)
  double base_cycle_frequency_hz{1.25};        // Gait cycle frequency [Hz]
  std::array<double, kNumLegs> phase_offsets{}; // Per-leg phase offset in [0, 1)
};

class GaitGenerator
{
public:
  explicit GaitGenerator(const HexapodConfig & cfg = HexapodConfig{});

  void setConfig(const HexapodConfig & cfg);
  const HexapodConfig & config() const noexcept;

  // Resets the generator to neutral standing posture for the active stance profile.
  GaitStepOutput resetToNeutral(double body_height_override_m = 0.0) noexcept;

  // Advances the continuous phase-driven gait generator by dt_s seconds (nominal 0.002 s @ 500 Hz).
  // Combines holonomic planar velocity (vx, vy, wz), 3D body posture, and IMU balance compensation.
  GaitStepOutput step(
    const MotionCommand & cmd,
    double dt_s,
    const BalanceCompensation & balance_comp = BalanceCompensation{},
    double speed_scale = 1.0) noexcept;

  bool isStationary() const noexcept;
  double globalPhase() const noexcept;

  // Returns the phase schedule for a given GaitType
  //   - kTripod: sequence {0, 1, 1, 0, 0, 1} from Hexapod::EnableTripodGait() -> offsets {0, 0.5, 0.5, 0, 0, 0.5}
  //   - kRipple: sequence {0, 2, 3, 1, 2, 0} from Hexapod::EnableRippleGait() -> offsets {0, 0.5, 0.75, 0.25, 0.5, 0}
  //   - kWave:   6-beat sequence {0, 3, 1, 4, 2, 5} -> offsets {0/6, 3/6, 1/6, 4/6, 2/6, 5/6}
  static GaitSchedule getSchedule(GaitType gait_type) noexcept;

private:
  HexapodConfig cfg_;
  SlewRateLimiter slew_limiter_;
  double global_phase_{0.0};
  bool is_stationary_{true};
  std::array<double, kNumJoints> last_valid_urdf_joints_{};
  std::array<Vec3d, kNumLegs> last_foot_positions_{};
};

}  // namespace antdroid_locomotion

#endif  // ANTDROID_LOCOMOTION__GAIT_GENERATOR_HPP_
