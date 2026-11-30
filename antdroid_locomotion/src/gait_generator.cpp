#include "antdroid_locomotion/gait_generator.hpp"

#include <algorithm>
#include <cmath>

namespace antdroid_locomotion
{
namespace
{

constexpr double kLinearVelocityDeadbandMps = 1e-4;
constexpr double kAngularVelocityDeadbandRadps = 1e-4;

// Smooth C2 minimum-jerk interpolation s(u) in [0, 1] for u in [0, 1]:
// zero velocity and zero acceleration at liftoff (u=0) and touchdown (u=1).
constexpr double smoothStepQuintic(double u) noexcept
{
  const double c = (u < 0.0) ? 0.0 : ((u > 1.0) ? 1.0 : u);
  return c * c * c * (10.0 + c * (-15.0 + 6.0 * c));
}

}  // namespace

GaitGenerator::GaitGenerator(const HexapodConfig & cfg)
: cfg_(cfg),
  slew_limiter_(cfg.max_joint_velocity_rad_s)
{
  cfg_.validate();
  (void)resetToNeutral();
}

void GaitGenerator::setConfig(const HexapodConfig & cfg)
{
  cfg.validate();
  cfg_ = cfg;
  slew_limiter_.setMaxVelocity(cfg_.max_joint_velocity_rad_s);
}

const HexapodConfig & GaitGenerator::config() const noexcept
{
  return cfg_;
}

GaitSchedule GaitGenerator::getSchedule(GaitType gait_type) noexcept
{
  switch (gait_type) {
    case GaitType::kRipple:
      // Legacy sequence {0, 2, 3, 1, 2, 0} over 4 steps
      return GaitSchedule{
        0.65,
        1.10,
        {{0.0, 0.50, 0.75, 0.25, 0.50, 0.0}}
      };
    case GaitType::kWave:
      // 6-phase wave gait for heavy payload (5 legs supporting at all times)
      return GaitSchedule{
        5.0 / 6.0,
        0.85,
        {{0.0 / 6.0, 3.0 / 6.0, 1.0 / 6.0, 4.0 / 6.0, 2.0 / 6.0, 5.0 / 6.0}}
      };
    case GaitType::kTripod:
    default:
      // Legacy sequence {0, 1, 1, 0, 0, 1} over 2 steps
      return GaitSchedule{
        0.50,
        1.40,
        {{0.0, 0.50, 0.50, 0.0, 0.0, 0.50}}
      };
  }
}

GaitStepOutput GaitGenerator::resetToNeutral(double body_height_override_m) noexcept
{
  global_phase_ = 0.0;
  is_stationary_ = true;

  const StanceProfile stance = cfg_.getActiveStance();
  const double body_height = (body_height_override_m > 0.02)
    ? body_height_override_m
    : stance.body_height_m;

  GaitStepOutput out{};
  out.global_phase = 0.0;
  out.is_stationary = true;
  out.all_ik_reachable = true;

  for (std::size_t i = 0; i < kNumLegs; ++i) {
    const Vec3d neutral_foot = LegKinematics::defaultFootPosition(
      i, stance.foot_distance_m, body_height, cfg_);
    last_foot_positions_[i] = neutral_foot;
    out.foot_positions_leg_frame[i] = neutral_foot;
    out.leg_in_stance[i] = true;

    const IkResult ik = LegKinematics::solveLegIK(i, neutral_foot, cfg_);
    if (ik.reachable) {
      last_valid_urdf_joints_[3U * i + 0U] = ik.angles.coxa_rad;
      last_valid_urdf_joints_[3U * i + 1U] = ik.angles.femur_rad;
      last_valid_urdf_joints_[3U * i + 2U] = ik.angles.tibia_rad;
    } else {
      out.all_ik_reachable = false;
    }
  }

  slew_limiter_.reset(last_valid_urdf_joints_);
  out.joint_positions_rad = slew_limiter_.positions();
  out.joint_velocities_rad_s = slew_limiter_.velocities();

  for (std::size_t i = 0; i < kNumLegs; ++i) {
    const JointAngles urdf_a{
      out.joint_positions_rad[3U * i + 0U],
      out.joint_positions_rad[3U * i + 1U],
      out.joint_positions_rad[3U * i + 2U]
    };
    const JointAngles servo_a = LegKinematics::toLegacyServoAngles(i, urdf_a);
    out.legacy_servo_positions_rad[3U * i + 0U] = servo_a.coxa_rad;
    out.legacy_servo_positions_rad[3U * i + 1U] = servo_a.femur_rad;
    out.legacy_servo_positions_rad[3U * i + 2U] = servo_a.tibia_rad;
  }

  return out;
}

GaitStepOutput GaitGenerator::step(
  const MotionCommand & cmd,
  double dt_s,
  const BalanceCompensation & balance_comp,
  double speed_scale) noexcept
{
  const StanceProfile stance = cfg_.getActiveStance();
  const GaitSchedule schedule = getSchedule(cmd.gait_type);

  // Clamp requested body height within safe vertical workspace
  const double min_body_height_m = 0.050;
  const double max_body_height_m = std::abs(cfg_.maxFloorDepthM()) - 0.012;
  const double raw_height = (cmd.body_height_m > 0.01) ? cmd.body_height_m : stance.body_height_m;
  const double target_body_height_m = std::clamp(raw_height, min_body_height_m, max_body_height_m);

  // Combine commanded posture with IMU active balance reflex compensation, clamped to max_safe_tilt_rad
  const double max_posture_angle = 0.85 * cfg_.max_safe_tilt_rad;
  const BodyPose combined_pose{
    std::clamp(cmd.body_roll_rad + balance_comp.roll_offset_rad, -max_posture_angle, max_posture_angle),
    std::clamp(cmd.body_pitch_rad + balance_comp.pitch_offset_rad, -max_posture_angle, max_posture_angle),
    0.0
  };

  const bool velocity_commanded =
    (std::hypot(cmd.vx_m_s, cmd.vy_m_s) > kLinearVelocityDeadbandMps) ||
    (std::abs(cmd.wz_rad_s) > kAngularVelocityDeadbandRadps);

  GaitStepOutput out{};
  out.all_ik_reachable = true;

  // Anti-collision step amplitude bound (mirrors Hexapod::IsCollising() with safety margin)
  const double max_step_amp_m = 0.65 * cfg_.maxSafeStepAmplitudeM(stance.foot_distance_m);
  const double cycle_period_s = 1.0 / schedule.base_cycle_frequency_hz;
  const double stance_duration_s = schedule.duty_factor * cycle_period_s;

  // Advance global phase if velocity is commanded or if legs are still mid-stride returning to neutral
  if (cmd.force_ground_stance) {
    global_phase_ = 0.0;
    is_stationary_ = true;
  } else if (dt_s > 0.0 && (velocity_commanded || !is_stationary_)) {
    global_phase_ += schedule.base_cycle_frequency_hz * dt_s;
    if (!velocity_commanded && global_phase_ >= 1.0) {
      // Completed settling cycle back to neutral stance
      global_phase_ = 0.0;
      is_stationary_ = true;
    } else {
      global_phase_ = std::fmod(global_phase_, 1.0);
      if (global_phase_ < 0.0) {
        global_phase_ += 1.0;
      }
      is_stationary_ = false;
    }
  } else if (!velocity_commanded) {
    is_stationary_ = true;
    global_phase_ = 0.0;
  }

  out.global_phase = global_phase_;
  out.is_stationary = is_stationary_;

  std::array<double, kNumJoints> desired_urdf_joints = last_valid_urdf_joints_;

  for (std::size_t i = 0; i < kNumLegs; ++i) {
    const Vec3d neutral_foot = LegKinematics::defaultFootPosition(
      i, stance.foot_distance_m, target_body_height_m, cfg_);
    const LegMountConfig mount = cfg_.getLegMount(i);

    // Nominal foot position in body frame (for yaw rotation lever arm: r = c_i + p_neutral_i)
    const double r_body_x = mount.offset_x_m + neutral_foot.x;
    const double r_body_y = mount.offset_y_m + neutral_foot.y;

    // Velocity of body at foot i due to linear (vx, vy) + angular (wz x r)
    const double foot_vel_x = cmd.vx_m_s - cmd.wz_rad_s * r_body_y;
    const double foot_vel_y = cmd.vy_m_s + cmd.wz_rad_s * r_body_x;

    // Half-stride displacement from neutral stance
    double half_stride_x = 0.5 * foot_vel_x * stance_duration_s;
    double half_stride_y = 0.5 * foot_vel_y * stance_duration_s;
    const double half_stride_norm = std::hypot(half_stride_x, half_stride_y);
    if (half_stride_norm > max_step_amp_m && half_stride_norm > 1e-9) {
      const double scale = max_step_amp_m / half_stride_norm;
      half_stride_x *= scale;
      half_stride_y *= scale;
      out.step_amplitude_clamped = true;
    }

    Vec3d target_foot_before_posture = neutral_foot;
    bool in_stance = true;

    if (!is_stationary_) {
      double leg_phase = std::fmod(global_phase_ + schedule.phase_offsets[i], 1.0);
      if (leg_phase < 0.0) {
        leg_phase += 1.0;
      }

      if (leg_phase < schedule.duty_factor) {
        // Stance phase: foot sweeps backward from +half_stride to -half_stride on the ground
        in_stance = true;
        const double u = leg_phase / schedule.duty_factor;  // in [0, 1)
        const double alpha = 1.0 - 2.0 * u;                 // +1 -> -1
        target_foot_before_posture.x = neutral_foot.x + alpha * half_stride_x;
        target_foot_before_posture.y = neutral_foot.y + alpha * half_stride_y;
        target_foot_before_posture.z = neutral_foot.z;
      } else {
        // Swing phase: foot lifts by step_clearance_m and moves from -half_stride to +half_stride
        in_stance = false;
        const double w = (leg_phase - schedule.duty_factor) / (1.0 - schedule.duty_factor);
        const double s = smoothStepQuintic(w);
        const double alpha = -1.0 + 2.0 * s;                // -1 -> +1
        const double swing_lift_z = stance.step_clearance_m * std::sin(kPi * w);

        target_foot_before_posture.x = neutral_foot.x + alpha * half_stride_x;
        target_foot_before_posture.y = neutral_foot.y + alpha * half_stride_y;
        target_foot_before_posture.z = neutral_foot.z + swing_lift_z;
      }
    }

    out.leg_in_stance[i] = in_stance;

    // Apply 3D body posture + IMU balance rotation around body center
    const Vec3d posed_foot = BodyPostureSolver::transformFootForBodyPose(
      i, target_foot_before_posture, combined_pose, cfg_);

    IkResult ik = LegKinematics::solveLegIK(i, posed_foot, cfg_);
    if (!ik.reachable && !in_stance) {
      // Try swing fallback retraction if high clearance point clipped the outer sphere
      Vec3d fallback_foot{};
      ik = LegKinematics::solveSwingTransferIK(
        i, last_foot_positions_[i], neutral_foot, stance.step_clearance_m * 0.5, cfg_, &fallback_foot);
      if (ik.reachable) {
        out.foot_positions_leg_frame[i] = fallback_foot;
      }
    } else {
      out.foot_positions_leg_frame[i] = posed_foot;
    }

    if (ik.reachable) {
      desired_urdf_joints[3U * i + 0U] = ik.angles.coxa_rad;
      desired_urdf_joints[3U * i + 1U] = ik.angles.femur_rad;
      desired_urdf_joints[3U * i + 2U] = ik.angles.tibia_rad;
      last_foot_positions_[i] = out.foot_positions_leg_frame[i];
    } else {
      out.all_ik_reachable = false;
      out.foot_positions_leg_frame[i] = last_foot_positions_[i];
    }
  }

  last_valid_urdf_joints_ = desired_urdf_joints;
  out.joint_positions_rad = slew_limiter_.step(desired_urdf_joints, dt_s, speed_scale);
  out.joint_velocities_rad_s = slew_limiter_.velocities();

  for (std::size_t i = 0; i < kNumLegs; ++i) {
    const JointAngles urdf_a{
      out.joint_positions_rad[3U * i + 0U],
      out.joint_positions_rad[3U * i + 1U],
      out.joint_positions_rad[3U * i + 2U]
    };
    const JointAngles servo_a = LegKinematics::toLegacyServoAngles(i, urdf_a);
    out.legacy_servo_positions_rad[3U * i + 0U] = servo_a.coxa_rad;
    out.legacy_servo_positions_rad[3U * i + 1U] = servo_a.femur_rad;
    out.legacy_servo_positions_rad[3U * i + 2U] = servo_a.tibia_rad;
  }

  return out;
}

bool GaitGenerator::isStationary() const noexcept
{
  return is_stationary_;
}

double GaitGenerator::globalPhase() const noexcept
{
  return global_phase_;
}

}  // namespace antdroid_locomotion
