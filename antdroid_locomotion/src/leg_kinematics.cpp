#include "antdroid_locomotion/leg_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace antdroid_locomotion
{

Vec3d LegKinematics::defaultFootPosition(
  std::size_t leg_index,
  double foot_distance_m,
  double body_height_m,
  const HexapodConfig & cfg)
{
  if (leg_index >= kNumLegs) {
    throw std::out_of_range("Leg index out of range [0..5]");
  }
  const double mount_yaw = cfg.mount_yaw_rad[leg_index];
  return Vec3d{
    foot_distance_m * std::cos(mount_yaw),
    foot_distance_m * std::sin(mount_yaw),
    -body_height_m
  };
}

IkResult LegKinematics::solveLegIK(
  std::size_t leg_index,
  const Vec3d & foot_pos_leg_frame,
  const HexapodConfig & cfg) noexcept
{
  if (leg_index >= kNumLegs) {
    return IkResult{false, IkStatus::kInvalidLegIndex, {}, "invalid_leg_index"};
  }

  const double x = foot_pos_leg_frame.x;
  const double y = foot_pos_leg_frame.y;
  const double z = foot_pos_leg_frame.z;

  const double xy_hyp = std::hypot(x, y);
  if (xy_hyp < 1e-6) {
    return IkResult{false, IkStatus::kCoxaSingularOrTooClose, {}, "coxa_singularity"};
  }

  // Angle of foot in XY plane relative to leg's mount_yaw_rad.
  // Normalize angle difference into [-pi, +pi] to handle rear legs near ±135° / ±180° seamlessly.
  const double foot_azimuth = std::atan2(y, x);
  const double mount_yaw = cfg.mount_yaw_rad[leg_index];
  const double coxa_rad = std::remainder(foot_azimuth - mount_yaw, 2.0 * kPi);

  if (!cfg.coxa_limits.contains(coxa_rad)) {
    return IkResult{false, IkStatus::kCoxaLimitExceeded, {coxa_rad, 0.0, 0.0}, "coxa_limit"};
  }

  const double radial_from_femur = xy_hyp - cfg.coxa_length_m;
  const double hip_foot = std::hypot(z, radial_from_femur);

  const double max_reach = cfg.femur_length_m + cfg.tibia_length_m;
  const double min_reach = std::abs(cfg.tibia_length_m - cfg.femur_length_m);

  if (hip_foot > max_reach + 1e-7 || hip_foot < min_reach - 1e-7 || hip_foot < 1e-6) {
    return IkResult{
      false,
      IkStatus::kReachExceeded,
      {coxa_rad, 0.0, 0.0},
      "reach_exceeded"
    };
  }

  // Elevation angle of the hip-to-foot vector in the (radial, z) plane:
  //   phi = atan2(z, radial_from_femur)
  //   cos(alpha_1) = (Femur^2 - Tibia^2 + hip_foot^2) / (2 * Femur * hip_foot)
  //   femur_rad = -(phi + alpha_1)
  const double phi = std::atan2(z, radial_from_femur);
  const double cos_alpha1 = std::clamp(
    (cfg.femur_length_m * cfg.femur_length_m -
     cfg.tibia_length_m * cfg.tibia_length_m +
     hip_foot * hip_foot) /
    (2.0 * cfg.femur_length_m * hip_foot),
    -1.0,
    1.0);
  const double alpha1 = std::acos(cos_alpha1);
  const double femur_rad = -(phi + alpha1);

  if (!cfg.femur_limits.contains(femur_rad)) {
    return IkResult{
      false,
      IkStatus::kFemurLimitExceeded,
      {coxa_rad, femur_rad, 0.0},
      "femur_limit"
    };
  }

  // Law of cosines for interior femur-tibia angle beta:
  //   cos(beta) = (Femur^2 + Tibia^2 - hip_foot^2) / (2 * Femur * Tibia)
  //   In URDF/left-leg nominal convention: tibia_rad = -(beta - pi/2) = pi/2 - beta
  const double cos_beta = std::clamp(
    (cfg.femur_length_m * cfg.femur_length_m +
     cfg.tibia_length_m * cfg.tibia_length_m -
     hip_foot * hip_foot) /
    (2.0 * cfg.femur_length_m * cfg.tibia_length_m),
    -1.0,
    1.0);
  const double beta = std::acos(cos_beta);
  const double tibia_rad = 0.5 * kPi - beta;

  if (!cfg.tibia_limits.contains(tibia_rad)) {
    return IkResult{
      false,
      IkStatus::kTibiaLimitExceeded,
      {coxa_rad, femur_rad, tibia_rad},
      "tibia_limit"
    };
  }

  return IkResult{
    true,
    IkStatus::kSuccess,
    JointAngles{coxa_rad, femur_rad, tibia_rad},
    nullptr
  };
}

IkResult LegKinematics::solveSwingTransferIK(
  std::size_t leg_index,
  const Vec3d & current_foot_pos,
  const Vec3d & target_foot_pos,
  double clearance_gap_m,
  const HexapodConfig & cfg,
  Vec3d * resolved_foot_pos_out) noexcept
{
  Vec3d candidate{
    current_foot_pos.x,
    current_foot_pos.y,
    target_foot_pos.z + clearance_gap_m
  };

  IkResult res = solveLegIK(leg_index, candidate, cfg);
  if (res.reachable) {
    if (resolved_foot_pos_out != nullptr) {
      *resolved_foot_pos_out = candidate;
    }
    return res;
  }

  // Fallback heuristic from Leg::TryCalTransferTrajectory in legacy leg.cpp:
  // shifts Y by half the step target plus ±20 mm (0.020 m) outward along the leg's side
  const bool is_left = (cfg.mount_yaw_rad[leg_index] > 0.0);
  const double lateral_shift_m = is_left ? 0.020 : -0.020;
  candidate.y = 0.5 * target_foot_pos.y + current_foot_pos.y + lateral_shift_m;

  res = solveLegIK(leg_index, candidate, cfg);
  if (resolved_foot_pos_out != nullptr) {
    *resolved_foot_pos_out = candidate;
  }
  return res;
}

Vec3d LegKinematics::solveLegFK(
  std::size_t leg_index,
  const JointAngles & urdf_angles,
  const HexapodConfig & cfg) noexcept
{
  const double azimuth = cfg.mount_yaw_rad[leg_index] + urdf_angles.coxa_rad;
  const double femur_elevation = -urdf_angles.femur_rad;
  const double tibia_elevation = -urdf_angles.femur_rad - 0.5 * kPi - urdf_angles.tibia_rad;

  const double radial_from_femur =
    cfg.femur_length_m * std::cos(femur_elevation) +
    cfg.tibia_length_m * std::cos(tibia_elevation);
  const double total_xy_radius = cfg.coxa_length_m + radial_from_femur;
  const double z =
    cfg.femur_length_m * std::sin(femur_elevation) +
    cfg.tibia_length_m * std::sin(tibia_elevation);

  return Vec3d{
    total_xy_radius * std::cos(azimuth),
    total_xy_radius * std::sin(azimuth),
    z
  };
}

JointAngles LegKinematics::toLegacyServoAngles(
  std::size_t leg_index,
  const JointAngles & urdf_angles) noexcept
{
  const bool is_left = (leg_index % 2U == 0U);
  return JointAngles{
    -urdf_angles.coxa_rad,
    is_left ? urdf_angles.femur_rad : -urdf_angles.femur_rad,
    is_left ? urdf_angles.tibia_rad : -urdf_angles.tibia_rad
  };
}

JointAngles LegKinematics::fromLegacyServoAngles(
  std::size_t leg_index,
  const JointAngles & legacy_servo_angles) noexcept
{
  // The transformation is an involution (self-inverse)
  return toLegacyServoAngles(leg_index, legacy_servo_angles);
}

}  // namespace antdroid_locomotion
