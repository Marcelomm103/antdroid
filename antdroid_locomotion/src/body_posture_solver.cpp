#include "antdroid_locomotion/body_posture_solver.hpp"

#include <cmath>

namespace antdroid_locomotion
{

Mat3d BodyPostureSolver::computeRotationMatrix(const BodyPose & pose) noexcept
{
  const double sin_r = std::sin(pose.roll_rad);
  const double cos_r = std::cos(pose.roll_rad);
  const double sin_p = std::sin(pose.pitch_rad);
  const double cos_p = std::cos(pose.pitch_rad);
  const double sin_y = std::sin(pose.yaw_rad);
  const double cos_y = std::cos(pose.yaw_rad);

  return Mat3d{{
    {{
      cos_p * cos_y,
      -cos_p * sin_y,
      sin_p
    }},
    {{
      cos_r * sin_y + sin_r * sin_p * cos_y,
      cos_r * cos_y - sin_r * sin_p * sin_y,
      -sin_r * cos_p
    }},
    {{
      sin_r * sin_y - cos_r * sin_p * cos_y,
      sin_r * cos_y + cos_r * sin_p * sin_y,
      cos_r * cos_p
    }}
  }};
}

Vec3d BodyPostureSolver::transformFootForBodyPose(
  std::size_t leg_index,
  const Vec3d & foot_pos_leg_frame,
  const BodyPose & pose,
  const HexapodConfig & cfg,
  bool use_legacy_balance_middle_y) noexcept
{
  if (leg_index >= kNumLegs) {
    return foot_pos_leg_frame;
  }

  const LegMountConfig mount = cfg.getLegMount(leg_index, use_legacy_balance_middle_y);
  const Mat3d rot = computeRotationMatrix(pose);

  // Absolute coordinates of foot tip relative to body center
  const double abs_x = mount.offset_x_m + foot_pos_leg_frame.x;
  const double abs_y = mount.offset_y_m + foot_pos_leg_frame.y;
  const double abs_z = foot_pos_leg_frame.z;

  const double rot_x = rot[0][0] * abs_x + rot[0][1] * abs_y + rot[0][2] * abs_z;
  const double rot_y = rot[1][0] * abs_x + rot[1][1] * abs_y + rot[1][2] * abs_z;
  const double rot_z = rot[2][0] * abs_x + rot[2][1] * abs_y + rot[2][2] * abs_z;

  // Convert back to leg-local frame (subtract coxa mount offset)
  return Vec3d{
    rot_x - mount.offset_x_m,
    rot_y - mount.offset_y_m,
    rot_z
  };
}

std::array<IkResult, kNumLegs> BodyPostureSolver::solveBodyPostureIK(
  const std::array<Vec3d, kNumLegs> & foot_positions_leg_frame,
  const BodyPose & pose,
  const HexapodConfig & cfg,
  bool use_legacy_balance_middle_y) noexcept
{
  std::array<IkResult, kNumLegs> results{};
  for (std::size_t i = 0; i < kNumLegs; ++i) {
    const Vec3d rotated_foot = transformFootForBodyPose(
      i, foot_positions_leg_frame[i], pose, cfg, use_legacy_balance_middle_y);
    results[i] = LegKinematics::solveLegIK(i, rotated_foot, cfg);
  }
  return results;
}

}  // namespace antdroid_locomotion
