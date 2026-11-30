#ifndef ANTDROID_LOCOMOTION__LEG_KINEMATICS_HPP_
#define ANTDROID_LOCOMOTION__LEG_KINEMATICS_HPP_

#include <cstddef>
#include <cstdint>

#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_locomotion
{

struct JointAngles
{
  double coxa_rad{0.0};
  double femur_rad{0.0};
  double tibia_rad{0.0};
};

enum class IkStatus : std::uint8_t
{
  kSuccess = 0,
  kInvalidLegIndex = 1,
  kCoxaSingularOrTooClose = 2,
  kCoxaLimitExceeded = 3,
  kReachExceeded = 4,
  kFemurLimitExceeded = 5,
  kTibiaLimitExceeded = 6
};

struct IkResult
{
  bool reachable{false};
  IkStatus status{IkStatus::kSuccess};
  JointAngles angles{};
  const char * failure_reason{nullptr};
};

class LegKinematics
{
public:
  // Computes the nominal default foot position in the leg's local coordinate frame
  // (origin at coxa joint, +X forward, +Y left, +Z up) for a radial foot_distance_m
  // and positive torso height body_height_m (foot Z = -body_height_m).
  static Vec3d defaultFootPosition(
    std::size_t leg_index,
    double foot_distance_m,
    double body_height_m,
    const HexapodConfig & cfg);

  // Analytical 3-DOF Inverse Kinematics in the unified URDF/kinematic convention:
  //   - coxa_rad: rotation around local +Z (0 at mount_yaw_rad)
  //   - femur_rad: rotation around local +Y (negative lifts the femur upward, range [-100°, +10°])
  //   - tibia_rad: rotation around local +Y (range [-85°, +85°])
  static IkResult solveLegIK(
    std::size_t leg_index,
    const Vec3d & foot_pos_leg_frame,
    const HexapodConfig & cfg) noexcept;

  // Solves IK for a swing transfer trajectory point (mirrors Leg::TryCalTransferTrajectory).
  // If lifting the foot by +clearance_gap_m at current_xy exceeds the spherical reach envelope,
  // applies the lateral ±20 mm inward/outward fallback adjustment toward target_foot_pos.
  static IkResult solveSwingTransferIK(
    std::size_t leg_index,
    const Vec3d & current_foot_pos,
    const Vec3d & target_foot_pos,
    double clearance_gap_m,
    const HexapodConfig & cfg,
    Vec3d * resolved_foot_pos_out = nullptr) noexcept;

  // Analytical Forward Kinematics: converts URDF joint angles back to 3D foot position
  // in the leg frame (origin at coxa joint, +X forward, +Y left, +Z up).
  static Vec3d solveLegFK(
    std::size_t leg_index,
    const JointAngles & urdf_angles,
    const HexapodConfig & cfg) noexcept;

  // Converts unified URDF joint angles to the legacy firmware servo angle convention
  // (where coxa is negated and right-side femur/tibia signs are flipped due to mirror mounting).
  static JointAngles toLegacyServoAngles(
    std::size_t leg_index,
    const JointAngles & urdf_angles) noexcept;

  // Converts legacy firmware servo angles to unified URDF joint angles.
  static JointAngles fromLegacyServoAngles(
    std::size_t leg_index,
    const JointAngles & legacy_servo_angles) noexcept;
};

}  // namespace antdroid_locomotion

#endif  // ANTDROID_LOCOMOTION__LEG_KINEMATICS_HPP_
