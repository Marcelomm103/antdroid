#ifndef ANTDROID_LOCOMOTION__BODY_POSTURE_SOLVER_HPP_
#define ANTDROID_LOCOMOTION__BODY_POSTURE_SOLVER_HPP_

#include <array>
#include <cstddef>

#include "antdroid_locomotion/hexapod_config.hpp"
#include "antdroid_locomotion/leg_kinematics.hpp"

namespace antdroid_locomotion
{

struct BodyPose
{
  double roll_rad{0.0};
  double pitch_rad{0.0};
  double yaw_rad{0.0};
};

using Mat3d = std::array<std::array<double, 3>, 3>;

class BodyPostureSolver
{
public:
  // Computes the 3x3 3D posture rotation matrix matching Hexapod::Balance(pitch, roll, yaw)
  // in legacy firmware/hexapod.cpp.
  static Mat3d computeRotationMatrix(const BodyPose & pose) noexcept;

  // Rotates a single leg's foot position (given in leg-local coordinates relative to its coxa)
  // around the robot body center by the desired BodyPose, returning the transformed foot
  // position in the leg-local frame.
  static Vec3d transformFootForBodyPose(
    std::size_t leg_index,
    const Vec3d & foot_pos_leg_frame,
    const BodyPose & pose,
    const HexapodConfig & cfg,
    bool use_legacy_balance_middle_y = false) noexcept;

  // Solves full 6-leg posture IK for the given per-leg foot positions and BodyPose.
  static std::array<IkResult, kNumLegs> solveBodyPostureIK(
    const std::array<Vec3d, kNumLegs> & foot_positions_leg_frame,
    const BodyPose & pose,
    const HexapodConfig & cfg,
    bool use_legacy_balance_middle_y = false) noexcept;
};

}  // namespace antdroid_locomotion

#endif  // ANTDROID_LOCOMOTION__BODY_POSTURE_SOLVER_HPP_
