#include <gtest/gtest.h>

#include <cmath>

#include "antdroid_locomotion/body_posture_solver.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"
#include "antdroid_locomotion/leg_kinematics.hpp"

namespace antdroid_locomotion
{
namespace
{

TEST(BodyPostureTest, RotationMatrixIsProperOrthogonalSO3)
{
  const BodyPose pose{degToRad(12.0), degToRad(-8.5), degToRad(15.0)};
  const Mat3d R = BodyPostureSolver::computeRotationMatrix(pose);

  // Check R * R^T == I
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      double dot = 0.0;
      for (std::size_t k = 0; k < 3; ++k) {
        dot += R[i][k] * R[j][k];
      }
      const double expected = (i == j) ? 1.0 : 0.0;
      EXPECT_NEAR(dot, expected, 1e-12);
    }
  }

  // Check determinant == +1
  const double det =
    R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) -
    R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
    R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
  EXPECT_NEAR(det, 1.0, 1e-12);
}

TEST(BodyPostureTest, ZeroPosePreservesNominalFootPositions)
{
  const HexapodConfig cfg{};
  const BodyPose zero_pose{0.0, 0.0, 0.0};

  for (std::size_t i = 0; i < kNumLegs; ++i) {
    const Vec3d nominal = LegKinematics::defaultFootPosition(i, 0.120, 0.110, cfg);
    const Vec3d transformed = BodyPostureSolver::transformFootForBodyPose(
      i, nominal, zero_pose, cfg);
    EXPECT_NEAR(transformed.x, nominal.x, 1e-12);
    EXPECT_NEAR(transformed.y, nominal.y, 1e-12);
    EXPECT_NEAR(transformed.z, nominal.z, 1e-12);
  }
}

TEST(BodyPostureTest, PitchAndRollProduceSymmetricDifferentialLegExtensions)
{
  const HexapodConfig cfg{};
  std::array<Vec3d, kNumLegs> nominal_feet{};
  for (std::size_t i = 0; i < kNumLegs; ++i) {
    nominal_feet[i] = LegKinematics::defaultFootPosition(i, 0.120, 0.110, cfg);
  }

  // Positive pitch: front legs (0, 1) and rear legs (4, 5) shift Z in opposite directions,
  // while left/right pairs remain symmetric.
  const BodyPose pitch_pose{0.0, degToRad(8.0), 0.0};
  const Vec3d lf_pitched = BodyPostureSolver::transformFootForBodyPose(0, nominal_feet[0], pitch_pose, cfg);
  const Vec3d rf_pitched = BodyPostureSolver::transformFootForBodyPose(1, nominal_feet[1], pitch_pose, cfg);
  const Vec3d lr_pitched = BodyPostureSolver::transformFootForBodyPose(4, nominal_feet[4], pitch_pose, cfg);
  const Vec3d rr_pitched = BodyPostureSolver::transformFootForBodyPose(5, nominal_feet[5], pitch_pose, cfg);

  EXPECT_NEAR(lf_pitched.z, rf_pitched.z, 1e-12);
  EXPECT_NEAR(lr_pitched.z, rr_pitched.z, 1e-12);
  EXPECT_LT(lf_pitched.z, nominal_feet[0].z);  // Front feet pushed down
  EXPECT_GT(lr_pitched.z, nominal_feet[4].z);  // Rear feet pulled up

  const auto ik_results = BodyPostureSolver::solveBodyPostureIK(nominal_feet, pitch_pose, cfg);
  for (std::size_t i = 0; i < kNumLegs; ++i) {
    EXPECT_TRUE(ik_results[i].reachable) << "Leg " << i << " unreachable at 8 deg pitch";
  }

  // Positive roll: left legs (0, 2, 4) and right legs (1, 3, 5) shift Z in opposite directions
  const BodyPose roll_pose{degToRad(8.0), 0.0, 0.0};
  const Vec3d lm_rolled = BodyPostureSolver::transformFootForBodyPose(2, nominal_feet[2], roll_pose, cfg);
  const Vec3d rm_rolled = BodyPostureSolver::transformFootForBodyPose(3, nominal_feet[3], roll_pose, cfg);
  EXPECT_GT(lm_rolled.z, nominal_feet[2].z);
  EXPECT_LT(rm_rolled.z, nominal_feet[3].z);

  const auto roll_ik = BodyPostureSolver::solveBodyPostureIK(nominal_feet, roll_pose, cfg);
  for (std::size_t i = 0; i < kNumLegs; ++i) {
    EXPECT_TRUE(roll_ik[i].reachable) << "Leg " << i << " unreachable at 8 deg roll";
  }
}

}  // namespace
}  // namespace antdroid_locomotion
