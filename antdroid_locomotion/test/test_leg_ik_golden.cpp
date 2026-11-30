#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

#include "antdroid_locomotion/hexapod_config.hpp"
#include "antdroid_locomotion/leg_kinematics.hpp"
#include "antdroid_locomotion/legacy_compat.hpp"

namespace antdroid_locomotion
{
namespace
{

TEST(LegIkGoldenTest, ForwardAndInverseKinematicsAreExactInversesAcrossAllSixLegs)
{
  const HexapodConfig cfg{};

  // Sweep valid joint angles in the outward leg half-plane (radial_from_femur > 0)
  // and verify FK -> IK -> FK consistency to < 1e-12 m
  const std::array<double, 5> coxa_samples{{
    degToRad(-35.0), degToRad(-15.0), 0.0, degToRad(15.0), degToRad(35.0)
  }};
  const std::array<double, 5> femur_samples{{
    degToRad(-75.0), degToRad(-55.0), degToRad(-39.5), degToRad(-25.0), degToRad(-10.0)
  }};
  const std::array<double, 5> tibia_samples{{
    degToRad(-40.0), degToRad(-15.0), degToRad(0.0), degToRad(20.0), degToRad(35.0)
  }};

  for (std::size_t leg_idx = 0; leg_idx < kNumLegs; ++leg_idx) {
    for (const double q_coxa : coxa_samples) {
      for (const double q_femur : femur_samples) {
        for (const double q_tibia : tibia_samples) {
          const JointAngles original_angles{q_coxa, q_femur, q_tibia};
          const Vec3d foot_pos = LegKinematics::solveLegFK(leg_idx, original_angles, cfg);
          const IkResult ik = LegKinematics::solveLegIK(leg_idx, foot_pos, cfg);

          ASSERT_TRUE(ik.reachable)
            << "IK failed on leg " << leg_idx << " for valid angles";
          EXPECT_NEAR(ik.angles.coxa_rad, original_angles.coxa_rad, 1e-11);
          EXPECT_NEAR(ik.angles.femur_rad, original_angles.femur_rad, 1e-11);
          EXPECT_NEAR(ik.angles.tibia_rad, original_angles.tibia_rad, 1e-11);

          const Vec3d reconstructed_pos = LegKinematics::solveLegFK(leg_idx, ik.angles, cfg);
          EXPECT_NEAR(reconstructed_pos.x, foot_pos.x, 1e-12);
          EXPECT_NEAR(reconstructed_pos.y, foot_pos.y, 1e-12);
          EXPECT_NEAR(reconstructed_pos.z, foot_pos.z, 1e-12);
        }
      }
    }
  }
}

TEST(LegIkGoldenTest, DefaultStanceMatchesAnalyticalAndLegacyFirmwareSnapshots)
{
  const HexapodConfig cfg{};

  // Analytical reference for standard stance:
  // FootDistance = 120 mm -> radial_from_femur = 120 - 54 = 66 mm
  // FootHeight = -110 mm -> hip_foot = sqrt(66^2 + 110^2) = sqrt(16456) mm
  const double expected_coxa_deg = 0.0;
  const double expected_femur_deg = -39.5103446;
  const double expected_tibia_deg = 35.0722055;

  for (std::size_t leg_idx = 0; leg_idx < kNumLegs; ++leg_idx) {
    const Vec3d default_foot = LegKinematics::defaultFootPosition(
      leg_idx,
      cfg.stance_standard.foot_distance_m,
      cfg.stance_standard.body_height_m,
      cfg);
    const IkResult ik = LegKinematics::solveLegIK(leg_idx, default_foot, cfg);
    ASSERT_TRUE(ik.reachable) << "Leg " << leg_idx << " default stance unreachable";

    // Unified URDF convention matches analytical reference within 1e-5 deg
    EXPECT_NEAR(radToDeg(ik.angles.coxa_rad), expected_coxa_deg, 1e-5);
    EXPECT_NEAR(radToDeg(ik.angles.femur_rad), expected_femur_deg, 1e-5);
    EXPECT_NEAR(radToDeg(ik.angles.tibia_rad), expected_tibia_deg, 1e-5);

    // Compare against legacy AVR fixed-point oracle (firmware/leg.cpp + trig.cpp)
    static constexpr std::array<int16_t, kNumLegs> kMountDeg1{{450, -450, 900, -900, 1350, -1350}};
    const int16_t leg_x_mm = static_cast<int16_t>(
      (120L * legacy_oracle::getCos(kMountDeg1[leg_idx])) / legacy_oracle::kShift4Decimal);
    const int16_t leg_y_mm = static_cast<int16_t>(
      (120L * legacy_oracle::getSin(kMountDeg1[leg_idx])) / legacy_oracle::kShift4Decimal);
    const int16_t leg_z_mm = -110;

    const auto legacy_res = legacy_oracle::solveLegacyIK(leg_idx, leg_x_mm, leg_y_mm, leg_z_mm);
    ASSERT_TRUE(legacy_res.reachable);

    // Solve our floating-point IK at the exact integer-truncated mm coordinate used by the AVR
    const Vec3d avr_foot_m{mmToM(leg_x_mm), mmToM(leg_y_mm), mmToM(leg_z_mm)};
    const IkResult ik_at_avr_pt = LegKinematics::solveLegIK(leg_idx, avr_foot_m, cfg);
    ASSERT_TRUE(ik_at_avr_pt.reachable);
    const JointAngles servo_angles = LegKinematics::toLegacyServoAngles(leg_idx, ik_at_avr_pt.angles);

    // Legacy trig.cpp LUT (0.521 deg max error) + integer /3141 division + 0.1 deg truncation ≈ 0.61 deg max
    EXPECT_NEAR(radToDeg(servo_angles.coxa_rad), legacy_res.coxa_deci_deg * 0.1, 0.65);
    EXPECT_NEAR(radToDeg(servo_angles.femur_rad), legacy_res.femur_deci_deg * 0.1, 0.65);
    EXPECT_NEAR(radToDeg(servo_angles.tibia_rad), legacy_res.tibia_deci_deg * 0.1, 0.65);
  }
}

TEST(LegIkGoldenTest, AllFourStanceProfilesAreReachableForAllSixLegs)
{
  const HexapodConfig cfg{};
  const std::array<const char *, 4> profile_names{{
    "standard", "heavy_kinect", "low_crouch", "high_clearance"
  }};

  for (const char * name : profile_names) {
    const StanceProfile stance = cfg.getStanceByName(name);
    for (std::size_t leg_idx = 0; leg_idx < kNumLegs; ++leg_idx) {
      const Vec3d foot = LegKinematics::defaultFootPosition(
        leg_idx, stance.foot_distance_m, stance.body_height_m, cfg);
      const IkResult res = LegKinematics::solveLegIK(leg_idx, foot, cfg);
      EXPECT_TRUE(res.reachable) << "Profile " << name << " failed on leg " << leg_idx;
    }
  }
}

TEST(LegIkGoldenTest, RejectsOutOfBoundsJointAndWorkspaceTargets)
{
  const HexapodConfig cfg{};

  // 1. Target beyond maximum reach (54 + 70 + 155 = 279 mm)
  const Vec3d too_far{0.300, 0.300, -0.110};
  const IkResult res_far = LegKinematics::solveLegIK(0, too_far, cfg);
  EXPECT_FALSE(res_far.reachable);
  EXPECT_EQ(res_far.status, IkStatus::kReachExceeded);

  // 2. Target violating coxa angle limit (> 45 deg away from mount_yaw = +45 deg on leg 0 -> e.g. -20 deg)
  const Vec3d bad_coxa{0.110, -0.050, -0.110};
  const IkResult res_coxa = LegKinematics::solveLegIK(0, bad_coxa, cfg);
  EXPECT_FALSE(res_coxa.reachable);
  EXPECT_EQ(res_coxa.status, IkStatus::kCoxaLimitExceeded);

  // 3. Target violating femur upper limit (+10 deg downward pitch -> very deep Z at small radius)
  const Vec3d bad_femur{0.055, 0.055, -0.215};
  const IkResult res_femur = LegKinematics::solveLegIK(0, bad_femur, cfg);
  EXPECT_FALSE(res_femur.reachable);
  EXPECT_EQ(res_femur.status, IkStatus::kFemurLimitExceeded);
}

TEST(LegIkGoldenTest, SwingTransferFallbackRecoversBoundaryTrajectoryPoint)
{
  const HexapodConfig cfg{};

  // On Left Middle leg (mount_yaw = +90 deg), at y = 0.250 m, lifting Z to -0.115 m
  // exceeds max reach (hip_foot = 227.2 mm > 225 mm), whereas the swing fallback
  // shifts Y toward the inward target (y = 0.210 m, hip_foot = 193.8 mm), recovering IK.
  const Vec3d current_pos{0.0, 0.250, -0.145};
  const Vec3d target_pos{0.0, -0.120, -0.145};
  Vec3d resolved_pos{};

  const IkResult direct_try = LegKinematics::solveLegIK(2, Vec3d{0.0, 0.250, -0.115}, cfg);
  EXPECT_FALSE(direct_try.reachable);

  const IkResult res = LegKinematics::solveSwingTransferIK(
    2, current_pos, target_pos, 0.030, cfg, &resolved_pos);
  EXPECT_TRUE(res.reachable);
  EXPECT_NEAR(resolved_pos.y, 0.210, 1e-9);
}

}  // namespace
}  // namespace antdroid_locomotion
