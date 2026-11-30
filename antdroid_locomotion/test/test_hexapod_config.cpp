#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <string>

#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_locomotion
{
namespace
{

TEST(HexapodConfigTest, DefaultValuesMatchConfigurationHeaderGroundTruth)
{
  const HexapodConfig cfg{};
  EXPECT_NO_THROW(cfg.validate());

  // Link lengths from Configuration.h: 54 mm, 70 mm, 155 mm
  EXPECT_DOUBLE_EQ(cfg.coxa_length_m, 0.054);
  EXPECT_DOUBLE_EQ(cfg.femur_length_m, 0.070);
  EXPECT_DOUBLE_EQ(cfg.tibia_length_m, 0.155);
  EXPECT_DOUBLE_EQ(cfg.cad_tibia_tip_length_m, 0.1663004);

  // Body coxa mounts from Configuration.h: X=78 mm, Y=55 mm, MiddleY=78 mm
  EXPECT_DOUBLE_EQ(cfg.coxa_offset_x_m, 0.078);
  EXPECT_DOUBLE_EQ(cfg.coxa_offset_y_corners_m, 0.055);
  EXPECT_DOUBLE_EQ(cfg.coxa_offset_y_middle_m, 0.078);

  // Mount yaw angles: +45, -45, +90, -90, +135, -135 deg
  EXPECT_NEAR(radToDeg(cfg.mount_yaw_rad[0]), 45.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.mount_yaw_rad[1]), -45.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.mount_yaw_rad[2]), 90.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.mount_yaw_rad[3]), -90.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.mount_yaw_rad[4]), 135.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.mount_yaw_rad[5]), -135.0, 1e-9);

  // Joint limits: coxa [-45, +45], femur [-100, +10], tibia [-85, +85] deg
  EXPECT_NEAR(radToDeg(cfg.coxa_limits.min_rad), -45.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.coxa_limits.max_rad), 45.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.femur_limits.min_rad), -100.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.femur_limits.max_rad), 10.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.tibia_limits.min_rad), -85.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.tibia_limits.max_rad), 85.0, 1e-9);

  // Stances
  EXPECT_DOUBLE_EQ(cfg.stance_standard.foot_distance_m, 0.120);
  EXPECT_DOUBLE_EQ(cfg.stance_standard.body_height_m, 0.110);
  EXPECT_DOUBLE_EQ(cfg.stance_standard.step_clearance_m, 0.030);

  EXPECT_DOUBLE_EQ(cfg.stance_heavy_kinect.foot_distance_m, 0.100);
  EXPECT_DOUBLE_EQ(cfg.stance_heavy_kinect.body_height_m, 0.110);
  EXPECT_DOUBLE_EQ(cfg.stance_heavy_kinect.step_clearance_m, 0.030);

  EXPECT_DOUBLE_EQ(cfg.stance_low_crouch.foot_distance_m, 0.150);
  EXPECT_DOUBLE_EQ(cfg.stance_low_crouch.body_height_m, 0.080);

  EXPECT_DOUBLE_EQ(cfg.stance_high_clearance.foot_distance_m, 0.120);
  EXPECT_DOUBLE_EQ(cfg.stance_high_clearance.body_height_m, 0.150);

  // Speeds
  EXPECT_NEAR(radToDeg(cfg.max_joint_velocity_rad_s), 370.0, 1e-9);
  EXPECT_NEAR(radToDeg(cfg.urdf_joint_velocity_rad_s), 353.0, 1e-9);
  EXPECT_DOUBLE_EQ(cfg.balance_speed_proportion, 0.85);
}

TEST(HexapodConfigTest, LegMountCoordinatesAndLegacyCompatibility)
{
  const HexapodConfig cfg{};

  // Left Front (0)
  const auto lf = cfg.getLegMount(0);
  EXPECT_DOUBLE_EQ(lf.offset_x_m, 0.078);
  EXPECT_DOUBLE_EQ(lf.offset_y_m, 0.055);
  EXPECT_TRUE(lf.is_left_side);

  // Right Front (1)
  const auto rf = cfg.getLegMount(1);
  EXPECT_DOUBLE_EQ(rf.offset_x_m, 0.078);
  EXPECT_DOUBLE_EQ(rf.offset_y_m, -0.055);
  EXPECT_FALSE(rf.is_left_side);

  // Left Middle (2) - physical URDF offset Y = +0.078 m
  const auto lm = cfg.getLegMount(2, false);
  EXPECT_DOUBLE_EQ(lm.offset_x_m, 0.0);
  EXPECT_DOUBLE_EQ(lm.offset_y_m, 0.078);
  EXPECT_TRUE(lm.is_left_side);

  // Left Middle (2) - legacy hexapod.cpp CoxaOffset[] compatibility Y = +0.055 m
  const auto lm_legacy = cfg.getLegMount(2, true);
  EXPECT_DOUBLE_EQ(lm_legacy.offset_x_m, 0.0);
  EXPECT_DOUBLE_EQ(lm_legacy.offset_y_m, 0.055);

  // Right Rear (5)
  const auto rr = cfg.getLegMount(5);
  EXPECT_DOUBLE_EQ(rr.offset_x_m, -0.078);
  EXPECT_DOUBLE_EQ(rr.offset_y_m, -0.055);
  EXPECT_FALSE(rr.is_left_side);

  EXPECT_THROW((void)cfg.getLegMount(6), std::out_of_range);
}

TEST(HexapodConfigTest, DerivedGeometricBoundsMatchLegacyFormulas)
{
  const HexapodConfig cfg{};

  // Legacy CalculateMaxFloorHeight(): -(155 + sin(10 deg)*70) ≈ -167.155 mm = -0.167155 m
  const double expected_max_depth = -(0.155 + std::sin(degToRad(10.0)) * 0.070);
  EXPECT_NEAR(cfg.maxFloorDepthM(), expected_max_depth, 1e-9);

  // Legacy IsCollising(): (78 + 120 * cos(45 deg)) / 2 ≈ 81.426 mm = 0.081426 m
  const double expected_step_amp = 0.5 * (0.078 + 0.120 * std::cos(degToRad(45.0)));
  EXPECT_NEAR(cfg.maxSafeStepAmplitudeM(0.120), expected_step_amp, 1e-9);
}

TEST(HexapodConfigTest, LoadsDefaultYamlFileCleanly)
{
  const HexapodConfig cfg = HexapodConfig::fromYamlFile(HEXAPOD_DEFAULT_GEOMETRY_YAML_PATH);
  const HexapodConfig defaults{};

  EXPECT_NEAR(cfg.coxa_length_m, defaults.coxa_length_m, 1e-12);
  EXPECT_NEAR(cfg.femur_length_m, defaults.femur_length_m, 1e-12);
  EXPECT_NEAR(cfg.tibia_length_m, defaults.tibia_length_m, 1e-12);
  EXPECT_NEAR(cfg.max_joint_velocity_rad_s, defaults.max_joint_velocity_rad_s, 1e-12);
  EXPECT_EQ(cfg.active_stance_profile, "standard");
  EXPECT_NEAR(cfg.getActiveStance().foot_distance_m, 0.120, 1e-12);
}

TEST(HexapodConfigTest, LoadsCustomYamlOverridesAndRejectsInvalidYaml)
{
  const std::string custom_yaml = R"(
    # Switch to heavy Kinect stance and custom IMU mounting offset
    active_stance_profile: "heavy_kinect"
    stance_heavy_kinect_foot_distance_m: 0.102
    imu_mount_roll_rad: 0.015
    imu_mount_pitch_rad: -0.020
    control_loop_frequency_hz: 500.0
    pwm_update_frequency_hz: 100.0
  )";

  const HexapodConfig cfg = HexapodConfig::fromYamlString(custom_yaml);
  EXPECT_EQ(cfg.active_stance_profile, "heavy_kinect");
  EXPECT_DOUBLE_EQ(cfg.getActiveStance().foot_distance_m, 0.102);
  EXPECT_DOUBLE_EQ(cfg.imu_mount_rpy_rad.x, 0.015);
  EXPECT_DOUBLE_EQ(cfg.imu_mount_rpy_rad.y, -0.020);
  EXPECT_DOUBLE_EQ(cfg.pwm_update_frequency_hz, 100.0);

  // Unknown key must throw
  EXPECT_THROW(
    (void)HexapodConfig::fromYamlString("non_existent_parameter: 1.0"),
    std::invalid_argument);

  // Negative link length must throw on validate()
  EXPECT_THROW(
    (void)HexapodConfig::fromYamlString("coxa_length_m: -0.054"),
    std::invalid_argument);

  // Unknown stance profile must throw
  EXPECT_THROW(
    (void)HexapodConfig::fromYamlString("active_stance_profile: \"invalid_mode\""),
    std::invalid_argument);
}

TEST(HexapodConfigTest, UnitConversionAndJointNamingHelpers)
{
  EXPECT_EQ(radToDeciDeg(deciDegToRad(450)), 450);
  EXPECT_EQ(radToDeciDeg(deciDegToRad(-1000)), -1000);
  EXPECT_DOUBLE_EQ(mToMm(mmToM(155.0)), 155.0);

  EXPECT_STREQ(HexapodConfig::legPrefix(0), "lf");
  EXPECT_STREQ(HexapodConfig::legPrefix(5), "rr");
  EXPECT_STREQ(HexapodConfig::jointName(0, 0), "lf_coxa_joint");
  EXPECT_STREQ(HexapodConfig::jointName(3, 1), "rm_femur_joint");
  EXPECT_STREQ(HexapodConfig::jointName(5, 2), "rr_tibia_joint");
}

}  // namespace
}  // namespace antdroid_locomotion
