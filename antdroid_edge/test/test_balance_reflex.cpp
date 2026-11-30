#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "antdroid_edge/antdroid_servo_system.hpp"
#include "antdroid_edge/balance_reflex.hpp"
#include "antdroid_edge/gait_controller.hpp"
#include "antdroid_edge/madgwick_filter.hpp"
#include "antdroid_edge/mpu6050_driver.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_edge
{
namespace
{

TEST(BalanceReflexTest, Mpu6050DriverReadsAndCalibratesBurstSamplesOnI2cBus)
{
  auto mock_bus = std::make_shared<LoopbackMockI2cBus>();
  Mpu6050Config cfg{};
  cfg.i2c_device = "/dev/i2c-3";
  cfg.i2c_address = mpu6050_reg::kDefaultAddress;

  Mpu6050Driver driver(mock_bus, cfg);
  ASSERT_TRUE(driver.initialize());

  // Verify MPU6050 configuration registers were written (DLPF = 44 Hz, Gyro = 500 dps, Accel = 4g)
  EXPECT_EQ(mock_bus->getRegister(0x68, mpu6050_reg::kConfig), mpu6050_reg::kDlpf44Hz);
  EXPECT_EQ(mock_bus->getRegister(0x68, mpu6050_reg::kGyroConfig), mpu6050_reg::kGyroRange500Dps);
  EXPECT_EQ(mock_bus->getRegister(0x68, mpu6050_reg::kAccelConfig), mpu6050_reg::kAccelRange4G);

  // Inject a synthetic tilted gravity vector + small gyro DC bias into MPU6050 registers 0x3B..0x48
  const antdroid_locomotion::Vec3d expected_accel{1.25, -0.85, 9.65};
  const antdroid_locomotion::Vec3d injected_gyro_bias{0.012, -0.008, 0.004};
  const auto encoded = Mpu6050Driver::encodeRawBytes(expected_accel, injected_gyro_bias, 31.5);
  for (std::size_t i = 0; i < encoded.size(); ++i) {
    mock_bus->setRegister(
      0x68,
      static_cast<uint8_t>(mpu6050_reg::kAccelXoutH + i),
      encoded[i]);
  }

  RawImuSample sample{};
  ASSERT_TRUE(driver.readSample(sample));
  EXPECT_NEAR(sample.accel_m_s2.x, expected_accel.x, 0.01);
  EXPECT_NEAR(sample.accel_m_s2.y, expected_accel.y, 0.01);
  EXPECT_NEAR(sample.accel_m_s2.z, expected_accel.z, 0.01);
  EXPECT_NEAR(sample.gyro_rad_s.x, injected_gyro_bias.x, 0.001);
  EXPECT_NEAR(sample.temperature_c, 31.5, 0.1);

  // Calibrate stationary gyro bias and verify subsequent readings have zero DC gyro offset
  ASSERT_TRUE(driver.calibrateGyroBias(50));
  ASSERT_TRUE(driver.readSample(sample));
  EXPECT_NEAR(sample.gyro_rad_s.x, 0.0, 1e-6);
  EXPECT_NEAR(sample.gyro_rad_s.y, 0.0, 1e-6);
  EXPECT_NEAR(sample.gyro_rad_s.z, 0.0, 1e-6);
}

TEST(BalanceReflexTest, MadgwickFilterConvergesAccuratelyToRollAndPitchGravityVector)
{
  MadgwickFilter filter(0.15);

  const double true_roll = antdroid_locomotion::degToRad(10.0);
  const double true_pitch = antdroid_locomotion::degToRad(-7.5);
  const double g = 9.80665;

  // Gravity components in tilted body frame:
  // ax = -g * sin(pitch), ay = g * sin(roll) * cos(pitch), az = g * cos(roll) * cos(pitch)
  const antdroid_locomotion::Vec3d tilted_accel{
    -g * std::sin(true_pitch),
    g * std::sin(true_roll) * std::cos(true_pitch),
    g * std::cos(true_roll) * std::cos(true_pitch)
  };
  const antdroid_locomotion::Vec3d zero_gyro{0.0, 0.0, 0.0};

  // Run 500 Hz filter updates from flat initial quaternion for 1.5 s (750 ticks)
  for (int i = 0; i < 750; ++i) {
    filter.update(zero_gyro, tilted_accel, 0.002);
  }

  const auto rpy = filter.eulerRpyRad();
  EXPECT_NEAR(
    antdroid_locomotion::radToDeg(rpy.x),
    antdroid_locomotion::radToDeg(true_roll),
    0.15);
  EXPECT_NEAR(
    antdroid_locomotion::radToDeg(rpy.y),
    antdroid_locomotion::radToDeg(true_pitch),
    0.15);

  // Also verify direct gravity initialization is exact on the very first tick
  MadgwickFilter fast_init_filter(0.12);
  fast_init_filter.initializeFromGravity(tilted_accel);
  const auto init_rpy = fast_init_filter.eulerRpyRad();
  EXPECT_NEAR(init_rpy.x, true_roll, 1e-9);
  EXPECT_NEAR(init_rpy.y, true_pitch, 1e-9);
}

TEST(BalanceReflexTest, RespectsDeadbandConvergesMonotonicallyAndClampsAntiWindup)
{
  BalanceReflexConfig cfg{};
  cfg.kp = 0.65;
  cfg.ki = 1.20;
  cfg.kd = 0.02;
  cfg.deadband_rad = antdroid_locomotion::degToRad(1.0);
  cfg.max_authority_rad = antdroid_locomotion::degToRad(12.0);
  BalanceReflex reflex(cfg);

  const double dt_s = 0.002;  // 500 Hz

  // 1. Sub-deadband noise (+/- 0.8 deg < 1.0 deg) must produce strictly zero compensation
  for (int i = 0; i < 100; ++i) {
    const auto comp = reflex.update(
      0.0, 0.0,
      antdroid_locomotion::degToRad(0.8),
      antdroid_locomotion::degToRad(-0.7),
      0.0, 0.0, dt_s);
    EXPECT_DOUBLE_EQ(comp.roll_offset_rad, 0.0);
    EXPECT_DOUBLE_EQ(comp.pitch_offset_rad, 0.0);
  }

  // 2. Step disturbance of +10 deg in roll and +10 deg in pitch:
  // Compensation must move monotonically in the opposing direction (-roll, -pitch)
  // and converge cleanly within the +/-12 deg authority clamp.
  double prev_roll_comp = 0.0;
  double prev_pitch_comp = 0.0;
  for (int i = 0; i < 400; ++i) {
    const auto comp = reflex.update(
      0.0, 0.0,
      antdroid_locomotion::degToRad(10.0),
      antdroid_locomotion::degToRad(10.0),
      0.0, 0.0, dt_s);
    EXPECT_LE(comp.roll_offset_rad, prev_roll_comp + 1e-12);
    EXPECT_LE(comp.pitch_offset_rad, prev_pitch_comp + 1e-12);
    EXPECT_GE(comp.roll_offset_rad, -cfg.max_authority_rad - 1e-9);
    EXPECT_GE(comp.pitch_offset_rad, -cfg.max_authority_rad - 1e-9);
    prev_roll_comp = comp.roll_offset_rad;
    prev_pitch_comp = comp.pitch_offset_rad;
  }

  EXPECT_LT(prev_roll_comp, antdroid_locomotion::degToRad(-8.0));
  EXPECT_LT(prev_pitch_comp, antdroid_locomotion::degToRad(-8.0));

  // 3. Anti-windup check: even after 10 seconds (5000 ticks) of huge 25 deg tilt,
  // integral and output never exceed max_authority_rad (12 deg).
  antdroid_locomotion::BalanceCompensation final_comp{};
  for (int i = 0; i < 5000; ++i) {
    final_comp = reflex.update(
      0.0, 0.0,
      antdroid_locomotion::degToRad(25.0),
      antdroid_locomotion::degToRad(-25.0),
      0.0, 0.0, dt_s);
    EXPECT_LE(std::abs(final_comp.roll_offset_rad), cfg.max_authority_rad + 1e-9);
    EXPECT_LE(std::abs(final_comp.pitch_offset_rad), cfg.max_authority_rad + 1e-9);
  }
  EXPECT_NEAR(final_comp.roll_offset_rad, -cfg.max_authority_rad, 1e-9);
  EXPECT_NEAR(final_comp.pitch_offset_rad, cfg.max_authority_rad, 1e-9);
  EXPECT_NEAR(reflex.integralRoll(), -cfg.max_authority_rad, 1e-9);
  EXPECT_NEAR(reflex.integralPitch(), cfg.max_authority_rad, 1e-9);
}

TEST(BalanceReflexTest, ClosedLoopInGaitControllerExtendsLowerLegsAndFlexesHigherLegs)
{
  ServoSystemConfig sys_cfg{};
  sys_cfg.use_mock_hardware = true;
  AntdroidServoSystem system{};
  ASSERT_TRUE(system.onInit(sys_cfg));
  ASSERT_TRUE(system.onConfigure());
  ASSERT_TRUE(system.onActivate());

  GaitControllerConfig ctrl_cfg{};
  ctrl_cfg.enable_balance_reflex = true;
  GaitController controller(system, ctrl_cfg);

  const double dt_s = 0.002;
  double now_s = 0.0;

  // Baseline level foot Z heights
  (void)controller.update(now_s, dt_s);
  const auto level_feet = controller.lastFootPositionsLegFrame();

  // Inject +10 deg IMU roll tilt (left side raised, right side lowered in body frame):
  // BalanceReflex commands negative roll_offset_rad, which pushes left feet down (more negative Z)
  // and pulls right feet up (less negative Z) to counter the tilt!
  ImuMeasurement tilted_imu{};
  tilted_imu.rpy_rad = {
    antdroid_locomotion::degToRad(10.0),
    antdroid_locomotion::degToRad(8.0),
    0.0
  };
  controller.setImuMeasurement(tilted_imu);

  // Send a valid stationary intent so controller is in STATE_OK (integrator unfrozen)
  antdroid_interfaces::msg::MotionIntent intent{};
  intent.sequence_id = 1U;
  intent.body_height = 0.110f;
  intent.valid_for = 2.0f;
  controller.onMotionIntent(intent, now_s);

  for (int i = 0; i < 250; ++i) {
    now_s += dt_s;
    (void)controller.update(now_s, dt_s);
  }

  const auto leveled_feet = controller.lastFootPositionsLegFrame();
  // Left Middle (leg 2, x=0) vs Right Middle (leg 3, x=0) pure roll differential Z response
  EXPECT_LT(leveled_feet[2].z, level_feet[2].z - 0.005);
  EXPECT_GT(leveled_feet[3].z, level_feet[3].z + 0.005);

  // Front pair average (legs 0, 1) vs Rear pair average (legs 4, 5) pitch differential Z response
  const double front_avg_z = 0.5 * (leveled_feet[0].z + leveled_feet[1].z);
  const double rear_avg_z = 0.5 * (leveled_feet[4].z + leveled_feet[5].z);
  EXPECT_GT(front_avg_z, level_feet[0].z + 0.005);
  EXPECT_LT(rear_avg_z, level_feet[4].z - 0.005);

  // Verify telemetry reports the measured IMU RPY
  const auto & telem = controller.lastTelemetryMsg();
  EXPECT_NEAR(telem.imu_rpy.x, antdroid_locomotion::degToRad(10.0), 1e-6);
  EXPECT_NEAR(telem.imu_rpy.y, antdroid_locomotion::degToRad(8.0), 1e-6);
}

}  // namespace
}  // namespace antdroid_edge
