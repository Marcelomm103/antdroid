#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "antdroid_edge/pca9685_driver.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_edge
{
namespace
{

TEST(Pca9685DriverTest, LoadsDefaultCalibrationYamlAndValidatesAllEighteenChannels)
{
  const ServoCalibrationMap yaml_map =
    ServoCalibrationMap::fromYamlFile(SERVO_CALIBRATION_YAML_PATH);
  const ServoCalibrationMap default_map = ServoCalibrationMap::createDefault();

  EXPECT_EQ(yaml_map.i2c_device, "/dev/i2c-1");
  EXPECT_DOUBLE_EQ(yaml_map.pwm_frequency_hz, 50.0);
  EXPECT_EQ(yaml_map.left_board_address, 0x40);
  EXPECT_EQ(yaml_map.right_board_address, 0x41);

  for (std::size_t i = 0; i < antdroid_locomotion::kNumJoints; ++i) {
    EXPECT_EQ(yaml_map.joints[i].board_address, default_map.joints[i].board_address);
    EXPECT_EQ(yaml_map.joints[i].channel, default_map.joints[i].channel);
    EXPECT_DOUBLE_EQ(yaml_map.joints[i].neutral_servo_deg, default_map.joints[i].neutral_servo_deg);
    EXPECT_EQ(yaml_map.joints[i].direction_sign, default_map.joints[i].direction_sign);
    EXPECT_DOUBLE_EQ(yaml_map.joints[i].min_pulse_us, 544.0);
    EXPECT_DOUBLE_EQ(yaml_map.joints[i].max_pulse_us, 2400.0);
    EXPECT_DOUBLE_EQ(yaml_map.joints[i].trim_offset_rad, 0.0);
  }
}

TEST(Pca9685DriverTest, PrescaleAndAngleToPulseAndTicksConversionAccuracy)
{
  auto mock_bus = std::make_shared<LoopbackMockI2cBus>();
  ServoCalibrationMap cal = ServoCalibrationMap::createDefault();
  cal.joints[0].trim_offset_rad = antdroid_locomotion::degToRad(5.0);  // +5 deg trim on LF coxa

  Pca9685Driver driver(mock_bus, cal);

  // At 25 MHz clock and 50 Hz frame rate: round(25e6 / (4096 * 50)) - 1 = round(122.07) - 1 = 121
  EXPECT_EQ(driver.computePrescaleByte(), 121U);

  // LF coxa (joint 0): neutral_deg = 90, direction = -1, trim = +5 deg.
  // At urdf_angle = 0 rad -> servo_deg = 90 + (-1)*(5) = 85 deg.
  // pulse_us = 544 + (85 / 180) * (2400 - 544) = 544 + 876.4444 = 1420.4444 us
  const double expected_pulse_us = 544.0 + (85.0 / 180.0) * (2400.0 - 544.0);
  EXPECT_NEAR(driver.angleRadToPulseUs(0, 0.0), expected_pulse_us, 1e-6);

  // Saturation at min/max servo limits:
  EXPECT_GE(driver.angleRadToPulseUs(0, antdroid_locomotion::degToRad(500.0)), 544.0);
  EXPECT_LE(driver.angleRadToPulseUs(0, antdroid_locomotion::degToRad(-500.0)), 2400.0);

  // 1500 us @ 50 Hz (20000 us period) -> round(1500 / 20000 * 4096) = round(307.2) = 307 ticks
  EXPECT_EQ(driver.pulseUsToTicks(1500.0), 307U);
  EXPECT_EQ(driver.pulseUsToTicks(0.0), 0U);
  EXPECT_EQ(driver.pulseUsToTicks(25000.0), 4095U);
}

TEST(Pca9685DriverTest, InitializeAndBatchedAutoIncrementWritePopulateRegistersCorrectly)
{
  auto mock_bus = std::make_shared<LoopbackMockI2cBus>();
  const ServoCalibrationMap cal = ServoCalibrationMap::createDefault();
  Pca9685Driver driver(mock_bus, cal);

  ASSERT_TRUE(driver.initialize());
  EXPECT_TRUE(mock_bus->isOpen());

  // Both boards (0x40 and 0x41) must have PRE_SCALE = 121 and MODE1 awake with AI bit set
  EXPECT_EQ(mock_bus->getRegister(0x40, pca9685_reg::kPreScale), 121U);
  EXPECT_EQ(mock_bus->getRegister(0x41, pca9685_reg::kPreScale), 121U);
  EXPECT_EQ(
    mock_bus->getRegister(0x40, pca9685_reg::kMode1),
    pca9685_reg::kMode1AutoIncrement | pca9685_reg::kMode1AllCall);

  const std::size_t writes_before_l = mock_bus->writeTransactionCount(0x40);
  const std::size_t writes_before_r = mock_bus->writeTransactionCount(0x41);

  // Command neutral stance across all 18 joints in a single batch call
  std::array<double, antdroid_locomotion::kNumJoints> angles{};
  for (std::size_t leg = 0; leg < antdroid_locomotion::kNumLegs; ++leg) {
    angles[3U * leg + 0U] = 0.0;
    angles[3U * leg + 1U] = antdroid_locomotion::degToRad(-39.51);
    angles[3U * leg + 2U] = antdroid_locomotion::degToRad(35.07);
  }

  ASSERT_TRUE(driver.writeAllJointAnglesBatch(angles));

  // Verify exactly ONE I2C write transaction occurred per board
  EXPECT_EQ(mock_bus->writeTransactionCount(0x40), writes_before_l + 1U);
  EXPECT_EQ(mock_bus->writeTransactionCount(0x41), writes_before_r + 1U);

  // Verify the 12-bit OFF ticks in the PCA9685 LEDn_OFF_L / LEDn_OFF_H registers match lastWrittenTicks
  const auto & ticks = driver.lastWrittenTicks();
  for (std::size_t j = 0; j < antdroid_locomotion::kNumJoints; ++j) {
    const auto & ch_cal = cal.joints[j];
    const uint8_t reg_base = static_cast<uint8_t>(pca9685_reg::kLed0OnL + 4U * ch_cal.channel);
    const uint8_t off_l = mock_bus->getRegister(ch_cal.board_address, static_cast<uint8_t>(reg_base + 2U));
    const uint8_t off_h = mock_bus->getRegister(ch_cal.board_address, static_cast<uint8_t>(reg_base + 3U));
    const uint16_t reg_ticks = static_cast<uint16_t>(off_l | ((off_h & 0x0FU) << 8U));
    EXPECT_EQ(reg_ticks, ticks[j]) << "Mismatch on joint " << j;
    EXPECT_GT(reg_ticks, 100U);
    EXPECT_LT(reg_ticks, 600U);
  }

  // Verify disableAllOutputs sets ALL_LED_OFF_H = 0x10 on both boards
  ASSERT_TRUE(driver.disableAllOutputs());
  EXPECT_EQ(mock_bus->getRegister(0x40, pca9685_reg::kAllLedOffH), pca9685_reg::kFullOffBit);
  EXPECT_EQ(mock_bus->getRegister(0x41, pca9685_reg::kAllLedOffH), pca9685_reg::kFullOffBit);
}

TEST(Pca9685DriverTest, TracksBusWriteErrorsCleanly)
{
  auto mock_bus = std::make_shared<LoopbackMockI2cBus>();
  Pca9685Driver driver(mock_bus);
  ASSERT_TRUE(driver.initialize());

  mock_bus->setInjectWriteFailure(true);
  std::array<double, antdroid_locomotion::kNumJoints> zeros{};
  EXPECT_FALSE(driver.writeAllJointAnglesBatch(zeros));
  EXPECT_EQ(driver.errorCount(), 1U);
}

}  // namespace
}  // namespace antdroid_edge
