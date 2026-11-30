#ifndef ANTDROID_EDGE__MPU6050_DRIVER_HPP_
#define ANTDROID_EDGE__MPU6050_DRIVER_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "antdroid_edge/pca9685_driver.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_edge
{

namespace mpu6050_reg
{
constexpr uint8_t kDefaultAddress = 0x68;
constexpr uint8_t kSmprtDiv = 0x19;
constexpr uint8_t kConfig = 0x1A;
constexpr uint8_t kGyroConfig = 0x1B;
constexpr uint8_t kAccelConfig = 0x1C;
constexpr uint8_t kAccelXoutH = 0x3B;
constexpr uint8_t kPwrMgmt1 = 0x6B;
constexpr uint8_t kWhoAmI = 0x75;

// Configuration values
constexpr uint8_t kClockPllXGyro = 0x01;
constexpr uint8_t kDlpf44Hz = 0x03;        // Rejects high-frequency servo vibration
constexpr uint8_t kGyroRange500Dps = 0x08; // +/- 500 deg/s (65.5 LSB / deg/s)
constexpr uint8_t kAccelRange4G = 0x08;    // +/- 4g (8192.0 LSB / g)
}  // namespace mpu6050_reg

struct Mpu6050Config
{
  std::string i2c_device{"/dev/i2c-3"};  // Second I2C controller isolated from servo traffic
  uint8_t i2c_address{mpu6050_reg::kDefaultAddress};
  antdroid_locomotion::Vec3d mount_rpy_rad{0.0, 0.0, 0.0};
  antdroid_locomotion::Vec3d gyro_bias_rad_s{0.0, 0.0, 0.0};
  antdroid_locomotion::Vec3d accel_bias_m_s2{0.0, 0.0, 0.0};
};

struct RawImuSample
{
  antdroid_locomotion::Vec3d accel_m_s2{0.0, 0.0, 9.80665};
  antdroid_locomotion::Vec3d gyro_rad_s{0.0, 0.0, 0.0};
  double temperature_c{25.0};
};

class Mpu6050Driver
{
public:
  Mpu6050Driver(
    std::shared_ptr<II2cBus> i2c_bus,
    const Mpu6050Config & config = Mpu6050Config{});

  // Wakes up MPU6050, configures DLPF (44 Hz), gyro (+/-500 dps), and accel (+/-4g)
  bool initialize();

  // Burst-reads 14 bytes from ACCEL_XOUT_H (0x3B), converts to SI units, removes bias,
  // and rotates from IMU sensor frame into robot base_link frame.
  bool readSample(RawImuSample & sample_out) noexcept;

  // Averages N stationary readings to estimate and store the DC gyroscope bias
  bool calibrateGyroBias(std::size_t sample_count = 200) noexcept;

  void setGyroBias(const antdroid_locomotion::Vec3d & bias_rad_s) noexcept;
  const antdroid_locomotion::Vec3d & gyroBias() const noexcept;
  std::size_t errorCount() const noexcept;

  // Helper to encode a physical SI sample into 14 raw big-endian register bytes (for mock testing)
  static std::array<uint8_t, 14> encodeRawBytes(
    const antdroid_locomotion::Vec3d & accel_m_s2,
    const antdroid_locomotion::Vec3d & gyro_rad_s,
    double temperature_c = 25.0) noexcept;

private:
  std::shared_ptr<II2cBus> i2c_bus_;
  Mpu6050Config config_;
  std::size_t error_count_{0};
  bool initialized_{false};
};

}  // namespace antdroid_edge

#endif  // ANTDROID_EDGE__MPU6050_DRIVER_HPP_
