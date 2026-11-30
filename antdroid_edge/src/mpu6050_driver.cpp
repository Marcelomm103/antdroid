#include "antdroid_edge/mpu6050_driver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "antdroid_locomotion/body_posture_solver.hpp"

namespace antdroid_edge
{
namespace
{

constexpr double kStandardGravityMps2 = 9.80665;
constexpr double kAccelLsbPerG = 8192.0;    // +/- 4g full scale
constexpr double kGyroLsbPerDps = 65.5;     // +/- 500 deg/s full scale

int16_t unpackBigEndianInt16(uint8_t msb, uint8_t lsb) noexcept
{
  return static_cast<int16_t>((static_cast<uint16_t>(msb) << 8U) | static_cast<uint16_t>(lsb));
}

void packBigEndianInt16(int16_t val, uint8_t & msb_out, uint8_t & lsb_out) noexcept
{
  const uint16_t uval = static_cast<uint16_t>(val);
  msb_out = static_cast<uint8_t>((uval >> 8U) & 0xFFU);
  lsb_out = static_cast<uint8_t>(uval & 0xFFU);
}

antdroid_locomotion::Vec3d rotateVectorByRpy(
  const antdroid_locomotion::Vec3d & v,
  const antdroid_locomotion::Vec3d & rpy_rad) noexcept
{
  if (std::abs(rpy_rad.x) < 1e-9 && std::abs(rpy_rad.y) < 1e-9 && std::abs(rpy_rad.z) < 1e-9) {
    return v;
  }
  const auto R = antdroid_locomotion::BodyPostureSolver::computeRotationMatrix(
    antdroid_locomotion::BodyPose{rpy_rad.x, rpy_rad.y, rpy_rad.z});
  return antdroid_locomotion::Vec3d{
    R[0][0] * v.x + R[0][1] * v.y + R[0][2] * v.z,
    R[1][0] * v.x + R[1][1] * v.y + R[1][2] * v.z,
    R[2][0] * v.x + R[2][1] * v.y + R[2][2] * v.z
  };
}

}  // namespace

Mpu6050Driver::Mpu6050Driver(
  std::shared_ptr<II2cBus> i2c_bus,
  const Mpu6050Config & config)
: i2c_bus_(std::move(i2c_bus)),
  config_(config)
{
  if (!i2c_bus_) {
    throw std::invalid_argument("Mpu6050Driver requires a non-null II2cBus");
  }
}

bool Mpu6050Driver::initialize()
{
  if (!i2c_bus_->isOpen() && !i2c_bus_->openBus(config_.i2c_device)) {
    ++error_count_;
    return false;
  }

  const uint8_t pwr_cmd[2] = {mpu6050_reg::kPwrMgmt1, mpu6050_reg::kClockPllXGyro};
  const uint8_t smprt_cmd[2] = {mpu6050_reg::kSmprtDiv, 0x01};  // 1000 Hz / (1 + 1) = 500 Hz
  const uint8_t dlpf_cmd[2] = {mpu6050_reg::kConfig, mpu6050_reg::kDlpf44Hz};
  const uint8_t gyro_cmd[2] = {mpu6050_reg::kGyroConfig, mpu6050_reg::kGyroRange500Dps};
  const uint8_t accel_cmd[2] = {mpu6050_reg::kAccelConfig, mpu6050_reg::kAccelRange4G};

  if (!i2c_bus_->writeBytes(config_.i2c_address, pwr_cmd, sizeof(pwr_cmd)) ||
      !i2c_bus_->writeBytes(config_.i2c_address, smprt_cmd, sizeof(smprt_cmd)) ||
      !i2c_bus_->writeBytes(config_.i2c_address, dlpf_cmd, sizeof(dlpf_cmd)) ||
      !i2c_bus_->writeBytes(config_.i2c_address, gyro_cmd, sizeof(gyro_cmd)) ||
      !i2c_bus_->writeBytes(config_.i2c_address, accel_cmd, sizeof(accel_cmd)))
  {
    ++error_count_;
    return false;
  }

  initialized_ = true;
  return true;
}

bool Mpu6050Driver::readSample(RawImuSample & sample_out) noexcept
{
  if (!initialized_ || !i2c_bus_->isOpen()) {
    ++error_count_;
    return false;
  }

  std::array<uint8_t, 14> raw{};
  if (!i2c_bus_->readBytes(config_.i2c_address, mpu6050_reg::kAccelXoutH, raw.data(), raw.size())) {
    ++error_count_;
    return false;
  }

  const int16_t ax_raw = unpackBigEndianInt16(raw[0], raw[1]);
  const int16_t ay_raw = unpackBigEndianInt16(raw[2], raw[3]);
  const int16_t az_raw = unpackBigEndianInt16(raw[4], raw[5]);
  const int16_t temp_raw = unpackBigEndianInt16(raw[6], raw[7]);
  const int16_t gx_raw = unpackBigEndianInt16(raw[8], raw[9]);
  const int16_t gy_raw = unpackBigEndianInt16(raw[10], raw[11]);
  const int16_t gz_raw = unpackBigEndianInt16(raw[12], raw[13]);

  const double accel_scale = kStandardGravityMps2 / kAccelLsbPerG;
  const double gyro_scale = antdroid_locomotion::degToRad(1.0) / kGyroLsbPerDps;

  const antdroid_locomotion::Vec3d sensor_accel{
    static_cast<double>(ax_raw) * accel_scale - config_.accel_bias_m_s2.x,
    static_cast<double>(ay_raw) * accel_scale - config_.accel_bias_m_s2.y,
    static_cast<double>(az_raw) * accel_scale - config_.accel_bias_m_s2.z
  };

  const antdroid_locomotion::Vec3d sensor_gyro{
    static_cast<double>(gx_raw) * gyro_scale - config_.gyro_bias_rad_s.x,
    static_cast<double>(gy_raw) * gyro_scale - config_.gyro_bias_rad_s.y,
    static_cast<double>(gz_raw) * gyro_scale - config_.gyro_bias_rad_s.z
  };

  sample_out.accel_m_s2 = rotateVectorByRpy(sensor_accel, config_.mount_rpy_rad);
  sample_out.gyro_rad_s = rotateVectorByRpy(sensor_gyro, config_.mount_rpy_rad);
  sample_out.temperature_c = static_cast<double>(temp_raw) / 340.0 + 36.53;
  return true;
}

bool Mpu6050Driver::calibrateGyroBias(std::size_t sample_count) noexcept
{
  if (sample_count == 0U || !initialized_) {
    return false;
  }

  config_.gyro_bias_rad_s = {0.0, 0.0, 0.0};
  const auto saved_mount = config_.mount_rpy_rad;
  config_.mount_rpy_rad = {0.0, 0.0, 0.0};

  double sum_gx = 0.0;
  double sum_gy = 0.0;
  double sum_gz = 0.0;
  RawImuSample s{};

  for (std::size_t i = 0; i < sample_count; ++i) {
    if (!readSample(s)) {
      config_.mount_rpy_rad = saved_mount;
      return false;
    }
    sum_gx += s.gyro_rad_s.x;
    sum_gy += s.gyro_rad_s.y;
    sum_gz += s.gyro_rad_s.z;
  }

  const double inv_n = 1.0 / static_cast<double>(sample_count);
  config_.gyro_bias_rad_s = {sum_gx * inv_n, sum_gy * inv_n, sum_gz * inv_n};
  config_.mount_rpy_rad = saved_mount;
  return true;
}

void Mpu6050Driver::setGyroBias(const antdroid_locomotion::Vec3d & bias_rad_s) noexcept
{
  config_.gyro_bias_rad_s = bias_rad_s;
}

const antdroid_locomotion::Vec3d & Mpu6050Driver::gyroBias() const noexcept
{
  return config_.gyro_bias_rad_s;
}

std::size_t Mpu6050Driver::errorCount() const noexcept
{
  return error_count_;
}

std::array<uint8_t, 14> Mpu6050Driver::encodeRawBytes(
  const antdroid_locomotion::Vec3d & accel_m_s2,
  const antdroid_locomotion::Vec3d & gyro_rad_s,
  double temperature_c) noexcept
{
  const double accel_inv_scale = kAccelLsbPerG / kStandardGravityMps2;
  const double gyro_inv_scale = kGyroLsbPerDps / antdroid_locomotion::degToRad(1.0);

  const auto clamp_i16 = [](double v) -> int16_t {
    const double c = std::clamp(std::round(v), -32768.0, 32767.0);
    return static_cast<int16_t>(c);
  };

  std::array<uint8_t, 14> buf{};
  packBigEndianInt16(clamp_i16(accel_m_s2.x * accel_inv_scale), buf[0], buf[1]);
  packBigEndianInt16(clamp_i16(accel_m_s2.y * accel_inv_scale), buf[2], buf[3]);
  packBigEndianInt16(clamp_i16(accel_m_s2.z * accel_inv_scale), buf[4], buf[5]);
  packBigEndianInt16(clamp_i16((temperature_c - 36.53) * 340.0), buf[6], buf[7]);
  packBigEndianInt16(clamp_i16(gyro_rad_s.x * gyro_inv_scale), buf[8], buf[9]);
  packBigEndianInt16(clamp_i16(gyro_rad_s.y * gyro_inv_scale), buf[10], buf[11]);
  packBigEndianInt16(clamp_i16(gyro_rad_s.z * gyro_inv_scale), buf[12], buf[13]);
  return buf;
}

}  // namespace antdroid_edge
