#include "antdroid_edge/madgwick_filter.hpp"

#include <algorithm>
#include <cmath>

namespace antdroid_edge
{

MadgwickFilter::MadgwickFilter(double beta) noexcept
: beta_(std::max(0.0, beta))
{
}

void MadgwickFilter::reset() noexcept
{
  qw_ = 1.0;
  qx_ = 0.0;
  qy_ = 0.0;
  qz_ = 0.0;
}

void MadgwickFilter::setBeta(double beta) noexcept
{
  beta_ = std::max(0.0, beta);
}

double MadgwickFilter::beta() const noexcept
{
  return beta_;
}

void MadgwickFilter::initializeFromGravity(const antdroid_locomotion::Vec3d & accel_m_s2) noexcept
{
  const double norm = std::sqrt(
    accel_m_s2.x * accel_m_s2.x +
    accel_m_s2.y * accel_m_s2.y +
    accel_m_s2.z * accel_m_s2.z);
  if (norm < 1e-6) {
    reset();
    return;
  }

  const double ax = accel_m_s2.x / norm;
  const double ay = accel_m_s2.y / norm;
  const double az = accel_m_s2.z / norm;

  // For ZYX Euler orientation with gravity pointing along +Z in accelerometer reaction when level:
  // g_sensor = R^T * [0, 0, g]^T = [-sin(pitch), sin(roll)*cos(pitch), cos(roll)*cos(pitch)] * g
  const double roll = std::atan2(ay, az);
  const double pitch = std::atan2(-ax, std::hypot(ay, az));

  const double cr = std::cos(0.5 * roll);
  const double sr = std::sin(0.5 * roll);
  const double cp = std::cos(0.5 * pitch);
  const double sp = std::sin(0.5 * pitch);

  qw_ = cr * cp;
  qx_ = sr * cp;
  qy_ = cr * sp;
  qz_ = -sr * sp;
}

void MadgwickFilter::update(
  const antdroid_locomotion::Vec3d & gyro_rad_s,
  const antdroid_locomotion::Vec3d & accel_m_s2,
  double dt_s) noexcept
{
  if (dt_s <= 0.0 || !std::isfinite(dt_s)) {
    return;
  }

  double q0 = qw_;
  double q1 = qx_;
  double q2 = qy_;
  double q3 = qz_;

  const double gx = gyro_rad_s.x;
  const double gy = gyro_rad_s.y;
  const double gz = gyro_rad_s.z;

  // Rate of change of quaternion from gyroscope
  double q_dot0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
  double q_dot1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy);
  double q_dot2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx);
  double q_dot3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx);

  // Compute gradient descent corrective step if accelerometer measurement is valid
  const double accel_norm = std::sqrt(
    accel_m_s2.x * accel_m_s2.x +
    accel_m_s2.y * accel_m_s2.y +
    accel_m_s2.z * accel_m_s2.z);

  if (accel_norm > 1e-6 && std::isfinite(accel_norm)) {
    const double ax = accel_m_s2.x / accel_norm;
    const double ay = accel_m_s2.y / accel_norm;
    const double az = accel_m_s2.z / accel_norm;

    const double _2q0 = 2.0 * q0;
    const double _2q1 = 2.0 * q1;
    const double _2q2 = 2.0 * q2;
    const double _2q3 = 2.0 * q3;
    const double _4q0 = 4.0 * q0;
    const double _4q1 = 4.0 * q1;
    const double _4q2 = 4.0 * q2;
    const double _8q1 = 8.0 * q1;
    const double _8q2 = 8.0 * q2;
    const double q0q0 = q0 * q0;
    const double q1q1 = q1 * q1;
    const double q2q2 = q2 * q2;
    const double q3q3 = q3 * q3;

    // Gradient descent objective f(q, a)
    double s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    double s1 = _4q1 * q3q3 - _2q3 * ax + 4.0 * q0q0 * q1 - _2q0 * ay - _4q1 +
      _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    double s2 = 4.0 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 +
      _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    double s3 = 4.0 * q1q1 * q3 - _2q1 * ax + 4.0 * q2q2 * q3 - _2q2 * ay;

    const double s_norm = std::sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (s_norm > 1e-9) {
      s0 /= s_norm;
      s1 /= s_norm;
      s2 /= s_norm;
      s3 /= s_norm;

      q_dot0 -= beta_ * s0;
      q_dot1 -= beta_ * s1;
      q_dot2 -= beta_ * s2;
      q_dot3 -= beta_ * s3;
    }
  }

  // Integrate quaternion
  q0 += q_dot0 * dt_s;
  q1 += q_dot1 * dt_s;
  q2 += q_dot2 * dt_s;
  q3 += q_dot3 * dt_s;

  const double q_norm = std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  if (q_norm > 1e-9) {
    qw_ = q0 / q_norm;
    qx_ = q1 / q_norm;
    qy_ = q2 / q_norm;
    qz_ = q3 / q_norm;
  }
}

antdroid_locomotion::Vec3d MadgwickFilter::eulerRpyRad() const noexcept
{
  const double sinr_cosp = 2.0 * (qw_ * qx_ + qy_ * qz_);
  const double cosr_cosp = 1.0 - 2.0 * (qx_ * qx_ + qy_ * qy_);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = std::clamp(2.0 * (qw_ * qy_ - qz_ * qx_), -1.0, 1.0);
  const double pitch = std::asin(sinp);

  const double siny_cosp = 2.0 * (qw_ * qz_ + qx_ * qy_);
  const double cosy_cosp = 1.0 - 2.0 * (qy_ * qy_ + qz_ * qz_);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);

  return antdroid_locomotion::Vec3d{roll, pitch, yaw};
}

std::array<double, 4> MadgwickFilter::quaternion() const noexcept
{
  return {{qw_, qx_, qy_, qz_}};
}

}  // namespace antdroid_edge
