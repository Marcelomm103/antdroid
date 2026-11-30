#ifndef ANTDROID_EDGE__MADGWICK_FILTER_HPP_
#define ANTDROID_EDGE__MADGWICK_FILTER_HPP_

#include <array>

#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_edge
{

class MadgwickFilter
{
public:
  explicit MadgwickFilter(double beta = 0.12) noexcept;

  void reset() noexcept;
  void setBeta(double beta) noexcept;
  double beta() const noexcept;

  // Initializes roll and pitch directly from a static gravity accelerometer vector [m/s^2]
  void initializeFromGravity(const antdroid_locomotion::Vec3d & accel_m_s2) noexcept;

  // Updates the 6-DOF quaternion estimate using gyroscope [rad/s] and accelerometer [m/s^2]
  void update(
    const antdroid_locomotion::Vec3d & gyro_rad_s,
    const antdroid_locomotion::Vec3d & accel_m_s2,
    double dt_s) noexcept;

  // Returns orientation as ZYX Euler angles (roll, pitch, yaw) [rad]
  antdroid_locomotion::Vec3d eulerRpyRad() const noexcept;

  // Returns unit quaternion [qw, qx, qy, qz]
  std::array<double, 4> quaternion() const noexcept;

private:
  double beta_;
  double qw_{1.0};
  double qx_{0.0};
  double qy_{0.0};
  double qz_{0.0};
};

}  // namespace antdroid_edge

#endif  // ANTDROID_EDGE__MADGWICK_FILTER_HPP_
