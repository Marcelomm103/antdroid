#ifndef ANTDROID_LOCOMOTION__HEXAPOD_CONFIG_HPP_
#define ANTDROID_LOCOMOTION__HEXAPOD_CONFIG_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>

namespace antdroid_locomotion
{

constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kNumLegs = 6;
constexpr std::size_t kJointsPerLeg = 3;
constexpr std::size_t kNumJoints = kNumLegs * kJointsPerLeg;

enum class LegId : std::uint8_t
{
  kLeftFront = 0,
  kRightFront = 1,
  kLeftMiddle = 2,
  kRightMiddle = 3,
  kLeftRear = 4,
  kRightRear = 5
};

enum class JointType : std::uint8_t
{
  kCoxa = 0,
  kFemur = 1,
  kTibia = 2
};

constexpr double degToRad(double degrees) noexcept
{
  return degrees * (kPi / 180.0);
}

constexpr double radToDeg(double radians) noexcept
{
  return radians * (180.0 / kPi);
}

constexpr double deciDegToRad(int16_t deci_degrees) noexcept
{
  return degToRad(static_cast<double>(deci_degrees) * 0.1);
}

inline int16_t radToDeciDeg(double radians) noexcept
{
  return static_cast<int16_t>(std::llround(radToDeg(radians) * 10.0));
}

constexpr double mmToM(double millimeters) noexcept
{
  return millimeters * 1e-3;
}

constexpr double mToMm(double meters) noexcept
{
  return meters * 1e3;
}

struct Vec3d
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct JointLimits
{
  double min_rad{0.0};
  double max_rad{0.0};

  constexpr bool contains(double angle_rad, double tolerance_rad = 1e-7) const noexcept
  {
    return angle_rad >= (min_rad - tolerance_rad) && angle_rad <= (max_rad + tolerance_rad);
  }
};

struct LegMountConfig
{
  double offset_x_m{0.0};
  double offset_y_m{0.0};
  double mount_yaw_rad{0.0};
  bool is_left_side{true};
};

struct StanceProfile
{
  double foot_distance_m{0.120};
  double body_height_m{0.110};
  double step_clearance_m{0.030};
};

struct HexapodConfig
{
  // Link lengths [m] (from Configuration.h: 54 mm, 70 mm, 155 mm)
  double coxa_length_m{0.054};
  double femur_length_m{0.070};
  double tibia_length_m{0.155};
  double cad_tibia_tip_length_m{0.1663004};

  // Body coxa mount offsets [m] (from Configuration.h: X=78 mm, Y=55 mm, MiddleY=78 mm)
  double coxa_offset_x_m{0.078};
  double coxa_offset_y_corners_m{0.055};
  double coxa_offset_y_middle_m{0.078};

  // Coxa default mount yaw angles relative to +X axis [rad]
  // Order: LF (+45°), RF (-45°), LM (+90°), RM (-90°), LR (+135°), RR (-135°)
  std::array<double, kNumLegs> mount_yaw_rad{{
    degToRad(45.0),
    degToRad(-45.0),
    degToRad(90.0),
    degToRad(-90.0),
    degToRad(135.0),
    degToRad(-135.0)
  }};

  // Nominal URDF/kinematic joint limits [rad]
  // Coxa: [-45°, +45°], Femur: [-100°, +10°], Tibia: [-85°, +85°]
  JointLimits coxa_limits{degToRad(-45.0), degToRad(45.0)};
  JointLimits femur_limits{degToRad(-100.0), degToRad(10.0)};
  JointLimits tibia_limits{degToRad(-85.0), degToRad(85.0)};

  // Active stance selection ("standard", "heavy_kinect", "low_crouch", "high_clearance")
  std::string active_stance_profile{"standard"};

  // Predefined stance profiles
  StanceProfile stance_standard{0.120, 0.110, 0.030};
  StanceProfile stance_heavy_kinect{0.100, 0.110, 0.030};
  StanceProfile stance_low_crouch{0.150, 0.080, 0.020};
  StanceProfile stance_high_clearance{0.120, 0.150, 0.035};

  // Servo and speed parameters (from Configuration.h: MaxRealSpeed = 370 deg/s)
  double max_joint_velocity_rad_s{degToRad(370.0)};
  double urdf_joint_velocity_rad_s{degToRad(353.0)};
  double balance_speed_proportion{0.85};
  double default_speed_ratio{180.0 / 255.0};

  // IMU mounting orientation relative to base_link [rad]
  Vec3d imu_mount_rpy_rad{0.0, 0.0, 0.0};

  // Survival & loop frequencies
  double max_safe_tilt_rad{degToRad(30.0)};
  double control_loop_frequency_hz{500.0};
  double pwm_update_frequency_hz{50.0};

  // Returns the mount geometry for leg_index in [0..5]
  // If use_legacy_balance_middle_y is true, middle legs use coxa_offset_y_corners_m (55 mm)
  // to replicate the exact CoxaOffset[] table from legacy hexapod.cpp when running golden tests.
  LegMountConfig getLegMount(
    std::size_t leg_index,
    bool use_legacy_balance_middle_y = false) const;

  // Returns a stance profile by name ("standard", "heavy_kinect", "low_crouch", "high_clearance")
  StanceProfile getStanceByName(const std::string & profile_name) const;

  // Returns the currently selected stance profile
  StanceProfile getActiveStance() const;

  // Maximum downward foot reach (negative Z limit in leg frame) [m]
  // Equivalent to Hexapod::CalculateMaxFloorHeight() in legacy firmware
  double maxFloorDepthM() const noexcept;

  // Maximum safe longitudinal step amplitude before adjacent leg collision [m]
  // Equivalent to Hexapod::IsCollising() bound in legacy firmware
  double maxSafeStepAmplitudeM(double foot_distance_m) const noexcept;

  // Validates all geometric and physical invariants; throws std::invalid_argument if invalid
  void validate() const;

  // Loads configuration overrides from a YAML string or YAML file path
  static HexapodConfig fromYamlString(const std::string & yaml_content);
  static HexapodConfig fromYamlFile(const std::string & file_path);

  // Returns canonical joint name in URDF order (e.g. "lf_coxa_joint")
  static const char * jointName(std::size_t leg_index, std::size_t joint_index);
  static const char * legPrefix(std::size_t leg_index);
};

}  // namespace antdroid_locomotion

#endif  // ANTDROID_LOCOMOTION__HEXAPOD_CONFIG_HPP_
