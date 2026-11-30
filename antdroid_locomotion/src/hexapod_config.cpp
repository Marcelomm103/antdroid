#include "antdroid_locomotion/hexapod_config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace antdroid_locomotion
{
namespace
{

std::string trimString(const std::string & input)
{
  const auto first = std::find_if_not(
    input.begin(), input.end(), [](unsigned char c) { return std::isspace(c) != 0; });
  if (first == input.end()) {
    return "";
  }
  const auto last = std::find_if_not(
    input.rbegin(), input.rend(), [](unsigned char c) { return std::isspace(c) != 0; }).base();
  return std::string(first, last);
}

std::string stripQuotes(const std::string & value)
{
  if (value.size() >= 2U) {
    const char front = value.front();
    const char back = value.back();
    if ((front == '"' && back == '"') || (front == '\'' && back == '\'')) {
      return value.substr(1U, value.size() - 2U);
    }
  }
  return value;
}

double parseDoubleStrict(const std::string & key, const std::string & raw_val)
{
  std::size_t idx = 0;
  double result = 0.0;
  try {
    result = std::stod(raw_val, &idx);
  } catch (const std::exception &) {
    throw std::invalid_argument("Invalid numeric value for key '" + key + "': " + raw_val);
  }
  if (idx != raw_val.size() || !std::isfinite(result)) {
    throw std::invalid_argument("Non-finite or trailing characters in key '" + key + "': " + raw_val);
  }
  return result;
}

}  // namespace

LegMountConfig HexapodConfig::getLegMount(
  std::size_t leg_index,
  bool use_legacy_balance_middle_y) const
{
  if (leg_index >= kNumLegs) {
    throw std::out_of_range("Leg index out of range [0..5]");
  }

  const bool is_left = (leg_index % 2U == 0U);
  const double sign_y = is_left ? 1.0 : -1.0;

  double offset_x = 0.0;
  if (leg_index == 0U || leg_index == 1U) {
    offset_x = coxa_offset_x_m;
  } else if (leg_index == 4U || leg_index == 5U) {
    offset_x = -coxa_offset_x_m;
  }

  const bool is_middle = (leg_index == 2U || leg_index == 3U);
  const double y_mag = (is_middle && !use_legacy_balance_middle_y)
    ? coxa_offset_y_middle_m
    : coxa_offset_y_corners_m;

  return LegMountConfig{
    offset_x,
    sign_y * y_mag,
    mount_yaw_rad[leg_index],
    is_left
  };
}

StanceProfile HexapodConfig::getStanceByName(const std::string & profile_name) const
{
  if (profile_name == "standard") {
    return stance_standard;
  }
  if (profile_name == "heavy_kinect") {
    return stance_heavy_kinect;
  }
  if (profile_name == "low_crouch") {
    return stance_low_crouch;
  }
  if (profile_name == "high_clearance") {
    return stance_high_clearance;
  }
  throw std::invalid_argument("Unknown stance profile: '" + profile_name + "'");
}

StanceProfile HexapodConfig::getActiveStance() const
{
  return getStanceByName(active_stance_profile);
}

double HexapodConfig::maxFloorDepthM() const noexcept
{
  // Mirrors Hexapod::CalculateMaxFloorHeight():
  // _MaxFloorHeight = -(TibiaLength + sin(LeftFemurMax) * FemurLength)
  return -(tibia_length_m + std::sin(femur_limits.max_rad) * femur_length_m);
}

double HexapodConfig::maxSafeStepAmplitudeM(double foot_distance_m) const noexcept
{
  // Mirrors Hexapod::IsCollising():
  // max_distance < (CoxaOffsetX + FootDistance * cos(LeftFrontCoxaDefaultAngle)) / 2
  return 0.5 * (coxa_offset_x_m + foot_distance_m * std::cos(mount_yaw_rad[0]));
}

void HexapodConfig::validate() const
{
  if (coxa_length_m <= 0.0 || femur_length_m <= 0.0 || tibia_length_m <= 0.0 ||
      cad_tibia_tip_length_m <= 0.0)
  {
    throw std::invalid_argument("Link lengths must be strictly positive");
  }
  if (coxa_offset_x_m <= 0.0 || coxa_offset_y_corners_m <= 0.0 || coxa_offset_y_middle_m <= 0.0) {
    throw std::invalid_argument("Coxa body mount offsets must be strictly positive");
  }
  if (coxa_limits.min_rad >= coxa_limits.max_rad ||
      femur_limits.min_rad >= femur_limits.max_rad ||
      tibia_limits.min_rad >= tibia_limits.max_rad)
  {
    throw std::invalid_argument("Joint limit min_rad must be strictly less than max_rad");
  }
  if (max_joint_velocity_rad_s <= 0.0 || urdf_joint_velocity_rad_s <= 0.0) {
    throw std::invalid_argument("Joint velocity limits must be strictly positive");
  }
  if (balance_speed_proportion <= 0.0 || balance_speed_proportion > 1.0) {
    throw std::invalid_argument("balance_speed_proportion must be in (0.0, 1.0]");
  }
  if (default_speed_ratio <= 0.0 || default_speed_ratio > 1.0) {
    throw std::invalid_argument("default_speed_ratio must be in (0.0, 1.0]");
  }
  if (max_safe_tilt_rad <= 0.0 || max_safe_tilt_rad >= degToRad(90.0)) {
    throw std::invalid_argument("max_safe_tilt_rad must be in (0, pi/2)");
  }
  if (control_loop_frequency_hz <= 0.0 || pwm_update_frequency_hz <= 0.0 ||
      pwm_update_frequency_hz > control_loop_frequency_hz)
  {
    throw std::invalid_argument("Invalid loop frequency configuration");
  }

  const auto check_stance = [this](const StanceProfile & s, const char * label) {
    const double max_reach = coxa_length_m + femur_length_m + tibia_length_m;
    if (s.foot_distance_m <= coxa_length_m - 0.020 || s.foot_distance_m >= max_reach - 0.030) {
      throw std::invalid_argument(std::string("Stance foot_distance_m out of envelope: ") + label);
    }
    if (s.body_height_m <= 0.0 || -s.body_height_m < maxFloorDepthM()) {
      throw std::invalid_argument(std::string("Stance body_height_m out of envelope: ") + label);
    }
    if (s.step_clearance_m < 0.0 || s.step_clearance_m >= s.body_height_m) {
      throw std::invalid_argument(std::string("Stance step_clearance_m invalid: ") + label);
    }
  };

  check_stance(stance_standard, "standard");
  check_stance(stance_heavy_kinect, "heavy_kinect");
  check_stance(stance_low_crouch, "low_crouch");
  check_stance(stance_high_clearance, "high_clearance");

  (void)getActiveStance();
}

HexapodConfig HexapodConfig::fromYamlString(const std::string & yaml_content)
{
  HexapodConfig cfg{};
  std::istringstream stream(yaml_content);
  std::string line;
  std::size_t line_num = 0;

  while (std::getline(stream, line)) {
    ++line_num;
    // Strip comments outside quotes
    bool in_quotes = false;
    char quote_char = '\0';
    std::size_t comment_pos = std::string::npos;
    for (std::size_t i = 0; i < line.size(); ++i) {
      const char c = line[i];
      if ((c == '"' || c == '\'') && (i == 0U || line[i - 1U] != '\\')) {
        if (!in_quotes) {
          in_quotes = true;
          quote_char = c;
        } else if (c == quote_char) {
          in_quotes = false;
        }
      } else if (c == '#' && !in_quotes) {
        comment_pos = i;
        break;
      }
    }
    if (comment_pos != std::string::npos) {
      line = line.substr(0U, comment_pos);
    }

    const std::string trimmed = trimString(line);
    if (trimmed.empty() || trimmed == "---" || trimmed == "...") {
      continue;
    }

    const std::size_t colon_pos = trimmed.find(':');
    if (colon_pos == std::string::npos) {
      throw std::invalid_argument(
        "Malformed YAML line " + std::to_string(line_num) + ": " + trimmed);
    }

    const std::string key = trimString(trimmed.substr(0U, colon_pos));
    const std::string raw_val = stripQuotes(trimString(trimmed.substr(colon_pos + 1U)));

    if (key.empty() || raw_val.empty()) {
      throw std::invalid_argument(
        "Empty key or value on YAML line " + std::to_string(line_num));
    }

    if (key == "active_stance_profile") {
      cfg.active_stance_profile = raw_val;
    } else if (key == "coxa_length_m") {
      cfg.coxa_length_m = parseDoubleStrict(key, raw_val);
    } else if (key == "femur_length_m") {
      cfg.femur_length_m = parseDoubleStrict(key, raw_val);
    } else if (key == "tibia_length_m") {
      cfg.tibia_length_m = parseDoubleStrict(key, raw_val);
    } else if (key == "cad_tibia_tip_length_m") {
      cfg.cad_tibia_tip_length_m = parseDoubleStrict(key, raw_val);
    } else if (key == "coxa_offset_x_m") {
      cfg.coxa_offset_x_m = parseDoubleStrict(key, raw_val);
    } else if (key == "coxa_offset_y_corners_m") {
      cfg.coxa_offset_y_corners_m = parseDoubleStrict(key, raw_val);
    } else if (key == "coxa_offset_y_middle_m") {
      cfg.coxa_offset_y_middle_m = parseDoubleStrict(key, raw_val);
    } else if (key == "mount_yaw_lf_rad") {
      cfg.mount_yaw_rad[0] = parseDoubleStrict(key, raw_val);
    } else if (key == "mount_yaw_rf_rad") {
      cfg.mount_yaw_rad[1] = parseDoubleStrict(key, raw_val);
    } else if (key == "mount_yaw_lm_rad") {
      cfg.mount_yaw_rad[2] = parseDoubleStrict(key, raw_val);
    } else if (key == "mount_yaw_rm_rad") {
      cfg.mount_yaw_rad[3] = parseDoubleStrict(key, raw_val);
    } else if (key == "mount_yaw_lr_rad") {
      cfg.mount_yaw_rad[4] = parseDoubleStrict(key, raw_val);
    } else if (key == "mount_yaw_rr_rad") {
      cfg.mount_yaw_rad[5] = parseDoubleStrict(key, raw_val);
    } else if (key == "coxa_min_rad") {
      cfg.coxa_limits.min_rad = parseDoubleStrict(key, raw_val);
    } else if (key == "coxa_max_rad") {
      cfg.coxa_limits.max_rad = parseDoubleStrict(key, raw_val);
    } else if (key == "femur_min_rad") {
      cfg.femur_limits.min_rad = parseDoubleStrict(key, raw_val);
    } else if (key == "femur_max_rad") {
      cfg.femur_limits.max_rad = parseDoubleStrict(key, raw_val);
    } else if (key == "tibia_min_rad") {
      cfg.tibia_limits.min_rad = parseDoubleStrict(key, raw_val);
    } else if (key == "tibia_max_rad") {
      cfg.tibia_limits.max_rad = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_standard_foot_distance_m") {
      cfg.stance_standard.foot_distance_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_standard_body_height_m") {
      cfg.stance_standard.body_height_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_standard_step_clearance_m") {
      cfg.stance_standard.step_clearance_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_heavy_kinect_foot_distance_m") {
      cfg.stance_heavy_kinect.foot_distance_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_heavy_kinect_body_height_m") {
      cfg.stance_heavy_kinect.body_height_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_heavy_kinect_step_clearance_m") {
      cfg.stance_heavy_kinect.step_clearance_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_low_crouch_foot_distance_m") {
      cfg.stance_low_crouch.foot_distance_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_low_crouch_body_height_m") {
      cfg.stance_low_crouch.body_height_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_low_crouch_step_clearance_m") {
      cfg.stance_low_crouch.step_clearance_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_high_clearance_foot_distance_m") {
      cfg.stance_high_clearance.foot_distance_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_high_clearance_body_height_m") {
      cfg.stance_high_clearance.body_height_m = parseDoubleStrict(key, raw_val);
    } else if (key == "stance_high_clearance_step_clearance_m") {
      cfg.stance_high_clearance.step_clearance_m = parseDoubleStrict(key, raw_val);
    } else if (key == "max_joint_velocity_rad_s") {
      cfg.max_joint_velocity_rad_s = parseDoubleStrict(key, raw_val);
    } else if (key == "urdf_joint_velocity_rad_s") {
      cfg.urdf_joint_velocity_rad_s = parseDoubleStrict(key, raw_val);
    } else if (key == "balance_speed_proportion") {
      cfg.balance_speed_proportion = parseDoubleStrict(key, raw_val);
    } else if (key == "default_speed_ratio") {
      cfg.default_speed_ratio = parseDoubleStrict(key, raw_val);
    } else if (key == "imu_mount_roll_rad") {
      cfg.imu_mount_rpy_rad.x = parseDoubleStrict(key, raw_val);
    } else if (key == "imu_mount_pitch_rad") {
      cfg.imu_mount_rpy_rad.y = parseDoubleStrict(key, raw_val);
    } else if (key == "imu_mount_yaw_rad") {
      cfg.imu_mount_rpy_rad.z = parseDoubleStrict(key, raw_val);
    } else if (key == "max_safe_tilt_rad") {
      cfg.max_safe_tilt_rad = parseDoubleStrict(key, raw_val);
    } else if (key == "control_loop_frequency_hz") {
      cfg.control_loop_frequency_hz = parseDoubleStrict(key, raw_val);
    } else if (key == "pwm_update_frequency_hz") {
      cfg.pwm_update_frequency_hz = parseDoubleStrict(key, raw_val);
    } else {
      throw std::invalid_argument("Unknown configuration key in YAML: '" + key + "'");
    }
  }

  cfg.validate();
  return cfg;
}

HexapodConfig HexapodConfig::fromYamlFile(const std::string & file_path)
{
  std::ifstream file(file_path);
  if (!file.is_open()) {
    throw std::runtime_error("Failed to open hexapod geometry YAML file: " + file_path);
  }
  std::ostringstream buffer;
  buffer << file.rdbuf();
  return fromYamlString(buffer.str());
}

const char * HexapodConfig::legPrefix(std::size_t leg_index)
{
  static constexpr std::array<const char *, kNumLegs> kPrefixes{{
    "lf", "rf", "lm", "rm", "lr", "rr"
  }};
  if (leg_index >= kNumLegs) {
    throw std::out_of_range("Leg index out of range [0..5]");
  }
  return kPrefixes[leg_index];
}

const char * HexapodConfig::jointName(std::size_t leg_index, std::size_t joint_index)
{
  static constexpr std::array<std::array<const char *, kJointsPerLeg>, kNumLegs> kNames{{
    {{"lf_coxa_joint", "lf_femur_joint", "lf_tibia_joint"}},
    {{"rf_coxa_joint", "rf_femur_joint", "rf_tibia_joint"}},
    {{"lm_coxa_joint", "lm_femur_joint", "lm_tibia_joint"}},
    {{"rm_coxa_joint", "rm_femur_joint", "rm_tibia_joint"}},
    {{"lr_coxa_joint", "lr_femur_joint", "lr_tibia_joint"}},
    {{"rr_coxa_joint", "rr_femur_joint", "rr_tibia_joint"}}
  }};
  if (leg_index >= kNumLegs || joint_index >= kJointsPerLeg) {
    throw std::out_of_range("Leg or joint index out of range");
  }
  return kNames[leg_index][joint_index];
}

}  // namespace antdroid_locomotion
