#ifndef ANTDROID_LOCOMOTION__LEGACY_COMPAT_HPP_
#define ANTDROID_LOCOMOTION__LEGACY_COMPAT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>

#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_locomotion
{
namespace legacy_oracle
{

// Exact fixed-point constants from lib/antdroid/antdroid_antfirm/firmware/trig.h
constexpr int32_t kShift1Decimal = 10;
constexpr int32_t kShift4Decimal = 10000;
constexpr int16_t kLegacyPi = 31416;

struct LegacyJointDeciDeg
{
  bool reachable{false};
  int16_t coxa_deci_deg{0};
  int16_t femur_deci_deg{0};
  int16_t tibia_deci_deg{0};
};

// Exact GetACos table (278 bytes, indices 0..277) from firmware/trig.cpp
inline constexpr std::array<uint8_t, 278> kGetACosTable{{
  255,254,252,251,250,249,247,246,245,243,242,241,240,238,237,236,234,233,232,
  231,229,228,227,225,224,223,221,220,219,217,216,215,214,212,211,210,208,207,
  206,204,203,201,200,199,197,196,195,193,192,190,189,188,186,185,183,182,181,
  179,178,176,175,173,172,170,169,167,166,164,163,161,160,158,157,155,154,152,
  150,149,147,146,144,142,141,139,137,135,134,132,130,128,127,125,123,121,119,
  117,115,113,111,109,107,105,103,101,98,96,94,92,89,87,84,81,79,76,73,73,73,
  72,72,72,71,71,71,70,70,70,70,69,69,69,68,68,68,67,67,67,66,66,66,65,65,65,
  64,64,64,63,63,63,62,62,62,61,61,61,60,60,59,59,59,58,58,58,57,57,57,56,56,
  55,55,55,54,54,53,53,53,52,52,51,51,51,50,50,49,49,48,48,47,47,47,46,46,45,
  45,44,44,43,43,42,42,41,41,40,40,39,39,38,37,37,36,36,35,34,34,33,33,32,31,
  31,30,29,28,28,27,26,25,24,23,23,23,23,22,22,22,22,21,21,21,21,20,20,20,19,
  19,19,19,18,18,18,17,17,17,17,16,16,16,15,15,15,14,14,13,13,13,12,12,11,11,
  10,10,9,9,8,7,6,6,5,3,0
}};

// Exact Get_Sin table (181 words) from firmware/trig.cpp
inline constexpr std::array<uint16_t, 181> kGetSinTable{{
  0, 87, 174, 261, 348, 436, 523, 610, 697, 784, 871, 958, 1045, 1132, 1218,
  1305, 1391, 1478, 1564, 1650, 1736, 1822, 1908, 1993, 2079, 2164, 2249,
  2334, 2419, 2503, 2588, 2672, 2756, 2840, 2923, 3007, 3090, 3173, 3255,
  3338, 3420, 3502, 3583, 3665, 3746, 3826, 3907, 3987, 4067, 4146, 4226,
  4305, 4383, 4461, 4539, 4617, 4694, 4771, 4848, 4924, 4999, 5075, 5150,
  5224, 5299, 5372, 5446, 5519, 5591, 5664, 5735, 5807, 5877, 5948, 6018,
  6087, 6156, 6225, 6293, 6360, 6427, 6494, 6560, 6626, 6691, 6755, 6819,
  6883, 6946, 7009, 7071, 7132, 7193, 7253, 7313, 7372, 7431, 7489, 7547,
  7604, 7660, 7716, 7771, 7826, 7880, 7933, 7986, 8038, 8090, 8141, 8191,
  8241, 8290, 8338, 8386, 8433, 8480, 8526, 8571, 8616, 8660, 8703, 8746,
  8788, 8829, 8870, 8910, 8949, 8987, 9025, 9063, 9099, 9135, 9170, 9205,
  9238, 9271, 9304, 9335, 9366, 9396, 9426, 9455, 9483, 9510, 9537, 9563,
  9588, 9612, 9636, 9659, 9681, 9702, 9723, 9743, 9762, 9781, 9799, 9816,
  9832, 9848, 9862, 9876, 9890, 9902, 9914, 9925, 9935, 9945, 9953, 9961,
  9969, 9975, 9981, 9986, 9990, 9993, 9996, 9998, 9999, 10000
}};

inline int16_t getCos(int16_t angle_deg1) noexcept
{
  int16_t abs_angle = (angle_deg1 < 0) ? static_cast<int16_t>(-angle_deg1) : angle_deg1;
  if (angle_deg1 < 0) {
    angle_deg1 = static_cast<int16_t>(3600 - (abs_angle - (3600 * (abs_angle / 3600))));
  } else {
    angle_deg1 = static_cast<int16_t>(abs_angle - (3600 * (abs_angle / 3600)));
  }

  if (angle_deg1 >= 0 && angle_deg1 <= 900) {
    return static_cast<int16_t>(kGetSinTable[static_cast<std::size_t>((900 - angle_deg1) / 5)]);
  } else if (angle_deg1 > 900 && angle_deg1 <= 1800) {
    return static_cast<int16_t>(-static_cast<int32_t>(kGetSinTable[static_cast<std::size_t>((angle_deg1 - 900) / 5)]));
  } else if (angle_deg1 > 1800 && angle_deg1 <= 2700) {
    return static_cast<int16_t>(-static_cast<int32_t>(kGetSinTable[static_cast<std::size_t>((2700 - angle_deg1) / 5)]));
  } else {
    return static_cast<int16_t>(kGetSinTable[static_cast<std::size_t>((angle_deg1 - 2700) / 5)]);
  }
}

inline int16_t getSin(int16_t angle_deg1) noexcept
{
  return getCos(static_cast<int16_t>(900 - angle_deg1));
}

inline int16_t getArcCos(int16_t cos4) noexcept
{
  bool negative_value = false;
  if (cos4 < 0) {
    cos4 = static_cast<int16_t>(-cos4);
    negative_value = true;
  }
  cos4 = std::min<int16_t>(cos4, static_cast<int16_t>(kShift4Decimal));

  int16_t angle_rad4 = 0;
  if (cos4 >= 0 && cos4 < 9000) {
    angle_rad4 = kGetACosTable[static_cast<std::size_t>(cos4 / 79)];
    angle_rad4 = static_cast<int16_t>((static_cast<int32_t>(angle_rad4) * 616) / kShift1Decimal);
  } else if (cos4 >= 9000 && cos4 < 9900) {
    angle_rad4 = kGetACosTable[static_cast<std::size_t>((cos4 - 9000) / 8 + 114)];
    angle_rad4 = static_cast<int16_t>((static_cast<int32_t>(angle_rad4) * 616) / kShift1Decimal);
  } else {
    angle_rad4 = kGetACosTable[static_cast<std::size_t>((cos4 - 9900) / 2 + 227)];
    angle_rad4 = static_cast<int16_t>((static_cast<int32_t>(angle_rad4) * 616) / kShift1Decimal);
  }

  if (negative_value) {
    angle_rad4 = static_cast<int16_t>(31416 - angle_rad4);
  }
  return angle_rad4;
}

inline int16_t getArcTan(int16_t x, int16_t y, int32_t xy_hyp) noexcept
{
  const int16_t angle_rad4 = getArcCos(
    static_cast<int16_t>((static_cast<int32_t>(y) * kShift4Decimal) / xy_hyp));
  return (x < 0) ? static_cast<int16_t>(-angle_rad4) : angle_rad4;
}

inline uint32_t isqrt(uint32_t n) noexcept
{
  uint32_t root = 0;
  uint32_t remainder = n;
  uint32_t place = 0x40000000U;
  while (place > remainder) {
    place >>= 2U;
  }
  while (place != 0U) {
    if (remainder >= root + place) {
      remainder -= root + place;
      root += (place << 1U);
    }
    root >>= 1U;
    place >>= 2U;
  }
  return root;
}

inline int16_t hypotenuse(int16_t x, int16_t y) noexcept
{
  return static_cast<int16_t>(
    isqrt(static_cast<uint32_t>(static_cast<int32_t>(x) * x + static_cast<int32_t>(y) * y)));
}

inline int16_t rad2Deg(int16_t angle_rad4) noexcept
{
  return static_cast<int16_t>((static_cast<int32_t>(angle_rad4) * 180) / 3141);
}

// Bit-exact port of Leg::TryCalculateInverseKinematic() from firmware/leg.cpp
inline LegacyJointDeciDeg solveLegacyIK(
  std::size_t leg_index,
  int16_t foot_x_mm,
  int16_t foot_y_mm,
  int16_t foot_z_mm) noexcept
{
  static constexpr std::array<int16_t, kNumLegs> kDefaultAngles{{450, -450, 900, -900, 1350, -1350}};
  const int16_t coxa_default = kDefaultAngles[leg_index];
  const bool is_left = (coxa_default > 0);
  const int16_t femur_min = is_left ? -1000 : -100;
  const int16_t femur_max = is_left ? 100 : 1000;
  const int16_t tibia_min = -850;
  const int16_t tibia_max = 850;
  const int16_t coxa_min = -450;
  const int16_t coxa_max = 450;

  int32_t xy_hyp = hypotenuse(foot_x_mm, foot_y_mm);
  if (xy_hyp == 0) {
    return LegacyJointDeciDeg{false, 0, 0, 0};
  }

  int16_t coxa_angle = static_cast<int16_t>(
    rad2Deg(getArcTan(foot_y_mm, foot_x_mm, xy_hyp)) - coxa_default);
  coxa_angle = static_cast<int16_t>(-coxa_angle);
  if (coxa_angle < coxa_min || coxa_angle > coxa_max) {
    return LegacyJointDeciDeg{false, coxa_angle, 0, 0};
  }

  xy_hyp -= 54;  // CoxaLength = 54 mm
  const int16_t hip_foot = hypotenuse(foot_z_mm, static_cast<int16_t>(xy_hyp));
  if (hip_foot > (70 + 155) || hip_foot == 0) {
    return LegacyJointDeciDeg{false, coxa_angle, 0, 0};
  }

  const int32_t aux2 = getArcTan(static_cast<int16_t>(xy_hyp), static_cast<int16_t>(-foot_z_mm), hip_foot);
  int32_t aux0 = (70L * 70L - 155L * 155L) + static_cast<int32_t>(hip_foot) * hip_foot;
  int32_t aux1 = 2L * 70L * hip_foot;
  aux0 = getArcCos(static_cast<int16_t>((aux0 * kShift4Decimal) / aux1));
  int16_t femur_angle = static_cast<int16_t>(
    -rad2Deg(static_cast<int16_t>((aux2 - kLegacyPi / 2) + aux0)));
  if (coxa_default < 0) {
    femur_angle = static_cast<int16_t>(-femur_angle);
  }
  if (femur_angle < femur_min || femur_angle > femur_max) {
    return LegacyJointDeciDeg{false, coxa_angle, femur_angle, 0};
  }

  aux0 = (70L * 70L - static_cast<int32_t>(hip_foot) * hip_foot) + 155L * 155L;
  aux1 = 2L * 70L * 155L;
  aux0 = getArcCos(static_cast<int16_t>((aux0 * kShift4Decimal) / aux1));
  int16_t tibia_angle = rad2Deg(static_cast<int16_t>(aux0 - kLegacyPi / 2));
  if (coxa_default > 0) {
    tibia_angle = static_cast<int16_t>(-tibia_angle);
  }
  if (tibia_angle < tibia_min || tibia_angle > tibia_max) {
    return LegacyJointDeciDeg{false, coxa_angle, femur_angle, tibia_angle};
  }

  return LegacyJointDeciDeg{true, coxa_angle, femur_angle, tibia_angle};
}

}  // namespace legacy_oracle
}  // namespace antdroid_locomotion

#endif  // ANTDROID_LOCOMOTION__LEGACY_COMPAT_HPP_
