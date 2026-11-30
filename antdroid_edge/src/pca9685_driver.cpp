#include "antdroid_edge/pca9685_driver.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace antdroid_edge
{
namespace
{

std::string trimStr(const std::string & s)
{
  const auto first = std::find_if_not(
    s.begin(), s.end(), [](unsigned char c) { return std::isspace(c) != 0; });
  if (first == s.end()) {
    return "";
  }
  const auto last = std::find_if_not(
    s.rbegin(), s.rend(), [](unsigned char c) { return std::isspace(c) != 0; }).base();
  return std::string(first, last);
}

std::string unquoteStr(const std::string & v)
{
  if (v.size() >= 2U) {
    const char f = v.front();
    const char b = v.back();
    if ((f == '"' && b == '"') || (f == '\'' && b == '\'')) {
      return v.substr(1U, v.size() - 2U);
    }
  }
  return v;
}

double parseDouble(const std::string & key, const std::string & raw)
{
  std::size_t idx = 0;
  double val = 0.0;
  try {
    val = std::stod(raw, &idx);
  } catch (const std::exception &) {
    throw std::invalid_argument("Invalid number for '" + key + "': " + raw);
  }
  if (idx != raw.size() || !std::isfinite(val)) {
    throw std::invalid_argument("Malformed numeric value for '" + key + "': " + raw);
  }
  return val;
}

int parseInt(const std::string & key, const std::string & raw)
{
  std::size_t idx = 0;
  int val = 0;
  try {
    val = std::stoi(raw, &idx, 0);
  } catch (const std::exception &) {
    throw std::invalid_argument("Invalid integer for '" + key + "': " + raw);
  }
  if (idx != raw.size()) {
    throw std::invalid_argument("Trailing characters in integer '" + key + "': " + raw);
  }
  return val;
}

}  // namespace

// ============================================================================
// ServoCalibrationMap
// ============================================================================

ServoCalibrationMap ServoCalibrationMap::createDefault()
{
  ServoCalibrationMap map{};
  // Left legs (0: LF, 2: LM, 4: LR) -> Board 0x40, channels 0..2, 3..5, 6..8
  // Right legs (1: RF, 3: RM, 5: RR) -> Board 0x41, channels 0..2, 3..5, 6..8
  for (std::size_t leg = 0; leg < antdroid_locomotion::kNumLegs; ++leg) {
    const bool is_left = (leg % 2U == 0U);
    const uint8_t board_addr = is_left ? map.left_board_address : map.right_board_address;
    const uint8_t bank_leg_index = static_cast<uint8_t>(leg / 2U);  // 0, 1, 2 on each board

    // Coxa (channel = bank_leg_index * 3 + 0)
    map.joints[3U * leg + 0U] = ServoChannelCalibration{
      board_addr,
      static_cast<uint8_t>(bank_leg_index * 3U + 0U),
      90.0,
      -1,
      544.0,
      2400.0,
      0.0
    };

    // Femur (channel = bank_leg_index * 3 + 1):
    // Left femur neutral is 135 deg (dir +1); Right femur neutral is 45 deg (dir -1)
    map.joints[3U * leg + 1U] = ServoChannelCalibration{
      board_addr,
      static_cast<uint8_t>(bank_leg_index * 3U + 1U),
      is_left ? 135.0 : 45.0,
      static_cast<int8_t>(is_left ? 1 : -1),
      544.0,
      2400.0,
      0.0
    };

    // Tibia (channel = bank_leg_index * 3 + 2):
    // Left tibia neutral is 90 deg (dir +1); Right tibia neutral is 90 deg (dir -1)
    map.joints[3U * leg + 2U] = ServoChannelCalibration{
      board_addr,
      static_cast<uint8_t>(bank_leg_index * 3U + 2U),
      90.0,
      static_cast<int8_t>(is_left ? 1 : -1),
      544.0,
      2400.0,
      0.0
    };
  }
  return map;
}

void ServoCalibrationMap::validate() const
{
  if (i2c_device.empty()) {
    throw std::invalid_argument("i2c_device path cannot be empty");
  }
  if (pwm_frequency_hz < 24.0 || pwm_frequency_hz > 1526.0) {
    throw std::invalid_argument("pwm_frequency_hz outside PCA9685 range [24, 1526] Hz");
  }
  if (oscillator_clock_hz < 10000000.0 || oscillator_clock_hz > 50000000.0) {
    throw std::invalid_argument("oscillator_clock_hz outside valid range");
  }
  if (left_board_address == right_board_address) {
    throw std::invalid_argument("left_board_address and right_board_address must be distinct");
  }

  std::array<bool, kChannelsPerBoard> left_used{};
  std::array<bool, kChannelsPerBoard> right_used{};

  for (std::size_t i = 0; i < antdroid_locomotion::kNumJoints; ++i) {
    const auto & ch = joints[i];
    if (ch.channel >= kChannelsPerBoard) {
      throw std::invalid_argument("Servo channel index must be in [0..8] for batched write");
    }
    if (ch.direction_sign != 1 && ch.direction_sign != -1) {
      throw std::invalid_argument("Servo direction_sign must be +1 or -1");
    }
    if (ch.min_pulse_us < 300.0 || ch.max_pulse_us > 2700.0 || ch.min_pulse_us >= ch.max_pulse_us) {
      throw std::invalid_argument("Invalid servo pulse bounds [min_pulse_us, max_pulse_us]");
    }
    if (ch.neutral_servo_deg <= 0.0 || ch.neutral_servo_deg >= 180.0) {
      throw std::invalid_argument("neutral_servo_deg must be in (0, 180)");
    }

    if (ch.board_address == left_board_address) {
      if (left_used[ch.channel]) {
        throw std::invalid_argument("Duplicate channel assignment on left PCA9685 board");
      }
      left_used[ch.channel] = true;
    } else if (ch.board_address == right_board_address) {
      if (right_used[ch.channel]) {
        throw std::invalid_argument("Duplicate channel assignment on right PCA9685 board");
      }
      right_used[ch.channel] = true;
    } else {
      throw std::invalid_argument("Joint assigned to unknown board_address");
    }
  }
}

ServoCalibrationMap ServoCalibrationMap::fromYamlString(const std::string & yaml_content)
{
  ServoCalibrationMap map = createDefault();

  std::unordered_map<std::string, std::size_t> joint_name_to_idx;
  for (std::size_t leg = 0; leg < antdroid_locomotion::kNumLegs; ++leg) {
    for (std::size_t j = 0; j < antdroid_locomotion::kJointsPerLeg; ++j) {
      joint_name_to_idx[antdroid_locomotion::HexapodConfig::jointName(leg, j)] = 3U * leg + j;
    }
  }

  std::istringstream stream(yaml_content);
  std::string line;
  std::size_t line_num = 0;

  while (std::getline(stream, line)) {
    ++line_num;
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

    const std::string trimmed = trimStr(line);
    if (trimmed.empty() || trimmed == "---" || trimmed == "...") {
      continue;
    }

    const std::size_t colon_pos = trimmed.find(':');
    if (colon_pos == std::string::npos) {
      throw std::invalid_argument("Malformed YAML on line " + std::to_string(line_num));
    }

    const std::string key = trimStr(trimmed.substr(0U, colon_pos));
    const std::string val = unquoteStr(trimStr(trimmed.substr(colon_pos + 1U)));

    if (key == "i2c_device") {
      map.i2c_device = val;
      continue;
    }
    if (key == "pwm_frequency_hz") {
      map.pwm_frequency_hz = parseDouble(key, val);
      continue;
    }
    if (key == "oscillator_clock_hz") {
      map.oscillator_clock_hz = parseDouble(key, val);
      continue;
    }
    if (key == "left_board_address") {
      map.left_board_address = static_cast<uint8_t>(parseInt(key, val));
      continue;
    }
    if (key == "right_board_address") {
      map.right_board_address = static_cast<uint8_t>(parseInt(key, val));
      continue;
    }

    // Match <joint_name>_<field>
    bool matched = false;
    for (const auto & [jname, jidx] : joint_name_to_idx) {
      const std::string prefix = jname + "_";
      if (key.rfind(prefix, 0U) == 0U) {
        const std::string suffix = key.substr(prefix.size());
        auto & entry = map.joints[jidx];
        if (suffix == "board") {
          entry.board_address = static_cast<uint8_t>(parseInt(key, val));
        } else if (suffix == "channel") {
          entry.channel = static_cast<uint8_t>(parseInt(key, val));
        } else if (suffix == "neutral_deg") {
          entry.neutral_servo_deg = parseDouble(key, val);
        } else if (suffix == "direction") {
          entry.direction_sign = static_cast<int8_t>(parseInt(key, val));
        } else if (suffix == "min_us") {
          entry.min_pulse_us = parseDouble(key, val);
        } else if (suffix == "max_us") {
          entry.max_pulse_us = parseDouble(key, val);
        } else if (suffix == "trim_rad") {
          entry.trim_offset_rad = parseDouble(key, val);
        } else {
          throw std::invalid_argument("Unknown joint calibration suffix in key: '" + key + "'");
        }
        matched = true;
        break;
      }
    }

    if (!matched) {
      throw std::invalid_argument("Unknown key in servo calibration YAML: '" + key + "'");
    }
  }

  map.validate();
  return map;
}

ServoCalibrationMap ServoCalibrationMap::fromYamlFile(const std::string & file_path)
{
  std::ifstream file(file_path);
  if (!file.is_open()) {
    throw std::runtime_error("Cannot open servo calibration YAML file: " + file_path);
  }
  std::ostringstream ss;
  ss << file.rdbuf();
  return fromYamlString(ss.str());
}

// ============================================================================
// LinuxI2cBus
// ============================================================================

LinuxI2cBus::~LinuxI2cBus()
{
  closeBus();
}

bool LinuxI2cBus::openBus(const std::string & device_path)
{
  closeBus();
  fd_ = ::open(device_path.c_str(), O_RDWR);
  current_slave_addr_ = 0xFF;
  return fd_ >= 0;
}

void LinuxI2cBus::closeBus() noexcept
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
    current_slave_addr_ = 0xFF;
  }
}

bool LinuxI2cBus::isOpen() const noexcept
{
  return fd_ >= 0;
}

bool LinuxI2cBus::selectSlave(uint8_t i2c_address) noexcept
{
  if (fd_ < 0) {
    return false;
  }
  if (current_slave_addr_ == i2c_address) {
    return true;
  }
  if (::ioctl(fd_, I2C_SLAVE, static_cast<int>(i2c_address)) < 0) {
    return false;
  }
  current_slave_addr_ = i2c_address;
  return true;
}

bool LinuxI2cBus::writeBytes(
  uint8_t i2c_address,
  const uint8_t * buffer,
  std::size_t length) noexcept
{
  if (buffer == nullptr || length == 0U || !selectSlave(i2c_address)) {
    return false;
  }
  const ssize_t written = ::write(fd_, buffer, length);
  return written == static_cast<ssize_t>(length);
}

bool LinuxI2cBus::readBytes(
  uint8_t i2c_address,
  uint8_t reg_addr,
  uint8_t * buffer,
  std::size_t length) noexcept
{
  if (buffer == nullptr || length == 0U || !selectSlave(i2c_address)) {
    return false;
  }
  if (::write(fd_, &reg_addr, 1U) != 1) {
    return false;
  }
  const ssize_t bytes_read = ::read(fd_, buffer, length);
  return bytes_read == static_cast<ssize_t>(length);
}

// ============================================================================
// LoopbackMockI2cBus
// ============================================================================

bool LoopbackMockI2cBus::openBus(const std::string & device_path)
{
  if (device_path.empty()) {
    return false;
  }
  is_open_ = true;
  return true;
}

void LoopbackMockI2cBus::closeBus() noexcept
{
  is_open_ = false;
}

bool LoopbackMockI2cBus::isOpen() const noexcept
{
  return is_open_;
}

bool LoopbackMockI2cBus::writeBytes(
  uint8_t i2c_address,
  const uint8_t * buffer,
  std::size_t length) noexcept
{
  if (!is_open_ || inject_write_failure_ || buffer == nullptr || length < 2U) {
    return false;
  }
  auto & regs = device_registers_[i2c_address];
  const uint8_t start_reg = buffer[0];
  for (std::size_t i = 1U; i < length; ++i) {
    const uint8_t reg = static_cast<uint8_t>((start_reg + i - 1U) & 0xFFU);
    regs[reg] = buffer[i];
  }
  write_counts_[i2c_address] += 1U;
  return true;
}

bool LoopbackMockI2cBus::readBytes(
  uint8_t i2c_address,
  uint8_t reg_addr,
  uint8_t * buffer,
  std::size_t length) noexcept
{
  if (!is_open_ || buffer == nullptr || length == 0U) {
    return false;
  }
  const auto & regs = device_registers_[i2c_address];
  for (std::size_t i = 0U; i < length; ++i) {
    const uint8_t reg = static_cast<uint8_t>((reg_addr + i) & 0xFFU);
    buffer[i] = regs[reg];
  }
  return true;
}

uint8_t LoopbackMockI2cBus::getRegister(uint8_t i2c_address, uint8_t reg_addr) const noexcept
{
  const auto it = device_registers_.find(i2c_address);
  if (it == device_registers_.end()) {
    return 0U;
  }
  return it->second[reg_addr];
}

void LoopbackMockI2cBus::setRegister(
  uint8_t i2c_address,
  uint8_t reg_addr,
  uint8_t value) noexcept
{
  device_registers_[i2c_address][reg_addr] = value;
}

std::size_t LoopbackMockI2cBus::writeTransactionCount(uint8_t i2c_address) const noexcept
{
  const auto it = write_counts_.find(i2c_address);
  return (it == write_counts_.end()) ? 0U : it->second;
}

void LoopbackMockI2cBus::setInjectWriteFailure(bool fail) noexcept
{
  inject_write_failure_ = fail;
}

// ============================================================================
// Pca9685Driver
// ============================================================================

Pca9685Driver::Pca9685Driver(
  std::shared_ptr<II2cBus> i2c_bus,
  const ServoCalibrationMap & calibration)
: i2c_bus_(std::move(i2c_bus)),
  calibration_(calibration)
{
  if (!i2c_bus_) {
    throw std::invalid_argument("Pca9685Driver requires a non-null II2cBus");
  }
  calibration_.validate();
}

uint8_t Pca9685Driver::computePrescaleByte() const noexcept
{
  const double prescale_val = std::round(
    calibration_.oscillator_clock_hz /
    (static_cast<double>(kPca9685ResolutionTicks) * calibration_.pwm_frequency_hz)) - 1.0;
  const double clamped = std::clamp(prescale_val, 3.0, 255.0);
  return static_cast<uint8_t>(clamped);
}

bool Pca9685Driver::initSingleBoard(uint8_t board_address, uint8_t prescale_val) noexcept
{
  // 1. Inhibit all outputs first (ALL_LED_OFF_H = 0x10) so no servo twitches on power-up
  const uint8_t all_off_cmd[2] = {pca9685_reg::kAllLedOffH, pca9685_reg::kFullOffBit};
  if (!i2c_bus_->writeBytes(board_address, all_off_cmd, sizeof(all_off_cmd))) {
    return false;
  }

  // 2. Enter SLEEP mode + Auto-Increment enabled (MODE1 = SLEEP | AI) to allow PRE_SCALE change
  const uint8_t sleep_cmd[2] = {
    pca9685_reg::kMode1,
    static_cast<uint8_t>(pca9685_reg::kMode1Sleep | pca9685_reg::kMode1AutoIncrement)
  };
  if (!i2c_bus_->writeBytes(board_address, sleep_cmd, sizeof(sleep_cmd))) {
    return false;
  }

  // 3. Write PRE_SCALE for 50 Hz frame rate
  const uint8_t prescale_cmd[2] = {pca9685_reg::kPreScale, prescale_val};
  if (!i2c_bus_->writeBytes(board_address, prescale_cmd, sizeof(prescale_cmd))) {
    return false;
  }

  // 4. Configure MODE2 totem-pole output drive
  const uint8_t mode2_cmd[2] = {pca9685_reg::kMode2, pca9685_reg::kMode2OutDrvTotemPole};
  if (!i2c_bus_->writeBytes(board_address, mode2_cmd, sizeof(mode2_cmd))) {
    return false;
  }

  // 5. Wake up oscillator: clear SLEEP bit, keep Auto-Increment (AI) and ALLCALL
  const uint8_t wake_cmd[2] = {
    pca9685_reg::kMode1,
    static_cast<uint8_t>(pca9685_reg::kMode1AutoIncrement | pca9685_reg::kMode1AllCall)
  };
  if (!i2c_bus_->writeBytes(board_address, wake_cmd, sizeof(wake_cmd))) {
    return false;
  }

  return true;
}

bool Pca9685Driver::initialize()
{
  if (!i2c_bus_->isOpen() && !i2c_bus_->openBus(calibration_.i2c_device)) {
    ++error_count_;
    return false;
  }

  const uint8_t prescale = computePrescaleByte();
  if (!initSingleBoard(calibration_.left_board_address, prescale) ||
      !initSingleBoard(calibration_.right_board_address, prescale))
  {
    ++error_count_;
    return false;
  }

  // Wait >= 500 us per NXP PCA9685 datasheet for oscillator stabilization
  std::this_thread::sleep_for(std::chrono::microseconds(600));
  initialized_ = true;
  return true;
}

double Pca9685Driver::angleRadToPulseUs(
  std::size_t joint_index,
  double urdf_angle_rad) const noexcept
{
  if (joint_index >= antdroid_locomotion::kNumJoints) {
    return 1500.0;
  }

  const ServoChannelCalibration & cal = calibration_.joints[joint_index];
  const double adjusted_rad = urdf_angle_rad + cal.trim_offset_rad;
  const double delta_deg =
    static_cast<double>(cal.direction_sign) * antdroid_locomotion::radToDeg(adjusted_rad);
  const double servo_deg = std::clamp(cal.neutral_servo_deg + delta_deg, 1.0, 179.0);

  const double pulse_span_us = cal.max_pulse_us - cal.min_pulse_us;
  const double raw_pulse_us = cal.min_pulse_us + (servo_deg / 180.0) * pulse_span_us;
  return std::clamp(raw_pulse_us, cal.min_pulse_us, cal.max_pulse_us);
}

uint16_t Pca9685Driver::pulseUsToTicks(double pulse_us) const noexcept
{
  const double frame_period_us = 1e6 / calibration_.pwm_frequency_hz;
  const double ticks_f = std::round(
    (pulse_us / frame_period_us) * static_cast<double>(kPca9685ResolutionTicks));
  const double clamped = std::clamp(
    ticks_f, 0.0, static_cast<double>(kPca9685ResolutionTicks - 1U));
  return static_cast<uint16_t>(clamped);
}

bool Pca9685Driver::writeAllJointAnglesBatch(
  const std::array<double, antdroid_locomotion::kNumJoints> & urdf_joint_angles_rad) noexcept
{
  if (!initialized_ || !i2c_bus_->isOpen()) {
    ++error_count_;
    return false;
  }

  // Each board packet: 1 register start byte (LED0_ON_L = 0x06) + 9 channels * 4 bytes = 37 bytes
  constexpr std::size_t kPacketSize = 1U + kChannelsPerBoard * 4U;
  std::array<uint8_t, kPacketSize> left_packet{};
  std::array<uint8_t, kPacketSize> right_packet{};
  left_packet[0] = pca9685_reg::kLed0OnL;
  right_packet[0] = pca9685_reg::kLed0OnL;

  for (std::size_t j = 0; j < antdroid_locomotion::kNumJoints; ++j) {
    const auto & cal = calibration_.joints[j];
    const double pulse_us = angleRadToPulseUs(j, urdf_joint_angles_rad[j]);
    const uint16_t off_ticks = pulseUsToTicks(pulse_us);
    last_ticks_[j] = off_ticks;

    const std::size_t base_offset = 1U + static_cast<std::size_t>(cal.channel) * 4U;
    std::array<uint8_t, kPacketSize> & target_packet =
      (cal.board_address == calibration_.left_board_address) ? left_packet : right_packet;

    // ON count = 0 (pulse starts at tick 0), OFF count = off_ticks (12-bit)
    target_packet[base_offset + 0U] = 0x00U;
    target_packet[base_offset + 1U] = 0x00U;
    target_packet[base_offset + 2U] = static_cast<uint8_t>(off_ticks & 0xFFU);
    target_packet[base_offset + 3U] = static_cast<uint8_t>((off_ticks >> 8U) & 0x0FU);
  }

  const bool ok_left = i2c_bus_->writeBytes(
    calibration_.left_board_address, left_packet.data(), left_packet.size());
  const bool ok_right = i2c_bus_->writeBytes(
    calibration_.right_board_address, right_packet.data(), right_packet.size());

  if (!ok_left || !ok_right) {
    ++error_count_;
    return false;
  }
  return true;
}

bool Pca9685Driver::disableAllOutputs() noexcept
{
  if (!i2c_bus_->isOpen()) {
    return false;
  }
  const uint8_t all_off_cmd[2] = {pca9685_reg::kAllLedOffH, pca9685_reg::kFullOffBit};
  const bool ok_l = i2c_bus_->writeBytes(
    calibration_.left_board_address, all_off_cmd, sizeof(all_off_cmd));
  const bool ok_r = i2c_bus_->writeBytes(
    calibration_.right_board_address, all_off_cmd, sizeof(all_off_cmd));
  if (!ok_l || !ok_r) {
    ++error_count_;
    return false;
  }
  return true;
}

const ServoCalibrationMap & Pca9685Driver::calibration() const noexcept
{
  return calibration_;
}

const std::array<uint16_t, antdroid_locomotion::kNumJoints> &
Pca9685Driver::lastWrittenTicks() const noexcept
{
  return last_ticks_;
}

std::size_t Pca9685Driver::errorCount() const noexcept
{
  return error_count_;
}

}  // namespace antdroid_edge
