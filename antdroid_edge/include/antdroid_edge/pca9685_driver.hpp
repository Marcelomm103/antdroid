#ifndef ANTDROID_EDGE__PCA9685_DRIVER_HPP_
#define ANTDROID_EDGE__PCA9685_DRIVER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_edge
{

// PCA9685 Register Map (NXP PCA9685 datasheet)
namespace pca9685_reg
{
constexpr uint8_t kMode1 = 0x00;
constexpr uint8_t kMode2 = 0x01;
constexpr uint8_t kLed0OnL = 0x06;
constexpr uint8_t kAllLedOnL = 0xFA;
constexpr uint8_t kAllLedOffL = 0xFC;
constexpr uint8_t kAllLedOffH = 0xFD;
constexpr uint8_t kPreScale = 0xFE;

// MODE1 bits
constexpr uint8_t kMode1AllCall = 0x01;
constexpr uint8_t kMode1Sleep = 0x10;
constexpr uint8_t kMode1AutoIncrement = 0x20;
constexpr uint8_t kMode1Restart = 0x80;

// MODE2 bits
constexpr uint8_t kMode2OutDrvTotemPole = 0x04;

// ALL_LED_OFF_H full-off bit
constexpr uint8_t kFullOffBit = 0x10;
}  // namespace pca9685_reg

constexpr std::size_t kChannelsPerBoard = 9;  // 3 legs x 3 servos per PCA9685 board
constexpr uint16_t kPca9685ResolutionTicks = 4096;

struct ServoChannelCalibration
{
  uint8_t board_address{0x40};      // 0x40 (Left bank) or 0x41 (Right bank)
  uint8_t channel{0};               // 0..8 on the board
  double neutral_servo_deg{90.0};   // 90.0 for coxa/tibia, 135.0 for left femur, 45.0 for right femur
  int8_t direction_sign{1};         // +1 or -1
  double min_pulse_us{544.0};       // ServoEx MIN_PULSE_WIDTH
  double max_pulse_us{2400.0};      // ServoEx MAX_PULSE_WIDTH
  double trim_offset_rad{0.0};      // Mechanical horn zero trim [rad]
};

struct ServoCalibrationMap
{
  std::string i2c_device{"/dev/i2c-1"};
  double pwm_frequency_hz{50.0};
  double oscillator_clock_hz{25000000.0};
  uint8_t left_board_address{0x40};
  uint8_t right_board_address{0x41};
  std::array<ServoChannelCalibration, antdroid_locomotion::kNumJoints> joints{};

  // Creates the default 18-servo calibration map matching Configuration.h & Leg::CalculateCalibrationPosition
  static ServoCalibrationMap createDefault();

  // Loads calibration map from a YAML string or file path
  static ServoCalibrationMap fromYamlString(const std::string & yaml_content);
  static ServoCalibrationMap fromYamlFile(const std::string & file_path);

  void validate() const;
};

// Abstract I2C bus interface for deterministic hardware access and mock unit testing
class II2cBus
{
public:
  virtual ~II2cBus() = default;

  virtual bool openBus(const std::string & device_path) = 0;
  virtual void closeBus() noexcept = 0;
  virtual bool isOpen() const noexcept = 0;

  // Writes a contiguous block of bytes [reg_addr, data[0], ..., data[len-1]] to i2c_address
  virtual bool writeBytes(uint8_t i2c_address, const uint8_t * buffer, std::size_t length) noexcept = 0;

  // Reads a contiguous block of bytes starting at reg_addr from i2c_address
  virtual bool readBytes(
    uint8_t i2c_address,
    uint8_t reg_addr,
    uint8_t * buffer,
    std::size_t length) noexcept = 0;
};

// Real Linux /dev/i2c-* bus implementation using ioctl(I2C_SLAVE)
class LinuxI2cBus final : public II2cBus
{
public:
  LinuxI2cBus() = default;
  ~LinuxI2cBus() override;

  bool openBus(const std::string & device_path) override;
  void closeBus() noexcept override;
  bool isOpen() const noexcept override;

  bool writeBytes(uint8_t i2c_address, const uint8_t * buffer, std::size_t length) noexcept override;
  bool readBytes(
    uint8_t i2c_address,
    uint8_t reg_addr,
    uint8_t * buffer,
    std::size_t length) noexcept override;

private:
  int fd_{-1};
  uint8_t current_slave_addr_{0xFF};
  bool selectSlave(uint8_t i2c_address) noexcept;
};

// In-memory loopback I2C bus emulator for unit testing and PC simulation without hardware
class LoopbackMockI2cBus final : public II2cBus
{
public:
  LoopbackMockI2cBus() = default;
  ~LoopbackMockI2cBus() override = default;

  bool openBus(const std::string & device_path) override;
  void closeBus() noexcept override;
  bool isOpen() const noexcept override;

  bool writeBytes(uint8_t i2c_address, const uint8_t * buffer, std::size_t length) noexcept override;
  bool readBytes(
    uint8_t i2c_address,
    uint8_t reg_addr,
    uint8_t * buffer,
    std::size_t length) noexcept override;

  uint8_t getRegister(uint8_t i2c_address, uint8_t reg_addr) const noexcept;
  void setRegister(uint8_t i2c_address, uint8_t reg_addr, uint8_t value) noexcept;
  std::size_t writeTransactionCount(uint8_t i2c_address) const noexcept;
  void setInjectWriteFailure(bool fail) noexcept;

private:
  bool is_open_{false};
  bool inject_write_failure_{false};
  std::unordered_map<uint8_t, std::array<uint8_t, 256>> device_registers_{};
  std::unordered_map<uint8_t, std::size_t> write_counts_{};
};

class Pca9685Driver
{
public:
  Pca9685Driver(
    std::shared_ptr<II2cBus> i2c_bus,
    const ServoCalibrationMap & calibration = ServoCalibrationMap::createDefault());

  // Initializes both PCA9685 boards (0x40 and 0x41): sets sleep mode, writes PRE_SCALE
  // for 50 Hz, enables Auto-Increment (AI), inhibits all outputs initially, and wakes oscillator.
  bool initialize();

  // Converts a URDF joint angle [rad] to servo pulse width [us] for joint_index in [0..17]
  double angleRadToPulseUs(std::size_t joint_index, double urdf_angle_rad) const noexcept;

  // Converts a pulse width [us] to 12-bit PCA9685 OFF tick count [0..4095]
  uint16_t pulseUsToTicks(double pulse_us) const noexcept;

  // Computes the PCA9685 PRE_SCALE register byte for the configured PWM frequency and oscillator
  uint8_t computePrescaleByte() const noexcept;

  // Batched auto-increment write of all 18 joint angles [rad] across both PCA9685 boards:
  // Executes exactly ONE 37-byte I2C transaction to 0x40 (channels 0..8) and
  // ONE 37-byte I2C transaction to 0x41 (channels 0..8).
  bool writeAllJointAnglesBatch(
    const std::array<double, antdroid_locomotion::kNumJoints> & urdf_joint_angles_rad) noexcept;

  // Immediately sets ALL_LED_OFF_H full-off bit (0x10) on both PCA9685 boards
  bool disableAllOutputs() noexcept;

  const ServoCalibrationMap & calibration() const noexcept;
  const std::array<uint16_t, antdroid_locomotion::kNumJoints> & lastWrittenTicks() const noexcept;
  std::size_t errorCount() const noexcept;

private:
  std::shared_ptr<II2cBus> i2c_bus_;
  ServoCalibrationMap calibration_;
  std::array<uint16_t, antdroid_locomotion::kNumJoints> last_ticks_{};
  std::size_t error_count_{0};
  bool initialized_{false};

  bool initSingleBoard(uint8_t board_address, uint8_t prescale_val) noexcept;
};

}  // namespace antdroid_edge

#endif  // ANTDROID_EDGE__PCA9685_DRIVER_HPP_
