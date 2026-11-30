#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

#include <chrono>
#include <memory>
#include <string>

#include "antdroid_edge/antdroid_servo_system.hpp"
#include "antdroid_edge/gait_controller.hpp"
#include "antdroid_edge/madgwick_filter.hpp"
#include "antdroid_edge/mpu6050_driver.hpp"
#include "rclcpp/rclcpp.hpp"

namespace antdroid_edge
{

class EdgeControlNode final : public rclcpp::Node
{
public:
  EdgeControlNode()
  : rclcpp::Node("antdroid_edge_node")
  {
    this->declare_parameter<bool>("use_mock_hardware", true);
    this->declare_parameter<bool>("enable_hardware_imu", false);
    this->declare_parameter<bool>("enable_rt_scheduling", false);
    this->declare_parameter<int>("rt_priority", 80);
    this->declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
    this->declare_parameter<std::string>("imu_i2c_device", "/dev/i2c-3");
    this->declare_parameter<std::string>("calibration_yaml_path", "");
    this->declare_parameter<std::string>("geometry_yaml_path", "");
    this->declare_parameter<double>("control_rate_hz", 500.0);
    this->declare_parameter<double>("pwm_update_rate_hz", 50.0);
    this->declare_parameter<double>("telemetry_rate_hz", 50.0);
    this->declare_parameter<double>("nominal_battery_voltage_v", 11.1);

    ServoSystemConfig sys_cfg{};
    sys_cfg.use_mock_hardware = this->get_parameter("use_mock_hardware").as_bool();
    sys_cfg.i2c_device = this->get_parameter("i2c_device").as_string();
    sys_cfg.calibration_yaml_path = this->get_parameter("calibration_yaml_path").as_string();
    sys_cfg.geometry_yaml_path = this->get_parameter("geometry_yaml_path").as_string();
    sys_cfg.pwm_update_rate_hz = this->get_parameter("pwm_update_rate_hz").as_double();
    sys_cfg.nominal_battery_voltage_v =
      this->get_parameter("nominal_battery_voltage_v").as_double();

    if (!servo_system_.onInit(sys_cfg) ||
        !servo_system_.onConfigure() ||
        !servo_system_.onActivate())
    {
      throw std::runtime_error("Failed to initialize and activate AntdroidServoSystem");
    }

    GaitControllerConfig ctrl_cfg{};
    ctrl_cfg.control_rate_hz = this->get_parameter("control_rate_hz").as_double();
    ctrl_cfg.telemetry_rate_hz = this->get_parameter("telemetry_rate_hz").as_double();

    gait_controller_ = std::make_unique<GaitController>(servo_system_, ctrl_cfg);
    gait_controller_->attachToRosNode(this);

    const bool enable_hw_imu = this->get_parameter("enable_hardware_imu").as_bool();
    if (enable_hw_imu) {
      Mpu6050Config imu_cfg{};
      imu_cfg.i2c_device = this->get_parameter("imu_i2c_device").as_string();
      imu_cfg.mount_rpy_rad = servo_system_.hexapodConfig().imu_mount_rpy_rad;
      std::shared_ptr<II2cBus> imu_bus = sys_cfg.use_mock_hardware
        ? std::static_pointer_cast<II2cBus>(std::make_shared<LoopbackMockI2cBus>())
        : std::static_pointer_cast<II2cBus>(std::make_shared<LinuxI2cBus>());
      mpu_driver_ = std::make_unique<Mpu6050Driver>(imu_bus, imu_cfg);
      if (mpu_driver_->initialize()) {
        RawImuSample init_sample{};
        if (mpu_driver_->readSample(init_sample)) {
          madgwick_.initializeFromGravity(init_sample.accel_m_s2);
        }
      }
    }

    if (this->get_parameter("enable_rt_scheduling").as_bool()) {
      const int prio = static_cast<int>(this->get_parameter("rt_priority").as_int());
      (void)::mlockall(MCL_CURRENT | MCL_FUTURE);
      sched_param sch{};
      sch.sched_priority = std::clamp(prio, 1, 98);
      if (::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &sch) == 0) {
        RCLCPP_INFO(this->get_logger(), "Enabled SCHED_FIFO real-time priority %d", sch.sched_priority);
      } else {
        RCLCPP_WARN(
          this->get_logger(),
          "Could not set SCHED_FIFO priority %d (missing CAP_SYS_NICE); running with normal scheduler",
          sch.sched_priority);
      }
    }

    const double period_s = 1.0 / ctrl_cfg.control_rate_hz;
    last_tick_time_s_ = this->get_clock()->now().seconds();

    control_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(period_s)),
      [this]() {
        const double now_s = this->get_clock()->now().seconds();
        const double dt_s = std::max(1e-4, now_s - last_tick_time_s_);
        last_tick_time_s_ = now_s;
        if (mpu_driver_) {
          RawImuSample raw_imu{};
          if (mpu_driver_->readSample(raw_imu)) {
            madgwick_.update(raw_imu.gyro_rad_s, raw_imu.accel_m_s2, dt_s);
            ImuMeasurement meas{};
            meas.rpy_rad = madgwick_.eulerRpyRad();
            meas.linear_accel_m_s2 = raw_imu.accel_m_s2;
            meas.angular_vel_rad_s = raw_imu.gyro_rad_s;
            gait_controller_->setImuMeasurement(meas);
          }
        }
        (void)gait_controller_->update(now_s, dt_s);
      });

    RCLCPP_INFO(
      this->get_logger(),
      "antdroid_edge_node active: loop=%.0f Hz, pwm=%.0f Hz, telemetry=%.0f Hz, mock_hw=%s",
      ctrl_cfg.control_rate_hz,
      sys_cfg.pwm_update_rate_hz,
      ctrl_cfg.telemetry_rate_hz,
      sys_cfg.use_mock_hardware ? "true" : "false");
  }

  ~EdgeControlNode() override
  {
    (void)servo_system_.onDeactivate();
  }

private:
  AntdroidServoSystem servo_system_{};
  std::unique_ptr<GaitController> gait_controller_{};
  std::unique_ptr<Mpu6050Driver> mpu_driver_{};
  MadgwickFilter madgwick_{};
  rclcpp::TimerBase::SharedPtr control_timer_{};
  double last_tick_time_s_{0.0};
};

}  // namespace antdroid_edge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<antdroid_edge::EdgeControlNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
