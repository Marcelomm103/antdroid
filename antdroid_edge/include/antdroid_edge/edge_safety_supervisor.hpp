#ifndef ANTDROID_EDGE__EDGE_SAFETY_SUPERVISOR_HPP_
#define ANTDROID_EDGE__EDGE_SAFETY_SUPERVISOR_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "antdroid_interfaces/msg/edge_telemetry.hpp"
#include "antdroid_interfaces/msg/motion_intent.hpp"
#include "antdroid_interfaces/msg/symbolic_veto.hpp"
#include "antdroid_locomotion/gait_generator.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_edge
{

struct SafetySupervisorConfig
{
  double default_valid_for_s{0.500};
  double failsafe_crouch_height_m{0.080};

  // Rule 2: Critical tilt threshold and debounce/recovery
  double critical_tilt_rad{antdroid_locomotion::degToRad(30.0)};
  double tilt_recovery_threshold_rad{antdroid_locomotion::degToRad(15.0)};
  std::size_t critical_tilt_debounce_ticks{5};     // 5 ticks @ 500 Hz = 10 ms (< 50 ms budget)
  double tilt_recovery_hold_time_s{1.000};         // 1.0 s stable below 15 deg before clearing latch

  // Rule 3: Kinematic velocity envelope
  double max_linear_velocity_m_s{0.15};
  double max_angular_velocity_rad_s{0.80};

  // Rule 4: Battery voltage thresholds (3S LiPo)
  bool enable_battery_protection{true};
  double warning_battery_voltage_v{10.5};          // 3.5 V/cell -> STATE_DEGRADED (50% speed)
  double critical_battery_voltage_v{9.9};          // 3.3 V/cell -> STATE_FAILSAFE (crouch)
  double battery_hysteresis_v{0.4};
  double degraded_speed_scale{0.50};

  // Rule 5: Kinect V1 tilt motor stationary interlock
  bool enable_kinect_tilt_interlock{true};
};

struct SafetyContext
{
  double now_s{0.0};
  double dt_s{0.002};
  bool has_received_intent{false};
  antdroid_interfaces::msg::MotionIntent latest_intent{};
  double latest_intent_stamp_s{0.0};
  antdroid_locomotion::Vec3d imu_rpy_rad{0.0, 0.0, 0.0};
  double battery_voltage_v{11.1};
  bool is_gait_stationary{true};
  bool last_step_amplitude_clamped{false};
  bool last_step_all_ik_reachable{true};
  bool kinect_tilt_requested{false};
  double requested_kinect_tilt_rad{0.0};
};

struct SafetyDecision
{
  uint8_t edge_state{antdroid_interfaces::msg::EdgeTelemetry::STATE_DEGRADED};
  antdroid_locomotion::MotionCommand safe_motion_command{};
  double speed_scale{1.0};
  bool freeze_balance_integral{false};
  bool kinect_tilt_allowed{true};
  double approved_kinect_tilt_rad{0.0};
  std::vector<antdroid_interfaces::msg::SymbolicVeto> new_vetoes{};
};

class EdgeSafetySupervisor
{
public:
  explicit EdgeSafetySupervisor(
    const SafetySupervisorConfig & cfg = SafetySupervisorConfig{},
    const antdroid_locomotion::HexapodConfig & hexapod_cfg = antdroid_locomotion::HexapodConfig{});

  void setConfig(const SafetySupervisorConfig & cfg) noexcept;
  const SafetySupervisorConfig & config() const noexcept;

  void reset() noexcept;

  // Evaluates all 5 symbolic survival rules at 500 Hz and returns the safe command + audit vetoes.
  SafetyDecision evaluate(const SafetyContext & ctx);

  bool isTiltLatched() const noexcept;
  bool isCriticalBatteryLatched() const noexcept;
  bool isWarningBatteryLatched() const noexcept;
  std::size_t totalVetoCount() const noexcept;

private:
  SafetySupervisorConfig cfg_;
  antdroid_locomotion::HexapodConfig hexapod_cfg_;

  // Internal rule latch & edge-detection states
  std::size_t consecutive_tilt_violation_ticks_{0};
  double tilt_stable_recovery_time_s_{0.0};
  bool tilt_latched_{false};
  double tilt_latch_timestamp_s_{0.0};

  bool critical_battery_latched_{false};
  bool warning_battery_latched_{false};

  // Edge triggers so SymbolicVeto is emitted once per fault transition rather than every 2 ms
  bool prev_timeout_veto_active_{false};
  bool prev_tilt_veto_active_{false};
  bool prev_kinematic_veto_active_{false};
  bool prev_battery_warn_active_{false};
  bool prev_battery_crit_active_{false};
  bool prev_kinect_veto_active_{false};

  double last_approved_kinect_tilt_rad_{0.0};
  std::size_t total_veto_count_{0};

  static antdroid_interfaces::msg::SymbolicVeto makeVetoMsg(
    double now_s,
    uint32_t sequence_id,
    const std::string & rule_id,
    const std::string & predicate,
    const std::string & explanation,
    uint8_t severity);
};

}  // namespace antdroid_edge

#endif  // ANTDROID_EDGE__EDGE_SAFETY_SUPERVISOR_HPP_
