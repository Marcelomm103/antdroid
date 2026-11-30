#include "antdroid_edge/edge_safety_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace antdroid_edge
{

EdgeSafetySupervisor::EdgeSafetySupervisor(
  const SafetySupervisorConfig & cfg,
  const antdroid_locomotion::HexapodConfig & hexapod_cfg)
: cfg_(cfg),
  hexapod_cfg_(hexapod_cfg)
{
}

void EdgeSafetySupervisor::setConfig(const SafetySupervisorConfig & cfg) noexcept
{
  cfg_ = cfg;
}

const SafetySupervisorConfig & EdgeSafetySupervisor::config() const noexcept
{
  return cfg_;
}

void EdgeSafetySupervisor::reset() noexcept
{
  consecutive_tilt_violation_ticks_ = 0;
  tilt_stable_recovery_time_s_ = 0.0;
  tilt_latched_ = false;
  tilt_latch_timestamp_s_ = 0.0;
  critical_battery_latched_ = false;
  warning_battery_latched_ = false;

  prev_timeout_veto_active_ = false;
  prev_tilt_veto_active_ = false;
  prev_kinematic_veto_active_ = false;
  prev_battery_warn_active_ = false;
  prev_battery_crit_active_ = false;
  prev_kinect_veto_active_ = false;
}

antdroid_interfaces::msg::SymbolicVeto EdgeSafetySupervisor::makeVetoMsg(
  double now_s,
  uint32_t sequence_id,
  const std::string & rule_id,
  const std::string & predicate,
  const std::string & explanation,
  uint8_t severity)
{
  antdroid_interfaces::msg::SymbolicVeto msg{};
  const int64_t total_ns = static_cast<int64_t>(std::llround(now_s * 1e9));
  msg.header.stamp.sec = static_cast<int32_t>(total_ns / 1000000000LL);
  msg.header.stamp.nanosec = static_cast<uint32_t>(total_ns % 1000000000LL);
  msg.header.frame_id = "base_link";
  msg.intent_sequence_id = sequence_id;
  msg.rule_id = rule_id;
  msg.predicate = predicate;
  msg.explanation = explanation;
  msg.severity = severity;
  return msg;
}

SafetyDecision EdgeSafetySupervisor::evaluate(const SafetyContext & ctx)
{
  SafetyDecision decision{};
  const auto active_stance = hexapod_cfg_.getActiveStance();
  const uint32_t seq_id = ctx.has_received_intent ? ctx.latest_intent.sequence_id : 0U;

  // ==========================================================================
  // Rule 2: Critical Tilt Reflex (edge.critical_tilt)
  // |roll| > 30 deg OR |pitch| > 30 deg for >= critical_tilt_debounce_ticks (10 ms)
  // ==========================================================================
  const double abs_roll = std::abs(ctx.imu_rpy_rad.x);
  const double abs_pitch = std::abs(ctx.imu_rpy_rad.y);
  const bool tilt_exceeded =
    (abs_roll > cfg_.critical_tilt_rad) || (abs_pitch > cfg_.critical_tilt_rad);

  if (tilt_exceeded) {
    ++consecutive_tilt_violation_ticks_;
    tilt_stable_recovery_time_s_ = 0.0;
    if (consecutive_tilt_violation_ticks_ >= cfg_.critical_tilt_debounce_ticks && !tilt_latched_) {
      tilt_latched_ = true;
      tilt_latch_timestamp_s_ = ctx.now_s;
    }
  } else {
    consecutive_tilt_violation_ticks_ = 0;
    if (tilt_latched_) {
      if (abs_roll < cfg_.tilt_recovery_threshold_rad &&
          abs_pitch < cfg_.tilt_recovery_threshold_rad)
      {
        tilt_stable_recovery_time_s_ += std::max(0.0, ctx.dt_s);
        const bool fresh_post_fault_intent =
          ctx.has_received_intent && (ctx.latest_intent_stamp_s > tilt_latch_timestamp_s_);
        if (tilt_stable_recovery_time_s_ >= cfg_.tilt_recovery_hold_time_s &&
            fresh_post_fault_intent)
        {
          tilt_latched_ = false;
          tilt_stable_recovery_time_s_ = 0.0;
        }
      } else {
        tilt_stable_recovery_time_s_ = 0.0;
      }
    }
  }

  if (tilt_latched_ && !prev_tilt_veto_active_) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1)
        << "Critical body tilt detected (roll="
        << antdroid_locomotion::radToDeg(ctx.imu_rpy_rad.x) << " deg, pitch="
        << antdroid_locomotion::radToDeg(ctx.imu_rpy_rad.y)
        << " deg > 30.0 deg limit). Aborting gait and lowering CoM to crouch.";
    decision.new_vetoes.push_back(makeVetoMsg(
      ctx.now_s,
      seq_id,
      "edge.critical_tilt",
      "abs(imu_roll_deg) > 30.0 OR abs(imu_pitch_deg) > 30.0",
      oss.str(),
      antdroid_interfaces::msg::SymbolicVeto::SEVERITY_HARD_VETO));
    ++total_veto_count_;
  }
  prev_tilt_veto_active_ = tilt_latched_;

  // ==========================================================================
  // Rule 4: Battery Undervoltage Protection (edge.battery_undervoltage)
  // ==========================================================================
  if (cfg_.enable_battery_protection) {
    if (ctx.battery_voltage_v < cfg_.critical_battery_voltage_v) {
      critical_battery_latched_ = true;
    } else if (critical_battery_latched_ &&
               ctx.battery_voltage_v >= cfg_.critical_battery_voltage_v + cfg_.battery_hysteresis_v)
    {
      critical_battery_latched_ = false;
    }

    if (ctx.battery_voltage_v < cfg_.warning_battery_voltage_v) {
      warning_battery_latched_ = true;
    } else if (warning_battery_latched_ &&
               ctx.battery_voltage_v >= cfg_.warning_battery_voltage_v + cfg_.battery_hysteresis_v)
    {
      warning_battery_latched_ = false;
    }

    if (critical_battery_latched_ && !prev_battery_crit_active_) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "Critical battery voltage (" << ctx.battery_voltage_v
          << " V < " << cfg_.critical_battery_voltage_v
          << " V). Entering FAILSAFE crouch.";
      decision.new_vetoes.push_back(makeVetoMsg(
        ctx.now_s,
        seq_id,
        "edge.battery_undervoltage",
        "battery_voltage_v < critical_threshold_v",
        oss.str(),
        antdroid_interfaces::msg::SymbolicVeto::SEVERITY_HARD_VETO));
      ++total_veto_count_;
    } else if (!critical_battery_latched_ && warning_battery_latched_ && !prev_battery_warn_active_) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "Low battery warning (" << ctx.battery_voltage_v
          << " V < " << cfg_.warning_battery_voltage_v
          << " V). Limiting speed to " << (cfg_.degraded_speed_scale * 100.0) << "%.";
      decision.new_vetoes.push_back(makeVetoMsg(
        ctx.now_s,
        seq_id,
        "edge.battery_undervoltage",
        "battery_voltage_v < warning_threshold_v",
        oss.str(),
        antdroid_interfaces::msg::SymbolicVeto::SEVERITY_WARN));
      ++total_veto_count_;
    }
    prev_battery_crit_active_ = critical_battery_latched_;
    prev_battery_warn_active_ = warning_battery_latched_;
  }

  // ==========================================================================
  // Rule 1: Network Watchdog / Intent Timeout (edge.intent_timeout)
  // ==========================================================================
  bool timeout_active = false;
  if (ctx.has_received_intent) {
    const double valid_for_s = (ctx.latest_intent.valid_for > 0.0f)
      ? static_cast<double>(ctx.latest_intent.valid_for)
      : cfg_.default_valid_for_s;
    const double intent_age_s = ctx.now_s - ctx.latest_intent_stamp_s;
    timeout_active = (intent_age_s > valid_for_s + 1e-6);

    if (timeout_active && !prev_timeout_veto_active_) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(3)
          << "MotionIntent #" << seq_id << " expired (age=" << intent_age_s
          << " s > valid_for=" << valid_for_s
          << " s). Halting velocity and lowering CoM to crouch.";
      decision.new_vetoes.push_back(makeVetoMsg(
        ctx.now_s,
        seq_id,
        "edge.intent_timeout",
        "(now_s - last_intent_stamp_s) > valid_for",
        oss.str(),
        antdroid_interfaces::msg::SymbolicVeto::SEVERITY_HARD_VETO));
      ++total_veto_count_;
    }
  }
  prev_timeout_veto_active_ = timeout_active;

  // ==========================================================================
  // Synthesize EdgeState and MotionCommand
  // ==========================================================================
  const bool hard_failsafe = tilt_latched_ || critical_battery_latched_ || timeout_active;

  if (!ctx.has_received_intent && !tilt_latched_ && !critical_battery_latched_) {
    decision.edge_state = antdroid_interfaces::msg::EdgeTelemetry::STATE_DEGRADED;
    decision.safe_motion_command.vx_m_s = 0.0;
    decision.safe_motion_command.vy_m_s = 0.0;
    decision.safe_motion_command.wz_rad_s = 0.0;
    decision.safe_motion_command.body_height_m = active_stance.body_height_m;
    decision.safe_motion_command.body_pitch_rad = 0.0;
    decision.safe_motion_command.body_roll_rad = 0.0;
    decision.safe_motion_command.gait_type = antdroid_locomotion::GaitType::kTripod;
    decision.speed_scale = warning_battery_latched_ ? cfg_.degraded_speed_scale : 1.0;
    decision.freeze_balance_integral = false;
  } else if (hard_failsafe) {
    decision.edge_state = antdroid_interfaces::msg::EdgeTelemetry::STATE_FAILSAFE;
    decision.safe_motion_command.vx_m_s = 0.0;
    decision.safe_motion_command.vy_m_s = 0.0;
    decision.safe_motion_command.wz_rad_s = 0.0;
    decision.safe_motion_command.body_height_m = cfg_.failsafe_crouch_height_m;
    decision.safe_motion_command.body_pitch_rad = 0.0;
    decision.safe_motion_command.body_roll_rad = 0.0;
    decision.safe_motion_command.gait_type = antdroid_locomotion::GaitType::kTripod;
    decision.safe_motion_command.force_ground_stance = true;
    decision.speed_scale = 1.0;
    decision.freeze_balance_integral = true;
  } else {
    decision.edge_state = warning_battery_latched_
      ? antdroid_interfaces::msg::EdgeTelemetry::STATE_DEGRADED
      : antdroid_interfaces::msg::EdgeTelemetry::STATE_OK;
    decision.speed_scale = warning_battery_latched_ ? cfg_.degraded_speed_scale : 1.0;
    decision.freeze_balance_integral = false;

    double req_vx = ctx.latest_intent.velocity.linear.x;
    double req_vy = ctx.latest_intent.velocity.linear.y;
    double req_wz = ctx.latest_intent.velocity.angular.z;

    // ========================================================================
    // Rule 3: Kinematic Envelope Sanity (edge.kinematic_envelope)
    // ========================================================================
    bool velocity_clamped = false;
    const double lin_norm = std::hypot(req_vx, req_vy);
    const double max_lin = cfg_.max_linear_velocity_m_s * decision.speed_scale;
    const double max_ang = cfg_.max_angular_velocity_rad_s * decision.speed_scale;

    if (lin_norm > max_lin && lin_norm > 1e-9) {
      const double scale = max_lin / lin_norm;
      req_vx *= scale;
      req_vy *= scale;
      velocity_clamped = true;
    }
    if (std::abs(req_wz) > max_ang) {
      req_wz = std::copysign(max_ang, req_wz);
      velocity_clamped = true;
    }

    const bool kinematic_violation =
      velocity_clamped || ctx.last_step_amplitude_clamped || !ctx.last_step_all_ik_reachable;
    if (kinematic_violation && !prev_kinematic_veto_active_) {
      decision.new_vetoes.push_back(makeVetoMsg(
        ctx.now_s,
        seq_id,
        "edge.kinematic_envelope",
        "velocity_exceeds_gait_envelope OR ik_unreachable",
        "Commanded velocity or posture exceeded safe kinematic envelope; clamped to feasible boundary.",
        antdroid_interfaces::msg::SymbolicVeto::SEVERITY_WARN));
      ++total_veto_count_;
    }
    prev_kinematic_veto_active_ = kinematic_violation;

    decision.safe_motion_command.vx_m_s = req_vx;
    decision.safe_motion_command.vy_m_s = req_vy;
    decision.safe_motion_command.wz_rad_s = req_wz;
    decision.safe_motion_command.body_height_m = (ctx.latest_intent.body_height > 0.02f)
      ? static_cast<double>(ctx.latest_intent.body_height)
      : active_stance.body_height_m;
    decision.safe_motion_command.body_pitch_rad =
      static_cast<double>(ctx.latest_intent.body_pitch);
    decision.safe_motion_command.body_roll_rad =
      static_cast<double>(ctx.latest_intent.body_roll);
    decision.safe_motion_command.gait_type =
      (ctx.latest_intent.gait_type == antdroid_interfaces::msg::MotionIntent::GAIT_RIPPLE)
      ? antdroid_locomotion::GaitType::kRipple
      : antdroid_locomotion::GaitType::kTripod;
  }

  // ==========================================================================
  // Rule 5: Kinect V1 Tilt Motor Stationary Interlock (edge.kinect_tilt_interlock)
  // ==========================================================================
  const double max_kinect_tilt = antdroid_locomotion::degToRad(27.0);
  const double clamped_kinect_req = std::clamp(
    ctx.requested_kinect_tilt_rad, -max_kinect_tilt, max_kinect_tilt);

  if (cfg_.enable_kinect_tilt_interlock && ctx.kinect_tilt_requested && !ctx.is_gait_stationary) {
    decision.kinect_tilt_allowed = false;
    decision.approved_kinect_tilt_rad = last_approved_kinect_tilt_rad_;
    if (!prev_kinect_veto_active_) {
      decision.new_vetoes.push_back(makeVetoMsg(
        ctx.now_s,
        seq_id,
        "edge.kinect_tilt_interlock",
        "kinect_tilt_requested AND NOT is_stationary",
        "Kinect V1 tilt motor motion blocked while hexapod is walking to prevent dynamic CoM shift.",
        antdroid_interfaces::msg::SymbolicVeto::SEVERITY_WARN));
      ++total_veto_count_;
    }
    prev_kinect_veto_active_ = true;
  } else {
    decision.kinect_tilt_allowed = true;
    if (ctx.kinect_tilt_requested) {
      last_approved_kinect_tilt_rad_ = clamped_kinect_req;
    }
    decision.approved_kinect_tilt_rad = last_approved_kinect_tilt_rad_;
    prev_kinect_veto_active_ = false;
  }

  return decision;
}

bool EdgeSafetySupervisor::isTiltLatched() const noexcept
{
  return tilt_latched_;
}

bool EdgeSafetySupervisor::isCriticalBatteryLatched() const noexcept
{
  return critical_battery_latched_;
}

bool EdgeSafetySupervisor::isWarningBatteryLatched() const noexcept
{
  return warning_battery_latched_;
}

std::size_t EdgeSafetySupervisor::totalVetoCount() const noexcept
{
  return total_veto_count_;
}

}  // namespace antdroid_edge
