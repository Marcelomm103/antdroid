#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "antdroid_locomotion/gait_generator.hpp"
#include "antdroid_locomotion/hexapod_config.hpp"

namespace antdroid_locomotion
{
namespace
{

TEST(GaitContinuityTest, Continuous500HzLoopRespectsJointLimitsAndSlewRateAcrossAllGaits)
{
  const HexapodConfig cfg{};
  GaitGenerator generator(cfg);

  const double dt_s = 1.0 / cfg.control_loop_frequency_hz;  // 0.002 s (500 Hz)
  const double max_step_rad = cfg.max_joint_velocity_rad_s * dt_s + 1e-9;

  const std::array<GaitType, 3> gaits{{
    GaitType::kTripod,
    GaitType::kRipple,
    GaitType::kWave
  }};

  for (const GaitType gait : gaits) {
    GaitStepOutput prev = generator.resetToNeutral();
    EXPECT_TRUE(prev.is_stationary);
    EXPECT_TRUE(prev.all_ik_reachable);

    MotionCommand cmd{};
    cmd.vx_m_s = 0.06;         // 6 cm/s forward
    cmd.vy_m_s = 0.02;         // 2 cm/s lateral crab
    cmd.wz_rad_s = 0.25;       // 0.25 rad/s holonomic yaw turn
    cmd.body_height_m = 0.110;
    cmd.body_pitch_rad = degToRad(3.0);
    cmd.body_roll_rad = degToRad(-2.0);
    cmd.gait_type = gait;

    const BalanceCompensation imu_comp{degToRad(1.5), degToRad(-1.0)};

    // Simulate 3 seconds (1500 ticks @ 500 Hz)
    for (int tick = 0; tick < 1500; ++tick) {
      const GaitStepOutput cur = generator.step(cmd, dt_s, imu_comp);
      EXPECT_FALSE(cur.is_stationary);
      EXPECT_TRUE(cur.all_ik_reachable);

      for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
        const double q_coxa = cur.joint_positions_rad[3U * leg + 0U];
        const double q_femur = cur.joint_positions_rad[3U * leg + 1U];
        const double q_tibia = cur.joint_positions_rad[3U * leg + 2U];

        EXPECT_TRUE(cfg.coxa_limits.contains(q_coxa)) << "Coxa limit violated on leg " << leg;
        EXPECT_TRUE(cfg.femur_limits.contains(q_femur)) << "Femur limit violated on leg " << leg;
        EXPECT_TRUE(cfg.tibia_limits.contains(q_tibia)) << "Tibia limit violated on leg " << leg;
      }

      for (std::size_t j = 0; j < kNumJoints; ++j) {
        const double dq = std::abs(cur.joint_positions_rad[j] - prev.joint_positions_rad[j]);
        EXPECT_LE(dq, max_step_rad) << "Slew rate exceeded on joint " << j;
      }

      prev = cur;
    }
  }
}

TEST(GaitContinuityTest, SettlesSmoothlyToStationaryStateWhenVelocityStops)
{
  const HexapodConfig cfg{};
  GaitGenerator generator(cfg);
  const double dt_s = 0.002;

  MotionCommand walk_cmd{};
  walk_cmd.vx_m_s = 0.05;
  walk_cmd.gait_type = GaitType::kTripod;

  // Walk for 0.3 s (mid-cycle)
  for (int i = 0; i < 150; ++i) {
    (void)generator.step(walk_cmd, dt_s);
  }
  EXPECT_FALSE(generator.isStationary());

  // Command zero velocity; generator must finish the current cycle and settle to stationary
  MotionCommand stop_cmd{};
  stop_cmd.vx_m_s = 0.0;
  stop_cmd.vy_m_s = 0.0;
  stop_cmd.wz_rad_s = 0.0;

  bool reached_stationary = false;
  for (int i = 0; i < 600; ++i) {
    const GaitStepOutput out = generator.step(stop_cmd, dt_s);
    if (out.is_stationary) {
      reached_stationary = true;
      for (bool stance : out.leg_in_stance) {
        EXPECT_TRUE(stance);
      }
      break;
    }
  }
  EXPECT_TRUE(reached_stationary);
}

TEST(GaitContinuityTest, ClampsExcessiveVelocityCommandsToAntiCollisionEnvelope)
{
  const HexapodConfig cfg{};
  GaitGenerator generator(cfg);

  MotionCommand excessive_cmd{};
  excessive_cmd.vx_m_s = 2.0;  // Unrealistically fast 2 m/s
  excessive_cmd.gait_type = GaitType::kTripod;

  const GaitStepOutput out = generator.step(excessive_cmd, 0.002);
  EXPECT_TRUE(out.step_amplitude_clamped);
  EXPECT_TRUE(out.all_ik_reachable);
}

TEST(GaitContinuityTest, ExecutionTimeFitsWellUnder50MicrosecondsBudget)
{
  const HexapodConfig cfg{};
  GaitGenerator generator(cfg);

  MotionCommand cmd{};
  cmd.vx_m_s = 0.05;
  cmd.vy_m_s = -0.02;
  cmd.wz_rad_s = 0.2;
  cmd.gait_type = GaitType::kRipple;

  constexpr int kIterations = 5000;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < kIterations; ++i) {
    const auto out = generator.step(cmd, 0.002);
    ASSERT_TRUE(out.all_ik_reachable);
  }
  const auto end = std::chrono::steady_clock::now();

  const double total_us =
    std::chrono::duration<double, std::micro>(end - start).count();
  const double avg_us_per_step = total_us / static_cast<double>(kIterations);

  // Target budget for 500 Hz loop is < 50 us per step (2.5% of 2000 us period)
  EXPECT_LT(avg_us_per_step, 50.0)
    << "Average step latency too high: " << avg_us_per_step << " us";
}

}  // namespace
}  // namespace antdroid_locomotion
