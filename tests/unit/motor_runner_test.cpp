#include "services/motor/motor_runner.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <deque>
#include <thread>
#include <vector>

#include "services/main/config.h"
#include "services/motor/motor_service.h"

namespace {

class RecordingWaveBackend final : public WaveFrameBackend {
 public:
  struct Frame {
    unsigned left_pulses;
    unsigned right_pulses;
    bool synchronous;
  };

  int queueFrame(unsigned left_pulses, unsigned right_pulses, bool synchronous) override {
    if (fail_next) {
      fail_next = false;
      return -1;
    }
    frames.push_back({left_pulses, right_pulses, synchronous});
    return next_id++;
  }

  void deleteFrame(int) override {
    ++deleted_frames;
  }

  void stop() override {
    ++stop_calls;
  }

  std::vector<Frame> frames;
  bool fail_next{false};
  int deleted_frames{0};
  int stop_calls{0};

 private:
  int next_id{1};
};

double rmsDifference(const std::vector<double>& lhs, const std::vector<double>& rhs,
                     size_t first_sample) {
  double squared_sum = 0.0;
  for (size_t index = first_sample; index < lhs.size(); ++index) {
    const double error = lhs[index] - rhs[index];
    squared_sum += error * error;
  }
  return std::sqrt(squared_sum / static_cast<double>(lhs.size() - first_sample));
}

}  // namespace

class MotorRunnerTest : public ::testing::Test {
 protected:
  void SetUp() override {
    pigpio_stub_reset();
  }
  // Helper to pump the loop
  void RunFor(MotorRunner& runner, double spsL, double spsR, std::chrono::milliseconds duration) {
    auto start = std::chrono::steady_clock::now();
    auto end = start + duration;
    while (std::chrono::steady_clock::now() < end) {
      const auto now_us = static_cast<uint64_t>(
          std::chrono::duration_cast<std::chrono::microseconds>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count());
      runner.setTargets(spsL, spsR, now_us);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));  // Pump at ~500Hz
    }
  }

  void RunDeterministic(MotorRunner& runner, double spsL, double spsR, uint64_t& now_us,
                        int ticks, uint64_t dt_us = 2500) {
    for (int i = 0; i < ticks; ++i) {
      now_us += dt_us;
      runner.setTargets(spsL, spsR, now_us);
    }
  }
};

TEST_F(MotorRunnerTest, StepTrackingForwardConstantRate) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 1000.0);

  // Run at 100 sps for 100ms
  RunFor(runner, 100.0, 100.0, std::chrono::milliseconds(100));

  // Expected: ~10 steps (100 sps * 0.1s)
  // Tolerance increased due to S-D jitter and sleep timing
  int64_t leftSteps = runner.getLeftSteps();
  int64_t rightSteps = runner.getRightSteps();

  EXPECT_NEAR(static_cast<double>(leftSteps), 10.0, 3.0) << "Left steps should be ~10";
  EXPECT_NEAR(static_cast<double>(rightSteps), 10.0, 3.0) << "Right steps should be ~10";
}

TEST_F(MotorRunnerTest, StepTrackingReverseDirection) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 1000.0);

  RunFor(runner, -100.0, -100.0, std::chrono::milliseconds(100));

  int64_t leftSteps = runner.getLeftSteps();
  int64_t rightSteps = runner.getRightSteps();

  EXPECT_NEAR(static_cast<double>(leftSteps), -10.0, 3.0) << "Left steps should be ~-10";
  EXPECT_NEAR(static_cast<double>(rightSteps), -10.0, 3.0) << "Right steps should be ~-10";
}

TEST_F(MotorRunnerTest, InvertedMotorWritesPhysicalDirectionForBothCommandPolarities) {
  constexpr int kLeftDirPin = 13;
  constexpr int kRightDirPin = 14;
  Stepper left(1, Stepper::Pins{5, 6, kLeftDirPin});
  Stepper right(1, Stepper::Pins{7, 8, kRightDirPin}, true);
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  // Logical forward uses opposite physical DIR levels for the mirrored motors.
  EXPECT_TRUE(left.dirForward());
  EXPECT_TRUE(right.dirForward());
  EXPECT_EQ(pigpio_stub_get_gpio_level(kLeftDirPin), 1);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kRightDirPin), 0);

  // A first opposite request brakes/qualifies at zero; it must not change DIR
  // until the second fresh opposite sample.
  runner.setTargets(-500.0, -500.0, 1000);
  EXPECT_TRUE(left.dirForward());
  EXPECT_TRUE(right.dirForward());
  EXPECT_EQ(pigpio_stub_get_gpio_level(kLeftDirPin), 1);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kRightDirPin), 0);

  runner.setTargets(-500.0, -500.0, 2000);
  EXPECT_FALSE(left.dirForward());
  EXPECT_FALSE(right.dirForward());
  EXPECT_EQ(pigpio_stub_get_gpio_level(kLeftDirPin), 0);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kRightDirPin), 1);

  runner.setTargets(500.0, 500.0, 3000);
  runner.setTargets(500.0, 500.0, 4000);
  runner.setTargets(500.0, 500.0, 5000);
  EXPECT_TRUE(left.dirForward());
  EXPECT_TRUE(right.dirForward());
  EXPECT_EQ(pigpio_stub_get_gpio_level(kLeftDirPin), 1);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kRightDirPin), 0);
}

TEST_F(MotorRunnerTest, HardwareConfigMapsRobotForwardToCalibratedDirLevels) {
  constexpr int kLeftDirPin = 13;
  constexpr int kRightDirPin = 24;
  Stepper left(1, Stepper::Pins{12, 19, kLeftDirPin}, Config::invert_left);
  Stepper right(1, Stepper::Pins{4, 18, kRightDirPin}, Config::invert_right);
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(500.0, 500.0, 1000);
  runner.setTargets(500.0, 500.0, 2000);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kLeftDirPin), 0);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kRightDirPin), 1);

  runner.setTargets(-500.0, -500.0, 2000);
  runner.setTargets(-500.0, -500.0, 3000);
  runner.setTargets(-500.0, -500.0, 4000);
  runner.setTargets(-500.0, -500.0, 5000);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kLeftDirPin), 1);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kRightDirPin), 0);
}

TEST_F(MotorRunnerTest, StepTrackingDifferentialSteering) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 1000.0);

  RunFor(runner, 100.0, -100.0, std::chrono::milliseconds(100));

  int64_t leftSteps = runner.getLeftSteps();
  int64_t rightSteps = runner.getRightSteps();

  EXPECT_NEAR(static_cast<double>(leftSteps), 10.0, 3.0) << "Left steps should be ~10";
  EXPECT_NEAR(static_cast<double>(rightSteps), -10.0, 3.0) << "Right steps should be ~-10";
}

TEST_F(MotorRunnerTest, StepTrackingAccumulation) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 1000.0);

  // The completed-pulse count includes the configured slew and queued-frame latency.
  RunFor(runner, 1000.0, 1000.0, std::chrono::milliseconds(50));

  // It must report completed frames, not the ideal 50 requested steps.
  int64_t leftSteps = runner.getLeftSteps();
  int64_t rightSteps = runner.getRightSteps();

  EXPECT_GT(leftSteps, 20);
  EXPECT_LT(leftSteps, 50);
  EXPECT_EQ(rightSteps, leftSteps);
}

TEST_F(MotorRunnerTest, StepTrackingZeroRate) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 1000.0);

  RunFor(runner, 0.0, 0.0, std::chrono::milliseconds(100));

  int64_t leftSteps = runner.getLeftSteps();
  int64_t rightSteps = runner.getRightSteps();

  EXPECT_NEAR(static_cast<double>(leftSteps), 0.0, 1.0) << "Left steps should be 0";
  EXPECT_NEAR(static_cast<double>(rightSteps), 0.0, 1.0) << "Right steps should be 0";
}

TEST_F(MotorRunnerTest, VelocityEstimation) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 1000.0);

  // Init state (first call returns 0 and sets baseline)
  runner.getActualSpeedSps();

  // Move forward 1000 sps for 500ms
  // Note: RunFor pumps at ~500Hz (2ms sleep), so plenty of updates.
  RunFor(runner, 400.0, 400.0, std::chrono::milliseconds(50));

  double v = runner.getActualSpeedSps();
  // Allow loose tolerance due to simulation timing jitter
  EXPECT_NEAR(v, 400.0, 150.0) << "Velocity should be approx 1000 sps";

  // Differential (spin)
  RunFor(runner, 400.0, -400.0, std::chrono::milliseconds(80));
  v = runner.getActualSpeedSps();
  EXPECT_NEAR(v, 0.0, 25.0) << "Average velocity should be 0 after the pulse window flushes";
}

TEST_F(MotorRunnerTest, VelocityEstimationResolvesBelowOnePulsePerFrame) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 400.0, 50000.0);

  runner.getActualSpeedSps();
  RunFor(runner, 100.0, 100.0, std::chrono::milliseconds(100));

  const double v = runner.getActualSpeedSps();
  EXPECT_NEAR(v, 100.0, 35.0) << "Estimated velocity should average below one wave-frame pulse";
}

TEST_F(MotorRunnerTest, VelocityEstimationUsesActualStepDeltaOverWindow) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 400.0, 500000.0);

  uint64_t now_us = 1000;
  RunDeterministic(runner, 400.0, 400.0, now_us, 60);

  const auto feedback = runner.getFeedbackSample();
  EXPECT_NEAR(feedback.update_dt_ms, 2.5, 1e-9);
  EXPECT_NEAR(feedback.measured_avg_sps, 400.0, 20.0);
  EXPECT_NEAR(static_cast<double>(feedback.left_actual_steps), 59.0, 1.0);
  EXPECT_NEAR(static_cast<double>(feedback.right_actual_steps), 59.0, 1.0);
}

TEST_F(MotorRunnerTest, VelocityEstimationAveragesSubFrameSigmaDeltaSteps) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 400.0, 500000.0);

  uint64_t now_us = 1000;
  RunDeterministic(runner, 125.0, 125.0, now_us, 100);

  const auto feedback = runner.getFeedbackSample();
  EXPECT_NEAR(feedback.measured_avg_sps, 125.0, 25.0);
  EXPECT_NEAR(static_cast<double>(feedback.left_actual_steps), 31.0, 2.0);
  EXPECT_NEAR(static_cast<double>(feedback.right_actual_steps), 31.0, 2.0);
}

TEST_F(MotorRunnerTest, StepDerivedFeedbackReportsAccurateWindowAverage) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 400.0, 50000.0);

  RunFor(runner, 125.0, 125.0, std::chrono::milliseconds(60));

  const auto feedback = runner.getFeedbackSample();
  EXPECT_NEAR(feedback.measured_avg_sps, 125.0, 35.0);
}

TEST_F(MotorRunnerTest, CountsOnlyCompletedFrames) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(1000.0, 1000.0, 1000);
  EXPECT_EQ(runner.getActualLeftSteps(), 0);
  ASSERT_EQ(backend.frames.size(), 2U);
  EXPECT_EQ(backend.frames[0].left_pulses, 2U);
  EXPECT_FALSE(backend.frames[0].synchronous);
  EXPECT_TRUE(backend.frames[1].synchronous);

  runner.setTargets(1000.0, 1000.0, 3499);
  EXPECT_EQ(runner.getActualLeftSteps(), 0);
  runner.setTargets(1000.0, 1000.0, 3500);
  EXPECT_EQ(runner.getActualLeftSteps(), 2);
  EXPECT_EQ(runner.getActualRightSteps(), 2);
}

TEST_F(MotorRunnerTest, PhysicalPulsePositionAdvancesInsideFrameButFeedbackWaitsForCompletion) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(1000.0, 1000.0, 1000);
  EXPECT_EQ(runner.getFeedbackSample().left_actual_steps, 0);
  EXPECT_DOUBLE_EQ(runner.getScheduledStepPosition(1001).left_steps, 0.0);
  EXPECT_DOUBLE_EQ(runner.getScheduledStepPosition(2250).left_steps, 1.0);
  EXPECT_EQ(runner.getFeedbackSample().left_actual_steps, 0);
  EXPECT_DOUBLE_EQ(runner.getScheduledStepPosition(3400).left_steps, 2.0);

  runner.setTargets(1000.0, 1000.0, 3500);
  EXPECT_EQ(runner.getFeedbackSample().left_actual_steps, 2);
}

TEST_F(MotorRunnerTest, FractionalPhaseProducesCorrectLowRatePulseCount) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  uint64_t now_us = 1000;
  RunDeterministic(runner, 125.0, 125.0, now_us, 405);

  const auto feedback = runner.getFeedbackSample();
  EXPECT_NEAR(static_cast<double>(feedback.left_actual_steps), 125.0, 2.0);
  EXPECT_NEAR(feedback.measured_avg_sps, 125.0, 25.0);
  ASSERT_GT(backend.frames.size(), 100U);
  for (const auto& frame : backend.frames) {
    EXPECT_LE(frame.left_pulses, 1U);
    EXPECT_LE(frame.right_pulses, 1U);
  }
}

TEST_F(MotorRunnerTest, SupportsOneAndTwelveThousandSps) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  uint64_t now_us = 1000;
  RunDeterministic(runner, 1.0, 1.0, now_us, 805);
  EXPECT_NEAR(static_cast<double>(runner.getActualLeftSteps()), 2.0, 1.0);

  runner.stop();
  backend.frames.clear();
  RunDeterministic(runner, 12000.0, 12000.0, now_us, 8);
  ASSERT_FALSE(backend.frames.empty());
  EXPECT_EQ(backend.frames.front().left_pulses, 30U);
  EXPECT_EQ(backend.frames.front().right_pulses, 30U);
}

TEST_F(MotorRunnerTest, ProductionSlewAllowsExactlyFiveHundredSpsPerTick) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, Config::control_hz, Config::motor_slew_sps_per_s, &backend);

  runner.setTargets(2000.0, -2000.0, 2500);
  auto feedback = runner.getFeedbackSample();
  EXPECT_DOUBLE_EQ(feedback.left_slewed_sps, 500.0);
  EXPECT_DOUBLE_EQ(feedback.right_slewed_sps, 0.0);
  EXPECT_EQ(feedback.actuator_saturation_flags,
            ActuatorSaturationLeftSlew | ActuatorSaturationRightSlew);

  runner.setTargets(2000.0, -2000.0, 5000);
  feedback = runner.getFeedbackSample();
  EXPECT_DOUBLE_EQ(feedback.left_slewed_sps, 1000.0);
  EXPECT_DOUBLE_EQ(feedback.right_slewed_sps, -500.0);

  runner.setTargets(1000.0, -1000.0, 7500);
  feedback = runner.getFeedbackSample();
  EXPECT_DOUBLE_EQ(feedback.left_slewed_sps, 1000.0);
  EXPECT_DOUBLE_EQ(feedback.right_slewed_sps, -1000.0);
  EXPECT_EQ(feedback.actuator_saturation_flags, ActuatorSaturationNone);
}

TEST_F(MotorRunnerTest, ProductionBurstSpendsOnlyBoundedHighDemandSameDirectionCredit) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, Config::control_hz,
                     Config::motor_slew_sps_per_s, &backend);

  // 250 SPS of credit supplies one 750-SPS tick.
  runner.setTargets(48000.0, 48000.0, 2500);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 750.0);
  runner.setTargets(48000.0, 48000.0, 5000);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 1250.0);
  runner.setTargets(48000.0, 48000.0, 7500);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 1750.0);

  // A request below the high-demand threshold retains the ordinary envelope.
  runner.stop();
  runner.setTargets(30000.0, 30000.0, 10000);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 500.0);
}

TEST_F(MotorRunnerTest, ProductionBurstDoesNotAccelerateAReversal) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, Config::control_hz,
                     Config::motor_slew_sps_per_s, &backend);

  runner.setTargets(48000.0, 48000.0, 2500);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 750.0);
  runner.setTargets(-48000.0, -48000.0, 5000);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 250.0);
  runner.setTargets(-48000.0, -48000.0, 7500);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 0.0);
  runner.setTargets(-48000.0, -48000.0, 10000);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 0.0);
  runner.setTargets(-48000.0, -48000.0, 12500);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, -500.0);
  runner.setTargets(-48000.0, -48000.0, 15000);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, -1000.0);
}

TEST_F(MotorRunnerTest, ProductionEnvelopeTapersGrowthAndRetainsHighFieldBraking) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, Config::control_hz,
                     Config::motor_slew_sps_per_s, &backend);

  uint64_t timestamp_us = 0;
  while (runner.getFeedbackSample().left_slewed_sps <=
         Config::motor_slew_taper_start_sps) {
    timestamp_us += 2500;
    runner.setTargets(48000.0, 48000.0, timestamp_us);
  }
  const double above_taper = runner.getFeedbackSample().left_slewed_sps;
  timestamp_us += 2500;
  runner.setTargets(48000.0, 48000.0, timestamp_us);
  const double tapered_growth =
      runner.getFeedbackSample().left_slewed_sps - above_taper;
  EXPECT_GT(tapered_growth, 0.0);
  EXPECT_LT(tapered_growth,
            Config::motor_slew_sps_per_s / Config::control_hz);

  const double before_braking = runner.getFeedbackSample().left_slewed_sps;
  timestamp_us += 2500;
  const double reduced_target = 0.5 * Config::motor_slew_taper_start_sps;
  runner.setTargets(reduced_target, reduced_target, timestamp_us);
  EXPECT_NEAR(before_braking - runner.getFeedbackSample().left_slewed_sps,
              Config::motor_high_field_braking_slew_sps_per_s /
                  Config::control_hz,
              1e-9);
}

TEST_F(MotorRunnerTest, NewTargetIsQueuedForTheNextTwoPointFiveMillisecondFrame) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(1000.0, 1000.0, 1000);
  ASSERT_EQ(backend.frames.size(), 2U);
  runner.setTargets(2000.0, 2000.0, 3500);

  ASSERT_EQ(backend.frames.size(), 3U);
  EXPECT_EQ(backend.frames.back().left_pulses, 5U);
  EXPECT_EQ(backend.frames.back().right_pulses, 5U);
  EXPECT_TRUE(backend.frames.back().synchronous);
  EXPECT_FALSE(runner.getFeedbackSample().actuator_fault);
}

TEST_F(MotorRunnerTest, NineHertzThreeThousandSpsTracksWithoutSteadySlewLimiting) {
  constexpr double kFrequencyHz = 9.0;
  constexpr double kOffsetSps = 5000.0;
  constexpr double kAmplitudeSps = 3000.0;
  constexpr double kDtS = 1.0 / 400.0;
  constexpr int kTicks = 1600;
  constexpr size_t kFirstMeasuredSample = 400;

  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, Config::control_hz, Config::motor_slew_sps_per_s, &backend);
  std::vector<double> requested;
  std::vector<double> slewed;
  requested.reserve(kTicks);
  slewed.reserve(kTicks);
  size_t steady_slew_ticks = 0;

  for (int tick = 0; tick < kTicks; ++tick) {
    const double time_s = static_cast<double>(tick + 1) * kDtS;
    const double target = kOffsetSps + kAmplitudeSps *
        std::sin(2.0 * M_PI * kFrequencyHz * time_s);
    runner.setTargets(target, target, static_cast<uint64_t>((tick + 1) * 2500));
    const auto feedback = runner.getFeedbackSample();
    requested.push_back(target);
    slewed.push_back(feedback.left_slewed_sps);
    if (static_cast<size_t>(tick) >= kFirstMeasuredSample &&
        feedback.actuator_saturation_flags != ActuatorSaturationNone) {
      ++steady_slew_ticks;
    }
  }

  EXPECT_EQ(steady_slew_ticks, 0U);
  EXPECT_NEAR(rmsDifference(requested, slewed, kFirstMeasuredSample), 0.0, 1e-9);
  EXPECT_FALSE(runner.getFeedbackSample().actuator_fault);
  EXPECT_GE(backend.frames.size(), static_cast<size_t>(kTicks));
}

TEST_F(MotorRunnerTest, DelayedUpdateCannotCrossZeroInOneSlewStep) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, Config::motor_slew_sps_per_s, &backend);

  runner.setTargets(5000.0, 5000.0, 2500);
  runner.setTargets(-5000.0, -5000.0, 22500);

  const auto feedback = runner.getFeedbackSample();
  EXPECT_DOUBLE_EQ(feedback.left_slewed_sps, 0.0);
  EXPECT_DOUBLE_EQ(feedback.right_slewed_sps, 0.0);
  EXPECT_TRUE(left.dirForward());
  EXPECT_TRUE(right.dirForward());
}

TEST_F(MotorRunnerTest, ZeroHoldKeepsStepperEnergizedWithoutDirectionChatter) {
  constexpr int kLeftEnablePin = 5;
  constexpr int kRightEnablePin = 7;
  Stepper left(1, Stepper::Pins{kLeftEnablePin, 6, 13});
  Stepper right(1, Stepper::Pins{kRightEnablePin, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(500.0, 500.0, 1000);
  runner.setTargets(-100.0, -100.0, 2000);
  runner.setTargets(-100.0, -100.0, 3000);
  runner.setTargets(100.0, 100.0, 4000);
  runner.setTargets(-100.0, -100.0, 5000);
  runner.setTargets(100.0, 100.0, 6000);

  EXPECT_EQ(backend.stop_calls, 0);
  EXPECT_TRUE(left.dirForward());
  EXPECT_TRUE(right.dirForward());
  EXPECT_EQ(pigpio_stub_get_gpio_level(kLeftEnablePin), 1);
  EXPECT_EQ(pigpio_stub_get_gpio_level(kRightEnablePin), 1);
}

TEST_F(MotorRunnerTest, PersistentLowRateOppositeRequestEventuallyReverses) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(-100.0, -100.0, 1000);
  runner.setTargets(-100.0, -100.0, 2000);
  runner.setTargets(-100.0, -100.0, 3000);
  EXPECT_TRUE(left.dirForward());
  runner.setTargets(-100.0, -100.0, 4000);

  EXPECT_FALSE(left.dirForward());
  EXPECT_FALSE(right.dirForward());
  EXPECT_EQ(backend.stop_calls, 1);
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, -100.0);
}

TEST_F(MotorRunnerTest, CancellingPendingReversalPreservesDirection) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(500.0, 500.0, 1000);
  runner.setTargets(-2000.0, -2000.0, 2000);
  runner.setTargets(-2000.0, -2000.0, 3000);
  runner.setTargets(500.0, 500.0, 4000);

  EXPECT_EQ(backend.stop_calls, 0);
  EXPECT_TRUE(left.dirForward());
  EXPECT_TRUE(right.dirForward());
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 500.0);
}

TEST_F(MotorRunnerTest, LeftAndRightDirectionsChangeIndependently) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(1000.0, 1000.0, 1000);
  runner.setTargets(-1000.0, 1000.0, 2000);
  runner.setTargets(-1000.0, 1000.0, 3000);
  runner.setTargets(-1000.0, 1000.0, 4000);

  EXPECT_FALSE(left.dirForward());
  EXPECT_TRUE(right.dirForward());
  const auto events = runner.getScheduledStepEvents(4000, 6500);
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(events[0].left_step_delta, -1);
  EXPECT_EQ(events[0].right_step_delta, 1);
  EXPECT_EQ(events[1].left_step_delta, -1);
  EXPECT_EQ(events[1].right_step_delta, 1);
}

TEST_F(MotorRunnerTest, QueuedFrameCancellationRestoresExecutedPulsePhase) {
  const auto run_case = [](double initial_sps, bool expect_first_frame_pulse) {
    Stepper left(1, Stepper::Pins{5, 6, 13});
    Stepper right(1, Stepper::Pins{7, 8, 14});
    RecordingWaveBackend backend;
    MotorRunner runner(left, right, 400.0, 1e9, &backend);

    runner.setTargets(initial_sps, initial_sps, 0);
    runner.setTargets(-200.0, -200.0, 1000);
    runner.setTargets(-200.0, -200.0, 2000);
    runner.setTargets(-200.0, -200.0, 3000);

    const auto events = runner.getScheduledStepEvents(3000, 5500);
    if (expect_first_frame_pulse) {
      ASSERT_EQ(events.size(), 1U);
      EXPECT_EQ(events.front().timestamp_us, 4250U);
      EXPECT_EQ(events.front().left_step_delta, -1);
      EXPECT_EQ(events.front().right_step_delta, -1);
    } else {
      EXPECT_TRUE(events.empty());
    }
  };

  // The executed prefix leaves 0.30 fractional pulses; retaining the phase
  // from all queued future frames would incorrectly emit a pulse here.
  run_case(100.0, false);
  // The executed prefix leaves 0.90 fractional pulses; resetting phase would
  // incorrectly suppress the first pulse after the reversal.
  run_case(300.0, true);
}

TEST_F(MotorRunnerTest, WaveFailureLatchesActuatorFaultAndZeroFeedback) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  backend.fail_next = true;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(500.0, 500.0, 1000);
  const auto feedback = runner.getFeedbackSample();
  EXPECT_TRUE(feedback.actuator_fault);
  EXPECT_GT(backend.stop_calls, 0);
}

TEST_F(MotorRunnerTest, ReversalBrakesToZeroBeforeChangingDirection) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(500.0, 500.0, 1000);
  ASSERT_EQ(backend.frames.size(), 2U);
  runner.setTargets(-500.0, -500.0, 2000);

  EXPECT_EQ(backend.stop_calls, 0);
  EXPECT_TRUE(left.dirForward());
  EXPECT_TRUE(right.dirForward());
  EXPECT_DOUBLE_EQ(runner.getFeedbackSample().left_slewed_sps, 0.0);
  EXPECT_EQ(runner.getActualLeftSteps(), 0);

  runner.setTargets(-500.0, -500.0, 3000);
  EXPECT_EQ(backend.stop_calls, 0);
  EXPECT_TRUE(left.dirForward());

  runner.setTargets(-500.0, -500.0, 4000);
  EXPECT_EQ(backend.stop_calls, 1);
  EXPECT_FALSE(left.dirForward());
  EXPECT_FALSE(right.dirForward());

  runner.setTargets(-500.0, -500.0, 10000);
  EXPECT_LT(runner.getActualLeftSteps(), 0);
  EXPECT_LT(runner.getActualRightSteps(), 0);
}

TEST_F(MotorRunnerTest, ReversalAccountsForPulsesAlreadyEmittedInStoppedFrame) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);

  runner.setTargets(12000.0, 12000.0, 1000);
  EXPECT_DOUBLE_EQ(runner.getScheduledStepPosition(3500).left_steps, 30.0);
  runner.setTargets(-12000.0, -12000.0, 3500);

  EXPECT_EQ(runner.getActualLeftSteps(), 30);
  EXPECT_EQ(runner.getActualRightSteps(), 30);
  EXPECT_DOUBLE_EQ(runner.getScheduledStepPosition(3500).left_steps, 30.0);

  runner.setTargets(-12000.0, -12000.0, 6000);
  EXPECT_TRUE(left.dirForward());
  EXPECT_EQ(runner.getActualLeftSteps(), 60);

  runner.setTargets(-12000.0, -12000.0, 8500);
  EXPECT_FALSE(left.dirForward());
  EXPECT_FALSE(right.dirForward());
  EXPECT_EQ(runner.getActualLeftSteps(), 60);
  EXPECT_DOUBLE_EQ(runner.getScheduledStepPosition(8500).left_steps, 60.0);

  runner.setTargets(-12000.0, -12000.0, 11000);
  EXPECT_EQ(runner.getActualLeftSteps(), 30);
  EXPECT_EQ(runner.getActualRightSteps(), 30);
}

TEST_F(MotorRunnerTest, MotorServicePublishesActuatorFault) {
  struct FeedbackSink {
    std::vector<ipc::MotorFeedbackPayload> samples;
    static void dispatch(void* ctx, MsgId id, const void* payload) {
      if (id == MsgId::MotorFeedback) {
        static_cast<FeedbackSink*>(ctx)->samples.push_back(
            unpack_payload<MsgId::MotorFeedback>(payload));
      }
    }
  } sink;

  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  backend.fail_next = true;
  MotorRunner runner(left, right, 400.0, 1e9, &backend);
  ipc::MessageBus bus(&sink, FeedbackSink::dispatch);
  sil::MotorService service(bus, &runner);

  service.on_message<MsgId::PhysicsTick>(PhysicsTickPayload{0.0025, 1000});
  service.on_message<MsgId::MotorTargets>(ipc::MotorTargetsPayload{500.0, 500.0});

  ASSERT_EQ(sink.samples.size(), 1U);
  EXPECT_TRUE(sink.samples.back().actuator_fault);
}

TEST_F(MotorRunnerTest, MotorServicePublishesPostSlewCommandsAndIndependentFlags) {
  struct FeedbackSink {
    std::vector<ipc::MotorFeedbackPayload> samples;
    static void dispatch(void* ctx, MsgId id, const void* payload) {
      if (id == MsgId::MotorFeedback) {
        static_cast<FeedbackSink*>(ctx)->samples.push_back(
            unpack_payload<MsgId::MotorFeedback>(payload));
      }
    }
  } sink;

  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  RecordingWaveBackend backend;
  MotorRunner runner(left, right, Config::control_hz, Config::motor_slew_sps_per_s, &backend);
  ipc::MessageBus bus(&sink, FeedbackSink::dispatch);
  sil::MotorService service(bus, &runner);

  service.on_message<MsgId::PhysicsTick>(PhysicsTickPayload{0.0025, 2500});
  service.on_message<MsgId::MotorTargets>(ipc::MotorTargetsPayload{2000.0, 100.0});

  ASSERT_EQ(sink.samples.size(), 1U);
  EXPECT_DOUBLE_EQ(sink.samples.back().left_slewed_sps, 500.0);
  EXPECT_DOUBLE_EQ(sink.samples.back().right_slewed_sps, 100.0);
  EXPECT_EQ(sink.samples.back().actuator_saturation_flags,
            ActuatorSaturationLeftSlew);
  EXPECT_FALSE(sink.samples.back().actuator_fault);
}

TEST_F(MotorRunnerTest, FeedbackReportsUpdateTiming) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 400.0, 50000.0);

  RunFor(runner, 125.0, 125.0, std::chrono::milliseconds(60));

  const auto feedback = runner.getFeedbackSample();
  EXPECT_GT(feedback.update_dt_ms, 0.0);
  EXPECT_GE(feedback.feedback_age_ms, 0.0);
}

TEST_F(MotorRunnerTest, FeedbackSnapshotIncludesActualSteps) {
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 400.0, 50000.0);

  RunFor(runner, 4000.0, 4000.0, std::chrono::milliseconds(50));

  const auto feedback = runner.getFeedbackSample();
  EXPECT_GT(feedback.left_actual_steps, 0);
  EXPECT_GT(feedback.right_actual_steps, 0);
}

TEST_F(MotorRunnerTest, FeedbackStepsMatchDirectionWithRightMotorInversion) {
  {
    Stepper left(1, Stepper::Pins{5, 6, 13});
    Stepper right(1, Stepper::Pins{7, 8, 14}, true);
    MotorRunner runner(left, right, 400.0, 50000.0);

    RunFor(runner, 800.0, 800.0, std::chrono::milliseconds(80));
    const auto feedback = runner.getFeedbackSample();
    EXPECT_GT(feedback.left_actual_steps, 0);
    EXPECT_GT(feedback.right_actual_steps, 0);
  }

  {
    Stepper left(1, Stepper::Pins{15, 16, 17});
    Stepper right(1, Stepper::Pins{18, 19, 20}, true);
    MotorRunner runner(left, right, 400.0, 50000.0);

    RunFor(runner, -800.0, -800.0, std::chrono::milliseconds(80));
    const auto feedback = runner.getFeedbackSample();
    EXPECT_LT(feedback.left_actual_steps, 0);
    EXPECT_LT(feedback.right_actual_steps, 0);
  }
}

namespace {

constexpr unsigned kStandardPigpioUsableCbs = (53u * 4u - 10u) * 118u;  // 23836
constexpr unsigned kStandardPigpioMaxWaves = 250u;

void countPulsesAndDuration(const std::vector<gpioPulse_t>& pulses, unsigned left_pin,
                            unsigned right_pin, unsigned* out_left_edges,
                            unsigned* out_right_edges, uint32_t* out_duration_us) {
  unsigned left = 0;
  unsigned right = 0;
  uint32_t duration = 0;
  const uint32_t left_mask = 1u << left_pin;
  const uint32_t right_mask = 1u << right_pin;
  for (const auto& pulse : pulses) {
    if (pulse.gpioOn & left_mask) ++left;
    if (pulse.gpioOn & right_mask) ++right;
    duration += pulse.usDelay;
  }
  *out_left_edges = left;
  *out_right_edges = right;
  *out_duration_us = duration;
}

std::vector<gpioPulse_t> makeEqualLrPulses(unsigned n, unsigned left_pin, unsigned right_pin) {
  const uint32_t mask = (1u << left_pin) | (1u << right_pin);
  std::vector<gpioPulse_t> pulses;
  if (n == 0) {
    pulses.push_back(gpioPulse_t{0u, 0u, DualWave::kFrameUs});
    return pulses;
  }
  uint32_t cursor = 0;
  for (unsigned i = 0; i < n; ++i) {
    const double slot = (static_cast<double>(i) + 0.5) *
                        static_cast<double>(DualWave::kFrameUs) / static_cast<double>(n);
    uint32_t on_time = static_cast<uint32_t>(std::llround(slot));
    on_time = std::min(on_time, DualWave::kFrameUs - DualWave::kMinPulse - 1u);
    if (on_time > cursor) {
      pulses.push_back(gpioPulse_t{0u, 0u, on_time - cursor});
      cursor = on_time;
    }
    pulses.push_back(gpioPulse_t{mask, 0u, DualWave::kMinPulse});
    cursor += DualWave::kMinPulse;
    const uint32_t next_time = (i + 1u < n)
                                   ? std::min(static_cast<uint32_t>(std::llround(
                                                  (static_cast<double>(i) + 1.5) *
                                                  static_cast<double>(DualWave::kFrameUs) /
                                                  static_cast<double>(n))),
                                              DualWave::kFrameUs - DualWave::kMinPulse - 1u)
                                   : DualWave::kFrameUs;
    pulses.push_back(gpioPulse_t{0u, mask, next_time - cursor});
    cursor = next_time;
  }
  return pulses;
}

}  // namespace

TEST_F(MotorRunnerTest, DualWaveLegacyVariableAllocationFragmentsAndFailsAt109) {
  pigpio_stub_enable_finite_wave_pool(kStandardPigpioUsableCbs, kStandardPigpioMaxWaves);
  std::deque<int> live;

  for (unsigned n = 1; n <= 108; ++n) {
    while (live.size() >= 2u) {
      ASSERT_EQ(wave_delete(1, live.front()), 0);
      live.pop_front();
    }
    auto pulses = makeEqualLrPulses(n, 5u, 7u);
    ASSERT_EQ(wave_add_new(1), 0);
    ASSERT_GE(wave_add_generic(1, static_cast<unsigned>(pulses.size()), pulses.data()), 0);
    const int id = wave_create(1);
    ASSERT_GE(id, 0) << "Unexpected failure at n=" << n;
    live.push_back(id);
  }
  EXPECT_EQ(pigpio_stub_get_wave_stats().allocated_cbs, 23760u);

  // Retiring n=107 frees an internal hole; n=109 needs 438 more CBs -> 24198 > 23836.
  ASSERT_EQ(wave_delete(1, live.front()), 0);
  live.pop_front();
  auto pulses_109 = makeEqualLrPulses(109u, 5u, 7u);
  ASSERT_EQ(wave_add_new(1), 0);
  ASSERT_GE(wave_add_generic(1, static_cast<unsigned>(pulses_109.size()), pulses_109.data()), 0);
  EXPECT_EQ(wave_create(1), PI_TOO_MANY_CBS);

  // Contrast: steady 109 pulses/frame reuses just 2 slots totaling 876 CBs.
  const auto fragmented = pigpio_stub_get_wave_stats();
  EXPECT_EQ(fragmented.peak_cbs, 23760u);
  EXPECT_EQ(fragmented.peak_slots, 108u);
  ASSERT_EQ(wave_clear(1), 0);
  pigpio_stub_enable_finite_wave_pool(kStandardPigpioUsableCbs, kStandardPigpioMaxWaves);
  live.clear();
  for (int i = 0; i < 500; ++i) {
    while (live.size() >= 2u) {
      ASSERT_EQ(wave_delete(1, live.front()), 0);
      live.pop_front();
    }
    ASSERT_EQ(wave_add_new(1), 0);
    ASSERT_GE(wave_add_generic(1, static_cast<unsigned>(pulses_109.size()), pulses_109.data()), 0);
    const int id = wave_create(1);
    ASSERT_GE(id, 0);
    live.push_back(id);
  }
  const auto steady = pigpio_stub_get_wave_stats();
  EXPECT_EQ(steady.allocated_cbs, 876u);
  EXPECT_EQ(steady.peak_cbs, 876u);
  EXPECT_EQ(steady.peak_slots, 2u);
}

TEST_F(MotorRunnerTest, DualWaveProductionBackendReusesPaddedSlotsAcrossRampAndAsymmetric) {
  constexpr unsigned kLeftPin = 5u;
  constexpr unsigned kRightPin = 7u;
  pigpio_stub_enable_finite_wave_pool(kStandardPigpioUsableCbs, kStandardPigpioMaxWaves);
  DualWave backend(1, kLeftPin, kRightPin);

  std::deque<int> live;
  auto issue_and_check = [&](unsigned left_n, unsigned right_n, bool sync) {
    while (live.size() >= 2u) {
      backend.deleteFrame(live.front());
      live.pop_front();
    }
    const int id = backend.queueFrame(left_n, right_n, sync);
    ASSERT_GE(id, 0) << "Failed for L=" << left_n << " R=" << right_n;
    const auto pulses = pigpio_stub_get_wave_pulses(id);
    unsigned left_edges = 0;
    unsigned right_edges = 0;
    uint32_t duration_us = 0;
    countPulsesAndDuration(pulses, kLeftPin, kRightPin, &left_edges, &right_edges, &duration_us);
    EXPECT_EQ(left_edges, left_n);
    EXPECT_EQ(right_edges, right_n);
    EXPECT_EQ(duration_us, DualWave::kFrameUs);
    live.push_back(id);
  };

  // Equal-channel 0..109 and full 0..160 ramps (exceeds the legacy fragmentation point).
  for (unsigned n = 0; n <= 160u; ++n) {
    issue_and_check(n, n, !live.empty());
  }
  // Worst-case asymmetric frames at max scheduled rate (64 kSPS => 160 pulses/frame).
  issue_and_check(160u, 0u, true);
  issue_and_check(0u, 160u, true);
  issue_and_check(160u, 159u, true);
  issue_and_check(159u, 160u, true);
  for (unsigned k = 0; k <= 160u; ++k) {
    issue_and_check(k, 160u - k, true);
  }
  // Repeated varying-size reuse across 2000 frames.
  for (unsigned i = 0; i < 2000u; ++i) {
    const unsigned l = (i * 37u + 13u) % 161u;
    const unsigned r = (i * 53u + 7u) % 161u;
    issue_and_check(l, r, true);
  }

  const auto stats = pigpio_stub_get_wave_stats();
  const unsigned expected_slot_cbs =
      (kStandardPigpioUsableCbs * static_cast<unsigned>(DualWave::kWavePadPercent)) / 100u;
  EXPECT_EQ(stats.last_pad_percent, static_cast<unsigned>(DualWave::kWavePadPercent));
  EXPECT_EQ(stats.max_slot_cbs, expected_slot_cbs);
  // 2 active frames in MotorRunner + 1 deferred retired frame = 3 padded slots (99% of pool).
  EXPECT_EQ(stats.peak_slots, 3u);
  EXPECT_EQ(stats.slot_count, 3u);
  EXPECT_EQ(stats.live_count, 3u);
  EXPECT_EQ(stats.allocated_cbs, 3u * expected_slot_cbs);
  EXPECT_EQ(stats.peak_cbs, 3u * expected_slot_cbs);
  EXPECT_LE(stats.peak_cbs, kStandardPigpioUsableCbs);
  EXPECT_EQ(stats.wave_create_calls, 0u);
  EXPECT_GT(stats.wave_create_pad_calls, 2300u);
  EXPECT_EQ(stats.one_shot_send_count, 1u);
  EXPECT_EQ(stats.sync_send_count, stats.wave_create_pad_calls - 1u);
  EXPECT_EQ(stats.send_count, stats.wave_create_pad_calls);
  EXPECT_EQ(stats.wave_delete_calls, stats.wave_create_pad_calls - 3u);

  // stop() wipes all active and deferred slots; stale deletes after stop() are no-ops.
  const unsigned deletes_before_stop = stats.wave_delete_calls;
  backend.stop();
  const auto cleared = pigpio_stub_get_wave_stats();
  EXPECT_EQ(cleared.allocated_cbs, 0u);
  EXPECT_EQ(cleared.slot_count, 0u);
  EXPECT_EQ(cleared.live_count, 0u);
  while (!live.empty()) {
    backend.deleteFrame(live.front());
    live.pop_front();
  }
  const auto after_stale_deletes = pigpio_stub_get_wave_stats();
  EXPECT_EQ(after_stale_deletes.wave_delete_calls, deletes_before_stop);
  EXPECT_EQ(after_stale_deletes.allocated_cbs, 0u);
  EXPECT_EQ(after_stale_deletes.slot_count, 0u);
  EXPECT_EQ(after_stale_deletes.live_count, 0u);
}

TEST_F(MotorRunnerTest, DualWaveDefersRetiredWaveDeletionAndHandlesStopAndStalls) {
  constexpr unsigned kLeftPin = 5u;
  constexpr unsigned kRightPin = 7u;
  pigpio_stub_enable_finite_wave_pool(kStandardPigpioUsableCbs, kStandardPigpioMaxWaves);
  const unsigned expected_slot_cbs =
      (kStandardPigpioUsableCbs * static_cast<unsigned>(DualWave::kWavePadPercent)) / 100u;
  DualWave backend(1, kLeftPin, kRightPin);

  auto pulses_equal = [](const std::vector<gpioPulse_t>& lhs,
                         const std::vector<gpioPulse_t>& rhs) {
    if (lhs.size() != rhs.size()) return false;
    for (size_t i = 0; i < lhs.size(); ++i) {
      if (lhs[i].gpioOn != rhs[i].gpioOn || lhs[i].gpioOff != rhs[i].gpioOff ||
          lhs[i].usDelay != rhs[i].usDelay) {
        return false;
      }
    }
    return true;
  };

  // Early-retirement protection: frame 0 must stay intact across frame 2's queue.
  const int id0 = backend.queueFrame(10u, 10u, false);
  const int id1 = backend.queueFrame(20u, 20u, true);
  ASSERT_GE(id0, 0);
  ASSERT_GE(id1, 0);
  const auto frame0_pulses = pigpio_stub_get_wave_pulses(id0);
  const auto frame1_pulses = pigpio_stub_get_wave_pulses(id1);

  backend.deleteFrame(id0);
  EXPECT_EQ(pigpio_stub_get_wave_stats().wave_delete_calls, 0u);
  EXPECT_EQ(pigpio_stub_get_wave_stats().live_count, 2u);
  EXPECT_TRUE(pulses_equal(pigpio_stub_get_wave_pulses(id0), frame0_pulses));

  // Duplicate delete of the deferred ID must be a no-op.
  backend.deleteFrame(id0);
  EXPECT_EQ(pigpio_stub_get_wave_stats().wave_delete_calls, 0u);
  EXPECT_TRUE(pulses_equal(pigpio_stub_get_wave_pulses(id0), frame0_pulses));

  const int id2 = backend.queueFrame(30u, 30u, true);
  ASSERT_GE(id2, 0);
  EXPECT_NE(id2, id0);
  EXPECT_NE(id2, id1);
  EXPECT_EQ(pigpio_stub_get_wave_stats().live_count, 3u);
  EXPECT_EQ(pigpio_stub_get_wave_stats().peak_slots, 3u);
  EXPECT_TRUE(pulses_equal(pigpio_stub_get_wave_pulses(id0), frame0_pulses));
  EXPECT_TRUE(pulses_equal(pigpio_stub_get_wave_pulses(id1), frame1_pulses));

  // Retiring frame 1 releases frame 0; frame 3 can now reuse frame 0's slot.
  backend.deleteFrame(id1);
  EXPECT_EQ(pigpio_stub_get_wave_stats().wave_delete_calls, 1u);
  EXPECT_TRUE(pigpio_stub_get_wave_pulses(id0).empty());
  EXPECT_TRUE(pulses_equal(pigpio_stub_get_wave_pulses(id1), frame1_pulses));
  const int id3 = backend.queueFrame(40u, 40u, true);
  EXPECT_EQ(id3, id0);
  EXPECT_TRUE(pulses_equal(pigpio_stub_get_wave_pulses(id1), frame1_pulses));

  // Two-frame stall retirement deletes older deferred IDs and stays within 3 slots.
  backend.deleteFrame(id2);
  backend.deleteFrame(id3);
  const auto after_stall = pigpio_stub_get_wave_stats();
  EXPECT_EQ(after_stall.wave_delete_calls, 3u);
  EXPECT_EQ(after_stall.live_count, 1u);
  ASSERT_GE(backend.queueFrame(50u, 50u, true), 0);
  ASSERT_GE(backend.queueFrame(60u, 60u, true), 0);
  EXPECT_EQ(pigpio_stub_get_wave_stats().peak_slots, 3u);
  EXPECT_EQ(pigpio_stub_get_wave_stats().allocated_cbs, 3u * expected_slot_cbs);

  // stop() + stale deleteFrame() must not leak or poison deferred state for new frames.
  const unsigned deletes_before_stop = pigpio_stub_get_wave_stats().wave_delete_calls;
  backend.stop();
  backend.deleteFrame(id0);
  backend.deleteFrame(id1);
  const auto after_stop = pigpio_stub_get_wave_stats();
  EXPECT_EQ(after_stop.wave_delete_calls, deletes_before_stop);
  EXPECT_EQ(after_stop.live_count, 0u);
  EXPECT_EQ(after_stop.slot_count, 0u);
  EXPECT_EQ(after_stop.allocated_cbs, 0u);

  const int fresh0 = backend.queueFrame(15u, 15u, false);
  const int fresh1 = backend.queueFrame(25u, 25u, true);
  EXPECT_EQ(fresh0, 0);
  EXPECT_EQ(fresh1, 1);
  const auto fresh0_pulses = pigpio_stub_get_wave_pulses(fresh0);
  backend.deleteFrame(fresh0);
  EXPECT_EQ(pigpio_stub_get_wave_stats().wave_delete_calls, deletes_before_stop);
  EXPECT_TRUE(pulses_equal(pigpio_stub_get_wave_pulses(fresh0), fresh0_pulses));

  // Verify MotorRunner direction reversals under finite pool stay within 3 slots.
  Stepper left(1, Stepper::Pins{kLeftPin, 6, 13});
  Stepper right(1, Stepper::Pins{kRightPin, 8, 14});
  MotorRunner runner(left, right, 400.0, Config::motor_slew_sps_per_s);
  uint64_t now_us = 2500;
  for (int i = 0; i < 40; ++i, now_us += 2500) {
    runner.setTargets(12000.0, 12000.0, now_us);
  }
  const int64_t steps_before_reversal = runner.getActualLeftSteps();
  EXPECT_GT(steps_before_reversal, 0);
  const unsigned stops_before_reversal = pigpio_stub_get_wave_stats().stop_calls;
  for (int i = 0; i < 80; ++i, now_us += 2500) {
    runner.setTargets(-12000.0, -12000.0, now_us);
  }
  EXPECT_FALSE(runner.getFeedbackSample().actuator_fault);
  EXPECT_GT(pigpio_stub_get_wave_stats().stop_calls, stops_before_reversal);
  EXPECT_LT(runner.getActualLeftSteps(), steps_before_reversal);
  const auto rev_stats = pigpio_stub_get_wave_stats();
  EXPECT_LE(rev_stats.peak_slots, 3u);
  EXPECT_LE(rev_stats.peak_cbs, kStandardPigpioUsableCbs);
}

TEST_F(MotorRunnerTest, DualWavePreservesInjectedFailuresAndMotorRunnerLatchesFault) {
  pigpio_stub_enable_finite_wave_pool(kStandardPigpioUsableCbs, kStandardPigpioMaxWaves);
  DualWave backend(1, 5u, 7u);

  const struct {
    const char* op;
    int rc;
  } cases[] = {
      {"wave_add_new", -91},
      {"wave_add_generic", -92},
      {"wave_create_and_pad", PI_TOO_MANY_CBS},
      {"wave_send_using_mode", -93},
  };
  for (const auto& tc : cases) {
    pigpio_stub_fail_next_op(tc.op, tc.rc);
    testing::internal::CaptureStderr();
    EXPECT_EQ(backend.queueFrame(10u, 10u, false), -1) << tc.op;
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_NE(err.find(tc.op), std::string::npos) << err;
    EXPECT_NE(err.find("rc=" + std::to_string(tc.rc)), std::string::npos) << err;
    EXPECT_NE(err.find("pad_pct=" + std::to_string(DualWave::kWavePadPercent)), std::string::npos)
        << err;
    EXPECT_EQ(pigpio_stub_get_wave_stats().live_count, 0u) << "Leaked wave after " << tc.op;
  }

  // Wire production DualWave inside MotorRunner and verify fault latching & stop.
  Stepper left(1, Stepper::Pins{5, 6, 13});
  Stepper right(1, Stepper::Pins{7, 8, 14});
  MotorRunner runner(left, right, 400.0, 1e9);
  uint64_t now_us = 2500;
  runner.setTargets(40000.0, 40000.0, now_us);
  EXPECT_FALSE(runner.getFeedbackSample().actuator_fault);

  const auto before_fault = pigpio_stub_get_wave_stats();
  pigpio_stub_fail_next_op("wave_create_and_pad", PI_TOO_MANY_CBS);
  now_us += 2500;
  testing::internal::CaptureStderr();
  runner.setTargets(41296.0, 41296.0, now_us);
  const std::string fault_log = testing::internal::GetCapturedStderr();
  EXPECT_TRUE(runner.getFeedbackSample().actuator_fault);
  EXPECT_NE(fault_log.find("op=wave_create_and_pad rc=-67"), std::string::npos) << fault_log;
  EXPECT_NE(fault_log.find("MotorRunner actuator fault latched"), std::string::npos) << fault_log;

  const auto after_fault = pigpio_stub_get_wave_stats();
  EXPECT_GT(after_fault.stop_calls, before_fault.stop_calls);
  EXPECT_EQ(after_fault.live_count, 0u);
  EXPECT_EQ(after_fault.slot_count, 0u);
  EXPECT_EQ(after_fault.allocated_cbs, 0u);

  // Subsequent ticks remain latched and do not queue more waves or leak slots.
  now_us += 2500;
  runner.setTargets(1000.0, 1000.0, now_us);
  const auto after_latched_tick = pigpio_stub_get_wave_stats();
  EXPECT_EQ(after_latched_tick.send_count, after_fault.send_count);
  EXPECT_EQ(after_latched_tick.live_count, 0u);
  EXPECT_EQ(after_latched_tick.allocated_cbs, 0u);
  EXPECT_TRUE(runner.getFeedbackSample().actuator_fault);
}
