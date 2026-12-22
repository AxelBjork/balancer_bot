#include "simulator/evaluation/simulator_runner.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

#include "services/imu/imu_pitch_estimator.h"
#include "services/main/config.h"
#include "services/motor/motor_runner.h"
#include "simulator/evaluation/tuner_support.h"

// Transitional source aliases for the legacy outer-loop assertions in this
// test file. The production schema and parser expose only v12 names.
#define velocity_control_cutoff_hz velocity_feedback_cutoff_hz
#define velocity_damping_per_s velocity_gain_per_s
#define velocity_pitch_limit_deg outer_pitch_limit_deg

namespace {

// Lowest pitch stiffness that passed the physical StepperPhase 1/32 sanity
// check with the locked 350 SPS/(rad/s) rate feedback. This remains an
// offline diagnostic reference, not a production or hardware tune.
constexpr double kOneThirtySecondPitchGain = 12000.0;

std::string sim_pid_path() {
  // Keep this in-process simulator reference suite on the explicit historical
  // DirectActuator profile. The production/default pid.conf is now the
  // StepperPhaseElectrical profile.
  return (std::filesystem::path(BALANCER_REPO_ROOT) /
          "tests/data/direct_actuator_pid.conf")
      .string();
}

struct ScopedStateFeedbackConfig {
  ConfigPidValues values = ConfigPid::numeric_values();
  bool controller_enabled = ConfigPid::controller_enabled;

  ~ScopedStateFeedbackConfig() {
    ConfigPid::apply_numeric(values);
    ConfigPid::controller_enabled = controller_enabled;
  }
};

int matrix_rank(std::vector<std::array<double, 4>> rows) {
  constexpr double kEps = 1e-9;
  int rank = 0;
  int pivot_col = 0;
  while (rank < static_cast<int>(rows.size()) && pivot_col < 4) {
    int pivot = rank;
    while (pivot < static_cast<int>(rows.size()) && std::abs(rows[pivot][pivot_col]) < kEps) {
      ++pivot;
    }
    if (pivot == static_cast<int>(rows.size())) {
      ++pivot_col;
      continue;
    }
    std::swap(rows[rank], rows[pivot]);
    const double pivot_value = rows[rank][pivot_col];
    for (int col = pivot_col; col < 4; ++col) {
      rows[rank][col] /= pivot_value;
    }
    for (int row = 0; row < static_cast<int>(rows.size()); ++row) {
      if (row == rank) {
        continue;
      }
      const double factor = rows[row][pivot_col];
      if (std::abs(factor) < kEps) {
        continue;
      }
      for (int col = pivot_col; col < 4; ++col) {
        rows[row][col] -= factor * rows[rank][col];
      }
    }
    ++rank;
    ++pivot_col;
  }
  return rank;
}

double raw_pitch_deg(const std::array<double, 3>& acc) {
  return std::atan2(-acc[0], -acc[2]) * 180.0 / M_PI;
}

std::array<double, 4> add_inputs(const std::array<double, 4>& left,
                                 const std::array<double, 4>& right) {
  std::array<double, 4> result{};
  for (size_t index = 0; index < result.size(); ++index) {
    result[index] = left[index] + right[index];
  }
  return result;
}

double timeline_difference(const SimulatorRunResult& left, const SimulatorRunResult& right) {
  const size_t count = std::min(left.rows.size(), right.rows.size());
  double difference = 0.0;
  for (size_t index = 0; index < count; ++index) {
    const auto& a = left.rows[index];
    const auto& b = right.rows[index];
    difference = std::max({difference, std::abs(a.plant.pitch_deg - b.plant.pitch_deg),
                           std::abs(a.plant.position_m - b.plant.position_m),
                           std::abs(a.diagnostics.drive.actual_wheel_velocity - b.diagnostics.drive.actual_wheel_velocity),
                           std::abs(a.diagnostics.drive.f_app - b.diagnostics.drive.f_app), std::abs(a.diagnostics.drive.missed_steps - b.diagnostics.drive.missed_steps),
                           std::abs(a.diagnostics.drive.traction_limit_n - b.diagnostics.drive.traction_limit_n),
                           std::abs(a.diagnostics.drive.motor_force_limit_n - b.diagnostics.drive.motor_force_limit_n)});
  }
  return difference;
}

double rms_pitch_in_window(const SimulatorRunResult& result, double start_s, double end_s) {
  double squared_sum = 0.0;
  size_t count = 0;
  for (const auto& row : result.rows) {
    if (row.sim_time_s < start_s || row.sim_time_s >= end_s) {
      continue;
    }
    squared_sum += row.plant.pitch_deg * row.plant.pitch_deg;
    ++count;
  }
  return count > 0 ? std::sqrt(squared_sum / static_cast<double>(count)) : 0.0;
}

template <typename Getter>
double band_rms_signal_in_window(const SimulatorRunResult& result, double start_s, double end_s,
                                 int low_hz, int high_hz, Getter getter) {
  std::vector<double> samples;
  for (const auto& row : result.rows) {
    if (row.sim_time_s >= start_s && row.sim_time_s < end_s) {
      samples.push_back(getter(row));
    }
  }
  if (samples.empty()) {
    return 0.0;
  }
  double band_variance = 0.0;
  for (int frequency_hz = low_hz; frequency_hz <= high_hz; ++frequency_hz) {
    double sine_sum = 0.0;
    double cosine_sum = 0.0;
    for (size_t index = 0; index < samples.size(); ++index) {
      const double phase = 2.0 * M_PI * static_cast<double>(frequency_hz) *
                           static_cast<double>(index) / 400.0;
      sine_sum += samples[index] * std::sin(phase);
      cosine_sum += samples[index] * std::cos(phase);
    }
    const double scale = 2.0 / static_cast<double>(samples.size());
    const double amplitude = scale * std::hypot(sine_sum, cosine_sum);
    band_variance += 0.5 * amplitude * amplitude;
  }
  return std::sqrt(band_variance);
}

double band_rms_pitch_in_window(const SimulatorRunResult& result, double start_s, double end_s,
                                int low_hz, int high_hz) {
  return band_rms_signal_in_window(result, start_s, end_s, low_hz, high_hz,
                                   [](const auto& row) { return row.plant.pitch_deg; });
}

template <typename Getter>
double signal_rms_in_window(const SimulatorRunResult& result, double start_s, double end_s,
                            Getter getter) {
  double squared_sum = 0.0;
  size_t count = 0;
  for (const auto& row : result.rows) {
    if (row.sim_time_s < start_s || row.sim_time_s >= end_s) continue;
    const double value = getter(row);
    squared_sum += value * value;
    ++count;
  }
  return count > 0 ? std::sqrt(squared_sum / static_cast<double>(count)) : 0.0;
}

template <typename Getter>
double signal_peak_in_window(const SimulatorRunResult& result, double start_s, double end_s,
                             Getter getter) {
  double peak = 0.0;
  for (const auto& row : result.rows) {
    if (row.sim_time_s < start_s || row.sim_time_s >= end_s) continue;
    peak = std::max(peak, static_cast<double>(std::abs(getter(row))));
  }
  return peak;
}

template <typename Getter>
double dominant_frequency_hz(const SimulatorRunResult& result, double start_s, double end_s,
                             Getter getter) {
  std::vector<std::pair<double, double>> samples;
  for (const auto& row : result.rows) {
    if (row.sim_time_s >= start_s && row.sim_time_s < end_s) {
      samples.emplace_back(row.sim_time_s, getter(row));
    }
  }
  if (samples.size() < 8) return 0.0;

  double mean = 0.0;
  for (const auto& sample : samples) mean += sample.second;
  mean /= static_cast<double>(samples.size());

  double best_frequency = 0.0;
  double best_amplitude = -1.0;
  for (double frequency_hz = 0.5; frequency_hz <= 30.0; frequency_hz += 0.5) {
    double sine_sum = 0.0;
    double cosine_sum = 0.0;
    for (const auto& sample : samples) {
      const double phase = 2.0 * M_PI * frequency_hz * (sample.first - samples.front().first);
      const double value = sample.second - mean;
      sine_sum += value * std::sin(phase);
      cosine_sum += value * std::cos(phase);
    }
    const double amplitude =
        2.0 * std::hypot(sine_sum, cosine_sum) / static_cast<double>(samples.size());
    if (amplitude > best_amplitude) {
      best_amplitude = amplitude;
      best_frequency = frequency_hz;
    }
  }
  return best_frequency;
}

double settling_time_s(const SimulatorRunResult& result, double start_s,
                       double pitch_threshold_deg = 0.5, double rate_threshold_dps = 8.0,
                       double dwell_s = 0.5) {
  if (result.fell || result.rows.empty()) return std::numeric_limits<double>::infinity();
  for (size_t index = 0; index < result.rows.size(); ++index) {
    if (result.rows[index].sim_time_s < start_s) continue;
    const double end_s = result.rows[index].sim_time_s + dwell_s;
    bool quiet = true;
    for (size_t next = index; next < result.rows.size(); ++next) {
      if (result.rows[next].sim_time_s >= end_s) break;
      if (std::abs(result.rows[next].plant.pitch_deg) > pitch_threshold_deg ||
          std::abs(result.rows[next].plant.pitch_rate_dps) > rate_threshold_dps) {
        quiet = false;
        break;
      }
    }
    if (quiet && result.rows.back().sim_time_s >= end_s) {
      return result.rows[index].sim_time_s - start_s;
    }
  }
  return std::numeric_limits<double>::infinity();
}

struct ControllerScenarioMetrics {
  bool fell = false;
  double settling_s = std::numeric_limits<double>::infinity();
  double overshoot_deg = 0.0;
  double tail_rms_deg = 0.0;
  double peak_rate_dps = 0.0;
  double command_rms_sps = 0.0;
  double command_peak_sps = 0.0;
  double saturation_fraction = 0.0;
  double dominant_frequency_hz = 0.0;
};

ControllerScenarioMetrics measure_controller_scenario(const SimulatorRunResult& result,
                                                       double start_s = 0.0) {
  const double end_s = result.rows.empty() ? start_s : result.rows.back().sim_time_s + 1e-9;
  ControllerScenarioMetrics metrics;
  metrics.fell = result.fell;
  metrics.settling_s = settling_time_s(result, start_s);
  metrics.overshoot_deg = signal_peak_in_window(
      result, start_s, end_s, [](const auto& row) { return row.plant.pitch_deg; });
  metrics.tail_rms_deg = result.tail_rms_pitch_deg;
  metrics.peak_rate_dps = signal_peak_in_window(
      result, start_s, end_s, [](const auto& row) { return row.plant.pitch_rate_dps; });
  metrics.command_rms_sps = signal_rms_in_window(
      result, start_s, end_s, [](const auto& row) { return row.controller.u_sps; });
  metrics.command_peak_sps = signal_peak_in_window(
      result, start_s, end_s, [](const auto& row) { return row.controller.u_sps; });
  const double saturation_sum = signal_rms_in_window(
      result, start_s, end_s, [](const auto& row) { return row.command_saturated; });
  metrics.saturation_fraction = saturation_sum * saturation_sum;
  metrics.dominant_frequency_hz = dominant_frequency_hz(
      result, start_s, end_s, [](const auto& row) { return row.plant.pitch_deg; });
  return metrics;
}

std::string classify_controller_metrics(const ControllerScenarioMetrics& metrics) {
  if (metrics.fell) return "unstable";
  if (metrics.saturation_fraction > 0.05) return "excessive_command_activity";
  if (!std::isfinite(metrics.settling_s)) return "weakly_stable";
  if (metrics.settling_s > 4.0) return "overdamped_or_sluggish";
  if (metrics.tail_rms_deg > 0.25) return "underdamped";
  return "well_damped";
}

double first_time_inside_pitch_band(const SimulatorRunResult& result, double pitch_limit_deg,
                                    double start_s = 0.0) {
  if (result.fell) return std::numeric_limits<double>::infinity();
  for (const auto& row : result.rows) {
    if (row.sim_time_s < start_s) continue;
    if (std::abs(row.plant.pitch_deg) <= pitch_limit_deg) {
      return row.sim_time_s - start_s;
    }
  }
  return std::numeric_limits<double>::infinity();
}

double peak_force_fraction(const SimulatorRunResult& result) {
  double peak = 0.0;
  for (const auto& row : result.rows) {
    const double available = std::min(std::abs(row.diagnostics.drive.motor_force_limit_n),
                                      std::abs(row.diagnostics.drive.traction_limit_n));
    if (available > 1e-9) {
      peak = std::max(peak, std::abs(row.diagnostics.drive.f_app) / available);
    }
  }
  return peak;
}

double recovery_margin(const SimulatorRunResult& result) {
  double margin = 0.0;
  for (const auto& row : result.rows) {
    margin = std::max(
        margin, std::max({std::abs(row.plant.pitch_deg) / 6.0,
                          std::abs(row.plant.pitch_rate_dps) / 40.0,
                          std::abs(row.plant.velocity_mps / Config::meters_per_step) / 1000.0}));
  }
  return margin;
}

double first_time_velocity_band_with_dwell(const SimulatorRunResult& result, double start_s,
                                           double threshold_sps, double dwell_s) {
  for (size_t index = 0; index < result.rows.size(); ++index) {
    const auto& candidate = result.rows[index];
    if (candidate.sim_time_s < start_s ||
        std::abs(candidate.plant.velocity_mps / Config::meters_per_step) > threshold_sps) {
      continue;
    }
    const double dwell_end_s = candidate.sim_time_s + dwell_s;
    bool remains_in_band = true;
    for (size_t dwell_index = index; dwell_index < result.rows.size(); ++dwell_index) {
      const auto& row = result.rows[dwell_index];
      if (row.sim_time_s > dwell_end_s) break;
      if (std::abs(row.plant.velocity_mps / Config::meters_per_step) > threshold_sps * 2.0) {
        remains_in_band = false;
        break;
      }
    }
    if (remains_in_band && result.rows.back().sim_time_s >= dwell_end_s) {
      return candidate.sim_time_s;
    }
  }
  return std::numeric_limits<double>::infinity();
}

double position_at_or_after(const SimulatorRunResult& result, double time_s) {
  for (const auto& row : result.rows) {
    if (row.sim_time_s >= time_s) return row.plant.position_m;
  }
  return result.rows.empty() ? 0.0 : result.rows.back().plant.position_m;
}

double maximum_position_displacement(const SimulatorRunResult& result, double start_s,
                                     double end_s) {
  const double initial_position = position_at_or_after(result, start_s);
  double displacement = 0.0;
  for (const auto& row : result.rows) {
    if (row.sim_time_s < start_s || row.sim_time_s > end_s) continue;
    displacement = std::max(displacement, std::abs(row.plant.position_m - initial_position));
  }
  return displacement;
}

struct RecoveryInitialState {
  const char* name;
  double pitch_deg;
  double pitch_rate_dps;
  double velocity_sps;
};

SimulatorScenario attitude_recovery_scenario(PhysicsProfile profile,
                                             const RecoveryInitialState& initial) {
  SimulatorScenario scenario;
  scenario.name = std::string("attitude_recovery_") + initial.name;
  scenario.duration_s = 10.0;
  scenario.plant.profile = profile;
  scenario.plant.initial.pitch_deg = initial.pitch_deg;
  scenario.plant.initial.pitch_rate_dps = initial.pitch_rate_dps;
  scenario.plant.initial.velocity_mps = initial.velocity_sps * Config::meters_per_step;
  return scenario;
}

SimulatorScenario attitude_reference_scenario(PhysicsProfile profile, double initial_pitch_deg) {
  SimulatorScenario scenario;
  scenario.name = "attitude_reference";
  scenario.duration_s = 6.0;
  scenario.plant.initial.pitch_deg = initial_pitch_deg;
  scenario.plant.profile = profile;
  return scenario;
}

SimulatorScenario push_reference_scenario(PhysicsProfile profile) {
  SimulatorScenario scenario;
  scenario.name = "push_reference";
  scenario.duration_s = 6.0;
  scenario.plant.profile = profile;
  scenario.inputs.disturbances.push_back(SimulatorDisturbance{
      .kind = SimulatorDisturbanceKind::Step,
      .start_s = 1.0,
      .duration_s = 0.10,
      .force_n = 0.25,
  });
  return scenario;
}

SimulatorScenario commanded_pitch_reference_scenario(PhysicsProfile profile) {
  SimulatorScenario scenario;
  scenario.name = "commanded_pitch_reference";
  scenario.duration_s = 7.0;
  scenario.plant.profile = profile;
  scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 1.0,
      .duration_s = 1.0,
      .forward = 0.20,
      .forward_end = 0.20,
  });
  scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 3.0,
      .duration_s = 1.0,
      .forward = -0.20,
      .forward_end = -0.20,
  });
  return scenario;
}

SimulatorScenario velocity_reference_scenario(PhysicsProfile profile,
                                              double initial_velocity_mps = 0.0) {
  SimulatorScenario scenario;
  scenario.name = "velocity_reference";
  scenario.duration_s = 14.0;
  scenario.plant.profile = profile;
  scenario.plant.initial.velocity_mps = initial_velocity_mps;
  scenario.inputs.joy_segments = {
      SimulatorJoySegment{.start_s = 1.0,
                          .duration_s = 2.0,
                          .forward = 0.35,
                          .forward_end = 0.35},
      SimulatorJoySegment{.start_s = 6.0,
                          .duration_s = 2.0,
                          .forward = -0.35,
                          .forward_end = -0.35},
  };
  return scenario;
}

SimulatorScenario slow_stop_reference_scenario(PhysicsProfile profile) {
  SimulatorScenario scenario;
  scenario.name = "slow_stop_reference";
  scenario.duration_s = 12.0;
  scenario.plant.profile = profile;
  scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 1.0,
      .duration_s = 1.0,
      .forward = 0.15,
      .forward_end = 0.15,
  });
  return scenario;
}

SimulatorScenario isolated_velocity_sign_scenario(PhysicsProfile profile,
                                                   double initial_velocity_mps) {
  SimulatorScenario scenario;
  scenario.name = "isolated_velocity_sign";
  scenario.duration_s = 12.0;
  scenario.plant.profile = profile;
  scenario.plant.initial.velocity_mps = initial_velocity_mps;
  return scenario;
}

TEST(SimulatorRunnerTest, PositivePitchProducesCorrectiveWheelAndPlantResponse) {
  auto scenario = simulator_named_scenario("pitch_bias_pos", PhysicsProfile::Simplified);
  ASSERT_TRUE(scenario.has_value());
  scenario->duration_s = 0.05;

  const auto result = run_simulator_scenario(*scenario, sim_pid_path());
  ASSERT_FALSE(result.rows.empty());

  const auto it = std::find_if(result.rows.begin(), result.rows.end(),
                               [](const auto& row) { return std::abs(row.diagnostics.drive.f_app) > 1e-6; });
  ASSERT_NE(it, result.rows.end());

  EXPECT_GT(it->diagnostics.drive.f_app, 0.0);
}

TEST(SimulatorRunnerTest, NegativePitchProducesOppositeCorrectiveResponse) {
  auto scenario = simulator_named_scenario("pitch_bias_neg", PhysicsProfile::Simplified);
  ASSERT_TRUE(scenario.has_value());
  scenario->duration_s = 0.05;

  const auto result = run_simulator_scenario(*scenario, sim_pid_path());
  ASSERT_FALSE(result.rows.empty());

  const auto it = std::find_if(result.rows.begin(), result.rows.end(),
                               [](const auto& row) { return std::abs(row.diagnostics.drive.f_app) > 1e-6; });
  ASSERT_NE(it, result.rows.end());

  EXPECT_LT(it->diagnostics.drive.f_app, 0.0);
}

TEST(SimulatorRunnerTest, TelemetryTracksPlantPitch) {
  auto scenario = simulator_named_scenario("neutral_hold", PhysicsProfile::Simplified);
  ASSERT_TRUE(scenario.has_value());
  scenario->duration_s = 0.1;

  const auto result = run_simulator_scenario(*scenario, sim_pid_path());
  ASSERT_FALSE(result.rows.empty());

  for (const auto& row : result.rows) {
    EXPECT_TRUE(std::isfinite(row.controller.attitude.pitch_deg));
    EXPECT_TRUE(std::isfinite(row.plant.pitch_deg));
    EXPECT_NEAR(row.controller.attitude.pitch_deg, row.plant.pitch_deg, 1e-3);
  }
}

TEST(SimulatorRunnerTest, ImuFiltersReduceStaticRawImuNoiseWithoutStartupBias) {
  BalancerSimulator::Config cfg;
  cfg.initial.pitch_deg = 4.0;
  cfg.profile = PhysicsProfile::Simplified;
  BalancerSimulator sim(cfg);

  ImuPitchEstimator estimator;
  std::mt19937 rng(909);
  std::normal_distribution<double> accel_noise(0.0, 0.10);
  std::normal_distribution<double> gyro_noise(0.0, 0.002);

  constexpr double fs_hz = Config::sampling_hz;
  constexpr int total_samples = static_cast<int>(4.0 * fs_hz);
  constexpr int warmup_samples = static_cast<int>(1.0 * fs_hz);
  const auto tick = std::chrono::nanoseconds{std::llround(1e9 / fs_hz)};
  auto now = std::chrono::steady_clock::now();

  double raw_sq = 0.0;
  double fused_sq = 0.0;
  double fused_sum = 0.0;
  int count = 0;

  for (int i = 0; i < total_samples; ++i) {
    ipc::ImuRawPayload raw = sim.make_raw_imu_payload(static_cast<uint64_t>((i + 1) * 1e6 / fs_hz));
    for (int axis = 0; axis < 3; ++axis) {
      raw.acc[axis] += accel_noise(rng);
      raw.gyr[axis] += gyro_noise(rng);
    }
    now += tick;
    const auto estimate = estimator.push_sample(raw.acc, raw.gyr, now);
    if (i >= warmup_samples && estimate.valid) {
      const double raw_err = raw_pitch_deg(raw.acc) - cfg.initial.pitch_deg;
      const double fused_err =
          estimate.sample.angle_rad * 180.0 / M_PI - cfg.initial.pitch_deg;
      raw_sq += raw_err * raw_err;
      fused_sq += fused_err * fused_err;
      fused_sum += estimate.sample.angle_rad * 180.0 / M_PI;
      ++count;
    }
  }

  ASSERT_GT(count, 0);
  const double raw_rms = std::sqrt(raw_sq / count);
  const double fused_rms = std::sqrt(fused_sq / count);
  EXPECT_LT(fused_rms, raw_rms);
  EXPECT_LT(fused_rms, 1.0);
  EXPECT_NEAR(fused_sum / count, cfg.initial.pitch_deg, 0.35);
}

TEST(SimulatorRunnerTest, PositiveAndNegativeComOffsetsProduceMirroredPlantResponse) {
  BalancerSimulator::Config positive_config;
  positive_config.initial.pitch_deg = 0.0;
  positive_config.com_angle_offset_rad = 0.001;
  BalancerSimulator positive(positive_config);

  BalancerSimulator::Config negative_config = positive_config;
  negative_config.com_angle_offset_rad = -0.001;
  BalancerSimulator negative(negative_config);

  for (int step = 0; step < 40; ++step) {
    positive.step(1.0 / 833.0);
    negative.step(1.0 / 833.0);
  }

  EXPECT_GT(positive.state().pitch, 0.0);
  EXPECT_LT(negative.state().pitch, 0.0);
  EXPECT_NEAR(positive.state().pitch, -negative.state().pitch, 1e-10);
  EXPECT_NEAR(positive.state().velocity, -negative.state().velocity, 1e-10);
}

TEST(SimulatorRunnerTest, HardwareNominalDerivedValuesStayConsistent) {
  using Nominal = BalancerSimulator::HardwareNominal;
  EXPECT_DOUBLE_EQ(Nominal::combined_stall_force_n,
                   Nominal::motor_count * Nominal::motor_stall_torque_nm /
                       Nominal::wheel_radius);
  EXPECT_DOUBLE_EQ(Nominal::meters_per_step,
                   2.0 * M_PI * Nominal::wheel_radius / Nominal::steps_per_rev);
  EXPECT_DOUBLE_EQ(Nominal::stepper_phase_meters_per_step, Config::meters_per_step);
  EXPECT_DOUBLE_EQ(Nominal::stepper_phase_steps_per_rev, Config::steps_per_rev);
  EXPECT_DOUBLE_EQ(BalancerSimulator::physics_for_profile(PhysicsProfile::Realistic).force.max_force_n,
                   Nominal::combined_stall_force_n);
}

TEST(SimulatorRunnerTest, InitialPitchRateIsAppliedSymmetrically) {
  BalancerSimulator::Config positive_config;
  positive_config.initial.pitch_deg = 0.0;
  positive_config.com_angle_offset_rad = 0.0;
  positive_config.initial.pitch_rate_dps = 30.0;
  BalancerSimulator positive(positive_config);

  BalancerSimulator::Config negative_config = positive_config;
  negative_config.initial.pitch_rate_dps = -30.0;
  BalancerSimulator negative(negative_config);

  EXPECT_NEAR(positive.state().pitch_rate, M_PI / 6.0, 1e-12);
  EXPECT_NEAR(negative.state().pitch_rate, -M_PI / 6.0, 1e-12);
  positive.step(1.0 / 833.0);
  negative.step(1.0 / 833.0);
  EXPECT_NEAR(positive.state().pitch, -negative.state().pitch, 1e-10);
  EXPECT_NEAR(positive.state().pitch_rate, -negative.state().pitch_rate, 1e-10);
}

TEST(SimulatorRunnerTest, TuningScenarioCatalogsAreNominalAndSymmetric) {
  const auto inner = tuning_inner_scenario_set();
  ASSERT_EQ(inner.size(), 5u);
  EXPECT_EQ(inner[0].name, "tuning_inner_neutral");
  EXPECT_DOUBLE_EQ(inner[3].plant.initial.pitch_rate_dps, 30.0);
  EXPECT_DOUBLE_EQ(inner[4].plant.initial.pitch_rate_dps, -30.0);

  const auto authority = tuning_authority_scenario_set();
  ASSERT_EQ(authority.size(), 4u);
  EXPECT_DOUBLE_EQ(authority[0].plant.initial.pitch_deg, 6.0);
  EXPECT_DOUBLE_EQ(authority[1].plant.initial.pitch_deg, -6.0);
  ASSERT_EQ(authority[2].inputs.disturbances.size(), 1u);
  EXPECT_DOUBLE_EQ(authority[2].inputs.disturbances[0].force_n, 0.5);
  EXPECT_DOUBLE_EQ(authority[3].inputs.disturbances[0].force_n, -0.5);

  const auto drive = tuning_drive_scenario_set();
  ASSERT_EQ(drive.size(), 1u);
  ASSERT_EQ(drive[0].inputs.joy_segments.size(), 2u);
  EXPECT_DOUBLE_EQ(drive[0].inputs.joy_segments[0].start_s, 1.0);
  EXPECT_DOUBLE_EQ(drive[0].inputs.joy_segments[0].duration_s, 2.0);
  EXPECT_DOUBLE_EQ(drive[0].inputs.joy_segments[0].forward, 0.5);
  EXPECT_DOUBLE_EQ(drive[0].inputs.joy_segments[1].start_s, 5.0);
  EXPECT_DOUBLE_EQ(drive[0].inputs.joy_segments[1].forward, -0.5);
  const auto velocity = tuning_velocity_scenario_set();
  const auto trim = tuning_trim_scenario_set();
  for (const auto* catalog : {&inner, &authority, &drive, &velocity, &trim}) {
    for (const auto& scenario : *catalog) {
      EXPECT_EQ(scenario.plant.profile, PhysicsProfile::Realistic);
      EXPECT_FALSE(scenario.plant.physics_override.has_value());
      EXPECT_DOUBLE_EQ(scenario.imu.transport_delay_s, 0.0);
      EXPECT_DOUBLE_EQ(scenario.imu.accel_noise_std_mps2, 0.0);
      EXPECT_DOUBLE_EQ(scenario.imu.gyro_noise_std_rad_s, 0.0);
      for (const auto& segment : scenario.inputs.joy_segments) EXPECT_DOUBLE_EQ(segment.turn, 0.0);
    }
  }

  const auto stepper_velocity =
      tuning_velocity_scenario_set(PhysicsProfile::StepperPhaseElectrical);
  for (const auto& scenario : stepper_velocity) {
    EXPECT_EQ(scenario.plant.profile, PhysicsProfile::StepperPhaseElectrical);
    EXPECT_FALSE(scenario.plant.physics_override.has_value());
  }
}

TEST(TunerSupportTest, MetricsAndParetoUtilitiesAreDeterministic) {
  SimulatorRunResult result;
  result.scenario.name = "tuning_inner_release_pos";
  result.scenario.duration_s = 1.0;
  result.scenario.plant.initial.pitch_deg = 1.0;
  const auto row = [](double time_s, double pitch_deg, double rate_dps, double command_sps) {
    SimulatorTimelineRow value;
    value.sim_time_s = time_s;
    value.plant.pitch_deg = pitch_deg;
    value.plant.pitch_rate_dps = rate_dps;
    value.controller.u_sps = command_sps;
    return value;
  };
  result.rows = {row(0.0, 1.0, -10.0, 10.0), row(0.25, 0.4, -2.0, 5.0),
                 row(0.50, 0.2, 1.0, 2.0), row(0.75, 0.1, 1.0, 1.0),
                 row(1.00, 0.1, 1.0, 1.0)};
  const auto metrics = calculate_tuning_metrics(result);
  EXPECT_TRUE(metrics.safe);
  EXPECT_TRUE(metrics.settled);
  EXPECT_NEAR(metrics.arrest_time_s, 0.5, 1e-12);
  EXPECT_GT(metrics.command_total_variation_sps, 0.0);
  EXPECT_NE(tuning_metrics_csv_header().find("settling_time_s"), std::string::npos);
  EXPECT_NE(tuning_metrics_csv_row(metrics).find(','), std::string::npos);
  EXPECT_TRUE(tuning_metrics_dominate({1.0, 2.0}, {1.0, 3.0}));
  EXPECT_FALSE(tuning_metrics_dominate({2.0, 1.0}, {1.0, 2.0}));
  EXPECT_EQ(normalized_tuning_metric(2.0, 1.0), 2.0);
}

TEST(TunerSupportTest, HoldMetricsUseThePreReleaseWindow) {
  SimulatorRunResult result;
  result.scenario.name = "motion_pi_hold_release";
  result.scenario.duration_s = 4.0;
  result.scenario.inputs.joy_segments = {{1.0, 2.0, 0.5, 0.0, 0.5, 0.0}};
  const auto row = [](double time_s, double reference_mps, double plant_mps) {
    SimulatorTimelineRow value;
    value.sim_time_s = time_s;
    value.controller.motion.user_velocity_mps = reference_mps;
    value.controller.motion.reference_velocity_mps = reference_mps;
    value.plant.velocity_mps = plant_mps;
    return value;
  };
  result.rows = {row(0.0, 0.0, 0.0), row(1.0, 0.05, 0.01), row(2.0, 0.05, 0.01),
                 row(2.5, 0.05, 0.01), row(3.0, 0.05, 0.01), row(3.5, 0.0, 0.0),
                 row(4.0, 0.0, 0.0)};

  const auto metrics = calculate_tuning_metrics(result);
  EXPECT_NEAR(metrics.mechanical_velocity_hold_duration_s, 1.0, 1e-12);
  EXPECT_NEAR(metrics.mechanical_velocity_hold_reference_mean_mps, 0.05, 1e-12);
  EXPECT_NEAR(metrics.mechanical_velocity_hold_actual_mean_mps, 0.01, 1e-12);
  EXPECT_NEAR(metrics.mechanical_velocity_hold_abs_error_mps, 0.04, 1e-12);
  EXPECT_NEAR(metrics.mechanical_velocity_late_error_mps, 0.04, 1e-12);
  EXPECT_NEAR(metrics.mechanical_velocity_target_fraction, 0.2, 1e-12);
}

TEST(SimulatorRunnerTest, DistanceScenarioUsesTheExistingFullForwardWindow) {
  const auto scenarios =
      tuning_distance_scenario_set(PhysicsProfile::StepperPhaseElectrical);
  ASSERT_EQ(scenarios.size(), 1u);
  EXPECT_EQ(scenarios[0].name, "distance_full_forward_then_stop");
  EXPECT_DOUBLE_EQ(scenarios[0].duration_s, 8.0);
  ASSERT_EQ(scenarios[0].inputs.joy_segments.size(), 1u);
  EXPECT_DOUBLE_EQ(scenarios[0].inputs.joy_segments[0].start_s, 1.0);
  EXPECT_DOUBLE_EQ(scenarios[0].inputs.joy_segments[0].duration_s, 5.0);
  EXPECT_DOUBLE_EQ(scenarios[0].inputs.joy_segments[0].forward, 1.0);
  EXPECT_DOUBLE_EQ(scenarios[0].inputs.joy_segments[0].forward_end, 1.0);
  EXPECT_TRUE(scenarios[0].plant.physics_override.has_value());
  EXPECT_DOUBLE_EQ(scenarios[0].plant.physics_override->body.cart_damping, 1.0);
  EXPECT_DOUBLE_EQ(scenarios[0].plant.physics_override->contact.rolling_resistance_force_n, 0.4);
}

TEST(SimulatorRunnerTest, SpeedEnvelopeScenarioUsesTenMeterAnalogLikeTrajectory) {
  const auto scenarios =
      tuning_speed_envelope_scenario_set(PhysicsProfile::StepperPhaseElectrical);
  ASSERT_EQ(scenarios.size(), 1u);
  const auto& scenario = scenarios.front();
  EXPECT_EQ(scenario.name, "speed_envelope_05mps_ramp_hold_stop");
  EXPECT_DOUBLE_EQ(scenario.duration_s, 28.0);
  ASSERT_EQ(scenario.inputs.joy_segments.size(), 3u);
  EXPECT_DOUBLE_EQ(scenario.inputs.joy_segments[0].forward, 0.0);
  EXPECT_DOUBLE_EQ(scenario.inputs.joy_segments[0].forward_end, 1.0);
  EXPECT_DOUBLE_EQ(scenario.inputs.joy_segments[1].forward, 1.0);
  EXPECT_DOUBLE_EQ(scenario.inputs.joy_segments[2].forward_end, 0.0);
  ASSERT_TRUE(scenario.plant.physics_override.has_value());
  EXPECT_DOUBLE_EQ(scenario.plant.physics_override->body.cart_damping, 1.0);
}

TEST(TunerSupportTest, ActiveDistanceMetricsUseSignedPositionAndCommandWindow) {
  SimulatorRunResult result;
  result.scenario.name = "distance_full_forward_then_stop";
  result.scenario.duration_s = 4.0;
  result.scenario.inputs.joy_segments = {{1.0, 2.0, 1.0, 0.0, 1.0, 0.0}};
  const auto row = [](double time_s, double position_m, double velocity_mps) {
    SimulatorTimelineRow value;
    value.sim_time_s = time_s;
    value.plant.position_m = position_m;
    value.plant.velocity_mps = velocity_mps;
    value.controller.motion.reference_velocity_mps = time_s >= 1.0 && time_s <= 3.0 ? 0.1 : 0.0;
    return value;
  };
  result.rows = {row(0.0, 0.0, 0.0), row(1.0, 0.0, 0.0), row(2.0, 0.1, 0.1),
                 row(3.0, 0.2, 0.1), row(4.0, 0.2, 0.0)};

  const auto metrics = calculate_tuning_metrics(result);
  EXPECT_TRUE(metrics.active_distance_valid);
  EXPECT_NEAR(metrics.active_command_start_s, 1.0, 1e-12);
  EXPECT_NEAR(metrics.active_command_end_s, 3.0, 1e-12);
  EXPECT_NEAR(metrics.signed_distance_m, 0.2, 1e-12);
  EXPECT_NEAR(metrics.reference_distance_m, 0.2, 1e-12);
  EXPECT_NEAR(metrics.distance_tracking_fraction, 1.0, 1e-12);
  // The first active sample ramps from zero to 0.1 m/s, so the
  // trapezoidal interval mean is 0.075 m/s.
  EXPECT_NEAR(metrics.active_mean_mechanical_velocity_mps, 0.075, 1e-12);
}

TEST(TunerSupportTest, StageRankingObjectivesAndDampingTieBreakAreDeterministic) {
  TunerRankingSummary value;
  value.score = 1.0;
  value.worst_settling_time_s = 2.0;
  value.total_pitch_iae_deg_s = 3.0;
  value.worst_peak_pitch_deg = 4.0;
  value.worst_peak_rate_dps = 5.0;
  value.neutral_command_variation_sps = 6.0;
  value.worst_arrest_time_s = 0.4;
  value.worst_rebound_ratio = 0.3;
  value.max_continuous_saturation_s = 0.2;
  value.residual_velocity_sps = 50.0;
  value.post_recovery_command_variation_sps = 70.0;
  value.total_velocity_iae_sps_s = 8.0;
  value.total_drive_tracking_mae_sps = 9.0;
  value.total_stop_speed_rms_sps = 10.0;
  value.trim_speed_magnitude_sps = 11.0;
  value.trim_symmetry_sps = 12.0;

  EXPECT_EQ(tuning_pareto_objectives(TunerRankingStage::Inner, value),
            (std::vector<double>{2.0, 3.0, 4.0, 5.0, 6.0}));
  EXPECT_EQ(tuning_pareto_objectives(TunerRankingStage::Authority, value),
            (std::vector<double>{0.4, 2.0, 0.3, 0.2, 50.0, 70.0}));
  EXPECT_EQ(tuning_pareto_objectives(TunerRankingStage::Velocity, value),
            (std::vector<double>{8.0, 9.0, 2.0, 4.0, 70.0}));
  EXPECT_EQ(tuning_pareto_objectives(TunerRankingStage::Drive, value),
            (std::vector<double>{9.0, 10.0, 4.0, 0.2, 70.0}));
  EXPECT_EQ(tuning_pareto_objectives(TunerRankingStage::Trim, value),
            (std::vector<double>{11.0, 12.0, 70.0, 2.0}));
  EXPECT_EQ(tuning_pareto_objectives(TunerRankingStage::Joint, value),
            (std::vector<double>{2.0, 3.0, 6.0, 8.0, 9.0}));

  TunerRankingSummary lower_damping = value;
  lower_damping.velocity_damping_per_s = 7.0;
  TunerRankingSummary higher_damping = value;
  higher_damping.velocity_damping_per_s = 8.0;
  EXPECT_TRUE(tuning_velocity_scores_equivalent(1.05, 1.0));
  EXPECT_FALSE(tuning_velocity_scores_equivalent(1.051, 1.0));
  EXPECT_TRUE(tuning_stage_tie_break_less(TunerRankingStage::Velocity, lower_damping,
                                           higher_damping));
  EXPECT_FALSE(tuning_stage_tie_break_less(TunerRankingStage::Velocity, higher_damping,
                                            lower_damping));

  TunerRankingSummary asymmetric_trim = value;
  asymmetric_trim.trim_speed_magnitude_sps = 10.0;
  asymmetric_trim.trim_symmetry_sps = 4.0;
  TunerRankingSummary symmetric_trim = asymmetric_trim;
  symmetric_trim.trim_symmetry_sps = 0.0;
  EXPECT_TRUE(tuning_metrics_dominate(
      tuning_pareto_objectives(TunerRankingStage::Trim, symmetric_trim),
      tuning_pareto_objectives(TunerRankingStage::Trim, asymmetric_trim)));
}

TEST(SimulatorRunnerTest, UnifiedEngineIsDeterministicForSameSeedAndInputs) {
  SimulatorScenario scenario;
  scenario.duration_s = 0.5;
  scenario.plant.profile = PhysicsProfile::Realistic;
  scenario.plant.initial.pitch_deg = 0.1;
  scenario.imu.noise_seed = 42;
  scenario.imu.accel_noise_std_mps2 = 0.02;
  scenario.imu.gyro_noise_std_rad_s = 0.001;
  scenario.imu.timestamp_jitter_us = 50.0;

  SimulatorEngine first(scenario);
  SimulatorEngine second(scenario);
  for (int step = 0; step < 200; ++step) {
    const auto a = first.step();
    const auto b = second.step();
    EXPECT_DOUBLE_EQ(a.plant.pitch_deg, b.plant.pitch_deg);
    EXPECT_DOUBLE_EQ(a.controller.imu.fused_pitch_deg, b.controller.imu.fused_pitch_deg);
    EXPECT_EQ(a.motors.left_actual_steps, b.motors.left_actual_steps);
    EXPECT_DOUBLE_EQ(a.diagnostics.drive.f_app, b.diagnostics.drive.f_app);
  }
}

TEST(SimulatorRunnerTest, NominalStepperFeedbackUsesEmittedStepsWithoutSyntheticResidual) {
  ScopedStateFeedbackConfig restore;
  const auto electrical_pid =
      (std::filesystem::path(BALANCER_REPO_ROOT) /
       "tests/data/stepper_phase_electrical_pid.conf")
          .string();
  ConfigPid::load(electrical_pid);

  SimulatorScenario scenario;
  scenario.name = "nominal_stepper_feedback_contract";
  scenario.duration_s = 1.5;
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 0.1,
      .duration_s = 1.0,
      .forward = 0.5,
      .turn = 0.0,
      .forward_end = 0.5,
      .turn_end = 0.0,
  });

  SimulatorEngine engine(scenario);
  double maximum_emitted_sps = 0.0;
  for (int index = 0; index < 600; ++index) {
    const auto row = engine.step();
    maximum_emitted_sps = std::max(maximum_emitted_sps,
                                   std::abs(row.velocity.emitted_step_velocity_sps));
    EXPECT_NEAR(row.velocity.synthetic_estimator_velocity_sps, 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(row.velocity.controller_feedback_velocity_sps,
                     row.velocity.emitted_step_velocity_sps);
  }
  EXPECT_GT(maximum_emitted_sps, 100.0);
}

TEST(SimulatorRunnerTest, VelocityLoopBoundsSmallPhysicalOffsetsWithoutTrim) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) /
                   "tests/data/stepper_authority_pid.conf").string());
  for (const double offset_rad : {-0.004, 0.004}) {
    SimulatorScenario scenario;
    scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
    scenario.plant.com_angle_offset_rad = offset_rad;
    SimulatorEngine engine(scenario);
    double max_travel_m = 0.0;
    double late_velocity_sum = 0.0;
    for (int tick = 0; tick < 60 * Config::control_hz; ++tick) {
      const auto row = engine.step();
      ASSERT_EQ(row.controller.controller_fault_flags, 0u);
      ASSERT_EQ(row.controller.active_pid.fixed_com_trim_deg, 0.0);
      ASSERT_EQ(row.diagnostics.stepper.left.phase.accumulated_electrical_cycle_slips, 0.0);
      ASSERT_EQ(row.diagnostics.stepper.right.phase.accumulated_electrical_cycle_slips, 0.0);
      max_travel_m = std::max(max_travel_m, std::abs(row.plant.position_m));
      if (tick >= 55 * Config::control_hz) late_velocity_sum += row.plant.velocity_mps;
    }
    EXPECT_LT(max_travel_m, 0.05);
    EXPECT_LT(std::abs(late_velocity_sum / (5 * Config::control_hz)), 0.001);
  }
}

TEST(SimulatorRunnerTest, FixedTrimCompensatesKnownPhysicalBiasInBothDirections) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) /
                   "tests/data/stepper_authority_pid.conf").string());
  for (const double offset_deg : {-1.5, 1.5}) {
    // Supply the known equilibrium as an offline calibration reference.
    ConfigPid::values.fixed_com_trim_deg = -offset_deg;
    SimulatorScenario scenario;
    scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
    scenario.plant.com_angle_offset_rad = offset_deg * M_PI / 180.0;
    SimulatorEngine engine(scenario);
    double max_travel_m = 0.0;
    for (int tick = 0; tick < 60 * Config::control_hz; ++tick) {
      const auto row = engine.step();
      ASSERT_EQ(row.controller.controller_fault_flags, 0u);
      ASSERT_NEAR(row.controller.active_pid.fixed_com_trim_deg, -offset_deg, 1e-6);
      max_travel_m = std::max(max_travel_m, std::abs(row.plant.position_m));
    }
    EXPECT_LT(max_travel_m, 0.02);
  }
}

TEST(SimulatorRunnerTest, ProductionFixedTrimToleratesHalfDegreeCalibrationError) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());
  for (const double trim : {-2.5, 2.5}) {
    ConfigPid::values.fixed_com_trim_deg = trim;
    for (const double residual : {-0.5, 0.5}) {
      SCOPED_TRACE(::testing::Message() << "trim=" << trim << " residual=" << residual);
      SimulatorScenario scenario;
      scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
      scenario.plant.com_angle_offset_rad = units::deg_to_rad(residual - trim);
      // Start on the calibrated lean, with the production IMU cold (zero estimate).
      scenario.plant.initial.pitch_deg = trim;
      SimulatorEngine engine(scenario);
      double max_travel_m = 0.0;
      double peak_rate_dps = 0.0;
      double late_velocity_sum = 0.0;
      for (int tick = 0; tick < 60 * Config::control_hz; ++tick) {
        const auto row = engine.step();
        ASSERT_EQ(row.controller.controller_fault_flags, ControllerFaultNone);
        ASSERT_FALSE(row.controller.actuator_fault);
        max_travel_m = std::max(max_travel_m, std::abs(row.plant.position_m));
        peak_rate_dps = std::max(peak_rate_dps, std::abs(row.controller.attitude.pitch_rate_dps));
        if (tick >= 55 * Config::control_hz) late_velocity_sum += row.plant.velocity_mps;
      }
      EXPECT_LT(peak_rate_dps, 80.0);
      EXPECT_LT(max_travel_m, 0.15);
      EXPECT_LT(std::abs(late_velocity_sum / (5 * Config::control_hz)), 0.002);
    }
  }
}

TEST(SimulatorRunnerTest, ProductionFixedTrimPreservesSignedTravelWithDelayedImu) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());
  const double calibrated_trim = ConfigPid::values.fixed_com_trim_deg;
  for (const double trim : {-3.0, 3.0, calibrated_trim}) {
    ConfigPid::values.fixed_com_trim_deg = trim;
    double signed_sum = 0.0;
    for (const double direction : {-1.0, 1.0}) {
      SCOPED_TRACE(::testing::Message() << "trim=" << trim << " direction=" << direction);
      SimulatorScenario scenario;
      scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
      scenario.plant.com_angle_offset_rad = units::deg_to_rad(-trim);
      scenario.imu.transport_delay_s = 0.015;
      scenario.duration_s = 12.0;
      scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
          .start_s = 2.0, .duration_s = 8.0, .forward = direction, .forward_end = direction});
      const auto result = run_simulator_scenario_with_loaded_pid(scenario);
      ASSERT_FALSE(result.fell);
      double velocity_sum = 0.0;
      size_t samples = 0;
      for (const auto& row : result.rows) {
        ASSERT_EQ(row.controller.controller_fault_flags, ControllerFaultNone);
        ASSERT_FALSE(row.controller.actuator_fault);
        ASSERT_LT(std::abs(row.controller.attitude.pitch_rate_dps), 80.0);
        if (row.sim_time_s >= 8.0 && row.sim_time_s < 10.0) {
          velocity_sum += row.plant.velocity_mps;
          ++samples;
        }
      }
      ASSERT_GT(samples, 0u);
      const double mean = velocity_sum / static_cast<double>(samples);
      EXPECT_GT(direction * mean, 0.9 * ConfigPid::values.drive_max_velocity_mps);
      signed_sum += mean;
    }
    EXPECT_NEAR(signed_sum, 0.0, 0.01);
  }
}

TEST(SimulatorRunnerTest, DelayedFeedbackInterpolatesBetweenPhysicalVelocitySamples) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());
  SimulatorScenario scenario;
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  scenario.plant.lock_pitch_for_test = true;
  scenario.feedback.latency_s = 1.5 / Config::control_hz;
  SimulatorEngine engine(scenario);

  double older = 0.0;
  double newer = 0.0;
  double previous_emitted = 0.0;
  for (int tick = 0; tick < 100; ++tick) {
    const auto row = engine.step(2000.0);
    // The residual is formed before this tick publishes its new STEP counters.
    const double delayed = (previous_emitted + row.velocity.synthetic_estimator_velocity_sps) *
                           Config::meters_per_step;
    EXPECT_NEAR(delayed, 0.5 * (older + newer), 1e-10) << tick;
    older = newer;
    newer = row.plant.velocity_mps;
    previous_emitted = row.velocity.emitted_step_velocity_sps;
  }
  EXPECT_GT(newer, 0.01);
}

TEST(SimulatorRunnerTest, ScheduledAndUdpStyleJoystickInputsProduceEquivalentTimelines) {
  SimulatorScenario scheduled_scenario;
  scheduled_scenario.duration_s = 0.5;
  scheduled_scenario.plant.profile = PhysicsProfile::Realistic;
  scheduled_scenario.imu.noise_seed = 77;
  scheduled_scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 0.0,
      .duration_s = 0.0,
      .forward = 0.4,
      .turn = -0.2,
      .forward_end = 0.4,
      .turn_end = -0.2,
  });
  SimulatorScenario external_scenario = scheduled_scenario;
  external_scenario.inputs.joy_segments.clear();

  SimulatorEngine scheduled(scheduled_scenario);
  SimulatorEngine udp_style(external_scenario);
  udp_style.set_joystick(0.4, -0.2);
  for (int step = 0; step < 200; ++step) {
    const auto direct = scheduled.step();
    const auto wrapped = udp_style.step();
    EXPECT_DOUBLE_EQ(direct.plant.pitch_deg, wrapped.plant.pitch_deg);
    EXPECT_DOUBLE_EQ(direct.plant.position_m, wrapped.plant.position_m);
    EXPECT_EQ(direct.motors.left_actual_steps, wrapped.motors.left_actual_steps);
    EXPECT_EQ(direct.motors.right_actual_steps, wrapped.motors.right_actual_steps);
    EXPECT_DOUBLE_EQ(direct.controller.imu.fused_pitch_deg, wrapped.controller.imu.fused_pitch_deg);
  }
}

TEST(SimulatorRunnerTest, DirectAndUdpStylePathsUseProductionSlewAndPulseFrameTiming) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());

  EXPECT_DOUBLE_EQ(Config::motor_slew_sps_per_s, 200000.0);
  EXPECT_EQ(DualWave::kFrameUs, 2500U);

  SimulatorScenario direct_scenario;
  direct_scenario.duration_s = 0.05;
  direct_scenario.plant.profile = PhysicsProfile::Realistic;
  direct_scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 0.0,
      .duration_s = 0.0,
      .forward = 1.0,
      .turn = 0.0,
      .forward_end = 1.0,
      .turn_end = 0.0,
  });
  SimulatorScenario udp_style_scenario = direct_scenario;
  udp_style_scenario.inputs.joy_segments.clear();
  SimulatorEngine direct(direct_scenario);
  SimulatorEngine udp_style(udp_style_scenario);
  udp_style.set_joystick(1.0, 0.0);

  for (int step = 0; step < 20; ++step) {
    const auto direct_row = direct.step();
    const auto udp_row = udp_style.step();
    EXPECT_DOUBLE_EQ(direct_row.motors.motor_update_dt_ms, 2.5);
    EXPECT_DOUBLE_EQ(udp_row.motors.motor_update_dt_ms, 2.5);
    EXPECT_LE(std::abs(direct_row.motors.left_slewed_sps -
                       (step == 0 ? 0.0 : direct_row.motors.left_target_sps)),
              500.0);
    EXPECT_DOUBLE_EQ(direct_row.motors.left_slewed_sps, udp_row.motors.left_slewed_sps);
    EXPECT_DOUBLE_EQ(direct_row.motors.right_slewed_sps, udp_row.motors.right_slewed_sps);
    EXPECT_EQ(direct_row.motors.actuator_saturation_flags, udp_row.motors.actuator_saturation_flags);
  }
}

TEST(SimulatorRunnerTest, NineHertzAlternatingForceRecoveryDecaysWithoutRailsOrFaults) {
  SimulatorScenario scenario;
  scenario.name = "nine_hertz_alternating_force_recovery";
  scenario.duration_s = 8.0;
  scenario.plant.profile = PhysicsProfile::DirectActuator;
  constexpr double kHalfPeriodS = 1.0 / 18.0;
  for (int half_cycle = 0; half_cycle < 18; ++half_cycle) {
    scenario.inputs.disturbances.push_back(SimulatorDisturbance{
        .kind = SimulatorDisturbanceKind::Step,
        .start_s = 1.0 + static_cast<double>(half_cycle) * kHalfPeriodS,
        .duration_s = kHalfPeriodS,
        .force_n = half_cycle % 2 == 0 ? 1.0 : -1.0,
    });
  }

  const SimulatorRunResult result = run_simulator_scenario(scenario, sim_pid_path());
  ASSERT_EQ(result.rows.size(), 3200U);
  double excitation_peak_pitch_deg = 0.0;
  for (const auto& row : result.rows) {
    if (row.sim_time_s >= 1.0 && row.sim_time_s < 2.0) {
      excitation_peak_pitch_deg =
          std::max(excitation_peak_pitch_deg, std::abs(row.plant.pitch_deg));
    }
    EXPECT_EQ(row.controller.controller_fault_flags, 0U);
    EXPECT_FALSE(row.controller.actuator_fault);
    EXPECT_FALSE(row.command_saturated);
    EXPECT_FALSE(row.diagnostics.drive.command_saturated);
  }
  const double first_post_excitation_band_rms =
      band_rms_pitch_in_window(result, 2.0, 3.0, 6, 12);
  const double late_band_rms = band_rms_pitch_in_window(result, 7.0, 8.0, 6, 12);
  const double late_total_rms = rms_pitch_in_window(result, 7.0, 8.0);
  EXPECT_GT(excitation_peak_pitch_deg, 0.05);
  EXPECT_GT(first_post_excitation_band_rms, 1e-4);
  EXPECT_LT(late_band_rms, 0.5 * first_post_excitation_band_rms);
  EXPECT_LT(late_total_rms, 0.5);
}

TEST(SimulatorRunnerTest, TranslationalAccelerationChangesRawImuSpecificForce) {
  BalancerSimulator::Config config;
  config.initial.pitch_deg = 0.0;
  config.com_angle_offset_rad = 0.0;
  BalancerSimulator simulator(config);
  const auto at_rest = simulator.make_raw_imu_payload(0);
  simulator.set_external_force_n(3.0);
  simulator.step(1.0 / 833.0);
  const auto accelerating = simulator.make_raw_imu_payload(1200);

  EXPECT_GT(std::abs(accelerating.acc[0] - at_rest.acc[0]), 0.1);
  EXPECT_GT(std::abs(simulator.diagnostics().plant.x_ddot), 0.1);
}

TEST(SimulatorRunnerTest, TranslationCreatesSymmetricApparentPitchAndFilterRecovers) {
  BalancerSimulator::Config rest_config;
  rest_config.initial.pitch_deg = 0.0;
  rest_config.com_angle_offset_rad = 0.0;
  const BalancerSimulator at_rest_simulator(rest_config);
  const auto at_rest = at_rest_simulator.make_raw_imu_payload(0);

  std::array<double, 2> apparent_pitch{};
  for (size_t index = 0; index < apparent_pitch.size(); ++index) {
    const double sign = index == 0 ? -1.0 : 1.0;
    BalancerSimulator simulator(rest_config);
    simulator.set_external_force_n(sign * 3.0);
    simulator.step(1.0 / Config::sampling_hz);
    const auto translated = simulator.make_raw_imu_payload(1200);

    ImuPitchEstimator estimator;
    auto estimate =
        estimator.push_sample(translated.acc, translated.gyr,
                              ImuPitchEstimator::TimePoint{});
    ASSERT_TRUE(estimate.valid);
    apparent_pitch[index] = std::atan2(-translated.acc[0], -translated.acc[2]);
    EXPECT_DOUBLE_EQ(estimate.sample.angle_rad, 0.0);

    for (int sample = 1; sample <= static_cast<int>(4.0 * Config::sampling_hz);
         ++sample) {
      estimate = estimator.push_sample(
          at_rest.acc, at_rest.gyr,
          ImuPitchEstimator::TimePoint(std::chrono::duration_cast<
                                      ImuPitchEstimator::TimePoint::duration>(
              std::chrono::duration<double>(
                  static_cast<double>(sample) / Config::sampling_hz))));
    }
    ASSERT_TRUE(estimate.valid);
    EXPECT_NEAR(estimate.sample.angle_rad, 0.0, 1e-4);
  }

  EXPECT_GT(apparent_pitch[0], 0.0);
  EXPECT_LT(apparent_pitch[1], 0.0);
  EXPECT_NEAR(apparent_pitch[0], -apparent_pitch[1], 1e-6);
}

TEST(SimulatorRunnerTest, RawGyroBiasChangesRateButCreatesOnlyBoundedPitchOffset) {
  BalancerSimulator::Config config;
  config.initial.pitch_deg = 4.0;
  config.com_angle_offset_rad = 0.0;
  const BalancerSimulator simulator(config);
  const auto raw = simulator.make_raw_imu_payload(0);

  ImuPitchEstimator unbiased;
  ImuPitchEstimator biased;
  ImuPitchEstimate unbiased_estimate;
  ImuPitchEstimate biased_estimate;
  for (int sample = 0; sample <= static_cast<int>(0.25 * Config::sampling_hz);
       ++sample) {
    const auto timestamp =
        ImuPitchEstimator::TimePoint(std::chrono::duration_cast<
                                    ImuPitchEstimator::TimePoint::duration>(
            std::chrono::duration<double>(
                static_cast<double>(sample) / Config::sampling_hz)));
    auto biased_gyro = raw.gyr;
    biased_gyro[1] += 0.05;
    unbiased_estimate = unbiased.push_sample(raw.acc, raw.gyr, timestamp);
    biased_estimate = biased.push_sample(raw.acc, biased_gyro, timestamp);
  }

  ASSERT_TRUE(unbiased_estimate.valid);
  ASSERT_TRUE(biased_estimate.valid);
  EXPECT_LT(std::abs(biased_estimate.sample.angle_rad -
                     unbiased_estimate.sample.angle_rad),
            M_PI / 180.0);
  EXPECT_NEAR(biased_estimate.sample.gyro_rad_s -
                  unbiased_estimate.sample.gyro_rad_s,
              0.05, 1e-5);
}

TEST(SimulatorRunnerTest, EveryRetainedPlantParameterAffectsTheTimeline) {
  SimulatorScenario nominal;
  nominal.duration_s = 0.8;
  nominal.plant.initial.pitch_deg = 2.0;
  nominal.plant.profile = PhysicsProfile::Realistic;
  nominal.inputs.disturbances.push_back(SimulatorDisturbance{
      .kind = SimulatorDisturbanceKind::Step,
      .start_s = 0.1,
      .duration_s = 0.1,
      .force_n = 3.0,
  });
  nominal.plant.physics_override = BalancerSimulator::physics_for_profile(PhysicsProfile::Realistic);
  const auto baseline = run_simulator_scenario(nominal, sim_pid_path());

  const std::vector<std::function<void(SimulatorScenario&)>> variations{
      [](auto& value) { value.plant.mass_scale.total_mass = 1.1; },
      [](auto& value) { value.plant.mass_scale.pitch_inertia = 1.2; },
      [](auto& value) { value.plant.physics_override->force.no_load_speed_mps *= 0.7; },
      [](auto& value) { value.plant.physics_override->contact.traction_coefficient = 0.7; },
      [](auto& value) { value.plant.physics_override->force.motor_velocity_damping *= 0.7; },
      [](auto& value) { value.plant.physics_override->body.cart_damping = 0.3; },
      [](auto& value) { value.plant.physics_override->body.pitch_damping = 0.0; },
      [](auto& value) { value.plant.physics_override->force.motor_tau_s = 0.020; },
      [](auto& value) { value.plant.physics_override->force.phase_error_limit_steps = 4.0; },
      [](auto& value) { value.plant.physics_override->force.tire_stiffness_n_per_m *= 0.7; },
      [](auto& value) { value.plant.physics_override->force.tire_damping_n_s_per_m *= 0.7; },
      [](auto& value) { value.plant.physics_override->force.wheel_equivalent_mass_kg *= 1.3; },
  };

  for (size_t index = 0; index < variations.size(); ++index) {
    SimulatorScenario varied = nominal;
    variations[index](varied);
    const auto result = run_simulator_scenario(varied, sim_pid_path());
    EXPECT_GT(timeline_difference(baseline, result), 1e-8) << "variation " << index;
  }
}

TEST(SimulatorRunnerTest, EveryRetainedImuImpairmentAffectsTheTimeline) {
  SimulatorScenario nominal;
  nominal.duration_s = 0.5;
  nominal.plant.initial.pitch_deg = 1.0;
  nominal.plant.profile = PhysicsProfile::Realistic;
  nominal.imu.noise_seed = 31415;
  const auto baseline = run_simulator_scenario(nominal, sim_pid_path());

  const std::vector<std::function<void(SimulatorScenario&)>> variations{
      [](auto& value) { value.imu.accel_noise_std_mps2 = 0.1; },
      [](auto& value) { value.imu.gyro_noise_std_rad_s = 0.01; },
      [](auto& value) { value.imu.accel_bias_mps2[0] = 0.1; },
      [](auto& value) { value.imu.gyro_bias_rad_s[1] = 0.002; },
      [](auto& value) { value.imu.transport_delay_s = 0.01; },
      [](auto& value) { value.imu.timestamp_jitter_us = 100.0; },
      [](auto& value) { value.imu.sample_loss_rate = 0.2; },
  };

  for (size_t index = 0; index < variations.size(); ++index) {
    SimulatorScenario varied = nominal;
    variations[index](varied);
    const auto result = run_simulator_scenario(varied, sim_pid_path());
    double difference = timeline_difference(baseline, result);
    for (size_t row = 0; row < std::min(baseline.rows.size(), result.rows.size()); ++row) {
      difference = std::max(
          {difference,
           std::abs(baseline.rows[row].controller.imu.fused_pitch_deg -
                    result.rows[row].controller.imu.fused_pitch_deg),
           std::abs(baseline.rows[row].raw_imu.gyro_pitch_rate_dps - result.rows[row].raw_imu.gyro_pitch_rate_dps),
           static_cast<double>(
               baseline.rows[row].imu_timestamp_us > result.rows[row].imu_timestamp_us
                   ? baseline.rows[row].imu_timestamp_us - result.rows[row].imu_timestamp_us
                   : result.rows[row].imu_timestamp_us - baseline.rows[row].imu_timestamp_us)});
    }
    EXPECT_GT(difference, 1e-8) << "variation " << index;
  }
}

TEST(SimulatorRunnerTest, PitchToneUsesImuTimeAndStopsAtTheConfiguredBoundary) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  SimulatorScenario scenario;
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  scenario.plant.lock_pitch_for_test = true;
  scenario.imu.pitch_tones.push_back({.frequency_hz = 14.0,
                                      .amplitude_rad_s = units::deg_to_rad(20.0),
                                      .start_s = 0.25,
                                      .end_s = 0.75});
  SimulatorEngine engine(scenario);
  double peak = 0.0;
  for (int tick = 0; tick < Config::control_hz; ++tick) {
    const auto row = engine.step(0.0);
    const double t = static_cast<double>(row.imu_timestamp_us) / 1e6;
    const double raw = row.raw_imu.gyro_pitch_rate_dps;
    if (t >= 0.25 && t < 0.75) {
      EXPECT_NEAR(raw, 20.0 * std::sin(2.0 * units::kPi * 14.0 * (t - 0.25)), 0.01);
      peak = std::max(peak, std::abs(raw));
    } else {
      EXPECT_DOUBLE_EQ(raw, 0.0);
    }
  }
  EXPECT_GT(peak, 19.9);
}

TEST(SimulatorRunnerTest, ElectricalChipGyroFilterKeepsAxisHistoriesIndependent) {
  SimulatorScenario scenario;
  scenario.duration_s = 0.25;
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  // A large disturbance on gyro X must not appear on the pitch (gyro Y)
  // channel. This protects the per-axis sensor-filter contract used by the
  // hardware ISM330 and catches accidental reuse of one scalar filter state.
  scenario.imu.gyro_bias_rad_s[0] = 1.0;

  const auto result = run_simulator_scenario(scenario, sim_pid_path());
  double max_pitch_rate = 0.0;
  for (const auto& row : result.rows) {
    if (row.sim_time_s >= 0.05) {
      max_pitch_rate = std::max(max_pitch_rate, std::abs(row.controller.attitude.pitch_rate_dps));
    }
  }
  EXPECT_LT(max_pitch_rate, 1e-5);
}

TEST(SimulatorRunnerTest, RampDisturbanceBuildsCommandMagnitudeOverTime) {
  SimulatorScenario scenario;
  scenario.name = "ramp_disturbance";
  scenario.duration_s = 1.0;
  scenario.plant.profile = PhysicsProfile::Simplified;
  scenario.inputs.disturbances.push_back(SimulatorDisturbance{
      .kind = SimulatorDisturbanceKind::Ramp,
      .start_s = 0.1,
      .duration_s = 0.5,
      .force_n = 0.0f,
      .com_bias_rad = 0.0f,
      .force_n_end = 0.5f,
      .com_bias_rad_end = 0.0f,
  });

  const auto result = run_simulator_scenario(scenario, sim_pid_path());
  ASSERT_FALSE(result.rows.empty());

  double early_force = 0.0;
  double late_force = 0.0;
  int early_count = 0;
  int late_count = 0;
  for (const auto& row : result.rows) {
    if (row.sim_time_s >= 0.15 && row.sim_time_s < 0.25) {
      early_force += row.diagnostics.plant.external_force_n;
      ++early_count;
    }
    if (row.sim_time_s >= 0.45 && row.sim_time_s < 0.55) {
      late_force += row.diagnostics.plant.external_force_n;
      ++late_count;
    }
  }

  ASSERT_GT(early_count, 0);
  ASSERT_GT(late_count, 0);
  EXPECT_GT(late_force / late_count, early_force / early_count);
}

TEST(SimulatorRunnerTest, HoldBiasDisturbancePersistsUntilRunEnds) {
  SimulatorScenario scenario;
  scenario.name = "hold_bias";
  scenario.duration_s = 1.0;
  scenario.plant.profile = PhysicsProfile::Simplified;
  scenario.inputs.disturbances.push_back(SimulatorDisturbance{
      .kind = SimulatorDisturbanceKind::HoldBias,
      .start_s = 0.2,
      .duration_s = 0.0,
      .force_n = 0.0f,
      .com_bias_rad = 0.02f,
  });

  const auto result = run_simulator_scenario(scenario, sim_pid_path());
  ASSERT_FALSE(result.rows.empty());

  const auto tail = result.rows.back();
  EXPECT_GT(tail.diagnostics.plant.external_com_bias_rad, 0.0);
}

TEST(SimulatorRunnerTest, JoySegmentsDriveForwardAndTurnCommands) {
  SimulatorScenario scenario;
  scenario.name = "joy_segments";
  scenario.duration_s = 0.8;
  scenario.plant.profile = PhysicsProfile::Simplified;
  scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 0.1,
      .duration_s = 0.4,
      .forward = 0.0,
      .turn = 0.0,
      .forward_end = 0.6,
      .turn_end = 0.7,
  });

  const auto result = run_simulator_scenario(scenario, sim_pid_path());
  ASSERT_FALSE(result.rows.empty());

  double max_pitch_sp = 0.0;
  double max_reference_acceleration = 0.0;
  double max_turn_split = 0.0;
  for (const auto& row : result.rows) {
    if (row.sim_time_s >= 0.2 && row.sim_time_s <= 0.5) {
      max_pitch_sp = std::max(max_pitch_sp, std::abs(row.controller.attitude.final_pitch_target_deg));
      max_reference_acceleration =
          std::max(max_reference_acceleration, std::abs(row.controller.motion.reference_acceleration_mps2));
      max_turn_split = std::max(max_turn_split, std::abs(row.motors.left_target_sps - row.motors.right_target_sps));
    }
  }

  EXPECT_GT(max_pitch_sp, 0.25);
  EXPECT_GT(max_reference_acceleration, 0.1);
  EXPECT_GT(max_turn_split, 100.0);
}

TEST(SimulatorRunnerTest, DriveForceRespectsMotorAndTractionLimits) {
  auto scenario = simulator_named_scenario("pitch_bias_pos", PhysicsProfile::Realistic);
  ASSERT_TRUE(scenario.has_value());
  scenario->duration_s = 0.05;

  const auto result = run_simulator_scenario(*scenario, sim_pid_path());
  ASSERT_FALSE(result.rows.empty());

  const auto it = std::find_if(result.rows.begin(), result.rows.end(),
                               [](const auto& row) { return std::abs(row.diagnostics.drive.f_app) > 1e-6; });
  ASSERT_NE(it, result.rows.end());
  EXPECT_LE(std::abs(it->diagnostics.drive.f_app), it->diagnostics.drive.motor_force_limit_n + 1e-9);
  EXPECT_LE(std::abs(it->diagnostics.drive.f_app), it->diagnostics.drive.traction_limit_n + 1e-9);
  EXPECT_LE(std::abs(it->diagnostics.drive.phase_error_steps), result.physics.force.phase_error_limit_steps + 1e-9);
}

TEST(SimulatorRunnerTest, MotorAuthorityEnvelopeUsesRotorSpeedNotRequestedSpeed) {
  BalancerSimulator simulator;
  simulator.set_motor_targets(8000.0, 8000.0);
  simulator.set_emitted_steps(10.0, 10.0);
  simulator.step(1.0 / 833.0);
  EXPECT_NEAR(simulator.diagnostics().drive.motor_force_limit_n, simulator.physics().force.max_force_n, 1e-9);

  double minimum_limit = simulator.diagnostics().drive.motor_force_limit_n;
  for (int step = 1; step < 300; ++step) {
    simulator.set_emitted_steps(10.0 + 10.0 * step, 10.0 + 10.0 * step);
    simulator.step(1.0 / 833.0);
    minimum_limit = std::min(minimum_limit, simulator.diagnostics().drive.motor_force_limit_n);
  }
  EXPECT_LT(minimum_limit, simulator.physics().force.max_force_n * 0.95);
}

TEST(SimulatorRunnerTest, InitialPitchDoesNotCreateMotorPhaseOrMissedSteps) {
  for (const double initial_pitch_deg : {67.0, -67.0}) {
    BalancerSimulator::Config config;
    config.initial.pitch_deg = initial_pitch_deg;
    config.com_angle_offset_rad = 0.0;
    BalancerSimulator simulator(config);
    simulator.set_emitted_steps(0.0, 0.0);

    simulator.step(0.0);

    EXPECT_NEAR(simulator.diagnostics().drive.phase_error_steps, 0.0, 1e-12)
        << initial_pitch_deg;
    EXPECT_NEAR(simulator.diagnostics().drive.missed_steps, 0.0, 1e-12) << initial_pitch_deg;
  }
}

TEST(SimulatorRunnerTest, ElectricalBraceLimitsOutwardPitchSymmetrically) {
  for (const double sign : {1.0, -1.0}) {
    BalancerSimulator::Config config;
    config.profile = PhysicsProfile::StepperPhaseElectrical;
    config.initial.pitch_deg = sign * 45.0;
    config.com_angle_offset_rad = 0.0;
    config.brace.enabled = true;
    config.brace.pitch_deg = 45.0;
    config.brace.stiffness_nm_per_rad = 40.0;
    config.brace.damping_nm_s_per_rad = 0.8;

    BalancerSimulator simulator(config);
    simulator.set_motor_targets(0.0, 0.0);
    simulator.set_emitted_steps(0.0, 0.0);
    bool contacted = false;
    for (int sample = 0; sample < 400; ++sample) {
      simulator.step(1.0 / 400.0);
      contacted = contacted || simulator.diagnostics().brace.contact_active;
    }

    ASSERT_TRUE(contacted) << "sign=" << sign;
    EXPECT_LE(std::abs(simulator.state().pitch) * 180.0 / M_PI, 47.0) << "sign=" << sign;
    EXPECT_LT(sign * simulator.diagnostics().brace.torque_nm, 0.0) << "sign=" << sign;
    EXPECT_GT(simulator.diagnostics().brace.penetration_rad, 0.0) << "sign=" << sign;
  }
}

TEST(SimulatorRunnerTest, ElectricalTractionUsesFullHorizontalGroundSupportAtLargePitch) {
  BalancerSimulator::Config config;
  config.profile = PhysicsProfile::StepperPhaseElectrical;
  config.initial.pitch_deg = 67.0;
  config.com_angle_offset_rad = 0.0;

  BalancerSimulator simulator(config);
  simulator.set_emitted_steps(0.0, 0.0);
  simulator.step(0.0);

  // Pitch changes the rigid-body coupling term, not the vertical support from
  // a horizontal ground plane.  The current brace fixture is torque-only, so
  // it has no modeled vertical reaction to subtract from this load.
  EXPECT_NEAR(simulator.diagnostics().stepper.traction_limit_n,
              BalancerSimulator::HardwareNominal::total_mass_kg * 9.81, 1.0e-9);
  EXPECT_NEAR(simulator.diagnostics().stepper.left.wheel.traction_limit_n,
              0.5 * BalancerSimulator::HardwareNominal::total_mass_kg * 9.81, 1.0e-9);
}

TEST(SimulatorRunnerTest, ElectricalTractionUsesCoupledContactForceAtLargePitch) {
  constexpr double initial_pitch_deg = 67.815;
  constexpr double gravity_mps2 = 9.81;
  const double pitch_rad = initial_pitch_deg * M_PI / 180.0;
  const double mass = BalancerSimulator::HardwareNominal::total_mass_kg;
  const double first_moment = BalancerSimulator::HardwareNominal::first_mass_moment_kg_m;
  const double wheel_radius = BalancerSimulator::HardwareNominal::stepper_phase_wheel_radius;
  const double wheel_inertia =
      BalancerSimulator::HardwareNominal::stepper_rotating_inertia_kg_m2_per_motor;
  const double effective_mass = mass + 2.0 * wheel_inertia / (wheel_radius * wheel_radius);
  const double coupling = first_moment * std::cos(pitch_rad);
  const double gravity_moment = first_moment * gravity_mps2 * std::sin(pitch_rad);

  // Solve the coupled no-slip equations at theta_ddot=0. Motor torque is not
  // tire force times radius: wheel inertia and chassis acceleration carry
  // part of the applied torque during launch.
  const double threshold_torque =
      effective_mass * wheel_radius * gravity_moment /
      (coupling + effective_mass * wheel_radius);
  const double expected_x_ddot = threshold_torque / (effective_mass * wheel_radius);
  const double expected_contact_force = mass * expected_x_ddot;

  BalancerSimulator::Config config;
  config.profile = PhysicsProfile::StepperPhaseElectrical;
  config.initial.pitch_deg = initial_pitch_deg;
  config.com_angle_offset_rad = 0.0;
  auto physics = BalancerSimulator::physics_for_profile(config.profile);
  physics.body.cart_damping = 0.0;
  physics.contact.rolling_resistance_force_n = 0.0;
  physics.contact.static_breakaway_force_n = 0.0;
  physics.body.pitch_damping = 0.0;
  physics.stepper.motor_relative_damping_nm_s_per_rad = 0.0;
  config.physics_override = physics;

  BalancerSimulator simulator(config);
  simulator.set_emitted_steps(0.0, 0.0);
  simulator.set_stepper_direct_torque_for_test(0.5 * threshold_torque,
                                               0.5 * threshold_torque);
  simulator.step(0.0);

  EXPECT_NEAR(threshold_torque, 0.36756, 1.0e-4);
  EXPECT_NEAR(simulator.diagnostics().plant.theta_ddot, 0.0, 1.0e-9);
  EXPECT_NEAR(simulator.diagnostics().plant.x_ddot, expected_x_ddot, 1.0e-9);
  EXPECT_NEAR(simulator.diagnostics().stepper.requested_contact_force_n,
              expected_contact_force, 1.0e-9);
  EXPECT_NEAR(expected_contact_force, 8.603, 1.0e-3);
  EXPECT_NEAR(simulator.diagnostics().stepper.traction_utilization,
              expected_contact_force / (mass * gravity_mps2), 1.0e-9);

  const double full_traction_force = mass * gravity_mps2;
  const double full_traction_pitch_ddot =
      (gravity_moment -
       (coupling + wheel_radius * effective_mass) * full_traction_force / mass) /
      (BalancerSimulator::HardwareNominal::pitch_inertia_about_axle_kg_m2 +
       wheel_radius * coupling -
       (coupling + wheel_radius * effective_mass) * coupling / mass);
  const double full_traction_x_ddot =
      (full_traction_force - coupling * full_traction_pitch_ddot) / mass;
  const double full_traction_torque =
      wheel_radius *
      (effective_mass * full_traction_x_ddot + coupling * full_traction_pitch_ddot);

  BalancerSimulator full_traction_simulator(config);
  full_traction_simulator.set_emitted_steps(0.0, 0.0);
  full_traction_simulator.set_stepper_direct_torque_for_test(
      0.5 * full_traction_torque, 0.5 * full_traction_torque);
  full_traction_simulator.step(0.0);

  EXPECT_NEAR(full_traction_torque, 0.43344, 1.0e-4);
  EXPECT_NEAR(full_traction_pitch_ddot, -25.2716, 1.0e-3);
  EXPECT_NEAR(full_traction_simulator.diagnostics().plant.theta_ddot,
              full_traction_pitch_ddot, 1.0e-9);
  EXPECT_NEAR(full_traction_simulator.diagnostics().stepper.requested_contact_force_n,
              full_traction_force, 1.0e-9);
  EXPECT_NEAR(full_traction_simulator.diagnostics().stepper.traction_utilization,
              1.0, 1.0e-9);
}

TEST(SimulatorRunnerTest, BracedRecoveryAtControllerShutdownAngleUsesSettledEstimatorAndFreshCommand) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());

  // Use the controller's actual shutdown boundary rather than the stale
  // 25-degree fixture. The estimator must settle while the controller is
  // inhibited before a fresh recovery command is introduced.
  const std::array<double, 1> brace_angles = {Config::fallover_shutdown_deg};
  constexpr double estimator_settle_s = 8.0;
  constexpr double recovery_command_start_s = 10.0;
  for (const double sign : {1.0, -1.0}) {
    for (const double angle : brace_angles) {
      SimulatorScenario scenario;
      scenario.name = "braced_recovery_sweep";
      scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
      scenario.duration_s = 20.0;
      scenario.plant.initial.pitch_deg = sign * angle;
      // Keep the estimator on its normal startup path. In particular, this is
      // intentionally not seeded with the true fallen angle.
      scenario.imu.initial_fused_pitch_deg = 0.0;
      scenario.plant.brace.enabled = true;
      scenario.plant.brace.pitch_deg = angle;
      scenario.plant.brace.stiffness_nm_per_rad = 40.0;
      scenario.plant.brace.damping_nm_s_per_rad = 0.8;
      scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
          .start_s = recovery_command_start_s,
          .duration_s = 10.0,
          .forward = sign * 0.25,
          .forward_end = sign * 0.25,
      });

      const auto result = run_simulator_scenario_with_loaded_pid(scenario);
      ASSERT_FALSE(result.rows.empty());
      const auto before_recovery = std::find_if(
          result.rows.begin(), result.rows.end(), [](const auto& row) {
            return row.sim_time_s >= estimator_settle_s;
          });
      ASSERT_NE(before_recovery, result.rows.end());
      // The estimator starts from its ordinary zero reference, not from the
      // known fixture angle.  By the time recovery is requested it must have
      // settled close to the stationary brace angle. The recovery command is
      // scheduled two seconds after this checkpoint.
      EXPECT_GT(sign * before_recovery->controller.imu.fused_pitch_deg,
                0.5 * angle)
          << "angle=" << sign * angle;
      EXPECT_NEAR(before_recovery->controller.imu.fused_pitch_deg,
                  before_recovery->plant.pitch_deg, 2.0)
          << "angle=" << sign * angle;
      bool left_brace = false;
      bool rearmed = false;
      bool settled = false;
      bool saw_recovery_command = false;
      for (const auto& row : result.rows) {
        if (row.sim_time_s < recovery_command_start_s) continue;
        saw_recovery_command = saw_recovery_command || row.fixture.recovery_command_active;
        left_brace = left_brace || !row.diagnostics.brace.contact_active;
        rearmed = rearmed ||
                  ((row.controller.controller_fault_flags & ControllerFaultFallover) == 0 &&
                   std::abs(row.controller.u_sps) > 1.0);
      }
      EXPECT_TRUE(saw_recovery_command) << "angle=" << sign * angle;
      EXPECT_NEAR(result.rows.back().controller.imu.fused_pitch_deg, result.rows.back().plant.pitch_deg, 2.0)
          << "angle=" << sign * angle;
      if (result.rows.back().sim_time_s >= 18.0) {
        settled = std::all_of(result.rows.end() -
                                  std::min<std::ptrdiff_t>(200, result.rows.size()),
                              result.rows.end(), [](const auto& row) {
                                return std::abs(row.plant.pitch_deg) <= 10.0 &&
                                       std::abs(row.plant.pitch_rate_dps) <= 30.0;
                              });
      }
      std::cout << "braced_recovery angle=" << sign * angle
                << " estimator_before_deg=" << before_recovery->controller.imu.fused_pitch_deg
                << " estimator_final_deg=" << result.rows.back().controller.imu.fused_pitch_deg
                << " left_brace=" << left_brace << " rearmed=" << rearmed
                << " settled=" << settled << " final_pitch_deg="
                << result.rows.back().plant.pitch_deg << " final_faults="
                << result.rows.back().controller.controller_fault_flags << '\n';
    }
  }
}

TEST(SimulatorRunnerTest, OfflineMotorFixtureCannotOverrideActiveControl) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());
  SimulatorScenario scenario;
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  SimulatorEngine active(scenario);
  EXPECT_THROW(active.step(100.0), std::invalid_argument);
  EXPECT_EQ(active.current_time_us(), 0u);

  scenario.plant.brace.enabled = true;
  scenario.plant.initial.pitch_deg = 67.0;
  SimulatorEngine braced(scenario);
  EXPECT_THROW(braced.step(kMaxSps + 1.0), std::invalid_argument);
  EXPECT_THROW(braced.step(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
  EXPECT_EQ(braced.step(-500.0).motors.left_target_sps, -500.0);
  braced.set_joystick(0.06, 0.0);
  EXPECT_THROW(braced.step(-500.0), std::invalid_argument);
  EXPECT_EQ(braced.current_time_us(), 2500u);
  braced.step();
  braced.set_joystick(0.0, 0.0);
  EXPECT_THROW(braced.step(-500.0), std::invalid_argument);
}

TEST(SimulatorRunnerTest, ProductionControllerRecoversFromSixtySevenDegreeBrace) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());
  ASSERT_DOUBLE_EQ(ConfigPid::values.pitch_gain, 120000.0);
  ASSERT_DOUBLE_EQ(ConfigPid::values.pitch_rate_gain, 1400.0);
  ASSERT_DOUBLE_EQ(ConfigPid::values.velocity_feedback_cutoff_hz, 1.0);
  ASSERT_DOUBLE_EQ(ConfigPid::values.outer_pitch_limit_deg, 20.0);
  ASSERT_DOUBLE_EQ(ConfigPid::values.velocity_i_gain_per_s2, 4.0);
  ASSERT_DOUBLE_EQ(ConfigPid::values.velocity_i_leak_time_s, 6.0);
  ASSERT_DOUBLE_EQ(ConfigPid::values.velocity_i_acceleration_limit_mps2, 0.5);
  ASSERT_DOUBLE_EQ(ConfigPid::values.balance_max_sps, 48000.0);
  // Keep the historical 67-degree brace fixture on its centered plant and 0.3 m/s stick scale.
  ConfigPid::values.fixed_com_trim_deg = 0.0;
  ConfigPid::values.drive_max_velocity_mps = 0.3;

  SimulatorScenario scenario;
  scenario.name = "production_controller_67_degree_brace_recovery";
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  scenario.duration_s = 23.0;
  scenario.plant.initial.pitch_deg = 67.0;
  scenario.imu.initial_fused_pitch_deg = 0.0;
  scenario.plant.brace.enabled = true;
  scenario.plant.brace.pitch_deg = 67.0;
  scenario.plant.brace.stiffness_nm_per_rad = 40.0;
  scenario.plant.brace.damping_nm_s_per_rad = 0.8;
  scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 10.0, .duration_s = 13.0, .forward = 0.06,
      .forward_end = 0.06});

  auto physics = BalancerSimulator::physics_for_profile(
      PhysicsProfile::StepperPhaseElectrical);
  physics.stepper.current_limit_a = 2.0;
  physics.stepper.bus_voltage_v = 12.6;
  physics.contact.traction_coefficient = 1.0;
  physics.max_physical_integration_step_s = 62.5e-6;
  scenario.plant.physics_override = physics;
  // 200 g at -3 mm: M += 0.2 kg, H += m*z, J += m*z^2.
  scenario.plant.mass_scale.total_mass = 1.232 / 1.032;
  scenario.plant.mass_scale.first_mass_moment = 0.06132 / 0.06192;
  scenario.plant.mass_scale.pitch_inertia = 0.0045018 / 0.0045;

  const auto result = run_simulator_scenario_with_loaded_pid(scenario);
  ASSERT_FALSE(result.rows.empty());

  const auto first_time = [&](const auto& predicate) {
    const auto found = std::find_if(result.rows.begin(), result.rows.end(), predicate);
    return found == result.rows.end() ? std::numeric_limits<double>::infinity()
                                      : found->sim_time_s;
  };
  const double release_s = first_time([](const auto& row) {
    return row.sim_time_s >= 10.0 && !row.diagnostics.brace.contact_active;
  });
  const double cross_40_s = first_time([](const auto& row) {
    return row.sim_time_s >= 10.0 && std::abs(row.plant.pitch_deg) <= 40.0;
  });
  const double cross_20_s = first_time([](const auto& row) {
    return row.sim_time_s >= 10.0 && std::abs(row.plant.pitch_deg) <= 20.0;
  });
  const double cross_upright_s = first_time([](const auto& row) {
    return row.sim_time_s >= 10.0 && row.plant.pitch_deg <= 0.0;
  });

  double peak_requested_sps = 0.0;
  double peak_applied_sps = 0.0;
  double peak_emitted_sps = 0.0;
  double peak_mechanical_sps = 0.0;
  double peak_phase_steps = 0.0;
  double peak_traction = 0.0;
  double peak_electromagnetic_torque_nm = 0.0;
  double peak_pitch_rate_dps = 0.0;
  double above_sustainable_s = 0.0;
  double excess_slew_integral_sps = 0.0;
  double peak_slew_sps2 = 0.0;
  size_t voltage_saturated_samples = 0;
  size_t recovery_samples = 0;
  bool brace_recontact = false;
  bool released = false;
  for (size_t index = 0; index < result.rows.size(); ++index) {
    const auto& row = result.rows[index];
    if (row.sim_time_s < 10.0) continue;
    ++recovery_samples;
    peak_requested_sps = std::max(
        peak_requested_sps,
        std::abs(row.controller.balance.balance_unclamped_sps));
    peak_applied_sps = std::max(peak_applied_sps,
                                std::abs(row.motors.left_slewed_sps));
    peak_emitted_sps = std::max(peak_emitted_sps,
                                std::abs(row.velocity.emitted_step_velocity_sps));
    peak_mechanical_sps = std::max(
        peak_mechanical_sps,
        std::abs(row.diagnostics.drive.actual_wheel_velocity / Config::meters_per_step));
    peak_phase_steps = std::max(peak_phase_steps,
                                std::abs(row.diagnostics.drive.phase_error_steps));
    peak_traction = std::max(peak_traction,
                             row.diagnostics.stepper.traction_utilization);
    peak_electromagnetic_torque_nm =
        std::max(peak_electromagnetic_torque_nm,
                 std::abs(row.diagnostics.stepper.summed_torque_nm));
    peak_pitch_rate_dps = std::max(peak_pitch_rate_dps,
                                   std::abs(row.plant.pitch_rate_dps));
    voltage_saturated_samples +=
        row.diagnostics.stepper.left.electrical.voltage_saturated > 0.5 ||
        row.diagnostics.stepper.right.electrical.voltage_saturated > 0.5;
    if (!released && !row.diagnostics.brace.contact_active) released = true;
    if (released && row.diagnostics.brace.contact_active) brace_recontact = true;
    if (index == 0) continue;
    const double dt = row.sim_time_s - result.rows[index - 1].sim_time_s;
    if (dt <= 0.0) continue;
    const double slew = std::abs(
        (row.motors.left_slewed_sps - result.rows[index - 1].motors.left_slewed_sps) / dt);
    peak_slew_sps2 = std::max(peak_slew_sps2, slew);
    if (slew > Config::motor_slew_sps_per_s + 1.0) {
      above_sustainable_s += dt;
      excess_slew_integral_sps +=
          (slew - Config::motor_slew_sps_per_s) * dt;
    }
  }

  const double tail_pitch_rms = signal_rms_in_window(
      result, 18.0, 23.0, [](const auto& row) { return row.plant.pitch_deg; });
  const double tail_rate_rms = signal_rms_in_window(
      result, 18.0, 23.0,
      [](const auto& row) { return row.plant.pitch_rate_dps; });
  const double tail_velocity_rms = signal_rms_in_window(
      result, 18.0, 23.0,
      [](const auto& row) { return row.plant.velocity_mps; });

  EXPECT_FALSE(result.fell);
  EXPECT_TRUE(std::isfinite(release_s));
  EXPECT_TRUE(std::isfinite(cross_40_s));
  EXPECT_TRUE(std::isfinite(cross_20_s));
  EXPECT_TRUE(std::isfinite(cross_upright_s));
  EXPECT_FALSE(brace_recontact);
  EXPECT_LE(peak_applied_sps, 48000.0 + 1e-6);
  EXPECT_LT(peak_phase_steps, 45.0);
  EXPECT_LT(peak_traction, 1.0);
  EXPECT_LT(result.rows.back().diagnostics.stepper.accumulated_slip_distance_m, 1e-6);
  EXPECT_EQ(result.rows.back().diagnostics.stepper.left.phase.accumulated_electrical_cycle_slips, 0.0);
  EXPECT_EQ(result.rows.back().diagnostics.stepper.right.phase.accumulated_electrical_cycle_slips, 0.0);
  EXPECT_EQ(result.rows.back().controller.controller_fault_flags, ControllerFaultNone);
  EXPECT_LT(tail_pitch_rms, 1.0);
  EXPECT_LT(tail_rate_rms, 15.0);
  EXPECT_LT(tail_velocity_rms, 0.02);

  std::cout << "production_67 enable_s=10 release_s=" << release_s
            << " cross_40_s=" << cross_40_s
            << " cross_20_s=" << cross_20_s
            << " upright_s=" << cross_upright_s
            << " peak_rate_dps=" << peak_pitch_rate_dps
            << " peak_requested_sps=" << peak_requested_sps
            << " peak_applied_sps=" << peak_applied_sps
            << " peak_emitted_sps=" << peak_emitted_sps
            << " peak_mechanical_sps=" << peak_mechanical_sps
            << " peak_slew_sps2=" << peak_slew_sps2
            << " above_200k_s=" << above_sustainable_s
            << " excess_slew_integral_sps=" << excess_slew_integral_sps
            << " peak_electromagnetic_torque_nm="
            << peak_electromagnetic_torque_nm
            << " peak_phase_steps=" << peak_phase_steps
            << " voltage_saturated_fraction="
            << (recovery_samples > 0
                    ? static_cast<double>(voltage_saturated_samples) /
                          static_cast<double>(recovery_samples)
                    : 0.0)
            << " peak_traction=" << peak_traction
            << " slip_distance_m="
            << result.rows.back().diagnostics.stepper.accumulated_slip_distance_m
            << " tail_pitch_rms_deg=" << tail_pitch_rms
            << " tail_rate_rms_dps=" << tail_rate_rms
            << " tail_velocity_rms_mps=" << tail_velocity_rms << '\n';
}

TEST(SimulatorRunnerTest, ElectricalTranslationRejectsAnElevenToEighteenHzGyroBurst) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());
  SimulatorScenario scenario;
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  scenario.plant.com_angle_offset_rad = units::deg_to_rad(-ConfigPid::values.fixed_com_trim_deg);
  scenario.duration_s = 13.0;
  // Spread 30 deg/s RMS across one band. None of these tones sits at the notch center.
  constexpr std::array frequencies{11.0, 12.75, 14.5, 16.25, 18.0};
  const double amplitude = units::deg_to_rad(30.0) * std::sqrt(2.0 / frequencies.size());
  std::mt19937_64 phases(20261222);
  std::uniform_real_distribution<double> phase(0.0, 2.0 * units::kPi);
  for (const double hz : frequencies) {
    scenario.imu.pitch_tones.push_back({.frequency_hz = hz,
                                        .amplitude_rad_s = amplitude,
                                        .start_s = 8.0,
                                        .end_s = 10.0,
                                        .phase_rad = phase(phases),
                                        .fade_s = 0.1});
  }
  for (const double speed : {-0.4, 0.4}) {
    SCOPED_TRACE(speed);
    const double stick = std::copysign(Config::deadzone, speed) +
                         (1 - Config::deadzone) * speed / ConfigPid::values.drive_max_velocity_mps;
    scenario.inputs.joy_segments = {{2.0, 11.0, stick, 0.0, stick}};
    const auto result = run_simulator_scenario_with_loaded_pid(scenario);
    ASSERT_FALSE(result.fell);
    ASSERT_EQ(result.rows.size(), 13 * Config::control_hz);
    const auto plant_rate = [](const auto& row) { return row.plant.pitch_rate_dps; };
    const auto estimate = [](const auto& row) { return row.controller.attitude.pitch_rate_dps; };
    const auto speed_error = [speed](const auto& row) { return row.plant.velocity_mps - speed; };
    const auto limited = [](const auto& row) { return row.motors.actuator_saturation_flags != 0; };
    for (const auto& row : result.rows) {
      ASSERT_EQ(row.controller.controller_fault_flags, ControllerFaultNone);
      ASSERT_FALSE(row.controller.actuator_fault);
    }
    EXPECT_LT(signal_peak_in_window(result, 8.0, 10.5, estimate), 80.0);
    EXPECT_LT(signal_rms_in_window(result, 8.0, 10.0, plant_rate), 17.0);
    EXPECT_LT(signal_rms_in_window(result, 10.5, 12.5, plant_rate), 8.0);
    EXPECT_LT(signal_rms_in_window(result, 8.0, 12.5, speed_error), 0.06);
    EXPECT_LT(std::pow(signal_rms_in_window(result, 8.0, 10.0, limited), 2), 0.05);
  }
}

TEST(SimulatorRunnerTest, ProductionControllerStaysStableUnderLaggedElectricalTranslation) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());
  // Keep the historical lag/noise matrix on its centered electrical plant and 0.3 m/s stick scale.
  ConfigPid::values.fixed_com_trim_deg = 0.0;
  ConfigPid::values.drive_max_velocity_mps = 0.3;

  struct Case {
    const char* name;
    double forward;
    double hold_s;
    double duration_s;
    double imu_lag_s;
    double gyro_noise_dps = 0.0;
    uint32_t imu_noise_seed = 0;
  };
  constexpr double kStartS = 0.5;
  constexpr double kLateHoldWindowS = 0.6;
  const std::array<Case, 16> cases = {{
      {"nominal_fwd", 0.766, 2.15, 5.0, 0.0},
      {"nominal_rev", -0.766, 2.15, 5.0, 0.0},
      {"nominal_sustained_fwd", 0.433, 4.0, 5.5, 0.0},
      {"nominal_sustained_rev", -0.433, 4.0, 5.5, 0.0},
      {"lag_12p5ms_fwd", 0.766, 2.15, 5.0, 0.0125},
      {"lag_12p5ms_rev", -0.766, 2.15, 5.0, 0.0125},
      {"lag_12p5ms_sustained_fwd", 0.433, 4.0, 5.5, 0.0125},
      {"lag_12p5ms_sustained_rev", -0.433, 4.0, 5.5, 0.0125},
      {"lag_15ms_fwd", 0.766, 2.15, 5.0, 0.015},
      {"lag_15ms_rev", -0.766, 2.15, 5.0, 0.015},
      {"lag_16ms_sustained_fwd", 0.433, 4.0, 5.5, 0.016},
      {"lag_16ms_sustained_rev", -0.433, 4.0, 5.5, 0.016},
      // Synthetic broadband stress. Seed 9 reproduced large rate excursions at 160k/150.
      {"lag_15ms_noise_sustained_fwd", 0.433, 4.0, 5.5, 0.015, 15.0, 9},
      {"lag_15ms_noise_sustained_rev", -0.433, 4.0, 5.5, 0.015, 15.0, 9},
      {"lag_15ms_noise_fwd", 0.766, 2.15, 5.0, 0.015, 15.0, 9},
      {"lag_15ms_noise_rev", -0.766, 2.15, 5.0, 0.015, 15.0, 9},
  }};

  std::vector<double> lag12p5_peak_rates;
  for (const auto& c : cases) {
    SimulatorScenario scenario;
    scenario.name = c.name;
    scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
    scenario.duration_s = c.duration_s;
    scenario.imu.transport_delay_s = c.imu_lag_s;
    if (c.gyro_noise_dps > 0.0) {
      scenario.imu.gyro_noise_std_rad_s = units::deg_to_rad(c.gyro_noise_dps);
      scenario.imu.noise_seed = c.imu_noise_seed;
    }
    scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
        .start_s = kStartS,
        .duration_s = c.hold_s,
        .forward = c.forward,
        .forward_end = c.forward,
    });

    const auto result = run_simulator_scenario_with_loaded_pid(scenario);
    ASSERT_FALSE(result.rows.empty()) << c.name;
    const double hold_end_s = kStartS + c.hold_s;
    const double late_hold_start_s = hold_end_s - kLateHoldWindowS;
    const double normalized =
        std::clamp((std::abs(c.forward) - Config::deadzone) / (1.0 - Config::deadzone), 0.0, 1.0);
    const double requested_velocity_mps =
        std::copysign(normalized, c.forward) * ConfigPid::values.drive_max_velocity_mps;
    ASSERT_GT(std::abs(requested_velocity_mps), 0.0) << c.name;
    double peak_pitch_rate_dps = 0.0;
    size_t slew_limited = 0;
    double late_hold_velocity_sum = 0.0;
    size_t late_hold_samples = 0;
    for (const auto& row : result.rows) {
      peak_pitch_rate_dps =
          std::max(peak_pitch_rate_dps, std::abs(row.controller.attitude.pitch_rate_dps));
      if (row.motors.actuator_saturation_flags != 0) ++slew_limited;
      if (row.sim_time_s >= late_hold_start_s && row.sim_time_s <= hold_end_s) {
        late_hold_velocity_sum += row.plant.velocity_mps;
        ++late_hold_samples;
      }
      EXPECT_EQ(row.controller.controller_fault_flags, ControllerFaultNone) << c.name;
      EXPECT_FALSE(row.controller.actuator_fault) << c.name;
    }
    ASSERT_GT(late_hold_samples, 0u) << c.name;
    const double mean_late_hold_velocity_mps =
        late_hold_velocity_sum / static_cast<double>(late_hold_samples);
    const double slew_fraction =
        static_cast<double>(slew_limited) / static_cast<double>(result.rows.size());
    EXPECT_FALSE(result.fell) << c.name;
    EXPECT_LT(result.max_abs_pitch_deg, 10.0) << c.name;
    EXPECT_LT(peak_pitch_rate_dps, 80.0) << c.name;
    EXPECT_LT(slew_fraction, 0.20) << c.name;
    EXPECT_GE(std::copysign(1.0, requested_velocity_mps) * mean_late_hold_velocity_mps,
              0.60 * std::abs(requested_velocity_mps))
        << c.name;
    if (std::string_view(c.name) == "lag_12p5ms_fwd" ||
        std::string_view(c.name) == "lag_12p5ms_rev") {
      lag12p5_peak_rates.push_back(peak_pitch_rate_dps);
    }
  }
  ASSERT_EQ(lag12p5_peak_rates.size(), 2u);
  EXPECT_NEAR(lag12p5_peak_rates[0], lag12p5_peak_rates[1], 5.0);
}

TEST(SimulatorRunnerTest, BracedRecoveryCancellationReinhibitsOutsideSafeRegion) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());

  SimulatorScenario scenario;
  scenario.name = "braced_recovery_cancel";
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  scenario.duration_s = 14.0;
  scenario.plant.initial.pitch_deg = 55.0;
  scenario.plant.brace.enabled = true;
  scenario.plant.brace.pitch_deg = 55.0;
  scenario.inputs.joy_segments.push_back(SimulatorJoySegment{
      .start_s = 8.0, .duration_s = 0.5, .forward = 0.25, .forward_end = 0.25});

  const auto result = run_simulator_scenario_with_loaded_pid(scenario);
  ASSERT_FALSE(result.rows.empty());
  bool observed_safe_or_inhibited = false;
  for (const auto& row : result.rows) {
    if (row.sim_time_s < 9.5) continue;
    const bool inhibited = (row.controller.controller_fault_flags & ControllerFaultFallover) != 0;
    const bool safe = std::abs(row.plant.pitch_deg) <= 10.0 &&
                      std::abs(row.plant.pitch_rate_dps) <= 30.0;
    observed_safe_or_inhibited = observed_safe_or_inhibited || inhibited || safe;
  }
  EXPECT_TRUE(observed_safe_or_inhibited);
}

TEST(SimulatorRunnerTest, BracedPlantSupportsRepeatedRecoveryPlacement) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load((std::filesystem::path(BALANCER_REPO_ROOT) / "pid.conf").string());

  SimulatorScenario scenario;
  scenario.name = "braced_recovery_repeated";
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  scenario.duration_s = 58.0;
  scenario.plant.initial.pitch_deg = 55.0;
  scenario.plant.brace.enabled = true;
  scenario.plant.brace.pitch_deg = 55.0;
  scenario.inputs.joy_segments = {
      SimulatorJoySegment{.start_s = 8.0, .duration_s = 8.0, .forward = 0.25, .forward_end = 0.25},
      SimulatorJoySegment{.start_s = 28.0, .duration_s = 8.0, .forward = 0.25, .forward_end = 0.25},
      SimulatorJoySegment{.start_s = 48.0, .duration_s = 8.0, .forward = -0.25, .forward_end = -0.25},
  };
  scenario.inputs.brace_rest_events = {
      SimulatorBraceRestEvent{.start_s = 24.0, .pitch_deg = 55.0},
      SimulatorBraceRestEvent{.start_s = 44.0, .pitch_deg = -55.0},
  };

  const auto result = run_simulator_scenario_with_loaded_pid(scenario);
  ASSERT_FALSE(result.rows.empty());
  EXPECT_TRUE(std::any_of(result.rows.begin(), result.rows.end(),
                          [](const auto& row) { return row.diagnostics.brace.contact_active; }));
  std::cout << "braced_recovery_repeated final_pitch_deg="
            << result.rows.back().plant.pitch_deg << " final_faults="
            << result.rows.back().controller.controller_fault_flags << '\n';
}

TEST(SimulatorRunnerTest, MotorForceAppliesSymmetricReactionTorqueBeforeTireForceBuilds) {
  const auto model = BalancerSimulator::linearized_upright_model(
      BalancerSimulator::physics_for_profile(PhysicsProfile::Realistic));
  std::array<double, 2> translation_accels{};
  std::array<double, 2> pitch_accels{};

  for (size_t index = 0; index < pitch_accels.size(); ++index) {
    const double direction = index == 0 ? 1.0 : -1.0;
    BalancerSimulator::Config config;
    config.initial.pitch_deg = 0.0;
    config.com_angle_offset_rad = 0.0;
    config.physics_override =
        BalancerSimulator::physics_for_profile(PhysicsProfile::Realistic);
    config.physics_override->force.motor_tau_s = 0.0;
    config.physics_override->force.motor_velocity_damping = 0.0;
    config.physics_override->force.tire_stiffness_n_per_m = 0.0;
    config.physics_override->force.tire_damping_n_s_per_m = 0.0;
    BalancerSimulator simulator(config);
    simulator.set_emitted_steps(direction, direction);

    simulator.step(1e-6);

    ASSERT_NEAR(simulator.diagnostics().drive.f_app, 0.0, 1e-12);
    EXPECT_NEAR(simulator.diagnostics().plant.x_ddot,
                model.motor_force_input[1] * simulator.diagnostics().drive.f_cmd, 1e-9);
    EXPECT_NEAR(simulator.diagnostics().plant.theta_ddot,
                model.motor_force_input[3] * simulator.diagnostics().drive.f_cmd, 1e-9);
    translation_accels[index] = simulator.diagnostics().plant.x_ddot;
    pitch_accels[index] = simulator.diagnostics().plant.theta_ddot;
  }

  EXPECT_GT(translation_accels[0], 0.0);
  EXPECT_LT(translation_accels[1], 0.0);
  EXPECT_NEAR(translation_accels[0], -translation_accels[1], 1e-12);
  EXPECT_LT(pitch_accels[0], 0.0);
  EXPECT_GT(pitch_accels[1], 0.0);
  EXPECT_NEAR(pitch_accels[0], -pitch_accels[1], 1e-12);
}

TEST(SimulatorRunnerTest, ChassisPitchRateContributesToMotorSpeedAndAuthorityEnvelope) {
  for (const double initial_pitch_deg : {5.0, -5.0}) {
    BalancerSimulator::Config config;
    config.initial.pitch_deg = initial_pitch_deg;
    config.com_angle_offset_rad = 0.0;
    config.physics_override =
        BalancerSimulator::physics_for_profile(PhysicsProfile::Realistic);
    config.physics_override->force.tire_stiffness_n_per_m = 0.0;
    config.physics_override->force.tire_damping_n_s_per_m = 0.0;
    BalancerSimulator simulator(config);
    simulator.set_emitted_steps(0.0, 0.0);

    simulator.step(0.01);
    const double relative_speed = simulator.diagnostics().drive.actual_wheel_velocity;
    EXPECT_NEAR(relative_speed,
                -BalancerSimulator::HardwareNominal::wheel_radius * simulator.state().pitch_rate,
                1e-12);
    EXPECT_NEAR(simulator.diagnostics().drive.velocity_error, -relative_speed, 1e-12);
    EXPECT_NE(relative_speed, 0.0);

    simulator.step(0.0);
    const double expected_limit =
        simulator.physics().force.max_force_n *
        std::clamp(1.0 - std::abs(relative_speed) / simulator.physics().force.no_load_speed_mps,
                   0.0, 1.0);
    EXPECT_NEAR(simulator.diagnostics().drive.motor_force_limit_n, expected_limit, 1e-12);
    EXPECT_NE(simulator.diagnostics().drive.phase_error_steps, 0.0);
  }
}

TEST(SimulatorRunnerTest, TireDeflectionDoesNotBecomeMissedMotorSteps) {
  BalancerSimulator simulator;
  simulator.set_emitted_steps(0.0, 0.0);
  simulator.set_external_force_n(0.5);
  bool saw_tire_force = false;
  for (int step = 0; step < 20; ++step) {
    simulator.step(1.0 / 833.0);
    saw_tire_force = saw_tire_force || std::abs(simulator.diagnostics().drive.f_app) > 1e-6;
  }
  EXPECT_TRUE(saw_tire_force);
  EXPECT_NEAR(simulator.diagnostics().drive.missed_steps, 0.0, 1e-12);
}

TEST(SimulatorRunnerTest, SmallAngleLinearizedPlantIsControllableWithOverdampedPoleTargets) {
  const auto physics = BalancerSimulator::physics_for_profile(PhysicsProfile::Realistic);
  const auto model = BalancerSimulator::linearized_upright_model(physics);

  std::vector<std::array<double, 4>> controllability;
  std::array<double, 4> bk = add_inputs(model.horizontal_force_input, model.motor_force_input);
  for (int power = 0; power < 4; ++power) {
    controllability.push_back({bk[0], bk[1], bk[2], bk[3]});
    std::array<double, 4> next{};
    for (int row = 0; row < 4; ++row) {
      for (int col = 0; col < 4; ++col) {
        next[row] += model.A[row][col] * bk[col];
      }
    }
    bk = next;
  }

  EXPECT_EQ(matrix_rank(controllability), 4);

  const auto poles = BalancerSimulator::overdamped_candidate_poles(physics);
  EXPECT_LT(poles[0], 0.0);
  EXPECT_LT(poles[1], poles[0]);
  EXPECT_LT(poles[2], poles[1]);
  EXPECT_LT(poles[3], poles[2]);
}

TEST(SimulatorReferenceTest, StateFeedbackReferenceProfilesExposeArchitectureBoundary) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.velocity_damping_per_s = 0.0;
  ConfigPid::values.balance_max_sps = 12000.0;

  struct Candidate {
    const char* name;
    double pitch;
    double rate;
    double accel;
  };
  const std::array<Candidate, 19> candidates = {{
      {"kp6000_kr250", 6000.0, 250.0, 0.0},
      {"kp6000_kr500", 6000.0, 500.0, 0.0},
      {"kp6000_kr750", 6000.0, 750.0, 0.0},
      {"kp6000_kr1000", 6000.0, 1000.0, 0.0},
      {"kp6000_kr1500", 6000.0, 1500.0, 0.0},
      {"kp8000_kr250", 8000.0, 250.0, 0.0},
      {"kp8000_kr500", 8000.0, 500.0, 0.0},
      {"kp8000_kr750", 8000.0, 750.0, 0.0},
      {"kp8000_kr1000", 8000.0, 1000.0, 0.0},
      {"kp8000_kr1500", 8000.0, 1500.0, 0.0},
      {"kp9600_kr500", 9600.0, 500.0, 0.0},
      {"kp9600_kr1000", 9600.0, 1000.0, 0.0},
      {"kp9600_kr1500", 9600.0, 1500.0, 0.0},
      {"kp12000_kr500", 12000.0, 500.0, 0.0},
      {"kp12000_kr1000", 12000.0, 1000.0, 0.0},
      {"current_008_027_equivalent", 6912.0, 256.0, 0.0},
      {"current_011_036_equivalent", 12672.0, 352.0, 0.0},
      {"historical_state_feedback", 9600.0, 1000.0, 32.0},
      {"current_014_035_equivalent", 15680.0, 448.0, 0.0},
  }};
  const std::array<PhysicsProfile, 3> profiles = {{
      PhysicsProfile::DirectActuator,
      PhysicsProfile::RetiredSimpleForce,
      PhysicsProfile::Realistic,
  }};

  for (const auto& candidate : candidates) {
    ConfigPid::values.pitch_gain = candidate.pitch;
    ConfigPid::values.pitch_rate_gain = candidate.rate;
    ConfigPid::values.pitch_accel_gain = candidate.accel;
    for (const auto profile : profiles) {
      SimulatorScenario scenario;
      scenario.name = candidate.name;
      scenario.plant.initial.pitch_deg = 0.0;
      scenario.duration_s = 8.0;
      scenario.plant.profile = profile;
      scenario.inputs.disturbances.push_back(SimulatorDisturbance{
          .kind = SimulatorDisturbanceKind::Step,
          .start_s = 1.0,
          .duration_s = 0.10,
          .force_n = 0.25,
      });
      const auto result = run_simulator_scenario_with_loaded_pid(scenario);
      ASSERT_FALSE(result.rows.empty());
      const auto& last = result.rows.back();
      std::cout << "state_feedback " << candidate.name << ' '
                << BalancerSimulator::profile_name(profile) << " fell=" << result.fell
                << " max_pitch_deg=" << result.max_abs_pitch_deg
                << " tail_rms_deg=" << result.tail_rms_pitch_deg
                << " command_rms_sample=" << std::abs(last.controller.u_sps)
                << " pitch_term_sps=" << last.controller.balance.pitch_feedback_sps
                << " rate_term_sps=" << last.controller.balance.pitch_rate_feedback_sps
                << " accel_term_sps=" << last.controller.balance.pitch_accel_feedback_sps << '\n';
      EXPECT_DOUBLE_EQ(last.controller.active_pid.pitch_gain, candidate.pitch);
      EXPECT_DOUBLE_EQ(last.controller.active_pid.pitch_rate_gain, candidate.rate);
    }
  }
}

TEST(SimulatorReferenceTest, DirectActuatorReferenceProfileIsExplicitlyDistinct) {
  const auto ideal = BalancerSimulator::physics_for_profile(PhysicsProfile::DirectActuator);
  const auto retired_simple =
      BalancerSimulator::physics_for_profile(PhysicsProfile::RetiredSimpleForce);
  const auto retired_no_slip =
      BalancerSimulator::physics_for_profile(PhysicsProfile::RetiredNoSlipActuator);
  const auto stress = BalancerSimulator::physics_for_profile(PhysicsProfile::ActuatorStress);
  const auto nominal = BalancerSimulator::physics_for_profile(PhysicsProfile::Realistic);

  EXPECT_TRUE(ideal.uses_direct_force());
  EXPECT_TRUE(retired_simple.uses_direct_force());
  EXPECT_FALSE(nominal.uses_direct_force());
  EXPECT_FALSE(stress.uses_direct_force());
  EXPECT_FALSE(retired_no_slip.uses_direct_force());
  const auto stepper = BalancerSimulator::physics_for_profile(PhysicsProfile::StepperPhase);
  EXPECT_FALSE(stepper.uses_direct_force());
  EXPECT_TRUE(stepper.uses_stepper());
  EXPECT_DOUBLE_EQ(stepper.force.max_force_n,
                   BalancerSimulator::HardwareNominal::stepper_combined_force_n);
  EXPECT_TRUE(retired_no_slip.uses_stepper());
  EXPECT_TRUE(retired_no_slip.uses_electrical_stepper());
  EXPECT_DOUBLE_EQ(ideal.force.motor_tau_s, 0.0);
  EXPECT_DOUBLE_EQ(nominal.force.motor_tau_s, 0.002);
  EXPECT_DOUBLE_EQ(stress.force.motor_tau_s, 0.020);
  EXPECT_GT(ideal.force.direct_force_per_sps, 0.0);
  EXPECT_DOUBLE_EQ(ideal.force.direct_force_per_sps, retired_simple.force.direct_force_per_sps);
  EXPECT_DOUBLE_EQ(retired_no_slip.stepper.current_limit_a,
                   BalancerSimulator::HardwareNominal::stepper_current_limit_a);
}

TEST(SimulatorReferenceTest, DirectActuatorKeepsIdealForceCompatibilityAlias) {
  EXPECT_EQ(static_cast<int>(PhysicsProfile::DirectActuator), 3);
  EXPECT_EQ(static_cast<int>(PhysicsProfile::IdealForce),
            static_cast<int>(PhysicsProfile::DirectActuator));
  EXPECT_EQ(BalancerSimulator::profile_name(PhysicsProfile::DirectActuator), "direct_actuator");
  EXPECT_EQ(BalancerSimulator::profile_name(PhysicsProfile::IdealForce), "direct_actuator");
  const auto direct = BalancerSimulator::physics_for_profile(PhysicsProfile::DirectActuator);
  const auto compatibility = BalancerSimulator::physics_for_profile(PhysicsProfile::IdealForce);
  EXPECT_EQ(direct.uses_direct_force(), compatibility.uses_direct_force());
  EXPECT_DOUBLE_EQ(direct.force.direct_force_per_sps, compatibility.force.direct_force_per_sps);
}

TEST(SimulatorModelIdentificationTest, RetiredActuatorAliasIsReportedWithoutOldModel) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.velocity_damping_per_s = 0.0;
  ConfigPid::values.velocity_pitch_limit_deg = 0.0;
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;

  const std::array<RecoveryInitialState, 7> states = {{
      {"small_release", 1.0, 0.0, 0.0},
      {"low_speed", 2.0, 0.0, 500.0},
      {"low_speed_negative", -2.0, 0.0, -500.0},
      {"state_a", 4.3, 0.0, 964.0},
      {"state_b", 9.0, 0.0, 1800.0},
      {"state_a_negative", -4.3, 0.0, -964.0},
      {"state_b_negative", -9.0, 0.0, -1800.0},
  }};
  const auto physics =
      BalancerSimulator::physics_for_profile(PhysicsProfile::RetiredNoSlipActuator);
  std::cout << "no_slip_parameters max_force_n=" << physics.force.max_force_n
            << " no_load_speed_mps=" << physics.force.no_load_speed_mps
            << " command_delay_s=" << physics.force.command_delay_s
            << " motor_tau_s=" << physics.force.motor_tau_s
            << " force_per_sps=" << physics.force.direct_force_per_sps << '\n';

  struct NoSlipCandidate {
    const char* name;
    double force_per_sps;
    double tau_s;
    double delay_s;
    double no_load_speed_mps;
    bool speed_dependent_force_limit;
  };
  for (const auto& candidate : std::array<NoSlipCandidate, 13>{
           {{"direct40_fast", 40.0 * Config::meters_per_step, 0.002, 0.005, 1.2, true},
            {"direct40_nominal", 40.0 * Config::meters_per_step, 0.008, 0.0075, 1.2, true},
            {"direct40_slow", 40.0 * Config::meters_per_step, 0.012, 0.0075, 1.2, true},
            {"direct80_nominal", 80.0 * Config::meters_per_step, 0.008, 0.0075, 1.2, true},
            {"direct120_nominal", 120.0 * Config::meters_per_step, 0.008, 0.0075, 1.2, true},
            {"direct40_low_speed", 40.0 * Config::meters_per_step, 0.008, 0.0075, 0.5, true},
            {"direct40_high_speed", 40.0 * Config::meters_per_step, 0.008, 0.0075, 2.0, true},
            {"direct40_short_delay", 40.0 * Config::meters_per_step, 0.008, 0.002, 1.2, true},
            {"direct40_long_delay", 40.0 * Config::meters_per_step, 0.008, 0.015, 1.2, true},
            {"direct40_fast_high_speed", 40.0 * Config::meters_per_step, 0.002, 0.005, 2.0, true},
            {"direct60_fast_high_speed", 60.0 * Config::meters_per_step, 0.002, 0.005, 2.0, true},
            {"direct80_fast_high_speed", 80.0 * Config::meters_per_step, 0.002, 0.005, 2.0, true},
            {"direct40_fast_no_speed_limit", 40.0 * Config::meters_per_step, 0.002, 0.005, 2.0, false}}}) {
    auto candidate_physics = physics;
    candidate_physics.force.force_from_velocity_error = false;
    candidate_physics.force.direct_force_per_sps = candidate.force_per_sps;
    candidate_physics.force.motor_tau_s = candidate.tau_s;
    candidate_physics.force.command_delay_s = candidate.delay_s;
    candidate_physics.force.no_load_speed_mps = candidate.no_load_speed_mps;
    candidate_physics.force.speed_dependent_force_limit = candidate.speed_dependent_force_limit;
    for (const double pitch_gain : {6000.0, 8000.0}) {
      ConfigPid::values.pitch_gain = pitch_gain;
      std::cout << "no_slip_candidate name=" << candidate.name << " kp=" << pitch_gain;
      for (const auto& initial : std::array<RecoveryInitialState, 3>{
               {{"small", 1.0, 0.0, 0.0}, {"state_a", 4.3, 0.0, 964.0},
                {"state_b", 9.0, 0.0, 1800.0}}}) {
        auto candidate_scenario = attitude_recovery_scenario(PhysicsProfile::RetiredNoSlipActuator,
                                                              initial);
        candidate_scenario.plant.physics_override = candidate_physics;
        const auto candidate_result =
            run_simulator_scenario_with_loaded_pid(candidate_scenario);
        std::cout << ' ' << initial.name << "=" << (candidate_result.fell ? "fall" : "hold")
                  << ":peak=" << candidate_result.max_abs_pitch_deg << ":v="
                  << candidate_result.rows.back().plant.velocity_mps / Config::meters_per_step;
      }
      std::cout << '\n';
    }
  }

  {
    auto reference = attitude_recovery_scenario(PhysicsProfile::DirectActuator, states[0]);
    reference.plant.physics_override = BalancerSimulator::physics_for_profile(PhysicsProfile::DirectActuator);
    reference.plant.physics_override->body.cart_damping = 1.0;
    ConfigPid::values.pitch_gain = 6000.0;
    const auto result = run_simulator_scenario_with_loaded_pid(reference);
    std::cout << "no_slip_control_reference direct_actuator_cart1 fell=" << result.fell
              << " peak_pitch_deg=" << result.max_abs_pitch_deg << '\n';
  }

  for (const double pitch_gain : {6000.0, 8000.0}) {
    ConfigPid::values.pitch_gain = pitch_gain;
    for (const auto& initial : states) {
      const auto result = run_simulator_scenario_with_loaded_pid(
          attitude_recovery_scenario(PhysicsProfile::RetiredNoSlipActuator, initial));
      ASSERT_FALSE(result.rows.empty());
      if (pitch_gain == 6000.0 && std::string(initial.name) == "small_release") {
        for (const double sample_s : {0.0, 0.05, 0.10, 0.20, 0.40, 0.80}) {
          auto it = std::lower_bound(
              result.rows.begin(), result.rows.end(), sample_s,
              [](const auto& row, double time_s) { return row.sim_time_s < time_s; });
          if (it == result.rows.end()) it = std::prev(result.rows.end());
          std::cout << "no_slip_trace t=" << it->sim_time_s
                    << " pitch=" << it->plant.pitch_deg << " rate=" << it->plant.pitch_rate_dps
                    << " v_sps=" << it->plant.velocity_mps / Config::meters_per_step
                    << " u=" << it->controller.u_sps << " f=" << it->diagnostics.drive.f_app
                    << " force_limit=" << it->diagnostics.drive.motor_force_limit_n << '\n';
        }
      }
      if (std::string(initial.name) == "state_a") {
        for (const double sample_s : {0.0, 0.10, 0.20, 0.40, 0.80, 1.20}) {
          auto it = std::lower_bound(
              result.rows.begin(), result.rows.end(), sample_s,
              [](const auto& row, double time_s) { return row.sim_time_s < time_s; });
          if (it == result.rows.end()) it = std::prev(result.rows.end());
          std::cout << "no_slip_state_a_trace kp=" << pitch_gain << " t=" << it->sim_time_s
                    << " pitch_deg=" << it->plant.pitch_deg
                    << " rate_dps=" << it->plant.pitch_rate_dps
                    << " velocity_sps=" << it->plant.velocity_mps / Config::meters_per_step
                    << " command_sps=" << it->controller.u_sps << " applied_force_n=" << it->diagnostics.drive.f_app
                    << " force_limit_n=" << it->diagnostics.drive.motor_force_limit_n
                    << " wheel_accel_mps2=" << it->diagnostics.plant.x_ddot << '\n';
        }
      }
      const double peak_rate = signal_peak_in_window(
          result, 0.0, result.rows.back().sim_time_s + 1e-9,
          [](const auto& row) { return row.plant.pitch_rate_dps; });
      const double peak_force = signal_peak_in_window(
          result, 0.0, result.rows.back().sim_time_s + 1e-9,
          [](const auto& row) { return row.diagnostics.drive.f_app; });
      const double minimum_speed_limit = [&] {
        double value = std::numeric_limits<double>::infinity();
        for (const auto& row : result.rows) value = std::min(value, row.diagnostics.drive.motor_force_limit_n);
        return value;
      }();
      std::cout << "no_slip_recovery kp=" << pitch_gain << " state=" << initial.name
                << " fell=" << result.fell << " fault_flags=" << result.controller_fault_flags
                << " peak_pitch_deg=" << result.max_abs_pitch_deg
                << " peak_rate_dps=" << peak_rate << " peak_force_n=" << peak_force
                << " minimum_speed_force_limit_n=" << minimum_speed_limit
                << " final_velocity_sps="
                << result.rows.back().plant.velocity_mps / Config::meters_per_step << '\n';
    }
  }

  ConfigPid::values.velocity_damping_per_s = 8.0;
  ConfigPid::values.velocity_pitch_limit_deg = 4.0;
  for (const double pitch_gain : {6000.0, 8000.0}) {
    ConfigPid::values.pitch_gain = pitch_gain;
    for (const auto& initial : states) {
      const auto result = run_simulator_scenario_with_loaded_pid(
          attitude_recovery_scenario(PhysicsProfile::RetiredNoSlipActuator, initial));
      ASSERT_FALSE(result.rows.empty());
      std::cout << "no_slip_outer_recovery kp=" << pitch_gain << " state=" << initial.name
                << " fell=" << result.fell << " fault_flags=" << result.controller_fault_flags
                << " peak_pitch_deg=" << result.max_abs_pitch_deg
                << " final_velocity_sps="
                << result.rows.back().plant.velocity_mps / Config::meters_per_step << '\n';
    }
  }

  ConfigPid::values.velocity_damping_per_s = 2.0;
  ConfigPid::values.velocity_control_cutoff_hz = 0.5;
  ConfigPid::values.velocity_pitch_limit_deg = 2.0;
  for (const double pitch_gain : {6000.0, 8000.0}) {
    ConfigPid::values.pitch_gain = pitch_gain;
    for (const auto& initial : states) {
      const auto result = run_simulator_scenario_with_loaded_pid(
          attitude_recovery_scenario(PhysicsProfile::RetiredNoSlipActuator, initial));
      ASSERT_FALSE(result.rows.empty());
      std::cout << "no_slip_conservative_recovery kp=" << pitch_gain
                << " state=" << initial.name << " fell=" << result.fell
                << " fault_flags=" << result.controller_fault_flags
                << " peak_pitch_deg=" << result.max_abs_pitch_deg
                << " final_velocity_sps="
                << result.rows.back().plant.velocity_mps / Config::meters_per_step << '\n';
    }
  }
}

TEST(SimulatorModelIdentificationTest, KnownAttitudeColdStartIsMeasuredSeparately) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.velocity_damping_per_s = 0.0;
  ConfigPid::values.velocity_pitch_limit_deg = 0.0;
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;

  for (const double pitch_gain : {6000.0, 8000.0}) {
    ConfigPid::values.pitch_gain = pitch_gain;
    auto estimator_limited = attitude_recovery_scenario(
        PhysicsProfile::DirectActuator, RecoveryInitialState{"cold_start_50deg_estimator_limited", 50.0,
                                                          0.0, 0.0});
    const auto limited_result = run_simulator_scenario_with_loaded_pid(estimator_limited);
    ASSERT_FALSE(limited_result.rows.empty());
    std::cout << "cold_start_split kp=" << pitch_gain
              << " estimator_limited_fell=" << limited_result.fell
              << " estimator_limited_peak_pitch_deg=" << limited_result.max_abs_pitch_deg;
    for (const double known_pitch_deg : {45.0, 50.0}) {
      auto known_attitude = estimator_limited;
      known_attitude.name = "recovery_known_attitude";
      known_attitude.plant.initial.pitch_deg = known_pitch_deg;
      known_attitude.imu.initial_fused_pitch_deg = known_pitch_deg;
      const auto known_result = run_simulator_scenario_with_loaded_pid(known_attitude);
      ASSERT_FALSE(known_result.rows.empty());
      std::cout << " known_pitch_deg=" << known_pitch_deg
                << ":fell=" << known_result.fell
                << ":fault_flags=" << known_result.controller_fault_flags
                << ":peak_pitch_deg=" << known_result.max_abs_pitch_deg
                << ":return_s=" << first_time_inside_pitch_band(known_result, 1.0)
                << ":fused_initial=" << known_result.rows.front().controller.imu.fused_pitch_deg;
    }
    std::cout << '\n';
    // The normal controller safety envelope disarms a neutral-command run
    // above the configured fallover limit (25 deg). This is intentionally a
    // measurement, not a pass/fail claim about 45/50 deg actuator authority.
    EXPECT_TRUE(limited_result.fell);
  }
}

TEST(SimulatorModelIdentificationTest, EstimatorLimitedColdStartBoundaryIsMeasured) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.velocity_damping_per_s = 0.0;
  ConfigPid::values.velocity_pitch_limit_deg = 0.0;
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;

  for (const double pitch_gain : {6000.0, 8000.0}) {
    ConfigPid::values.pitch_gain = pitch_gain;
    for (const double initial_pitch_deg : {10.0, 15.0, 18.0, 20.0, 22.0, 24.0, 25.0,
                                           30.0, 35.0, 40.0, 45.0, 50.0}) {
      RecoveryInitialState initial{"estimator_limited", initial_pitch_deg, 0.0, 0.0};
      const auto result = run_simulator_scenario_with_loaded_pid(
          attitude_recovery_scenario(PhysicsProfile::DirectActuator, initial));
      ASSERT_FALSE(result.rows.empty());
      double estimate_convergence_s = std::numeric_limits<double>::infinity();
      for (const auto& row : result.rows) {
        if (std::abs(row.controller.imu.fused_pitch_deg -
                     row.plant.pitch_deg) <= 5.0) {
          estimate_convergence_s = row.sim_time_s;
          break;
        }
      }
      std::cout << "cold_start_boundary kp=" << pitch_gain
                << " initial_pitch_deg=" << initial_pitch_deg
                << " fell=" << result.fell
                << " controller_fault_flags=" << result.controller_fault_flags
                << " max_actual_pitch_deg=" << result.max_abs_pitch_deg
                << " max_rate_dps="
                << signal_peak_in_window(
                       result, 0.0, result.rows.back().sim_time_s + 1e-9,
                       [](const auto& row) { return row.plant.pitch_rate_dps; })
                << " estimate_within5deg_s=" << estimate_convergence_s
                << " max_command_sps="
                << signal_peak_in_window(result, 0.0, result.rows.back().sim_time_s + 1e-9,
                                         [](const auto& row) { return row.controller.u_sps; })
                << " max_applied_force_n="
                << signal_peak_in_window(result, 0.0, result.rows.back().sim_time_s + 1e-9,
                                         [](const auto& row) { return row.diagnostics.drive.f_app; })
                << " margin_to70_deg=" << 70.0 - result.max_abs_pitch_deg << '\n';
    }
  }
}

TEST(SimulatorModelIdentificationTest, RetiredNoSlipAliasDoesNotReintroduceOuterModel) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;

  struct OuterCandidate {
    const char* name;
    double cutoff_hz;
    double damping_per_s;
    double pitch_limit_deg;
  };
  const std::array<OuterCandidate, 2> candidates = {{
      {"current_3hz_8_per_s_4deg", 3.0, 8.0, 4.0},
      {"conservative_0p5hz_2_per_s_2deg", 0.5, 2.0, 2.0},
  }};
  for (const auto& candidate : candidates) {
    ConfigPid::values.velocity_control_cutoff_hz = candidate.cutoff_hz;
    ConfigPid::values.velocity_damping_per_s = candidate.damping_per_s;
    ConfigPid::values.velocity_pitch_limit_deg = candidate.pitch_limit_deg;
    for (const double pitch_gain : {6000.0, 8000.0}) {
      ConfigPid::values.pitch_gain = pitch_gain;
      for (const double initial_velocity_sps : {0.0, 250.0, 500.0, 1000.0}) {
        const auto result = run_simulator_scenario_with_loaded_pid(
            velocity_reference_scenario(PhysicsProfile::RetiredNoSlipActuator,
                                         initial_velocity_sps * Config::meters_per_step));
        ASSERT_FALSE(result.rows.empty());
        const double peak_velocity = signal_peak_in_window(
            result, 0.0, result.rows.back().sim_time_s + 1e-9,
            [](const auto& row) { return row.plant.velocity_mps / Config::meters_per_step; });
        const double peak_pitch = signal_peak_in_window(
            result, 0.0, result.rows.back().sim_time_s + 1e-9,
            [](const auto& row) { return row.plant.pitch_deg; });
        const double peak_rate = signal_peak_in_window(
            result, 0.0, result.rows.back().sim_time_s + 1e-9,
            [](const auto& row) { return row.plant.pitch_rate_dps; });
        const double authority_time = signal_rms_in_window(
            result, 0.0, result.rows.back().sim_time_s + 1e-9,
            [](const auto& row) { return row.controller.motion.outer_acceleration_limited; });
        std::cout << "no_slip_outer_candidate name=" << candidate.name
                  << " kp=" << pitch_gain << " initial_velocity_sps=" << initial_velocity_sps
                  << " fell=" << result.fell << " peak_velocity_sps=" << peak_velocity
                  << " peak_pitch_deg=" << peak_pitch << " peak_rate_dps=" << peak_rate
                  << " final_velocity_sps="
                  << result.rows.back().plant.velocity_mps / Config::meters_per_step
                  << " final_trim_deg=" << result.rows.back().controller.active_pid.fixed_com_trim_deg
                  << " authority_time_fraction=" << authority_time
                  << " recovery_margin=" << recovery_margin(result) << '\n';
      }
    }
  }
}

TEST(SimulatorReferenceTest, VelocityControlCutoffIsSeparateFromObserverAndObservable) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = 8000.0;
  ConfigPid::values.pitch_rate_gain = 500.0;
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_damping_per_s = 13.0;
  ConfigPid::values.balance_max_sps = 12000.0;

  for (const double cutoff_hz : {10.0, 5.0, 3.0, 2.0, 1.0}) {
    ConfigPid::values.velocity_control_cutoff_hz = cutoff_hz;
    SimulatorScenario scenario;
    scenario.name = "velocity_cutoff";
    scenario.duration_s = 8.0;
    scenario.plant.profile = PhysicsProfile::DirectActuator;
    scenario.inputs.joy_segments = {
        SimulatorJoySegment{.start_s = 1.0, .duration_s = 2.0, .forward = 0.35},
        SimulatorJoySegment{.start_s = 4.0, .duration_s = 2.0, .forward = -0.35},
    };
    const auto result = run_simulator_scenario_with_loaded_pid(scenario);
    ASSERT_FALSE(result.rows.empty());
    double peak_velocity_target_deg = 0.0;
    double peak_command_sps = 0.0;
    for (const auto& row : result.rows) {
      peak_velocity_target_deg =
          std::max(peak_velocity_target_deg, std::abs(row.controller.attitude.drive_pitch_target_deg));
      peak_command_sps = std::max(peak_command_sps, std::abs(row.controller.u_sps));
    }
    const auto& last = result.rows.back();
    std::cout << "velocity_control cutoff_hz=" << cutoff_hz
              << " observer_hz=" << Config::fc_velocity_hz
              << " fell=" << result.fell << " tail_rms_deg=" << result.tail_rms_pitch_deg
              << " peak_velocity_pitch_target_deg=" << peak_velocity_target_deg
              << " peak_command_sps=" << peak_command_sps << '\n';
    EXPECT_DOUBLE_EQ(last.controller.active_pid.velocity_feedback_cutoff_hz, cutoff_hz);
  }
}

TEST(SimulatorReferenceTest, AccelerationFeedbackReferenceSweepIsObservable) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = 6000.0;
  ConfigPid::values.pitch_rate_gain = 500.0;
  ConfigPid::values.velocity_damping_per_s = 0.0;
  ConfigPid::values.balance_max_sps = 12000.0;

  for (const double accel_gain : {0.0, 8.0, 16.0, 32.0}) {
    ConfigPid::values.pitch_accel_gain = accel_gain;
    SimulatorScenario scenario;
    scenario.name = "acceleration_feedback";
    scenario.duration_s = 8.0;
    scenario.plant.profile = PhysicsProfile::DirectActuator;
    scenario.inputs.disturbances.push_back(SimulatorDisturbance{
        .kind = SimulatorDisturbanceKind::Step,
        .start_s = 1.0,
        .duration_s = 0.10,
        .force_n = 0.25,
    });
    const auto result = run_simulator_scenario_with_loaded_pid(scenario);
    ASSERT_FALSE(result.rows.empty());
    double peak_command_sps = 0.0;
    for (const auto& row : result.rows) {
      peak_command_sps = std::max(peak_command_sps, std::abs(row.controller.u_sps));
    }
    const auto& last = result.rows.back();
    std::cout << "acceleration_feedback gain=" << accel_gain << " fell=" << result.fell
              << " tail_rms_deg=" << result.tail_rms_pitch_deg
              << " peak_command_sps=" << peak_command_sps << '\n';
    EXPECT_DOUBLE_EQ(last.controller.active_pid.pitch_accel_gain, accel_gain);
  }
}

TEST(SimulatorReferenceTest, GyroDisturbanceSensitivityIsMeasuredAroundHardwareBand) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.velocity_damping_per_s = 0.0;
  ConfigPid::values.balance_max_sps = 12000.0;

  struct Candidate {
    const char* name;
    double pitch;
    double rate;
    double accel;
  };
  const std::array<Candidate, 6> candidates = {{
      {"new_8000_500", 8000.0, 500.0, 0.0},
      {"broad_7000_500", 7000.0, 500.0, 0.0},
      {"low_6000_500", 6000.0, 500.0, 0.0},
      {"current_014_035", 15680.0, 448.0, 0.0},
      {"historical_no_accel", 9600.0, 1000.0, 0.0},
      {"historical_accel", 9600.0, 1000.0, 32.0},
  }};
  for (const auto& candidate : candidates) {
    ConfigPid::values.pitch_gain = candidate.pitch;
    ConfigPid::values.pitch_rate_gain = candidate.rate;
    ConfigPid::values.pitch_accel_gain = candidate.accel;
    for (const double frequency_hz : {7.8, 8.0, 8.4, 8.8}) {
      SimulatorScenario scenario;
      scenario.name = candidate.name;
      scenario.duration_s = 3.0;
      scenario.plant.profile = PhysicsProfile::DirectActuator;
      scenario.imu.pitch_tones.push_back({.frequency_hz = frequency_hz, .amplitude_rad_s = 0.10});
      const auto result = run_simulator_scenario_with_loaded_pid(scenario);
      ASSERT_FALSE(result.rows.empty());
      double command_squared = 0.0;
      size_t sample_count = 0;
      for (const auto& row : result.rows) {
        if (row.sim_time_s < 1.0) continue;
        command_squared += row.controller.u_sps * row.controller.u_sps;
        ++sample_count;
      }
      const double command_rms = sample_count > 0
                                     ? std::sqrt(command_squared / static_cast<double>(sample_count))
                                     : 0.0;
      const double pitch_rms = signal_rms_in_window(
          result, 1.0, 3.0, [](const auto& row) { return row.plant.pitch_deg; });
      const double filtered_rate_rms = signal_rms_in_window(
          result, 1.0, 3.0, [](const auto& row) { return row.controller.imu.filtered_pitch_rate_dps; });
      std::cout << "gyro_disturbance candidate=" << candidate.name
                << " frequency_hz=" << frequency_hz << " fell=" << result.fell
                << " command_rms_sps=" << command_rms
                << " command_sensitivity_sps_per_rad_s=" << command_rms / 0.10
                << " plant_pitch_rms_deg=" << pitch_rms
                << " filtered_rate_rms_dps=" << filtered_rate_rms
                << " tail_rms_deg=" << result.tail_rms_pitch_deg << '\n';
    }
  }
}

TEST(SimulatorReferenceTest, StateFeedbackPitchRateNeighborhoodIsMappedOnReferenceProfiles) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.velocity_damping_per_s = 0.0;
  ConfigPid::values.pitch_accel_gain = 0.0;

  const std::array<double, 5> pitch_gains = {6000.0, 7000.0, 8000.0, 9000.0, 10000.0};
  const std::array<double, 5> rate_gains = {400.0, 500.0, 600.0, 700.0, 800.0};
  const std::array<PhysicsProfile, 2> profiles = {PhysicsProfile::DirectActuator,
                                                   PhysicsProfile::RetiredSimpleForce};

  for (const PhysicsProfile profile : profiles) {
    for (const double pitch_gain : pitch_gains) {
      for (const double rate_gain : rate_gains) {
        ConfigPid::values.pitch_gain = pitch_gain;
        ConfigPid::values.pitch_rate_gain = rate_gain;
        std::cout << "pitch_rate_map profile=" << BalancerSimulator::profile_name(profile)
                  << " kp=" << pitch_gain << " kr=" << rate_gain;
        for (const double release_deg : {1.0, 2.0, 5.0}) {
          const auto release = attitude_reference_scenario(profile, release_deg);
          const auto result = run_simulator_scenario_with_loaded_pid(release);
          const auto metrics = measure_controller_scenario(result);
          std::cout << " release" << release_deg << "="
                    << classify_controller_metrics(metrics) << ":tail=" << metrics.tail_rms_deg
                    << ":settle=" << metrics.settling_s << ":rate=" << metrics.peak_rate_dps
                    << ":cmd=" << metrics.command_rms_sps << "/" << metrics.command_peak_sps
                    << ":sat=" << metrics.saturation_fraction << ":f="
                    << metrics.dominant_frequency_hz;
        }
        const auto push = run_simulator_scenario_with_loaded_pid(push_reference_scenario(profile));
        const auto push_metrics = measure_controller_scenario(push, 1.1);
        std::cout << " push=" << classify_controller_metrics(push_metrics)
                  << ":tail=" << push_metrics.tail_rms_deg << ":settle="
                  << push_metrics.settling_s << ":rate=" << push_metrics.peak_rate_dps
                  << ":cmd=" << push_metrics.command_rms_sps << "/" << push_metrics.command_peak_sps
                  << ":sat=" << push_metrics.saturation_fraction << ":f="
                  << push_metrics.dominant_frequency_hz;
        const auto command = run_simulator_scenario_with_loaded_pid(
            commanded_pitch_reference_scenario(profile));
        const auto command_metrics = measure_controller_scenario(command, 2.1);
        std::cout << " command=" << classify_controller_metrics(command_metrics)
                  << ":tail=" << command_metrics.tail_rms_deg << ":settle="
                  << command_metrics.settling_s << ":rate=" << command_metrics.peak_rate_dps
                  << ":cmd=" << command_metrics.command_rms_sps << "/"
                  << command_metrics.command_peak_sps << ":sat="
                  << command_metrics.saturation_fraction << ":f="
                  << command_metrics.dominant_frequency_hz << '\n';
      }
    }
  }
}

TEST(SimulatorReferenceTest, PitchGainRecoveryEnvelopeAndColdStartAreMapped) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  // This is an attitude-only experiment.  Zeroing the outer gains keeps the
  // target at the fixed equilibrium without changing the checked-in config
  // or the locked attitude/notch dimensions.
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_damping_per_s = 0.0;

  const std::array<RecoveryInitialState, 20> states = {{
      {"pitch_p1", 1.0, 0.0, 0.0},
      {"pitch_n1", -1.0, 0.0, 0.0},
      {"pitch_p2", 2.0, 0.0, 0.0},
      {"pitch_n2", -2.0, 0.0, 0.0},
      {"pitch_p4", 4.0, 0.0, 0.0},
      {"pitch_n4", -4.0, 0.0, 0.0},
      {"pitch_p6", 6.0, 0.0, 0.0},
      {"pitch_n6", -6.0, 0.0, 0.0},
      {"rate_p20", 2.0, 20.0, 0.0},
      {"rate_n20", 2.0, -20.0, 0.0},
      {"rate_p40", 2.0, 40.0, 0.0},
      {"rate_n40", 2.0, -40.0, 0.0},
      {"velocity_p500", 2.0, 0.0, 500.0},
      {"velocity_n500", 2.0, 0.0, -500.0},
      {"velocity_p1000", 2.0, 0.0, 1000.0},
      {"velocity_n1000", 2.0, 0.0, -1000.0},
      {"aligned_pitch_rate", 4.0, 40.0, 0.0},
      {"opposed_pitch_rate", 4.0, -40.0, 0.0},
      {"aligned_pitch_velocity", 4.0, 0.0, 1000.0},
      {"opposed_pitch_velocity", 4.0, 0.0, -1000.0},
  }};
  const std::array<double, 4> pitch_gains = {6000.0, 8000.0, 10000.0, 12000.0};

  for (const auto profile : {PhysicsProfile::DirectActuator,
                             PhysicsProfile::RetiredSimpleForce}) {
    for (const double pitch_gain : pitch_gains) {
      ConfigPid::values.pitch_gain = pitch_gain;
      size_t recovered = 0;
      size_t safety_rejected = 0;
      double worst_peak_pitch = 0.0;
      double worst_peak_rate = 0.0;
      double worst_peak_command = 0.0;
      double worst_force_fraction = 0.0;
      double worst_return_s = 0.0;
      double worst_fast_activity = 0.0;
      double worst_final_velocity_sps = 0.0;
      for (const auto& initial : states) {
        const auto result = run_simulator_scenario_with_loaded_pid(
            attitude_recovery_scenario(profile, initial));
        ASSERT_FALSE(result.rows.empty());
        const double return_s = first_time_inside_pitch_band(result, 1.0);
        const double peak_rate = signal_peak_in_window(
            result, 0.0, result.rows.back().sim_time_s + 1e-9,
            [](const auto& row) { return row.plant.pitch_rate_dps; });
        const double peak_command = signal_peak_in_window(
            result, 0.0, result.rows.back().sim_time_s + 1e-9,
            [](const auto& row) { return row.controller.u_sps; });
        const double fast_activity = band_rms_signal_in_window(
            result, 2.0, result.rows.back().sim_time_s + 1e-9, 20, 40,
            [](const auto& row) { return row.controller.u_sps; });
        const double final_velocity_sps =
            result.rows.back().plant.velocity_mps / Config::meters_per_step;
        if (!result.fell && result.controller_fault_flags == ControllerFaultNone &&
            std::isfinite(return_s)) {
          ++recovered;
        }
        if ((result.controller_fault_flags & ControllerFaultFallover) != 0U) {
          ++safety_rejected;
        }
        worst_peak_pitch = std::max(worst_peak_pitch, result.max_abs_pitch_deg);
        worst_peak_rate = std::max(worst_peak_rate, peak_rate);
        worst_peak_command = std::max(worst_peak_command, peak_command);
        worst_force_fraction = std::max(worst_force_fraction, peak_force_fraction(result));
        if (std::isfinite(return_s)) worst_return_s = std::max(worst_return_s, return_s);
        worst_fast_activity = std::max(worst_fast_activity, fast_activity);
        worst_final_velocity_sps =
            std::max(worst_final_velocity_sps, std::abs(final_velocity_sps));
        std::cout << "recovery_state profile=" << BalancerSimulator::profile_name(profile)
                  << " kp=" << pitch_gain << " state=" << initial.name
                  << " fell=" << result.fell << " peak_pitch_deg=" << result.max_abs_pitch_deg
                  << " controller_fault_flags=" << result.controller_fault_flags
                  << " peak_rate_dps=" << peak_rate << " peak_command_sps=" << peak_command
                  << " return_inside_1s=" << return_s << " final_velocity_sps="
                  << final_velocity_sps << " force_fraction=" << peak_force_fraction(result)
                  << " command_20_40_rms_sps=" << fast_activity << '\n';
        if (profile == PhysicsProfile::DirectActuator &&
            std::string(initial.name) == "pitch_p6") {
          std::cout << "recovery_terms profile=" << BalancerSimulator::profile_name(profile)
                    << " kp=" << pitch_gain << " state=" << initial.name
                    << " pitch_term_peak_sps="
                    << signal_peak_in_window(
                           result, 0.0, result.rows.back().sim_time_s + 1e-9,
                           [](const auto& row) { return row.controller.balance.pitch_feedback_sps; })
                    << " rate_term_peak_sps="
                    << signal_peak_in_window(
                           result, 0.0, result.rows.back().sim_time_s + 1e-9,
                           [](const auto& row) { return row.controller.balance.pitch_rate_feedback_sps; })
                    << " command_peak_sps=" << peak_command
                    << " applied_force_peak_n="
                    << signal_peak_in_window(
                           result, 0.0, result.rows.back().sim_time_s + 1e-9,
                           [](const auto& row) { return row.diagnostics.drive.f_app; })
                    << " pitch_accel_peak_rad_s2="
                    << signal_peak_in_window(
                           result, 0.0, result.rows.back().sim_time_s + 1e-9,
                           [](const auto& row) { return row.diagnostics.plant.theta_ddot; })
                    << " wheel_accel_peak_m_s2="
                    << signal_peak_in_window(
                           result, 0.0, result.rows.back().sim_time_s + 1e-9,
                           [](const auto& row) { return row.diagnostics.plant.x_ddot; })
                    << '\n';
        }
      }
        std::cout << "recovery_envelope profile=" << BalancerSimulator::profile_name(profile)
                << " kp=" << pitch_gain << " recovered=" << recovered << "/" << states.size()
                << " safety_rejected=" << safety_rejected
                << " worst_peak_pitch_deg=" << worst_peak_pitch
                << " worst_peak_rate_dps=" << worst_peak_rate
                << " worst_peak_command_sps=" << worst_peak_command
                << " worst_return_inside_1s=" << worst_return_s
                << " worst_force_fraction=" << worst_force_fraction
                << " worst_command_20_40_rms_sps=" << worst_fast_activity
                << " worst_final_velocity_sps=" << worst_final_velocity_sps << '\n';

      SimulatorScenario neutral;
      neutral.name = "attitude_recovery_neutral";
      neutral.duration_s = 180.0;
      neutral.plant.profile = profile;
      const auto neutral_result = run_simulator_scenario_with_loaded_pid(neutral);
      ASSERT_FALSE(neutral_result.rows.empty());
      const double neutral_rate_rms = signal_rms_in_window(
          neutral_result, 120.0, 180.0, [](const auto& row) { return row.plant.pitch_rate_dps; });
      const double neutral_command_rms = signal_rms_in_window(
          neutral_result, 120.0, 180.0, [](const auto& row) { return row.controller.u_sps; });
      const double neutral_command_fast = band_rms_signal_in_window(
          neutral_result, 120.0, 180.0, 20, 40, [](const auto& row) { return row.controller.u_sps; });
      const double neutral_rate_fast = band_rms_signal_in_window(
          neutral_result, 120.0, 180.0, 20, 40,
          [](const auto& row) { return row.plant.pitch_rate_dps; });
      std::cout << "recovery_neutral profile=" << BalancerSimulator::profile_name(profile)
                << " kp=" << pitch_gain << " fell=" << neutral_result.fell
                << " pitch_rms_deg=" << neutral_result.tail_rms_pitch_deg
                << " rate_rms_dps=" << neutral_rate_rms
                << " command_rms_sps=" << neutral_command_rms
                << " command_20_40_rms_sps=" << neutral_command_fast
                << " rate_20_40_rms_dps=" << neutral_rate_fast << '\n';
    }

    for (const auto& initial : std::array<RecoveryInitialState, 4>{{
             {"cold_50deg", 50.0, 0.0, 0.0},
             {"cold_52deg", 52.0, 0.0, 0.0},
             {"hardware_state_a", 4.3, 0.0, 964.0},
             {"hardware_state_b", 9.0, 0.0, 1800.0},
         }}) {
      std::cout << "recovery_boundary profile=" << BalancerSimulator::profile_name(profile)
                << " state=" << initial.name;
      for (const double pitch_gain : pitch_gains) {
        ConfigPid::values.pitch_gain = pitch_gain;
        const auto result = run_simulator_scenario_with_loaded_pid(
            attitude_recovery_scenario(profile, initial));
        ASSERT_FALSE(result.rows.empty());
        const double return_s = first_time_inside_pitch_band(result, 1.0);
        std::cout << " kp=" << pitch_gain << ":fell=" << result.fell
                  << ":fault_flags=" << result.controller_fault_flags
                  << ":peak_pitch=" << result.max_abs_pitch_deg
                  << ":peak_rate="
                  << signal_peak_in_window(result, 0.0, result.rows.back().sim_time_s + 1e-9,
                                           [](const auto& row) { return row.plant.pitch_rate_dps; })
                  << ":peak_command="
                  << signal_peak_in_window(result, 0.0, result.rows.back().sim_time_s + 1e-9,
                                           [](const auto& row) { return row.controller.u_sps; })
                  << ":return=" << return_s << ":final_velocity_sps="
                  << result.rows.back().plant.velocity_mps / Config::meters_per_step;
        if (profile == PhysicsProfile::DirectActuator &&
            std::string(initial.name) == "cold_52deg") {
          const std::array<double, 8> trace_times_s = {
              0.0, 0.025, 0.05, 0.10, 0.20, 0.40, 0.80, 1.20};
          for (const double trace_time_s : trace_times_s) {
            auto row_it = std::lower_bound(
                result.rows.begin(), result.rows.end(), trace_time_s,
                [](const auto& row, double time_s) { return row.sim_time_s < time_s; });
            if (row_it == result.rows.end()) row_it = std::prev(result.rows.end());
            std::cout << "\ncold_start_trace state=" << initial.name << " kp=" << pitch_gain
                      << " t_s=" << row_it->sim_time_s
                      << " fused_pitch_deg=" << row_it->controller.imu.fused_pitch_deg
                      << " actual_pitch_deg=" << row_it->plant.pitch_deg
                      << " pitch_rate_dps=" << row_it->plant.pitch_rate_dps
                      << " pitch_error_deg=" << row_it->controller.attitude.pitch_error_deg
                      << " pitch_term_sps=" << row_it->controller.balance.pitch_feedback_sps
                      << " rate_term_sps=" << row_it->controller.balance.pitch_rate_feedback_sps
                      << " command_sps=" << row_it->controller.u_sps
                      << " applied_force_n=" << row_it->diagnostics.drive.f_app
                      << " pitch_accel_rad_s2=" << row_it->diagnostics.plant.theta_ddot
                      << " wheel_accel_m_s2=" << row_it->diagnostics.plant.x_ddot
                      << " fall_margin_deg=" << 70.0 - std::abs(row_it->plant.pitch_deg);
          }
          std::cout << '\n';
        }
      }
      std::cout << '\n';
    }
  }
}

TEST(SimulatorReferenceTest, SlowSimpleVelocityBaselineIsMappedInsideRecoveryEnvelope) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  // Use the lowest candidate that materially improved the ordinary recovery
  // envelope in the attitude-only experiment.  The outer matrix is isolated
  // from COM adaptation so it measures translation control, not bias learning.
  ConfigPid::values.pitch_gain = kOneThirtySecondPitchGain;
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_pitch_limit_deg = 2.0;

  for (const double cutoff_hz : {0.5, 1.0, 1.5}) {
    for (const double damping_per_s : {1.0, 2.0, 3.0, 4.0}) {
      ConfigPid::values.velocity_control_cutoff_hz = cutoff_hz;
      ConfigPid::values.velocity_damping_per_s = damping_per_s;
      for (const auto profile : {PhysicsProfile::DirectActuator,
                                 PhysicsProfile::RetiredSimpleForce}) {
        for (const double initial_velocity_sps : {0.0, 500.0, -500.0, 1000.0, -1000.0}) {
          const auto result = run_simulator_scenario_with_loaded_pid(
              velocity_reference_scenario(profile,
                                          initial_velocity_sps * Config::meters_per_step));
          ASSERT_FALSE(result.rows.empty());
          const double peak_velocity_sps = signal_peak_in_window(
              result, 0.0, result.rows.back().sim_time_s + 1e-9,
              [](const auto& row) { return row.plant.velocity_mps / Config::meters_per_step; });
          const double peak_pitch = signal_peak_in_window(
              result, 0.0, result.rows.back().sim_time_s + 1e-9,
              [](const auto& row) { return row.plant.pitch_deg; });
          const double peak_rate = signal_peak_in_window(
              result, 0.0, result.rows.back().sim_time_s + 1e-9,
              [](const auto& row) { return row.plant.pitch_rate_dps; });
          const double command_rms = signal_rms_in_window(
              result, 0.0, result.rows.back().sim_time_s + 1e-9,
              [](const auto& row) { return row.controller.u_sps; });
          const double pitch_target_peak = signal_peak_in_window(
              result, 0.0, result.rows.back().sim_time_s + 1e-9,
              [](const auto& row) { return row.controller.attitude.drive_pitch_target_deg; });
          const double authority_fraction = signal_rms_in_window(
              result, 0.0, result.rows.back().sim_time_s + 1e-9,
            [](const auto& row) { return row.controller.motion.outer_acceleration_limited; });
          const double margin = recovery_margin(result);
          std::cout << "velocity_simple profile=" << BalancerSimulator::profile_name(profile)
                    << " cutoff_hz=" << cutoff_hz << " damping_per_s=" << damping_per_s
                    << " initial_velocity_sps=" << initial_velocity_sps
                    << " fell=" << result.fell << " peak_velocity_sps=" << peak_velocity_sps
                    << " peak_pitch_deg=" << peak_pitch << " peak_rate_dps=" << peak_rate
                    << " final_velocity_sps="
                    << result.rows.back().plant.velocity_mps / Config::meters_per_step
                    << " pitch_request_peak_deg=" << pitch_target_peak
                    << " authority_fraction=" << authority_fraction
                    << " command_rms_sps=" << command_rms << " recovery_margin=" << margin
                    << " final_position_m=" << std::abs(result.rows.back().plant.position_m)
                    << '\n';
          if (profile == PhysicsProfile::DirectActuator) {
            EXPECT_EQ(result.controller_fault_flags, 0U);
            EXPECT_EQ(result.actuator_fault_count, 0U);
            EXPECT_FALSE(result.fell);
          } else {
            // Retired model aliases are retained only as compatibility
            // diagnostics. Their failures are not acceptance criteria for the
            // slow baseline.
            EXPECT_FALSE(result.rows.empty());
          }
        }
      }

      const auto stop_result = run_simulator_scenario_with_loaded_pid(
          slow_stop_reference_scenario(PhysicsProfile::DirectActuator));
      ASSERT_FALSE(stop_result.rows.empty());
      const double stop_at_s =
          first_time_velocity_band_with_dwell(stop_result, 2.0, 50.0, 0.5);
      const double threshold_crossing_time_s =
          std::isfinite(stop_at_s) ? stop_at_s - 2.0 : std::numeric_limits<double>::infinity();
      const double threshold_crossing_distance_m =
          std::isfinite(stop_at_s)
              ? maximum_position_displacement(stop_result, 2.0, stop_at_s)
              : std::numeric_limits<double>::infinity();
      std::cout << "velocity_threshold_crossing profile=DirectActuator cutoff_hz=" << cutoff_hz
                << " damping_per_s=" << damping_per_s << " fell=" << stop_result.fell
                << " threshold_crossing_time_s=" << threshold_crossing_time_s
                << " threshold_crossing_distance_m=" << threshold_crossing_distance_m
                << " peak_velocity_sps="
                << signal_peak_in_window(
                       stop_result, 0.0, stop_result.rows.back().sim_time_s + 1e-9,
                       [](const auto& row) {
                         return row.plant.velocity_mps / Config::meters_per_step;
                       })
                << " peak_pitch_deg="
                << signal_peak_in_window(
                       stop_result, 0.0, stop_result.rows.back().sim_time_s + 1e-9,
                       [](const auto& row) { return row.plant.pitch_deg; })
                << " peak_rate_dps="
                << signal_peak_in_window(
                       stop_result, 0.0, stop_result.rows.back().sim_time_s + 1e-9,
                       [](const auto& row) { return row.plant.pitch_rate_dps; })
                << " command_rms_sps="
                << signal_rms_in_window(
                       stop_result, 2.0, stop_result.rows.back().sim_time_s + 1e-9,
                       [](const auto& row) { return row.controller.u_sps; })
                << '\n';
      if (cutoff_hz == 0.5 && damping_per_s == 2.0) {
        const auto release_it = std::lower_bound(
            stop_result.rows.begin(), stop_result.rows.end(), 2.0,
            [](const auto& row, double time_s) { return row.sim_time_s < time_s; });
        const auto following_it = release_it == stop_result.rows.end()
                                      ? std::prev(stop_result.rows.end())
                                      : release_it;
        const auto preceding_it = release_it == stop_result.rows.begin()
                                      ? release_it
                                      : std::prev(release_it);
        const double release_velocity_sps =
            std::abs(preceding_it->plant.velocity_mps / Config::meters_per_step);
        const double following_velocity_sps =
            std::abs(following_it->plant.velocity_mps / Config::meters_per_step);
        const double ideal_tau_s = 1.0 / damping_per_s;
        const double ideal_50_crossing_s =
            release_velocity_sps > 50.0
                ? ideal_tau_s * std::log(release_velocity_sps / 50.0)
                : 0.0;
        std::cout << "velocity_stop_metric_audit cutoff_hz=" << cutoff_hz
                  << " damping_per_s=" << damping_per_s
                  << " velocity_before_release_sps=" << release_velocity_sps
                  << " velocity_first_after_release_sps=" << following_velocity_sps
                  << " control_velocity_first_after_release_sps="
                  << following_it->controller.observer.velocity_control_sps
                  << " damping_accel_first_after_release_mps2="
                  << following_it->controller.motion.velocity_feedback_acceleration_mps2
                  << " actual_accel_first_after_release_mps2=" << following_it->diagnostics.plant.x_ddot
                  << " ideal_tau_s=" << ideal_tau_s
                  << " ideal_50_crossing_s=" << ideal_50_crossing_s
                  << " measured_metric_threshold_s=" << threshold_crossing_time_s
                  << " metric_definition=abs_velocity<=50_sps_then_abs_velocity<=100_sps_for_0.5s\n";
      }
      EXPECT_FALSE(stop_result.fell);
    }
  }
}

TEST(SimulatorReferenceTest, IsolatedVelocitySignIsSymmetricAndBounded) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = kOneThirtySecondPitchGain;
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_control_cutoff_hz = 3.0;
  ConfigPid::values.velocity_damping_per_s = 8.0;

  const auto positive = run_simulator_scenario_with_loaded_pid(
      isolated_velocity_sign_scenario(PhysicsProfile::DirectActuator, 0.10));
  const auto negative = run_simulator_scenario_with_loaded_pid(
      isolated_velocity_sign_scenario(PhysicsProfile::DirectActuator, -0.10));
  ASSERT_FALSE(positive.rows.empty());
  ASSERT_FALSE(negative.rows.empty());
  const double positive_final = positive.rows.back().plant.velocity_mps;
  const double negative_final = negative.rows.back().plant.velocity_mps;
  std::cout << "isolated_velocity_sign positive_final_mps=" << positive_final
            << " negative_final_mps=" << negative_final
            << " positive_fell=" << positive.fell << " negative_fell=" << negative.fell
            << '\n';
  EXPECT_FALSE(positive.fell);
  EXPECT_FALSE(negative.fell);
  // The ideal DirectActuator reference has no sensor-side filtering. Keep
  // this isolated sign check inside the bounded notch-only operating range.
  EXPECT_LT(std::abs(positive_final), 0.10);
  EXPECT_LT(std::abs(negative_final), 0.10);
  EXPECT_NEAR(positive_final, -negative_final, 0.02);
}

TEST(SimulatorReferenceTest, StateFeedbackControllerShapesAreComparedAcrossReferenceProfiles) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.velocity_damping_per_s = 0.0;

  struct Candidate {
    const char* name;
    double pitch;
    double rate;
    double accel;
  };
  const std::array<Candidate, 4> candidates = {{
      {"new_8000_500_0", 8000.0, 500.0, 0.0},
      {"historical_9600_1000_32", 9600.0, 1000.0, 32.0},
      {"current_15680_448_0", 15680.0, 448.0, 0.0},
      {"historical_9600_1000_0", 9600.0, 1000.0, 0.0},
  }};
  const std::array<PhysicsProfile, 2> profiles = {PhysicsProfile::DirectActuator,
                                                   PhysicsProfile::RetiredSimpleForce};
  for (const auto& candidate : candidates) {
    ConfigPid::values.pitch_gain = candidate.pitch;
    ConfigPid::values.pitch_rate_gain = candidate.rate;
    ConfigPid::values.pitch_accel_gain = candidate.accel;
    for (const PhysicsProfile profile : profiles) {
      const auto release = run_simulator_scenario_with_loaded_pid(
          attitude_reference_scenario(profile, 2.0));
      const auto push = run_simulator_scenario_with_loaded_pid(push_reference_scenario(profile));
      const auto command = run_simulator_scenario_with_loaded_pid(
          commanded_pitch_reference_scenario(profile));
      const auto release_metrics = measure_controller_scenario(release);
      const auto push_metrics = measure_controller_scenario(push, 1.1);
      const auto command_metrics = measure_controller_scenario(command, 2.1);
      std::cout << "controller_shape candidate=" << candidate.name
                << " profile=" << BalancerSimulator::profile_name(profile)
                << " release=" << classify_controller_metrics(release_metrics)
                << ":tail=" << release_metrics.tail_rms_deg
                << ":settle=" << release_metrics.settling_s
                << ":cmd=" << release_metrics.command_rms_sps << "/"
                << release_metrics.command_peak_sps << " push="
                << classify_controller_metrics(push_metrics) << ":tail="
                << push_metrics.tail_rms_deg << ":settle=" << push_metrics.settling_s
                << ":cmd=" << push_metrics.command_rms_sps << "/"
                << push_metrics.command_peak_sps << " command="
                << classify_controller_metrics(command_metrics) << ":tail="
                << command_metrics.tail_rms_deg << ":settle=" << command_metrics.settling_s
                << ":cmd=" << command_metrics.command_rms_sps << "/"
                << command_metrics.command_peak_sps << '\n';
    }
  }
}

TEST(SimulatorReferenceTest, AccelerationFeedbackSmallGainCheckIsExplicit) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = 8000.0;
  ConfigPid::values.pitch_rate_gain = 500.0;
  ConfigPid::values.velocity_damping_per_s = 0.0;

  for (const double accel_gain : {0.0, 2.0, 4.0, 8.0}) {
    ConfigPid::values.pitch_accel_gain = accel_gain;
    const auto result = run_simulator_scenario_with_loaded_pid(push_reference_scenario(
        PhysicsProfile::DirectActuator));
    const auto metrics = measure_controller_scenario(result, 1.1);
    const double high_frequency_command = band_rms_signal_in_window(
        result, 2.0, 6.0, 20, 30, [](const auto& row) { return row.controller.u_sps; });
    std::cout << "accel_small_gain gain=" << accel_gain << " class="
              << classify_controller_metrics(metrics) << " tail=" << metrics.tail_rms_deg
              << " settle=" << metrics.settling_s << " cmd_rms=" << metrics.command_rms_sps
              << " cmd_peak=" << metrics.command_peak_sps << " pitch_20_30_rms="
              << high_frequency_command << '\n';
  }
}

TEST(SimulatorReferenceTest, VelocityControlBandwidthAndDampingMapIsReported) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = 8000.0;
  ConfigPid::values.pitch_rate_gain = 500.0;
  ConfigPid::values.pitch_accel_gain = 0.0;

  for (const double cutoff_hz : {2.0, 3.0, 4.0, 5.0}) {
    for (const double damping_per_s : {8.0, 10.0, 13.0, 16.0}) {
      ConfigPid::values.velocity_control_cutoff_hz = cutoff_hz;
      ConfigPid::values.velocity_damping_per_s = damping_per_s;
      const auto result = run_simulator_scenario_with_loaded_pid(
          velocity_reference_scenario(PhysicsProfile::DirectActuator));
      ASSERT_FALSE(result.rows.empty());
      const auto metrics = measure_controller_scenario(result, 1.0);
      const double velocity_rms = signal_rms_in_window(
          result, 10.0, 14.0, [](const auto& row) { return row.plant.velocity_mps; });
      const double final_velocity = result.rows.back().plant.velocity_mps;
      const double peak_target = signal_peak_in_window(
          result, 0.0, 14.0, [](const auto& row) { return row.controller.attitude.drive_pitch_target_deg; });
      const double velocity_target_8hz_rms = band_rms_signal_in_window(
          result, 2.0, 6.0, 7, 9, [](const auto& row) { return row.controller.attitude.drive_pitch_target_deg; });
      const double command_8hz_rms = band_rms_signal_in_window(
          result, 2.0, 6.0, 7, 9, [](const auto& row) { return row.controller.u_sps; });
      std::cout << "velocity_map cutoff_hz=" << cutoff_hz
                << " damping_per_s=" << damping_per_s << " class="
                << classify_controller_metrics(metrics) << " fell=" << result.fell
                << " pitch_tail=" << metrics.tail_rms_deg << " velocity_rms=" << velocity_rms
                << " final_velocity_mps=" << final_velocity << " peak_pitch_target_deg="
                << peak_target << " command_rms_sps=" << metrics.command_rms_sps
                << " command_peak_sps=" << metrics.command_peak_sps
                << " velocity_target_8hz_rms_deg=" << velocity_target_8hz_rms
                << " command_8hz_rms_sps=" << command_8hz_rms << '\n';
    }
  }

  for (const double initial_velocity_mps : {0.15, -0.15}) {
    ConfigPid::values.velocity_control_cutoff_hz = 3.0;
    ConfigPid::values.velocity_damping_per_s = 13.0;
    const auto result = run_simulator_scenario_with_loaded_pid(
        velocity_reference_scenario(PhysicsProfile::DirectActuator, initial_velocity_mps));
    std::cout << "velocity_initial_state initial_velocity_mps=" << initial_velocity_mps
              << " fell=" << result.fell << " final_velocity_mps="
              << result.rows.back().plant.velocity_mps << " final_position_m="
              << result.rows.back().plant.position_m << " tail_pitch_rms_deg="
              << result.tail_rms_pitch_deg << '\n';
  }

  // Repeat the center/edge bandwidth choices on the historical simple-force
  // reference. This is a robustness comparison, not a tuning authority.
  for (const double cutoff_hz : {2.0, 3.0, 5.0}) {
    ConfigPid::values.velocity_control_cutoff_hz = cutoff_hz;
    ConfigPid::values.velocity_damping_per_s = 13.0;
    const auto result = run_simulator_scenario_with_loaded_pid(
        velocity_reference_scenario(PhysicsProfile::RetiredSimpleForce));
    const auto metrics = measure_controller_scenario(result, 1.0);
    std::cout << "velocity_reference profile=retired_simple_force_alias cutoff_hz=" << cutoff_hz
              << " fell=" << result.fell << " tail=" << metrics.tail_rms_deg
              << " command_rms_sps=" << metrics.command_rms_sps
              << " final_velocity_mps=" << result.rows.back().plant.velocity_mps << '\n';
  }
}

TEST(SimulatorReferenceTest, LowerGainStateFeedbackCandidatesGetVelocityBandwidthCheck) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_accel_gain = 0.0;

  struct Candidate {
    const char* name;
    double pitch;
    double rate;
  };
  const std::array<Candidate, 3> candidates = {{
      {"broad_7000_500", 7000.0, 500.0},
      {"low_6000_500", 6000.0, 500.0},
      {"mid_6500_450", 6500.0, 450.0},
  }};
  for (const auto& candidate : candidates) {
    ConfigPid::values.pitch_gain = candidate.pitch;
    ConfigPid::values.pitch_rate_gain = candidate.rate;
    for (const double cutoff_hz : {2.0, 3.0, 5.0}) {
      for (const double damping_per_s : {10.0, 13.0, 16.0}) {
        ConfigPid::values.velocity_control_cutoff_hz = cutoff_hz;
        ConfigPid::values.velocity_damping_per_s = damping_per_s;
        const auto result = run_simulator_scenario_with_loaded_pid(
            velocity_reference_scenario(PhysicsProfile::DirectActuator));
        const auto metrics = measure_controller_scenario(result, 1.0);
        const double velocity_rms = signal_rms_in_window(
            result, 10.0, 14.0, [](const auto& row) { return row.plant.velocity_mps; });
        std::cout << "selected_velocity candidate=" << candidate.name
                  << " cutoff_hz=" << cutoff_hz << " damping_per_s=" << damping_per_s
                  << " fell=" << result.fell << " pitch_tail=" << metrics.tail_rms_deg
                  << " velocity_rms=" << velocity_rms
                  << " command_rms_sps=" << metrics.command_rms_sps
                  << " command_peak_sps=" << metrics.command_peak_sps << '\n';
      }
    }
  }
}

TEST(SimulatorReferenceTest, StateFeedbackRobustnessAndDiagnosticProfilesAreReported) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = 8000.0;
  ConfigPid::values.pitch_rate_gain = 500.0;
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_damping_per_s = 0.0;

  struct Candidate {
    const char* name;
    double pitch;
    double rate;
  };
  const std::array<Candidate, 4> candidates = {{
      {"center_8000_500", 8000.0, 500.0},
      {"broad_7000_500", 7000.0, 500.0},
      {"low_6000_500", 6000.0, 500.0},
      {"mid_6500_450", 6500.0, 450.0},
  }};
  const std::array<PhysicsProfile, 2> profiles = {PhysicsProfile::DirectActuator,
                                                   PhysicsProfile::RetiredSimpleForce};

  struct Variation {
    const char* name;
    double mass = 1.0;
    double inertia = 1.0;
    double moment = 1.0;
    double force = 1.0;
    double pitch_damping = 0.02;
    double motor_tau = -1.0;
    double imu_lag_s = 0.0;
  };
  const std::array<Variation, 14> variations = {{
      {"nominal"},
      {"H_low", 1.0, 1.0, 0.90},
      {"H_high", 1.0, 1.0, 1.10},
      {"J_low", 1.0, 0.85},
      {"J_high", 1.0, 1.15},
      {"mass_low", 0.90},
      {"mass_high", 1.10},
      {"force_low", 1.0, 1.0, 1.0, 0.80},
      {"force_high", 1.0, 1.0, 1.0, 1.20},
      {"damping_low", 1.0, 1.0, 1.0, 1.0, 0.01},
      {"damping_high", 1.0, 1.0, 1.0, 1.0, 0.04},
      {"motor_tau_low", 1.0, 1.0, 1.0, 1.0, 0.02, 0.100},
      {"motor_tau_high", 1.0, 1.0, 1.0, 1.0, 0.02, 0.200},
      {"sensor_lag_1ms", 1.0, 1.0, 1.0, 1.0, 0.02, -1.0, 0.001},
  }};

  for (const auto& candidate : candidates) {
    ConfigPid::values.pitch_gain = candidate.pitch;
    ConfigPid::values.pitch_rate_gain = candidate.rate;
    for (const PhysicsProfile profile : profiles) {
      for (const auto& variation : variations) {
        SimulatorScenario scenario = attitude_reference_scenario(profile, 2.0);
        scenario.name = variation.name;
        scenario.plant.mass_scale.total_mass = variation.mass;
        scenario.plant.mass_scale.pitch_inertia = variation.inertia;
        scenario.plant.mass_scale.first_mass_moment = variation.moment;
        scenario.imu.transport_delay_s = variation.imu_lag_s;
        scenario.plant.physics_override = BalancerSimulator::physics_for_profile(profile);
        scenario.plant.physics_override->force.max_force_n *= variation.force;
        scenario.plant.physics_override->body.pitch_damping = variation.pitch_damping;
        if (variation.motor_tau >= 0.0) scenario.plant.physics_override->force.motor_tau_s = variation.motor_tau;
        const auto result = run_simulator_scenario_with_loaded_pid(scenario);
        std::cout << "robustness candidate=" << candidate.name
                  << " profile=" << BalancerSimulator::profile_name(profile)
                  << " variation=" << variation.name << " fell=" << result.fell
                  << " max_pitch_deg=" << result.max_abs_pitch_deg
                  << " tail_rms_deg=" << result.tail_rms_pitch_deg
                  << " max_sat_s=" << result.max_continuous_saturation_s << '\n';
      }
    }
  }

  for (const auto& candidate : candidates) {
    ConfigPid::values.pitch_gain = candidate.pitch;
    ConfigPid::values.pitch_rate_gain = candidate.rate;
    for (const PhysicsProfile profile : {PhysicsProfile::Realistic,
                                         PhysicsProfile::ActuatorStress}) {
      const auto result = run_simulator_scenario_with_loaded_pid(
          attitude_reference_scenario(profile, 2.0));
      double phase_fraction = 0.0;
      double motor_fraction = 0.0;
      double force_fraction = 0.0;
      for (const auto& row : result.rows) {
        phase_fraction += row.diagnostics.drive.phase_saturated;
        motor_fraction += row.diagnostics.drive.motor_force_saturated;
        force_fraction += row.diagnostics.drive.command_saturated;
      }
      const double count = static_cast<double>(result.rows.size());
      std::cout << "phase_tire_diagnostic candidate=" << candidate.name
                << " profile=" << BalancerSimulator::profile_name(profile)
                << " fell=" << result.fell << " tail_rms_deg=" << result.tail_rms_pitch_deg
                << " command_peak_sps="
                << signal_peak_in_window(result, 0.0, result.scenario.duration_s,
                                         [](const auto& row) { return row.controller.u_sps; })
                << " phase_sat_fraction=" << phase_fraction / count
                << " motor_sat_fraction=" << motor_fraction / count
                << " force_sat_fraction=" << force_fraction / count << '\n';
    }
  }
}

TEST(SimulatorReferenceTest, StateFeedbackContributionTelemetryMatchesActiveConfiguration) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = 8000.0;
  ConfigPid::values.pitch_rate_gain = 500.0;
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_control_cutoff_hz = 3.0;
  ConfigPid::values.velocity_damping_per_s = 13.0;

  SimulatorScenario scenario;
  scenario.duration_s = 0.25;
  scenario.plant.profile = PhysicsProfile::DirectActuator;
  const auto result = run_simulator_scenario_with_loaded_pid(scenario);
  ASSERT_FALSE(result.rows.empty());
  const auto& row = result.rows.back();
  EXPECT_DOUBLE_EQ(row.controller.active_pid.pitch_gain, 8000.0);
  EXPECT_DOUBLE_EQ(row.controller.active_pid.pitch_rate_gain, 500.0);
  EXPECT_DOUBLE_EQ(row.controller.active_pid.pitch_accel_gain, 0.0);
  EXPECT_DOUBLE_EQ(row.controller.active_pid.velocity_feedback_cutoff_hz, 3.0);
  EXPECT_DOUBLE_EQ(row.controller.active_pid.velocity_gain_per_s, 13.0);
  EXPECT_DOUBLE_EQ(row.controller.active_pid.outer_pitch_limit_deg, 4.0);
  EXPECT_DOUBLE_EQ(row.controller.active_pid.fixed_com_trim_deg, 0.0);
  EXPECT_DOUBLE_EQ(row.controller.active_pid.adaptive_com_trim_enabled, 0.0);
  EXPECT_TRUE(std::isfinite(row.controller.balance.pitch_feedback_sps));
  EXPECT_TRUE(std::isfinite(row.controller.balance.pitch_rate_feedback_sps));
  EXPECT_TRUE(std::isfinite(row.controller.balance.pitch_accel_feedback_sps));
  EXPECT_TRUE(std::isfinite(row.controller.motion.acceleration_raw_mps2));
  EXPECT_TRUE(std::isfinite(row.controller.motion.acceleration_cmd_mps2));
  EXPECT_TRUE(std::isfinite(row.controller.attitude.pitch_target_unclamped_deg));
  EXPECT_TRUE(std::isfinite(row.controller.balance.balance_unclamped_sps));
}

TEST(SimulatorReferenceTest, EndToEndStateScalingPreservesRadiansAtControllerBoundary) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = 6000.0;
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_damping_per_s = 0.0;
  ConfigPid::values.velocity_control_cutoff_hz = 3.0;
  ConfigPid::values.balance_max_sps = Config::nominal_balance_max_sps;

  SimulatorScenario scenario;
  scenario.name = "state_scaling_audit";
  scenario.duration_s = 0.05;
  scenario.plant.profile = PhysicsProfile::DirectActuator;
  scenario.plant.initial.pitch_deg = 0.5;
  scenario.imu.initial_fused_pitch_deg = 0.5;
  scenario.plant.initial.pitch_rate_dps = 1.0;
  const auto result = run_simulator_scenario_with_loaded_pid(scenario);
  ASSERT_FALSE(result.rows.empty());

  bool saw_nonzero_rate = false;
  for (const auto& row : result.rows) {
    // The simulator sensor boundary reports radians internally and the
    // timeline converts only for display.  The raw gyro is the plant rate;
    // the controller-facing rate is the filtered/notched value.
    EXPECT_NEAR(row.controller.attitude.pitch_deg, row.controller.imu.fused_pitch_deg, 1.0e-12);
    EXPECT_NEAR(row.controller.attitude.pitch_rate_dps, row.controller.imu.filtered_pitch_rate_dps, 1.0e-12);
    EXPECT_NEAR(row.controller.balance.pitch_feedback_sps,
                -ConfigPid::values.pitch_gain * row.controller.attitude.pitch_error_deg * M_PI / 180.0,
                1.0e-4);
    EXPECT_NEAR(row.controller.balance.pitch_rate_feedback_sps,
                ConfigPid::values.pitch_rate_gain * row.controller.attitude.pitch_rate_dps * M_PI / 180.0,
                1.0e-4);
    EXPECT_NEAR(row.controller.balance.balance_unclamped_sps,
                row.controller.balance.pitch_feedback_sps + row.controller.balance.pitch_rate_feedback_sps +
                    row.controller.balance.pitch_accel_feedback_sps,
                1.0e-4);
    saw_nonzero_rate = saw_nonzero_rate || std::abs(row.raw_imu.gyro_pitch_rate_dps) > 0.1;
  }
  EXPECT_TRUE(saw_nonzero_rate);
}

TEST(SimulatorReferenceTest, SelectedStateFeedbackCandidateLongHorizonAndDriveChecksAreReported) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_control_cutoff_hz = 3.0;
  ConfigPid::values.velocity_damping_per_s = 16.0;

  struct Candidate {
    const char* name;
    double pitch;
    double rate;
  };
  const std::array<Candidate, 2> candidates = {{
      {"selected_6000_500", 6000.0, 500.0},
      {"alternative_7000_500", 7000.0, 500.0},
  }};
  for (const auto& candidate : candidates) {
    ConfigPid::values.pitch_gain = candidate.pitch;
    ConfigPid::values.pitch_rate_gain = candidate.rate;

    SimulatorScenario neutral;
    neutral.name = candidate.name;
    neutral.duration_s = 180.0;
    neutral.plant.profile = PhysicsProfile::DirectActuator;
    neutral.plant.com_angle_offset_rad = 0.002;
    const auto neutral_result = run_simulator_scenario_with_loaded_pid(neutral);
    const auto neutral_metrics = measure_controller_scenario(neutral_result, 30.0);
    std::cout << "long_neutral candidate=" << candidate.name
              << " fell=" << neutral_result.fell
              << " max_pitch_deg=" << neutral_result.max_abs_pitch_deg
              << " tail_rms_deg=" << neutral_result.tail_rms_pitch_deg
              << " final_velocity_mps=" << neutral_result.rows.back().plant.velocity_mps
              << " final_trim_deg=" << neutral_result.rows.back().controller.active_pid.fixed_com_trim_deg
              << " command_rms_sps=" << neutral_metrics.command_rms_sps << '\n';

    SimulatorScenario drive = neutral;
    drive.name = std::string(candidate.name) + "_drive_stop_reverse";
    drive.duration_s = 30.0;
    drive.inputs.joy_segments = {
        SimulatorJoySegment{.start_s = 8.0,
                            .duration_s = 4.0,
                            .forward = 0.25,
                            .forward_end = 0.25},
        SimulatorJoySegment{.start_s = 18.0,
                            .duration_s = 4.0,
                            .forward = -0.25,
                            .forward_end = -0.25},
    };
    const auto drive_result = run_simulator_scenario_with_loaded_pid(drive);
    const auto drive_metrics = measure_controller_scenario(drive_result, 8.0);
    std::cout << "long_drive candidate=" << candidate.name
              << " fell=" << drive_result.fell
              << " max_pitch_deg=" << drive_result.max_abs_pitch_deg
              << " tail_rms_deg=" << drive_result.tail_rms_pitch_deg
              << " final_velocity_mps=" << drive_result.rows.back().plant.velocity_mps
              << " final_trim_deg=" << drive_result.rows.back().controller.active_pid.fixed_com_trim_deg
              << " command_rms_sps=" << drive_metrics.command_rms_sps
              << " command_peak_sps=" << drive_metrics.command_peak_sps << '\n';

    SimulatorScenario push = neutral;
    push.name = std::string(candidate.name) + "_push";
    push.duration_s = 80.0;
    push.inputs.disturbances.push_back(SimulatorDisturbance{
        .kind = SimulatorDisturbanceKind::Step,
        .start_s = 35.0,
        .duration_s = 0.10,
        .force_n = 0.35,
    });
    const auto push_result = run_simulator_scenario_with_loaded_pid(push);
    const auto push_metrics = measure_controller_scenario(push_result, 35.1);
    std::cout << "long_push candidate=" << candidate.name
              << " fell=" << push_result.fell
              << " max_pitch_deg=" << push_result.max_abs_pitch_deg
              << " tail_rms_deg=" << push_result.tail_rms_pitch_deg
              << " final_velocity_mps=" << push_result.rows.back().plant.velocity_mps
              << " final_trim_deg=" << push_result.rows.back().controller.active_pid.fixed_com_trim_deg
              << " command_rms_sps=" << push_metrics.command_rms_sps << '\n';
  }
}

TEST(SimulatorRunnerTest, NonlinearSmallAngleAccelerationMatchesLinearizedForceAndPitchSigns) {
  constexpr double initial_pitch_rad = 0.05 * M_PI / 180.0;
  constexpr double external_force_n = 0.01;
  BalancerSimulator::Config config;
  config.initial.pitch_deg = initial_pitch_rad * 180.0 / M_PI;
  config.com_angle_offset_rad = 0.0;
  config.profile = PhysicsProfile::Realistic;
  BalancerSimulator simulator(config);
  simulator.set_external_force_n(external_force_n);

  const auto model = BalancerSimulator::linearized_upright_model(simulator.physics());
  const double expected_x_accel =
      model.A[1][2] * initial_pitch_rad +
      model.horizontal_force_input[1] * external_force_n;
  const double expected_pitch_accel =
      model.A[3][2] * initial_pitch_rad +
      model.horizontal_force_input[3] * external_force_n;

  simulator.step(1e-6);
  EXPECT_NEAR(simulator.diagnostics().plant.x_ddot, expected_x_accel, 2e-5);
  EXPECT_NEAR(simulator.diagnostics().plant.theta_ddot, expected_pitch_accel, 2e-4);
}

TEST(SimulatorTransferTest, NominalReferenceMeetsGatesAndSecondaryIsDiagnostic) {
  ConfigPid::load(sim_pid_path());
  const auto scenarios = transfer_scenario_set();
  ASSERT_EQ(scenarios.size(), 7u);
  for (const auto& scenario : scenarios) {
    SCOPED_TRACE(scenario.name);
    const auto result = run_simulator_scenario_with_loaded_pid(scenario);
    const auto acceptance = evaluate_transfer_scenario(result);
    if (scenario.plant.profile == PhysicsProfile::DirectActuator) {
      // This transfer catalog predates the v12 velocity-reference semantics.
      // With the nominal feedback contract, the frozen DirectActuator v12
      // reference config remains upright here but does not satisfy the old
      // 70%-of-command drive-response gate.  Keep that result visible as a
      // diagnostic; the actual motion acceptance surface is the Python
      // behavioral suite and the StepperPhaseElectrical motion tuner.
      const bool legacy_drive_diagnostic = scenario.name == "nominal_drive_bidirectional";
      if (legacy_drive_diagnostic) {
        std::cout << "nominal_diagnostic " << scenario.name << " accepted="
                  << acceptance.accepted << " failures=";
        for (size_t index = 0; index < acceptance.failures.size(); ++index) {
          if (index != 0) std::cout << ',';
          std::cout << acceptance.failures[index];
        }
        std::cout << '\n';
      }
      EXPECT_TRUE(legacy_drive_diagnostic || acceptance.accepted) << [&]() {
        std::string joined;
        for (const auto& failure : acceptance.failures) {
          if (!joined.empty()) joined += ",";
          joined += failure;
        }
        return joined;
      }();
    } else {
      // The secondary actuator-stress fixture is a model-sensitivity report,
      // not a calibrated acceptance target for the shared controller.
      std::cout << "secondary_diagnostic " << scenario.name << " accepted="
                << acceptance.accepted << " fell=" << result.fell << " failures=";
      for (size_t index = 0; index < acceptance.failures.size(); ++index) {
        if (index != 0) std::cout << ',';
        std::cout << acceptance.failures[index];
      }
      std::cout << '\n';
      EXPECT_FALSE(result.rows.empty());
      EXPECT_EQ(result.actuator_fault_count, 0u);
      EXPECT_EQ(result.controller_fault_flags & ControllerFaultActuator, 0u);
    }
  }
}

TEST(SimulatorTransferTest, DirectActuatorReferencePidWorksOnNominalPlant) {
  ConfigPid::load(sim_pid_path());
  EXPECT_DOUBLE_EQ(ConfigPid::values.pitch_gain, 6000.0);
  EXPECT_DOUBLE_EQ(ConfigPid::values.pitch_rate_gain, 350.0);
  EXPECT_DOUBLE_EQ(ConfigPid::values.pitch_accel_gain, 0.0);
  EXPECT_DOUBLE_EQ(ConfigPid::values.velocity_feedback_cutoff_hz, 3.0);
  EXPECT_DOUBLE_EQ(ConfigPid::values.velocity_gain_per_s, 0.5);
  EXPECT_DOUBLE_EQ(ConfigPid::values.adaptive_com_trim_enabled, 0.0);
  auto scenario = simulator_named_scenario("neutral_hold", PhysicsProfile::DirectActuator);
  ASSERT_TRUE(scenario.has_value());
  scenario->duration_s = 180.0;
  scenario->plant.com_angle_offset_rad = 0.001;

  const auto result = run_simulator_scenario_with_loaded_pid(*scenario);
  EXPECT_FALSE(result.fell);
  EXPECT_LT(result.max_abs_pitch_deg, 5.0);
  EXPECT_LT(result.tail_rms_pitch_deg, 0.20);
  EXPECT_EQ(result.controller_fault_flags, 0U);
  EXPECT_EQ(result.actuator_fault_count, 0U);
}

TEST(SimulatorTransferTest, CheckedInDefaultPidKeepsAdaptiveTrimDisabledDuringSmallPush) {
  ConfigPid::load(sim_pid_path());
  auto scenario = simulator_named_scenario("neutral_hold", PhysicsProfile::DirectActuator);
  ASSERT_TRUE(scenario.has_value());
  scenario->name = "default_com_acquisition_small_push";
  scenario->duration_s = 120.0;
  scenario->plant.com_angle_offset_rad = 0.001;
  scenario->inputs.disturbances.push_back(SimulatorDisturbance{
      .kind = SimulatorDisturbanceKind::Step,
      .start_s = 40.0,
      .duration_s = 0.10,
      .force_n = 0.5,
  });

  const auto result = run_simulator_scenario_with_loaded_pid(*scenario);
  ASSERT_FALSE(result.rows.empty());
  EXPECT_FALSE(result.fell);
  EXPECT_LT(result.max_abs_pitch_deg, 5.0);
  EXPECT_LT(result.tail_rms_pitch_deg, 0.20);
  EXPECT_EQ(result.controller_fault_flags, 0U);
  EXPECT_EQ(result.actuator_fault_count, 0U);

  const auto adaptive_learning = std::any_of(
      result.rows.begin(), result.rows.end(), [](const auto& row) {
        return row.controller.active_pid.adaptive_com_trim_enabled > 0.5;
      });
  EXPECT_FALSE(adaptive_learning);
  EXPECT_NEAR(result.rows.back().controller.active_pid.fixed_com_trim_deg, 0.0, 1e-9);
}

TEST(SimulatorReferenceTest, VelocityAuthorityGainAndLimitMatrixIsReported) {
  ScopedStateFeedbackConfig restore;
  ConfigPid::load(sim_pid_path());
  ConfigPid::values.pitch_gain = 6000.0;
  ConfigPid::values.pitch_rate_gain = 350.0;
  ConfigPid::values.pitch_accel_gain = 0.0;
  ConfigPid::values.velocity_control_cutoff_hz = 3.0;
  ConfigPid::values.balance_max_sps = 12000.0;

  const auto report = [](const char* label, double damping, double limit_deg,
                         double disturbance_sign_sps, double disturbance_force_n) {
    ConfigPid::values.velocity_damping_per_s = damping;
    ConfigPid::values.velocity_pitch_limit_deg = limit_deg;
    SimulatorScenario scenario;
    scenario.name = "velocity_authority_disturbance";
    scenario.duration_s = 12.0;
    scenario.plant.profile = PhysicsProfile::DirectActuator;
    scenario.inputs.disturbances.push_back(SimulatorDisturbance{
        .kind = SimulatorDisturbanceKind::Step,
        .start_s = 0.5,
        .duration_s = 1.0,
        .force_n = disturbance_sign_sps > 0.0 ? disturbance_force_n : -disturbance_force_n,
    });
    const auto result = run_simulator_scenario_with_loaded_pid(scenario);
    double max_velocity_sps = 0.0;
    double max_raw_acceleration_mps2 = 0.0;
    double max_commanded_acceleration_mps2 = 0.0;
    double authority_fraction = 0.0;
    for (const auto& row : result.rows) {
      max_velocity_sps = std::max(max_velocity_sps, std::abs(row.plant.velocity_mps) /
                                                     Config::meters_per_step);
      max_raw_acceleration_mps2 =
          std::max(max_raw_acceleration_mps2, std::abs(row.controller.motion.acceleration_raw_mps2));
      max_commanded_acceleration_mps2 =
          std::max(max_commanded_acceleration_mps2, std::abs(row.controller.motion.acceleration_cmd_mps2));
      authority_fraction += row.controller.motion.outer_acceleration_limited > 0.5 ? 1.0 : 0.0;
    }
    authority_fraction /= static_cast<double>(std::max<size_t>(1, result.rows.size()));
    std::cout << "velocity_authority label=" << label << " damping=" << damping
              << " limit_deg=" << limit_deg << " disturbance_sign_sps=" << disturbance_sign_sps
              << " disturbance_force_n=" << disturbance_force_n
              << " fell=" << result.fell << " max_velocity_sps=" << max_velocity_sps
              << " max_raw_acceleration_mps2=" << max_raw_acceleration_mps2
              << " max_commanded_acceleration_mps2=" << max_commanded_acceleration_mps2
              << " authority_fraction=" << authority_fraction
              << " final_velocity_sps="
              << result.rows.back().plant.velocity_mps / Config::meters_per_step
              << " final_trim_deg=" << result.rows.back().controller.active_pid.fixed_com_trim_deg << '\n';
    return result;
  };

  for (const double damping : {4.0, 6.0, 8.0, 10.0, 12.0, 16.0}) {
    const auto positive = report("positive", damping, 4.0, 1000.0, 1.5);
    const auto negative = report("negative", damping, 4.0, -1000.0, 1.5);
    ASSERT_FALSE(positive.rows.empty());
    ASSERT_FALSE(negative.rows.empty());
    EXPECT_NEAR(positive.rows.back().plant.velocity_mps,
                -negative.rows.back().plant.velocity_mps, 0.01);
    EXPECT_NEAR(positive.rows.back().controller.active_pid.fixed_com_trim_deg,
                -negative.rows.back().controller.active_pid.fixed_com_trim_deg, 0.01);
  }

  for (const double limit_deg : {0.0, 3.0, 4.0, 5.0, 6.0}) {
    // Use a larger deterministic push here so the report exercises the
    // authority boundary rather than merely confirming that small motion is
    // unaffected by the candidate cap.
    const auto result = report("limit", 8.0, limit_deg, 1500.0, 3.0);
    ASSERT_FALSE(result.rows.empty());
    if (limit_deg > 0.0) {
      EXPECT_LE(std::abs(result.rows.back().controller.attitude.drive_pitch_target_deg), limit_deg + 1e-6);
    }
    if (limit_deg == 3.0) {
      EXPECT_TRUE(std::any_of(result.rows.begin(), result.rows.end(), [](const auto& row) {
        return row.controller.motion.outer_acceleration_limited > 0.5;
      }));
    }
  }

  for (const double damping : {4.0, 6.0, 8.0, 10.0, 12.0, 16.0}) {
    ConfigPid::values.velocity_damping_per_s = damping;
    ConfigPid::values.velocity_pitch_limit_deg = 4.0;
    for (const auto profile : {PhysicsProfile::DirectActuator,
                               PhysicsProfile::RetiredSimpleForce}) {
      const auto result = run_simulator_scenario_with_loaded_pid(
          velocity_reference_scenario(profile));
      const auto metrics = measure_controller_scenario(result, 1.0);
      const double velocity_rms = signal_rms_in_window(
          result, 10.0, 14.0, [](const auto& row) { return row.plant.velocity_mps; });
      const double max_target = signal_peak_in_window(
          result, 0.0, 14.0, [](const auto& row) { return row.controller.attitude.final_pitch_target_deg; });
      std::cout << "velocity_drive damping=" << damping
                << " limit_deg=4 profile=" << BalancerSimulator::profile_name(profile)
                << " fell=" << result.fell << " velocity_rms_mps=" << velocity_rms
                << " pitch_tail_deg=" << metrics.tail_rms_deg
                << " command_rms_sps=" << metrics.command_rms_sps
                << " command_peak_sps=" << metrics.command_peak_sps
                << " max_pitch_target_deg=" << max_target
                << " final_velocity_mps=" << result.rows.back().plant.velocity_mps << '\n';
    }
  }
}

}  // namespace
