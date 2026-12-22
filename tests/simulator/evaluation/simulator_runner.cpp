#include "simulator/evaluation/simulator_runner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "messages/types.h"
#include "services/main/config.h"

namespace {

constexpr double kFallPitchDeg = 75.0;
constexpr double kTickDtS = 1.0 / 400.0;

}  // namespace

SimulatorRunResult run_simulator_scenario_with_loaded_pid(const SimulatorScenario& scenario) {
  SimulatorEngine engine(scenario);
  SimulatorRunResult result;
  result.scenario = scenario;
  result.physics = engine.physics();
  result.rows.reserve(static_cast<size_t>(scenario.duration_s * Config::control_hz));

  const int steps = std::max(1, static_cast<int>(std::llround(scenario.duration_s / kTickDtS)));
  result.max_abs_pitch_deg = units::rad_to_deg(std::abs(engine.simulator().get_pitch()));
  double continuous_saturation_s = 0.0;

  for (int i = 0; i < steps; ++i) {
    const SimulatorTimelineRow row = engine.step();
    result.rows.push_back(row);
    result.max_abs_pitch_deg = std::max(result.max_abs_pitch_deg, std::abs(row.plant.pitch_deg));
    result.controller_fault_flags |= row.controller.controller_fault_flags;
    if (row.controller.actuator_fault) ++result.actuator_fault_count;
    if (row.command_saturated) {
      continuous_saturation_s += kTickDtS;
      result.max_continuous_saturation_s =
          std::max(result.max_continuous_saturation_s, continuous_saturation_s);
    } else {
      continuous_saturation_s = 0.0;
    }
  }

  result.final_pitch_deg = units::rad_to_deg(engine.simulator().get_pitch());
  result.fell = result.max_abs_pitch_deg > kFallPitchDeg;
  double tail_squared = 0.0;
  const size_t tail_count = std::min(result.rows.size(), static_cast<size_t>(2.0 / kTickDtS));
  const size_t tail_begin = result.rows.size() - tail_count;
  for (size_t index = tail_begin; index < result.rows.size(); ++index) {
    const double pitch_deg = result.rows[index].plant.pitch_deg;
    tail_squared += pitch_deg * pitch_deg;
  }
  if (tail_count > 0) {
    result.tail_rms_pitch_deg = std::sqrt(tail_squared / static_cast<double>(tail_count));
  }
  return result;
}

SimulatorRunResult run_simulator_scenario(const SimulatorScenario& scenario,
                                          const std::string& pid_config_path) {
  ConfigPid::load(pid_config_path);
  SimulatorRunResult result = run_simulator_scenario_with_loaded_pid(scenario);
  result.pid_config_path = pid_config_path;
  return result;
}

TransferAcceptance evaluate_transfer_scenario(const SimulatorRunResult& result) {
  TransferAcceptance acceptance;
  const bool corner = result.scenario.name.rfind("nominal_", 0) != 0;
  const bool release = result.scenario.name.find("release") != std::string::npos;
  const bool push = result.scenario.name.find("push") != std::string::npos;
  const bool drive = result.scenario.name.find("drive") != std::string::npos;
  const auto reject = [&](bool condition, std::string reason) {
    if (condition) acceptance.failures.push_back(std::move(reason));
  };

  const auto window_rms = [&](double start_s, double end_s, const auto& select) {
    double squared = 0.0;
    size_t count = 0;
    for (const auto& row : result.rows) {
      if (row.sim_time_s < start_s || row.sim_time_s >= end_s) continue;
      const double value = select(row);
      squared += value * value;
      ++count;
    }
    return count > 0 ? std::sqrt(squared / static_cast<double>(count))
                     : std::numeric_limits<double>::infinity();
  };
  const auto window_mean = [&](double start_s, double end_s, const auto& select) {
    double sum = 0.0;
    size_t count = 0;
    for (const auto& row : result.rows) {
      if (row.sim_time_s < start_s || row.sim_time_s >= end_s) continue;
      sum += select(row);
      ++count;
    }
    return count > 0 ? sum / static_cast<double>(count)
                     : std::numeric_limits<double>::quiet_NaN();
  };

  reject(result.fell, "fell");
  reject(result.max_abs_pitch_deg >= 20.0, "peak_pitch");
  reject(result.actuator_fault_count != 0, "actuator_fault");
  const uint32_t invalid_timing_or_runtime_faults =
      result.controller_fault_flags & ~static_cast<uint32_t>(ControllerFaultNoImu);
  reject(invalid_timing_or_runtime_faults != ControllerFaultNone, "controller_fault");
  reject(result.tail_rms_pitch_deg >= (corner ? 1.5 : 1.0), "tail_rms");
  reject(result.max_continuous_saturation_s >= 0.500, "continuous_saturation");

  for (const auto& row : result.rows) {
    const auto& c = row.controller;
    const bool finite =
        std::isfinite(row.plant.pitch_deg) && std::isfinite(row.plant.pitch_rate_dps) &&
        std::isfinite(row.plant.position_m) && std::isfinite(row.plant.velocity_mps) &&
        std::isfinite(c.attitude.pitch_deg) && std::isfinite(c.attitude.pitch_rate_dps) &&
        std::isfinite(c.u_sps) && std::isfinite(c.observer.corrected_axle_velocity_sps);
    if (!finite) {
      reject(true, "non_finite");
      break;
    }
  }

  const double end_s = result.scenario.duration_s;
  const double preceding_pitch_rms =
      window_rms(end_s - 4.0, end_s - 2.0, [](const auto& row) { return row.plant.pitch_deg; });
  const double final_pitch_rms =
      window_rms(end_s - 2.0, end_s, [](const auto& row) { return row.plant.pitch_deg; });
  // The non-nominal profiles deliberately add IMU noise and lag. Their absolute tail-RMS gate
  // remains strict, but comparing adjacent noisy windows needs a larger noise floor.
  const double tail_growth_limit = corner ? 0.10 : 0.05;
  reject(final_pitch_rms > preceding_pitch_rms + tail_growth_limit, "growing_tail");

  if (release || push) {
    const double mean_neutral_speed = window_mean(end_s - 2.0, end_s, [](const auto& row) {
      return row.controller.observer.corrected_axle_velocity_sps;
    });
    reject(!std::isfinite(mean_neutral_speed) || std::abs(mean_neutral_speed) >= 150.0,
           "neutral_speed");
  }

  if (push) {
    const auto recovered_after = [&](double disturbance_end_s) {
      return std::any_of(result.rows.begin(), result.rows.end(), [&](const auto& row) {
        return row.sim_time_s >= disturbance_end_s && row.sim_time_s <= disturbance_end_s + 3.0 &&
               std::abs(row.plant.pitch_deg) < 2.0;
      });
    };
    reject(!recovered_after(2.1) || !recovered_after(10.1), "push_recovery");
  }

  if (drive) {
    // The drive segment is deliberately a 0.20 normalized command. Its
    // reference speed is now explicit SI configuration rather than an
    // acceleration/damping equilibrium inferred from legacy fields.
    const double normalized_drive =
        std::clamp((0.20 - Config::deadzone) / (1.0 - Config::deadzone), 0.0, 1.0);
    const double expected_speed_sps =
        normalized_drive * ConfigPid::values.drive_max_velocity_mps / Config::meters_per_step;
    const double target_sps = std::clamp(0.70 * expected_speed_sps, 50.0, 800.0);
    const auto first_correct_output = [&](double start_s, double sign) {
      return std::any_of(result.rows.begin(), result.rows.end(), [&](const auto& row) {
        return row.sim_time_s >= start_s && row.sim_time_s <= start_s + 0.5 &&
               sign * row.controller.u_sps > 1.0;
      });
    };
    const auto reaches_speed = [&](double start_s, double sign) {
      return std::any_of(result.rows.begin(), result.rows.end(), [&](const auto& row) {
        return row.sim_time_s >= start_s && row.sim_time_s <= start_s + 2.5 &&
               sign * row.controller.observer.corrected_axle_velocity_sps >= 0.70 * target_sps;
      });
    };
    const double positive_speed = window_mean(9.5, 10.8, [](const auto& row) {
      return row.controller.observer.corrected_axle_velocity_sps;
    });
    const double negative_speed = window_mean(16.5, 17.8, [](const auto& row) {
      return row.controller.observer.corrected_axle_velocity_sps;
    });
    const auto reaches_stop = [&](double start_s) {
      return std::any_of(result.rows.begin(), result.rows.end(), [&](const auto& row) {
        return row.sim_time_s >= start_s && row.sim_time_s <= start_s + 1.5 &&
               std::abs(row.controller.observer.corrected_axle_velocity_sps) < 200.0;
      });
    };
    const double symmetric_scale = 0.5 * (std::abs(positive_speed) + std::abs(negative_speed));

    reject(!first_correct_output(8.0, 1.0) || !first_correct_output(15.0, -1.0),
           "drive_direction");
    reject(!reaches_speed(8.0, 1.0) || !reaches_speed(15.0, -1.0), "drive_response");
    reject(!std::isfinite(symmetric_scale) || symmetric_scale <= 0.0 ||
               std::abs(positive_speed + negative_speed) > 0.30 * symmetric_scale,
           "drive_symmetry");
    reject(!reaches_stop(11.0) || !reaches_stop(18.0), "stop_speed");
  }

  acceptance.accepted = acceptance.failures.empty();
  return acceptance;
}
