// One offline run per process. tools/benchmark_simulator.py owns the matrix
// and evaluates the resulting full-rate timeline with the shared analysis code.
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string_view>

#include "services/main/config.h"
#include "simulator/evaluation/simulator_runner.h"
#include "simulator/runtime/simulator_timeline.h"

namespace {
double number(const char* argument) {
  size_t end = 0;
  const double value = std::stod(argument, &end);
  if (!std::isfinite(value) || argument[end] != '\0') throw std::invalid_argument(argument);
  return value;
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 15 && argc != 17) {
    std::cerr << "Use tools/benchmark_simulator.py (PID CSV mode velocity COM_deg force_N "
                 "push_s duration_s release_s brace_deg runup_sps drive_cap_mps "
                 "traction_coefficient actuator_ramp_mps2 [gyro_hz gyro_rms_dps])\n";
    return 2;
  }
  ConfigPid::load(argv[1]);
  const std::string_view mode = argv[3];
  const double velocity = number(argv[4]);
  const double speed = std::abs(velocity);
  const double sign = std::copysign(1.0, velocity);
  SimulatorScenario scenario;
  scenario.plant.profile = PhysicsProfile::StepperPhaseElectrical;
  scenario.plant.com_angle_offset_rad = units::deg_to_rad(number(argv[5]));
  const double force = number(argv[6]);
  if (force != 0.0) {
    scenario.inputs.disturbances.push_back(
        {.start_s = number(argv[7]), .duration_s = 0.1, .force_n = force});
  }
  scenario.duration_s = number(argv[8]);
  const double release = number(argv[9]);
  const double brace = number(argv[10]);
  const double runup = number(argv[11]);
  const double drive_cap = number(argv[12]);
  const double traction = number(argv[13]);
  const double ramp_rate = number(argv[14]);
  if (argc == 17) {
    const double hz = number(argv[15]);
    const double rms_dps = number(argv[16]);
    // Keep the tone observable on the 400 Hz benchmark timeline.
    if (hz < 0 || hz >= Config::control_hz / 2.0 || rms_dps < 0 ||
        (hz == 0) != (rms_dps == 0) || release <= 2.0) {
      throw std::invalid_argument("Invalid gyro tone frequency or RMS");
    }
    if (drive_cap != 0 || speed > ConfigPid::values.drive_max_velocity_mps) {
      throw std::invalid_argument("Vibration cases must use the configured drive range");
    }
    scenario.imu.pitch_tones.push_back({
        .frequency_hz = hz,
        .amplitude_rad_s = units::deg_to_rad(std::sqrt(2.0) * rms_dps),
        .start_s = 2.0,
        .end_s = release,
    });
  }
  if (scenario.duration_s <= 0 || scenario.duration_s > 60 || speed > 2.0 || release < 0 ||
      release > scenario.duration_s || runup < 0 || runup > kMaxSps || traction <= 0 ||
      ramp_rate < 0 || drive_cap < 0 || drive_cap > 1.5) {
    throw std::invalid_argument("Benchmark inputs outside fixture range");
  }
  if (traction != 1.0) {
    // Explicit grip stress cases only. Leave the nominal plant untouched.
    scenario.plant.edit_physics().contact.traction_coefficient = traction;
  }
  // Only this host process may exceed the production 25% drive allocation.
  // Test the same stick range at every speed, including the brace handoff.
  auto& config = ConfigPid::values;
  if (drive_cap > 0) {
    if (drive_cap < speed ||
        drive_cap > (config.balance_max_sps - config.turn_max_sps) * Config::meters_per_step) {
      throw std::invalid_argument("Drive range outside configured motor budget");
    }
    config.drive_max_velocity_mps = drive_cap;
  }

  if (mode == "noise" || mode == "brace_noise" || mode == "drive_noise") {
    scenario.imu.noise_seed = 42;
    scenario.imu.accel_noise_std_mps2 = 0.20;
    scenario.imu.gyro_noise_std_rad_s = 0.015;
  }
  if (mode == "brace" || mode == "brace_noise" || mode == "direct_brace") {
    scenario.plant.brace.enabled = true;
    scenario.control.momentum_recovery = mode != "direct_brace" && runup == 0;
    scenario.plant.initial.pitch_deg = brace;
    scenario.plant.brace.pitch_deg = std::abs(brace);
    const double request = std::copysign(0.06, brace);
    scenario.inputs.joy_segments.push_back({10.0, release - 10.0, request, 0.0, request});
  } else if (mode == "actuator") {
    scenario.plant.lock_pitch_for_test = true;
  } else if (mode == "drive" || mode == "drive_noise" || mode == "reverse" || mode == "ramp") {
    auto& cap = config.drive_max_velocity_mps;
    if (drive_cap == 0) cap = std::max(cap, speed);  // Historical envelope comparison.
    const double stick = sign * (Config::deadzone + (1.0 - Config::deadzone) * speed / cap);
    const double start = mode == "ramp" ? 4.0 : 2.0;
    const double end = mode == "reverse" ? 9.0 : release;
    if (mode == "ramp") scenario.inputs.joy_segments.push_back({2.0, 2.0, 0.0, 0.0, stick});
    scenario.inputs.joy_segments.push_back({start, end - start, stick, 0.0, stick});
    if (mode == "reverse") {
      scenario.inputs.joy_segments.push_back({end, release - end, -stick, 0.0, -stick});
    }
  } else if (mode != "balance" && mode != "noise") {
    throw std::invalid_argument("Unknown benchmark mode");
  }

  SimulatorEngine engine(scenario);
  const auto ticks = std::llround(scenario.duration_s * Config::control_hz);
  std::vector<SimulatorTimelineRow> rows;
  rows.reserve(static_cast<size_t>(ticks));
  for (int i = 1; i <= ticks; ++i) {
    const double t = static_cast<double>(i) / Config::control_hz;
    std::optional<double> target;
    if (scenario.plant.lock_pitch_for_test) {
      // Zero selects a step request. MotorRunner still enforces its complete slew envelope.
      const double ramp = ramp_rate == 0
                              ? (t >= 2.0 && t < release ? speed : 0.0)
                              : std::min((t - 2.0) * ramp_rate,
                                         speed - std::max(0.0, t - release) * ramp_rate);
      target = sign * std::clamp(ramp, 0.0, speed) / Config::meters_per_step;
    } else if (scenario.plant.brace.enabled && runup > 0 && t >= 9.5 && t < 10.0) {
      target = -std::copysign(std::min(runup, 80000.0 * (t - 9.5)), brace);
    }
    rows.push_back(engine.step(target));
  }
  write_simulator_timeline(argv[2], rows);
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
