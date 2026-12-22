#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

#include "services/main/config.h"
#include "simulator/evaluation/simulator_runner.h"
#include "simulator/evaluation/tuner_support.h"
#include "simulator/runtime/simulator_timeline.h"

namespace {

constexpr double kControlDtS = 1.0 / 400.0;

struct Variant {
  std::string name;
  bool endpoint_continuity_enabled;
  bool matched_reference_filter_enabled;
  bool drive_feedforward_enabled;
};

std::string file_component(std::string value) {
  for (char& character : value) {
    if (!std::isalnum(static_cast<unsigned char>(character)) && character != '_' &&
        character != '-' && character != '.') {
      character = '_';
    }
  }
  return value;
}

void write_variant_metrics(std::ofstream& output, const Variant& variant,
                           const SimulatorScenario& scenario,
                           const SimulatorRunResult& result) {
  const auto metrics = calculate_tuning_metrics(result);
  double drive_feedforward_sum = 0.0;
  double balance_correction_abs_sum = 0.0;
  double pitch_error_abs_sum = 0.0;
  size_t steady_count = 0;
  for (const auto& row : result.rows) {
    if (std::abs(row.controller.motion.reference_velocity_mps) < 0.25) continue;
    drive_feedforward_sum += row.sim_controller.drive_feedforward_sps;
    balance_correction_abs_sum += std::abs(row.sim_controller.balance_correction_sps);
    pitch_error_abs_sum += std::abs(row.controller.attitude.pitch_error_deg);
    ++steady_count;
  }
  const double steady_scale = steady_count > 0 ? 1.0 / static_cast<double>(steady_count) : 0.0;
  output << variant.name << ',' << scenario.name << ','
         << result.fell << ',' << result.controller_fault_flags << ','
         << result.actuator_fault_count << ',' << result.max_abs_pitch_deg << ','
         << result.final_pitch_deg << ',' << result.tail_rms_pitch_deg << ','
         << result.max_continuous_saturation_s << ','
         << metrics.mechanical_velocity_hold_target_fraction << ','
         << metrics.mechanical_velocity_hold_abs_error_mps << ','
         << metrics.release_distance_m << ',' << metrics.rebound_velocity_mps << ','
         << drive_feedforward_sum * steady_scale << ','
         << balance_correction_abs_sum * steady_scale << ','
         << pitch_error_abs_sum * steady_scale << ',' << metrics.slew_active_fraction << ','
         << metrics.requested_applied_error_p95_sps << ','
         << metrics.requested_command_delta_p95_sps << ','
         << metrics.integrated_slew_excess_sps << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  std::filesystem::path output_dir = "build/sim/outer_loop_ab";
  std::string pid_path = "pid.conf";
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--output" && index + 1 < argc) {
      output_dir = argv[++index];
    } else if (argument == "--pid" && index + 1 < argc) {
      pid_path = argv[++index];
    } else {
      std::cerr << "Usage: " << argv[0] << " [--output DIR] [--pid FILE]\n";
      return 1;
    }
  }

  std::filesystem::create_directories(output_dir);
  ConfigPid::load(pid_path);
  const std::vector<Variant> variants = {
      {"baseline", false, false, false},
      {"planner_only", true, false, false},
      {"matched_reference_only", false, true, false},
      {"combined", true, true, false},
      {"new_architecture", true, true, true},
  };
  const auto scenarios = tuning_root_controller_scenario_set(
      PhysicsProfile::StepperPhaseElectrical);

  std::ofstream summary(output_dir / "summary.csv");
  summary << "variant,scenario,fell,controller_fault_flags,actuator_fault_count,"
             "max_abs_pitch_deg,final_pitch_deg,tail_rms_pitch_deg,"
             "max_continuous_saturation_s,hold_target_fraction,hold_abs_error_mps,"
             "release_distance_m,rebound_velocity_mps,steady_drive_feedforward_sps,"
             "steady_abs_balance_correction_sps,steady_abs_pitch_error_deg,"
             "slew_active_fraction,requested_applied_error_p95_sps,"
             "requested_command_delta_p95_sps,integrated_slew_excess_sps\n";
  std::ofstream metadata(output_dir / "metadata.txt");
  metadata << "Velocity-reference outer-loop architecture A/B\n"
           << "pid=" << pid_path << "\n"
           << "profile=StepperPhaseElectrical\n"
           << "endpoint_continuity, matched_reference_filter, and drive feedforward are simulator-only hooks\n"
           << "all variants use identical root scenario definitions and gains\n"
           << "controller MotorRunner slew behavior is unchanged\n";

  for (const auto& variant : variants) {
    const auto variant_dir = output_dir / variant.name;
    std::filesystem::create_directories(variant_dir);
    for (const auto& source_scenario : scenarios) {
      auto scenario = source_scenario;
      scenario.control.endpoint_continuity_enabled =
          variant.endpoint_continuity_enabled;
      scenario.control.matched_reference_filter_enabled =
          variant.matched_reference_filter_enabled;
      scenario.control.drive_feedforward_enabled = variant.drive_feedforward_enabled;
      const auto result = run_simulator_scenario_with_loaded_pid(scenario);
      write_simulator_timeline(variant_dir / (file_component(scenario.name) + ".csv"), result.rows);
      write_variant_metrics(summary, variant, scenario, result);
    }
  }
  std::cout << "variants=" << variants.size() << " scenarios=" << scenarios.size()
            << " output=" << output_dir << '\n';
  return 0;
}
