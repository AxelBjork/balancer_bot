#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "messages/balancer_msgs.h"
#include "services/control/rate_controller_core.h"
#include "simulator/plant/balancer_simulator.h"
#include "simulator/evaluation/simulator_scenario.h"

struct SimulatorTimelineRow {
  struct PlantSnapshot {
    double pitch_deg = 0.0;
    double pitch_rate_dps = 0.0;
    double position_m = 0.0;
    double velocity_mps = 0.0;
  };

  struct RawImuSnapshot {
    double acc_pitch_deg = 0.0;
    double gyro_pitch_rate_dps = 0.0;
  };

  // Simulator-only high-precision controller terms not carried on the wire.
  struct ControllerExtras {
    double velocity_feedback_reference_mps = 0.0;
    double drive_feedforward_sps = 0.0;
    double balance_correction_sps = 0.0;
    double common_unclamped_sps = 0.0;
  };

  struct FixtureMetadata {
    double brace_pitch_deg = 0.0;
    bool recovery_command_active = false;
  };

  double sim_time_s = 0.0;
  uint32_t seed = 0;
  uint64_t imu_timestamp_us = 0;
  PlantSnapshot plant{};
  RawImuSnapshot raw_imu{};
  ipc::MotorTelemetryPayload motors{};
  bool command_saturated = false;
  ipc::SimVelocityProvenancePayload velocity{};
  ControllerExtras sim_controller{};
  FixtureMetadata fixture{};
  BalancerSimulator::Diagnostics diagnostics{};
  ipc::SystemTelemetryPayload controller{};
};

struct SimulatorRunResult {
  SimulatorScenario scenario;
  SimulatorPhysics physics;
  std::string pid_config_path;
  std::vector<SimulatorTimelineRow> rows;
  bool fell = false;
  double final_pitch_deg = 0.0;
  double max_abs_pitch_deg = 0.0;
  double tail_rms_pitch_deg = 0.0;
  double max_continuous_saturation_s = 0.0;
  uint32_t actuator_fault_count = 0;
  uint32_t controller_fault_flags = 0;
};

struct TransferAcceptance {
  bool accepted = false;
  std::vector<std::string> failures;
};

class SimulatorEngine {
 public:
  explicit SimulatorEngine(const SimulatorScenario& scenario);
  ~SimulatorEngine();
  SimulatorEngine(SimulatorEngine&&) noexcept;
  SimulatorEngine& operator=(SimulatorEngine&&) noexcept;
  SimulatorEngine(const SimulatorEngine&) = delete;
  SimulatorEngine& operator=(const SimulatorEngine&) = delete;

  // An offline fixture can drive MotorRunner only while control is inhibited.
  SimulatorTimelineRow step(std::optional<double> fixture_sps = std::nullopt);
  void set_joystick(double forward, double turn);
  uint64_t current_time_us() const;
  const BalancerSimulator& simulator() const;
  const SimulatorPhysics& physics() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

SimulatorRunResult run_simulator_scenario(const SimulatorScenario& scenario,
                                          const std::string& pid_config_path);
SimulatorRunResult run_simulator_scenario_with_loaded_pid(const SimulatorScenario& scenario);
std::optional<SimulatorScenario> simulator_named_scenario(std::string_view name,
                                                          PhysicsProfile physics_profile);
std::vector<SimulatorScenario> simulator_scenario_set(std::string_view set_name,
                                                      PhysicsProfile physics_profile);
std::vector<SimulatorScenario> transfer_scenario_set();
std::vector<SimulatorScenario> tuning_inner_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::Realistic);
std::vector<SimulatorScenario> tuning_root_controller_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::StepperPhaseElectrical);
std::vector<SimulatorScenario> tuning_authority_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::Realistic);
std::vector<SimulatorScenario> tuning_velocity_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::Realistic);
std::vector<SimulatorScenario> tuning_drive_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::Realistic);
std::vector<SimulatorScenario> tuning_motion_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::StepperPhaseElectrical);
std::vector<SimulatorScenario> tuning_outer_motion_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::StepperPhaseElectrical,
    std::optional<double> cart_damping_override = 1.0);
std::vector<SimulatorScenario> tuning_leaky_integral_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::StepperPhaseElectrical,
    std::optional<double> cart_damping_override = 1.0);
std::vector<SimulatorScenario> tuning_distance_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::StepperPhaseElectrical,
    std::optional<double> cart_damping_override = 1.0);
std::vector<SimulatorScenario> tuning_speed_envelope_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::StepperPhaseElectrical,
    std::optional<double> cart_damping_override = 1.0);
std::vector<SimulatorScenario> tuning_trim_scenario_set(
    PhysicsProfile physics_profile = PhysicsProfile::Realistic);
TransferAcceptance evaluate_transfer_scenario(const SimulatorRunResult& result);
