#pragma once

#include <optional>

enum class PhysicsProfile {
  // Existing wire values remain stable: simplified=0, realistic=1,
  // actuator_stress=2. New offline-only references follow them.
  Simplified = 0,
  Realistic = 1,
  // Realistic with the deliberately conservative aggregate actuator lag used
  // for robustness experiments. This is not the nominal motor time constant.
  ActuatorStress = 2,
  // Direct applied-force references bypass the phase-position model. They are
  // controller-architecture fixtures, not hardware-calibrated motor models.
  // Numeric value 3 is retained from the former IdealForce profile so old
  // simulator requests remain wire-compatible.
  DirectActuator = 3,
  // Source/config compatibility alias. New code and reports should use
  // DirectActuator; this is intentionally not a separate profile value.
  IdealForce = DirectActuator,
  // Wire values 4 and 5 are retained only so old simulator requests can be
  // rejected/migrated without renumbering the message field.  They no longer
  // select active actuator implementations.
  RetiredSimpleForce = 4,
  RetiredNoSlipActuator = 5,
  // First-stage magnetic-field/rotor phase model. It uses the authoritative
  // production 1/32 kinematics and ideal current tracking; electrical
  // dynamics are deferred.
  StepperPhase = 6,
  // First electrical/driver-stage StepperPhase model. It retains the same
  // mechanical topology but bounds current evolution with motor R/L,
  // back-EMF, and bus voltage.
  StepperPhaseElectrical = 7,
};

// Chassis translation and pitch damping are generalized viscous loads.
// Gravity can be set to zero for conservative energy tests.
struct BodyPhysics {
  double cart_damping = 1.0;   // N s/m
  double pitch_damping = 0.02;  // N m s/rad
  double gravity_mps2 = 9.81;
};

struct ContactPhysics {
  double traction_coefficient = 1.0;
  // Rolling resistance opposes motion. Breakaway holds a stationary contact.
  double rolling_resistance_force_n = 0.0;
  double static_breakaway_force_n = 0.0;
};

// Force-based reference and diagnostic profiles. Stepper profiles use the
// current/torque model instead, but still report the equivalent force ceiling.
struct ForceActuatorPhysics {
  double max_force_n = 22.5;
  double no_load_speed_mps = 1.2;
  double motor_velocity_damping = 8.0;
  double motor_tau_s = 0.008;
  double phase_error_limit_steps = 16.0;
  double tire_stiffness_n_per_m = 3000.0;
  double tire_damping_n_s_per_m = 12.0;
  double wheel_equivalent_mass_kg = 0.10;
  double direct_force_per_sps = 0.0;
  double command_delay_s = 0.0;
  bool speed_dependent_force_limit = false;
  bool force_from_velocity_error = false;
};

struct StepperPhysics {
  // Offline comparison against a continuously advancing magnetic field.
  bool continuous_field = false;
  // Absolute wheel/hub/rotor inertia contributes to xdot/r. Motor damping
  // acts on rotor velocity relative to the chassis.
  double rotating_inertia_kg_m2_per_motor = 0.0;
  double motor_relative_damping_nm_s_per_rad = 0.0;
  // Grounded stepper airgap/field-slip damping (acts on omega_field - omega_rotor)
  // that damps the ~62 Hz coupled phase mode without adding steady rolling drag.
  double phase_relative_damping_nm_s_per_rad = 0.0;
  double current_limit_a = 1.065;
  double bus_voltage_v = 11.1;
};

// Derived from the profile. A plant has exactly one actuator model.
enum class ActuatorModel { LegacyForce, DirectForce, StepperPhase, StepperPhaseElectrical };

struct SimulatorPhysics {
  ActuatorModel actuator = ActuatorModel::LegacyForce;
  BodyPhysics body;
  ContactPhysics contact;
  ForceActuatorPhysics force;
  StepperPhysics stepper;
  // Zero integrates once per call. Stepper profiles resolve the phase mode
  // independently of the 400 Hz controller tick.
  double max_physical_integration_step_s = 0.0;

  bool uses_direct_force() const { return actuator == ActuatorModel::DirectForce; }
  bool uses_electrical_stepper() const { return actuator == ActuatorModel::StepperPhaseElectrical; }
  bool uses_stepper() const {
    return actuator == ActuatorModel::StepperPhase || uses_electrical_stepper();
  }
};

struct SimulatorInitialState {
  double pitch_deg = 0.0;
  double pitch_rate_dps = 0.0;
  double velocity_mps = 0.0;
};

// Independent multipliers of the nominal M, H and J about the axle.
struct SimulatorMassScale {
  double total_mass = 1.0;
  double first_mass_moment = 1.0;
  double pitch_inertia = 1.0;
};

struct SimulatorBrace {
  // One-sided compliant contact. No torque inside the supported region.
  bool enabled = false;
  double pitch_deg = 67.0;
  double stiffness_nm_per_rad = 40.0;
  double damping_nm_s_per_rad = 0.8;
};

// Physical plant only. Standalone plant tests historically start with a
// biased release. SimulatorScenario selects a neutral start explicitly.
struct SimulatorConfig {
  PhysicsProfile profile = PhysicsProfile::Realistic;
  SimulatorInitialState initial{.pitch_deg = 2.0};
  double com_angle_offset_rad = 0.001;
  SimulatorMassScale mass_scale{};
  SimulatorBrace brace{};
  double imu_height_m = 0.070;
  bool lock_pitch_for_test = false;  // Offline actuator-envelope fixture.

  // A full override replaces the profile. For a single change, start from
  // the selected profile and preserve any earlier edits with edit_physics().
  std::optional<SimulatorPhysics> physics_override{};
  SimulatorPhysics resolved_physics() const;
  SimulatorPhysics& edit_physics();
};
