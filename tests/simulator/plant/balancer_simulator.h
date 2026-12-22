#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <string_view>

#include "messages/balancer_msgs.h"
#include "services/main/config.h"
#include "simulator/plant/simulator_config.h"
#include "simulator/plant/stepper_phase_actuator.h"

class BalancerSimulator {
 public:
  using Config = SimulatorConfig;

  struct State {
    double pitch = 0.0;
    double pitch_rate = 0.0;
    double position = 0.0;
    double velocity = 0.0;
  };

  struct DriveDiagnostics {
    double target_wheel_velocity = 0.0;
    double actual_wheel_velocity = 0.0;
    double velocity_error = 0.0;
    double f_cmd = 0.0;
    double f_app = 0.0;
    double desired_drive_force = 0.0;
    double limited_drive_force = 0.0;
    double applied_drive_force = 0.0;
    double desired_tire_force = 0.0;
    double phase_error_steps = 0.0;
    double missed_steps = 0.0;
    double traction_limit_n = 0.0;
    double motor_force_limit_n = 0.0;
    bool command_saturated = false;
    bool phase_saturated = false;
    bool motor_force_saturated = false;
    bool traction_saturated = false;
  };

  struct PlantDiagnostics {
    double external_force_n = 0.0;
    double external_com_bias_rad = 0.0;
    double x_ddot = 0.0;
    double theta_ddot = 0.0;
  };

  struct StepperSideDiagnostics {
    struct Phase {
      double commanded_microsteps = 0.0;
      double commanded_field_angle_rad = 0.0;
      double commanded_field_electrical_angle_rad = 0.0;
      double actual_relative_angle_rad = 0.0;
      double actual_rotor_electrical_angle_rad = 0.0;
      double electrical_phase_error_rad = 0.0;
      double unwrapped_electrical_phase_error_rad = 0.0;
      double field_rotor_relative_velocity_rad_s = 0.0;
      double electrical_cycle_index = 0.0;
      double accumulated_electrical_cycle_slips = 0.0;
      bool electrical_cycle_slipped = false;
    };

    struct Wheel {
      double torque_nm = 0.0;
      double damping_torque_nm = 0.0;
      double applied_torque_nm = 0.0;
      double motor_relative_velocity_rad_s = 0.0;
      double wheel_angle_rad = 0.0;
      double wheel_angular_velocity_rad_s = 0.0;
      double requested_contact_force_n = 0.0;
      double actual_contact_force_n = 0.0;
      double traction_limit_n = 0.0;
    };

    struct Electrical {
      double current_ref_a = 0.0;
      double current_ref_b = 0.0;
      double current_a = 0.0;
      double current_b = 0.0;
      double phase_voltage_a = 0.0;
      double phase_voltage_b = 0.0;
      double back_emf_a = 0.0;
      double back_emf_b = 0.0;
      double electrical_power_w = 0.0;
      double mechanical_power_w = 0.0;
      double resistive_loss_w = 0.0;
      double magnetic_energy_j = 0.0;
      bool voltage_saturated = false;
    };

    Phase phase{};
    Wheel wheel{};
    Electrical electrical{};
  };

  struct StepperDiagnostics {
    StepperSideDiagnostics left{};
    StepperSideDiagnostics right{};
    double commanded_field_velocity_mps = 0.0;
    double summed_torque_nm = 0.0;
    double actual_wheel_velocity_mps = 0.0;
    double chassis_velocity_mps = 0.0;
    // Electrical-profile contact/ground diagnostics. The legacy wheel field
    // above remains for compatibility; these fields make the independent
    // wheel, chassis, and slip velocities explicit.
    double wheel_surface_velocity_mps = 0.0;
    double chassis_ground_velocity_mps = 0.0;
    double slip_velocity_mps = 0.0;
    double accumulated_slip_distance_m = 0.0;
    double wheel_acceleration_mps2 = 0.0;
    double requested_contact_force_n = 0.0;
    double actual_contact_force_n = 0.0;
    double traction_limit_n = 0.0;
    double traction_utilization = 0.0;
    bool traction_saturated = false;
    bool contact_sticking = false;
    bool static_contact_active = false;
  };

  struct BraceDiagnostics {
    bool contact_active = false;
    double penetration_rad = 0.0;
    double torque_nm = 0.0;
  };

  struct Diagnostics {
    DriveDiagnostics drive{};
    PlantDiagnostics plant{};
    // StepperPhase-only diagnostics. These remain internal simulator fields;
    // the production telemetry wire schema is unchanged.
    StepperDiagnostics stepper{};
    // Simulator-only brace diagnostics. These are zero/inactive unless the
    // physical brace fixture is enabled and contacted.
    BraceDiagnostics brace{};
  };

  struct LinearizedUprightModel {
    std::array<std::array<double, 4>, 4> A{};
    std::array<double, 4> horizontal_force_input{};
    std::array<double, 4> motor_force_input{};
  };

  struct StepperMassMatrix {
    double d11 = 0.0;
    double d12 = 0.0;
    double d22 = 0.0;
    double determinant = 0.0;
  };

  explicit BalancerSimulator(const Config& cfg = Config());

  void set_motor_targets(double left_sps, double right_sps);
  void set_emitted_steps(double left_steps, double right_steps);
  void set_emitted_motor_steps(double left_steps, double right_steps);
  void set_emitted_motor_step_indices(std::int64_t left_steps, std::int64_t right_steps);
  // Simulator-only analytical fixture. When set, the StepperPhase mechanical
  // equations use these two torques instead of the actuator's phase torque.
  // This lets tests compare direct generalized torque with phase-generated
  // torque without adding another production actuator path.
  void set_stepper_direct_torque_for_test(double left_torque_nm, double right_torque_nm);
  void clear_stepper_direct_torque_for_test();
  // Test-only phase-mode initialization.  The production simulator derives
  // this state from rolling mechanics; exposing it here keeps isolated
  // numerical ringdown tests on the same plant/actuator path.
  void set_stepper_relative_angles_for_test(double left_angle_rad,
                                             double right_angle_rad);
  void set_external_force_n(double force_n);
  void set_external_com_bias_rad(double com_bias_rad);
  // Test-only placement used to model a robot already resting against the
  // brace.  No controller assistance or estimator state is changed.
  void place_on_brace_for_test(double pitch_deg);
  void step(double dt_s);
  ipc::ImuRawPayload make_raw_imu_payload(uint64_t sim_time_us) const;

  const Config& config() const {
    return cfg_;
  }
  const SimulatorPhysics& physics() const {
    return physics_;
  }
  const State& state() const {
    return state_;
  }
  const Diagnostics& diagnostics() const {
    return diagnostics_;
  }
  ipc::SimPlantTelemetryPayload plant_telemetry() const {
    return {
        .plant_pitch_deg = units::rad_to_deg(state_.pitch),
        .plant_pitch_rate_dps = units::rad_to_deg(state_.pitch_rate),
        .plant_position_m = state_.position,
        .plant_velocity_mps = state_.velocity,
        .external_force_n = diagnostics_.plant.external_force_n,
        .external_com_bias_rad = diagnostics_.plant.external_com_bias_rad,
        .x_ddot = diagnostics_.plant.x_ddot,
        .theta_ddot = diagnostics_.plant.theta_ddot,
    };
  }
  ipc::SimDriveTelemetryPayload drive_telemetry() const {
    const auto& d = diagnostics_.drive;
    return {
        .target_wheel_velocity = d.target_wheel_velocity,
        .actual_wheel_velocity = d.actual_wheel_velocity,
        .plant_velocity_error = d.velocity_error,
        .f_cmd = d.f_cmd,
        .f_app = d.f_app,
        .phase_error_steps = d.phase_error_steps,
        .missed_steps = d.missed_steps,
        .traction_limit_n = d.traction_limit_n,
        .motor_force_limit_n = d.motor_force_limit_n,
        .force_saturated = d.command_saturated,
    };
  }
  ipc::SimMassScaleTelemetryPayload mass_scale_telemetry() const {
    return {
        .total_mass_scale = cfg_.mass_scale.total_mass,
        .first_mass_moment_scale = cfg_.mass_scale.first_mass_moment,
        .pitch_inertia_scale = cfg_.mass_scale.pitch_inertia,
    };
  }
  ipc::SimPhysicsTelemetryPayload physics_telemetry() const {
    return {
        .motor_max_force_n = physics_.force.max_force_n,
        .motor_no_load_speed_mps = physics_.force.no_load_speed_mps,
        .motor_velocity_damping = physics_.force.motor_velocity_damping,
        .motor_tau_s = physics_.force.motor_tau_s,
        .traction_coefficient = physics_.contact.traction_coefficient,
        .pitch_damping = physics_.body.pitch_damping,
        .cart_damping = physics_.body.cart_damping,
        .phase_error_limit_steps = physics_.force.phase_error_limit_steps,
        .tire_stiffness_n_per_m = physics_.force.tire_stiffness_n_per_m,
        .tire_damping_n_s_per_m = physics_.force.tire_damping_n_s_per_m,
        .wheel_equivalent_mass_kg = physics_.force.wheel_equivalent_mass_kg,
        .stepper_current_limit_a = physics_.stepper.current_limit_a,
        .stepper_bus_voltage_v = physics_.stepper.bus_voltage_v,
    };
  }
  ipc::SimBraceTelemetryPayload brace_telemetry() const {
    return {
        .brace_pitch_deg = cfg_.brace.pitch_deg,
        .brace_penetration_deg = units::rad_to_deg(diagnostics_.brace.penetration_rad),
        .brace_torque_nm = diagnostics_.brace.torque_nm,
        .brace_enabled = cfg_.brace.enabled,
        .brace_contact_active = diagnostics_.brace.contact_active,
    };
  }
  ipc::SimStepperTelemetryPayload stepper_telemetry() const {
    const auto& s = diagnostics_.stepper;
    return {
        .stepper_traction_utilization = s.traction_utilization,
        .stepper_accumulated_slip_distance_m = s.accumulated_slip_distance_m,
        .stepper_summed_torque_nm = s.summed_torque_nm,
        .stepper_accumulated_cycle_slips_left =
            static_cast<uint32_t>(s.left.phase.accumulated_electrical_cycle_slips),
        .stepper_accumulated_cycle_slips_right =
            static_cast<uint32_t>(s.right.phase.accumulated_electrical_cycle_slips),
        .stepper_voltage_saturated_left = s.left.electrical.voltage_saturated,
        .stepper_voltage_saturated_right = s.right.electrical.voltage_saturated,
    };
  }
  const stepper_phase::Output& stepper_phase_output() const {
    return stepper_phase_actuator_.output();
  }
  const stepper_phase::ElectricalOutput& stepper_phase_electrical_output() const {
    return stepper_phase_electrical_actuator_.output();
  }
  double get_pitch() const {
    return state_.pitch;
  }
  double get_position() const {
    return state_.position;
  }

  static SimulatorPhysics physics_for_profile(PhysicsProfile profile);
  static std::string_view profile_name(PhysicsProfile profile);
  static StepperMassMatrix stepper_mass_matrix(
      const SimulatorPhysics& physics, double pitch_rad, SimulatorMassScale scale = {});
  static LinearizedUprightModel linearized_upright_model(const SimulatorPhysics& physics);
  static std::array<double, 4> overdamped_candidate_poles(const SimulatorPhysics& physics);

 private:
  enum class IntegrationScheme {
    Trapezoidal,
    SemiImplicitEuler,
  };

  struct RigidBodyStepInput {
    double horizontal_force_n = 0.0;
    double body_torque_nm = 0.0;
    double total_wheel_inertia_kg_m2 = 0.0;
    double wheel_radius_m = 0.0;
    double dt_s = 0.0;
    IntegrationScheme integration = IntegrationScheme::SemiImplicitEuler;
    bool enable_contact_friction = false;
    bool clamp_pitch_after_step = true;
  };

  struct RigidBodyStepResult {
    double x_ddot = 0.0;
    double theta_ddot = 0.0;
    bool static_contact = false;
  };

  void step_once(double dt_s);
  void step_stepper_once(double dt_s);
  void step_direct_force_once(double dt_s, double avg_steps_per_sec, double target_wheel_velocity);
  void step_compliant_tire_once(double dt_s, double avg_steps_per_sec,
                                double target_wheel_velocity);
  RigidBodyStepResult step_rigid_body(const RigidBodyStepInput& input);
  void clamp_fallen_state();
  void step_stepper_electrical_once(double dt_s, double commanded_left_steps,
                                    double commanded_right_steps,
                                    double field_velocity_left_mps,
                                    double field_velocity_right_mps);
  struct MassProperties {
    explicit MassProperties(SimulatorMassScale scale);
    double total_mass_kg;
    double first_mass_moment_kg_m;
    double pitch_inertia_kg_m2;
  };

  static StepperMassMatrix stepper_mass_matrix_with_cosine(
      const SimulatorPhysics& physics, double cos_pitch, const MassProperties& mass);

  struct DelayedCommand {
    double time_s = 0.0;
    double command_sps = 0.0;
  };

  struct ActuatorCommandState {
    double left_target_sps = 0.0;
    double right_target_sps = 0.0;
    double actuator_time_s = 0.0;
    double delayed_command_sps = 0.0;
    std::deque<DelayedCommand> history;

    double delayedTarget(double dt_s, double target_sps, double delay_s);
  };

  // Each rotor has its own mechanical motion and electrical synchronization
  // history. Absolute rim speed is relative_velocity_mps + r * pitch_rate.
  struct WheelState {
    double relative_velocity_mps = 0.0;
    std::optional<std::int64_t> cycle;
    std::uint64_t slips = 0;

    void observe_phase(double unwrapped_error_rad);
  };

  struct DrivetrainState {
    double applied_drive_force = 0.0;
    double wheel_position_m = 0.0;
    double wheel_velocity_mps = 0.0;
    WheelState left_wheel{};
    WheelState right_wheel{};
    double accumulated_slip_distance_m = 0.0;
    double missed_distance_m = 0.0;
  };

  struct EmittedStepState {
    double avg_steps = 0.0;
    double left_steps = 0.0;
    double right_steps = 0.0;
    double continuous_field_left_steps = 0.0;
    double continuous_field_right_steps = 0.0;
    bool have_external_steps = false;
    bool have_external_step_indices = false;
  };

  struct DisturbanceState {
    double external_force_n = 0.0;
    double external_com_bias_rad = 0.0;
  };

  Config cfg_;
  SimulatorPhysics physics_;
  MassProperties mass_;
  State state_{};
  ActuatorCommandState command_{};
  DrivetrainState drivetrain_{};
  EmittedStepState steps_{};
  DisturbanceState disturbance_{};
  std::optional<std::array<double, 2>> stepper_direct_torque_for_test_;
  stepper_phase::Actuator stepper_phase_actuator_;
  stepper_phase::ElectricalActuator stepper_phase_electrical_actuator_;
  Diagnostics diagnostics_{};

 public:
  struct HardwareNominal {
    static constexpr double gravity = 9.81;
    // Use the production geometry as the single source of truth.  The
    // measured wheel radius is 41.2 mm (82.4 mm diameter).
    static constexpr double wheel_radius = ::Config::wheel_diam_m / 2.0;
    static constexpr double motor_count = 2.0;
    // Manufacturer holding torque is specified at rated current in each
    // winding.  StepperPhase uses the Euclidean two-winding current-vector
    // amplitude, so the vector torque/back-EMF constants are normalized by
    // sqrt(2) rather than treating 0.45 / 1.5 as a vector constant.
    static constexpr double motor_stall_torque_nm = 0.45;
    static constexpr double motor_rated_phase_current_a = 1.5;
    static constexpr double stepper_sqrt_two = 1.4142135623730950488;
    static constexpr double stepper_torque_constant_nm_per_a =
        motor_stall_torque_nm / (stepper_sqrt_two * motor_rated_phase_current_a);
    static constexpr double stepper_back_emf_constant_v_per_rad_s =
        stepper_torque_constant_nm_per_a;
    static constexpr double combined_stall_force_n =
        motor_count * motor_stall_torque_nm / wheel_radius;
    static constexpr double total_mass_kg = 1.032;
    // Measured complete-robot COM height is 60 mm above the axle: H = T * z_c.
    static constexpr double first_mass_moment_kg_m = 0.06192;
    // Best current passive-pendulum estimate; controller retuning is expected around this value.
    static constexpr double pitch_inertia_about_axle_kg_m2 = 0.0045;
    // Production/controller kinematics are the authoritative 1/32 path.
    static constexpr double full_steps_per_rev =
        static_cast<double>(::Config::motor_full_steps_per_rev);
    static constexpr double microsteps_per_full_step =
        static_cast<double>(::Config::microsteps_per_full_step);
    static constexpr double microsteps_per_rev =
        full_steps_per_rev * microsteps_per_full_step;
    static constexpr double steps_per_rev = ::Config::steps_per_rev;
    static constexpr double meters_per_step = ::Config::meters_per_step;
    // StepperPhase uses exactly the production command kinematics.  Its
    // equivalent wheel radius is derived from the same production
    // meters-per-step value so field motion and applied torque use one scale.
    // The older wheel_radius remains unchanged for the other simulator
    // profiles and their historical plant semantics.
    static constexpr double stepper_phase_microsteps_per_full_step =
        steps_per_rev / full_steps_per_rev;
    static constexpr double stepper_phase_steps_per_rev = steps_per_rev;
    static constexpr double stepper_phase_meters_per_step = ::Config::meters_per_step;
    static constexpr double stepper_phase_wheel_radius =
        stepper_phase_meters_per_step * stepper_phase_steps_per_rev /
        (2.0 * 3.14159265358979323846);
    static constexpr double stepper_phase_radians_per_step =
        2.0 * 3.14159265358979323846 / stepper_phase_steps_per_rev;
    static constexpr double stepper_phase_electrical_cycles_per_rev = full_steps_per_rev / 4.0;
    // The diagnostic current LUT is 1/32-equivalent. Production STEP commands
    // advance it by one state at the verified microstep setting.
    static constexpr double stepper_phase_reference_lut_states_per_cycle =
        4.0 * microsteps_per_full_step;
    static constexpr double stepper_phase_lut_state_stride =
        microsteps_per_full_step / stepper_phase_microsteps_per_full_step;
    static constexpr double stepper_phase_electrical_radians_per_step =
        stepper_phase_radians_per_step * stepper_phase_electrical_cycles_per_rev;
    // Wheel/hub/O-ring plus motor rotor inertia per side. The maintained
    // characterization estimate is 2.7e-5 + 5.4e-6 kg m^2.
    static constexpr double stepper_rotating_inertia_kg_m2_per_motor = 3.24e-5;
    static constexpr double stepper_current_limit_a = 1.065;
    static constexpr double stepper_peak_torque_nm_per_motor =
        stepper_torque_constant_nm_per_a * stepper_current_limit_a;
    static constexpr double stepper_combined_force_n =
        motor_count * stepper_peak_torque_nm_per_motor / stepper_phase_wheel_radius;
    // Midpoint of the provisional optical ringdown damping range, derived
    // from the one-wheel fixture's phase stiffness and rotating inertia.
    static constexpr double stepper_motor_relative_damping_nm_s_per_rad = 0.0027;
  };
};
