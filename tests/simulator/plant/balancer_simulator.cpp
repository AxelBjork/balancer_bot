#include "balancer_simulator.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "services/control/rate_controller_core.h"
#include "simulator/plant/stepper_diagnostics.h"

namespace {

using simulator_plant_internal::fill_stepper_side_diagnostics;
using simulator_plant_internal::kPi;

double steps_per_sec_to_wheel_velocity(double steps_per_sec, double steps_per_rev,
                                       double wheel_radius) {
  return (steps_per_sec / steps_per_rev) * 2.0 * kPi * wheel_radius;
}

double speed_fraction_for_limit(double relative_speed_mps, double no_load_speed_mps,
                                double non_positive_fallback) {
  return no_load_speed_mps > 0.0 ? std::abs(relative_speed_mps) / no_load_speed_mps
                                 : non_positive_fallback;
}

struct ContactFrictionResult {
  double force_n = 0.0;
  bool static_contact = false;
};

ContactFrictionResult compute_contact_friction(const ContactPhysics& contact, double velocity_mps,
                                               double rhs1_without_contact, double rhs2,
                                               double d12, double d22, double det) {
  const double rolling_resistance_force_n = std::max(0.0, contact.rolling_resistance_force_n);
  const double static_breakaway_force_n = std::max(0.0, contact.static_breakaway_force_n);
  constexpr double kStaticContactVelocityMps = 1.0e-4;
  if (static_breakaway_force_n > 0.0 && std::abs(velocity_mps) <= kStaticContactVelocityMps) {
    // Solve the constrained x_ddot=0 equation for the contact force so the
    // same body/chassis mass matrix decides whether static friction holds.
    const double required_static_contact = d12 * rhs2 / d22 - rhs1_without_contact;
    if (std::abs(required_static_contact) <= static_breakaway_force_n) {
      return {.force_n = required_static_contact, .static_contact = true};
    }
  }
  if (std::abs(velocity_mps) > kStaticContactVelocityMps) {
    return {.force_n = -std::copysign(rolling_resistance_force_n, velocity_mps)};
  }
  if (rolling_resistance_force_n > 0.0) {
    const double free_x_ddot = (d22 * rhs1_without_contact - d12 * rhs2) / det;
    if (std::abs(free_x_ddot) > 1.0e-12) {
      return {.force_n = -std::copysign(rolling_resistance_force_n, free_x_ddot)};
    }
  }
  return {};
}

}  // namespace

SimulatorPhysics SimulatorConfig::resolved_physics() const {
  if (physics_override) return *physics_override;
  return BalancerSimulator::physics_for_profile(profile);
}

SimulatorPhysics& SimulatorConfig::edit_physics() {
  if (!physics_override) physics_override = BalancerSimulator::physics_for_profile(profile);
  return *physics_override;
}

SimulatorPhysics BalancerSimulator::physics_for_profile(PhysicsProfile profile) {
  SimulatorPhysics physics;
  auto& force = physics.force;
  switch (profile) {
    case PhysicsProfile::Simplified:
      physics.body.cart_damping = 0.4;
      physics.body.pitch_damping = 0.04;
      physics.contact.traction_coefficient = 1.2;
      force.max_force_n = 8.0;
      force.no_load_speed_mps = 1.6;
      force.motor_velocity_damping = 30.0;
      force.motor_tau_s = 0.004;
      force.tire_stiffness_n_per_m = 2500.0;
      force.tire_damping_n_s_per_m = 30.0;
      break;
    case PhysicsProfile::Realistic:
    case PhysicsProfile::ActuatorStress:
      force.max_force_n = HardwareNominal::combined_stall_force_n;
      force.motor_velocity_damping = 40.0;
      // The stress profile includes aggregate command and drivetrain lag.
      force.motor_tau_s = profile == PhysicsProfile::ActuatorStress ? 0.020 : 0.002;
      force.tire_damping_n_s_per_m = 35.0;
      break;
    case PhysicsProfile::RetiredSimpleForce:
    case PhysicsProfile::DirectActuator:
      // Frozen force reference with a strong translational return.
      physics.actuator = ActuatorModel::DirectForce;
      physics.body.cart_damping = 40.0;
      force.max_force_n = HardwareNominal::combined_stall_force_n;
      force.motor_velocity_damping = 0.0;
      force.motor_tau_s = 0.0;
      force.tire_damping_n_s_per_m = 35.0;
      force.direct_force_per_sps = 80.0 * HardwareNominal::meters_per_step;
      break;
    case PhysicsProfile::RetiredNoSlipActuator:
    case PhysicsProfile::StepperPhaseElectrical:
    case PhysicsProfile::StepperPhase:
      // Both stepper models share kinematics, inertia and integration timing.
      physics.actuator = ActuatorModel::StepperPhase;
      physics.max_physical_integration_step_s = 62.5e-6;
      physics.stepper.rotating_inertia_kg_m2_per_motor =
          HardwareNominal::stepper_rotating_inertia_kg_m2_per_motor;
      physics.stepper.current_limit_a = HardwareNominal::stepper_current_limit_a;
      force = {.max_force_n = HardwareNominal::stepper_combined_force_n,
               .no_load_speed_mps = 0.0,
               .motor_velocity_damping = 0.0,
               .motor_tau_s = 0.0,
               .phase_error_limit_steps = 0.0,
               .tire_stiffness_n_per_m = 0.0,
               .tire_damping_n_s_per_m = 0.0,
               .wheel_equivalent_mass_kg = 0.0};
      if (profile != PhysicsProfile::StepperPhase) {
        physics.actuator = ActuatorModel::StepperPhaseElectrical;
        physics.stepper.motor_relative_damping_nm_s_per_rad =
            HardwareNominal::stepper_motor_relative_damping_nm_s_per_rad;
        // Provisional grounded hardware fit (2026-12-21 runs 3042742154 /
        // 1027775925): hardware shows 0.67-3.14 deg/s RMS in 55-70 Hz at
        // kd=175..1400, whereas the unloaded free-wheel damping (0.0027)
        // alone allows a 61.4 Hz limit cycle at kd=1400.
        physics.stepper.phase_relative_damping_nm_s_per_rad = 0.012;
        // Steady-drive captures suggest 0.4 N beyond viscous drag at 0.3 m/s.
        // Use the same estimate for the static breakaway threshold.
        physics.contact.rolling_resistance_force_n = 0.4;
        physics.contact.static_breakaway_force_n = 0.4;
      }
      break;
    default:
      return physics_for_profile(PhysicsProfile::Realistic);
  }
  return physics;
}

std::string_view BalancerSimulator::profile_name(PhysicsProfile profile) {
  switch (profile) {
    case PhysicsProfile::Simplified:
      return "simplified";
    case PhysicsProfile::Realistic:
      return "realistic";
    case PhysicsProfile::ActuatorStress:
      return "actuator_stress";
    case PhysicsProfile::DirectActuator:
      return "direct_actuator";
    case PhysicsProfile::RetiredSimpleForce:
      return "retired_simple_force->direct_actuator";
    case PhysicsProfile::RetiredNoSlipActuator:
      return "retired_no_slip_actuator->stepper_phase_electrical";
    case PhysicsProfile::StepperPhase:
      return "stepper_phase";
    case PhysicsProfile::StepperPhaseElectrical:
      return "stepper_phase_electrical";
    default:
      return "realistic";
  }
}

BalancerSimulator::MassProperties::MassProperties(SimulatorMassScale scale)
    : total_mass_kg(HardwareNominal::total_mass_kg * std::max(0.1, scale.total_mass)),
      first_mass_moment_kg_m(HardwareNominal::first_mass_moment_kg_m *
                             std::max(0.1, scale.first_mass_moment)),
      pitch_inertia_kg_m2(HardwareNominal::pitch_inertia_about_axle_kg_m2 *
                          std::max(0.1, scale.pitch_inertia)) {}

BalancerSimulator::StepperMassMatrix BalancerSimulator::stepper_mass_matrix(
    const SimulatorPhysics& physics, double pitch_rad, SimulatorMassScale scale) {
  return stepper_mass_matrix_with_cosine(physics, std::cos(pitch_rad), MassProperties(scale));
}

BalancerSimulator::StepperMassMatrix BalancerSimulator::stepper_mass_matrix_with_cosine(
    const SimulatorPhysics& physics, double cos_pitch, const MassProperties& mass) {
  const auto& [total_mass, first_mass_moment, pitch_inertia] = mass;
  const double radius = HardwareNominal::stepper_phase_wheel_radius;
  const double rotating_inertia =
      std::max(0.0, physics.stepper.rotating_inertia_kg_m2_per_motor);

  // T = 1/2 (M + 2 I_w/r^2) x_dot^2 + H cos(theta) x_dot theta_dot
  //     + 1/2 J theta_dot^2.  I_w is the absolute wheel/rotor inertia;
  // theta_relative = x/r - theta is not a kinetic-energy coordinate.
  const double d11 = total_mass + 2.0 * rotating_inertia / (radius * radius);
  const double d12 = first_mass_moment * cos_pitch;
  const double d22 = pitch_inertia;
  return StepperMassMatrix{.d11 = d11,
                           .d12 = d12,
                           .d22 = d22,
                           .determinant = d11 * d22 - d12 * d12};
}

BalancerSimulator::BalancerSimulator(const Config& cfg)
    : cfg_(cfg),
      physics_(cfg.resolved_physics()),
      mass_(cfg.mass_scale),
      stepper_phase_actuator_(stepper_phase::Parameters{
          .wheel_radius_m = HardwareNominal::stepper_phase_wheel_radius,
          .current_limit_a = physics_.stepper.current_limit_a,
          .torque_constant_nm_per_a = HardwareNominal::stepper_torque_constant_nm_per_a,
      }),
      stepper_phase_electrical_actuator_(stepper_phase::ElectricalParameters{
          .wheel_radius_m = HardwareNominal::stepper_phase_wheel_radius,
          .current_limit_a = physics_.stepper.current_limit_a,
          .bus_voltage_v = physics_.stepper.bus_voltage_v,
          .torque_constant_nm_per_a = HardwareNominal::stepper_torque_constant_nm_per_a,
          .back_emf_constant_v_per_rad_s = HardwareNominal::stepper_back_emf_constant_v_per_rad_s,
      }) {
  state_.pitch = units::deg_to_rad(cfg_.initial.pitch_deg);
  state_.pitch_rate = units::deg_to_rad(cfg_.initial.pitch_rate_dps);
  state_.velocity = cfg_.initial.velocity_mps;
  if (physics_.uses_stepper()) {
    // The default release has the rotor phase aligned with the commanded
    // field (relative rotor angle zero).  With q = x/r - pitch, the absolute
    // wheel coordinate must therefore start at r * pitch; x's origin is
    // arbitrary, but the no-slip coordinate relation is not.
    state_.position = HardwareNominal::stepper_phase_wheel_radius * state_.pitch;
  }
  drivetrain_.wheel_velocity_mps = cfg_.initial.velocity_mps;
  if (physics_.uses_electrical_stepper()) {
    const double radius = HardwareNominal::stepper_phase_wheel_radius;
    drivetrain_.left_wheel.relative_velocity_mps =
        cfg_.initial.velocity_mps - radius * state_.pitch_rate;
    drivetrain_.right_wheel.relative_velocity_mps =
        drivetrain_.left_wheel.relative_velocity_mps;
  }
}

void BalancerSimulator::set_motor_targets(double left_sps, double right_sps) {
  command_.left_target_sps = left_sps;
  command_.right_target_sps = right_sps;
}

void BalancerSimulator::set_emitted_steps(double left_steps, double right_steps) {
  set_emitted_motor_steps(left_steps, right_steps);
}

void BalancerSimulator::set_emitted_motor_steps(double left_steps, double right_steps) {
  steps_.left_steps = left_steps;
  steps_.right_steps = right_steps;
  steps_.avg_steps = 0.5 * (left_steps + right_steps);
  steps_.have_external_steps = true;
  steps_.have_external_step_indices = false;
}

void BalancerSimulator::set_emitted_motor_step_indices(std::int64_t left_steps,
                                                        std::int64_t right_steps) {
  steps_.left_steps = static_cast<double>(left_steps);
  steps_.right_steps = static_cast<double>(right_steps);
  steps_.avg_steps = 0.5 * (steps_.left_steps + steps_.right_steps);
  steps_.have_external_steps = true;
  steps_.have_external_step_indices = true;
}

void BalancerSimulator::set_stepper_direct_torque_for_test(double left_torque_nm,
                                                            double right_torque_nm) {
  stepper_direct_torque_for_test_ = std::array<double, 2>{left_torque_nm, right_torque_nm};
}

void BalancerSimulator::clear_stepper_direct_torque_for_test() {
  stepper_direct_torque_for_test_.reset();
}

void BalancerSimulator::set_stepper_relative_angles_for_test(double left_angle_rad,
                                                              double right_angle_rad) {
  stepper_phase_actuator_.set_actual_relative_angles_for_test(left_angle_rad,
                                                              right_angle_rad);
  stepper_phase_electrical_actuator_.set_actual_relative_angles_for_test(left_angle_rad,
                                                                          right_angle_rad);
  // Keep the hidden actuator phase state and the no-slip generalized
  // coordinates consistent for isolated ringdown/passivity fixtures.  The
  // production path starts at zero relative displacement.
  const double mean_relative_angle_rad = 0.5 * (left_angle_rad + right_angle_rad);
  state_.position = HardwareNominal::stepper_phase_wheel_radius *
                    (mean_relative_angle_rad + state_.pitch);
  if (physics_.uses_electrical_stepper()) {
    const double radius = HardwareNominal::stepper_phase_wheel_radius;
    const double relative_velocity = state_.velocity - radius * state_.pitch_rate;
    drivetrain_.left_wheel = drivetrain_.right_wheel = WheelState{};
    drivetrain_.left_wheel.relative_velocity_mps =
        drivetrain_.right_wheel.relative_velocity_mps = relative_velocity;
    drivetrain_.accumulated_slip_distance_m = 0.0;
  }
}

void BalancerSimulator::set_external_force_n(double force_n) {
  disturbance_.external_force_n = force_n;
}

void BalancerSimulator::set_external_com_bias_rad(double com_bias_rad) {
  disturbance_.external_com_bias_rad = com_bias_rad;
}

void BalancerSimulator::place_on_brace_for_test(double pitch_deg) {
  // This is a simulator fixture for an already-resting robot.  It changes
  // only the physical state; the controller and estimator continue from
  // their existing states on the next simulated sample.
  state_.pitch = std::clamp(units::deg_to_rad(pitch_deg), -0.5 * kPi, 0.5 * kPi);
  state_.pitch_rate = 0.0;
  state_.velocity = 0.0;
  drivetrain_.wheel_velocity_mps = 0.0;
  if (physics_.uses_electrical_stepper()) {
    drivetrain_.left_wheel.relative_velocity_mps = 0.0;
    drivetrain_.right_wheel.relative_velocity_mps = 0.0;
  }
}

void BalancerSimulator::step(double dt_s) {
  using Nominal = HardwareNominal;
  const double duration_s = std::max(0.0, dt_s);
  if (physics_.uses_electrical_stepper()) {
    // The engine presents cumulative STEP positions at event boundaries. The
    // field changes discretely at those boundaries; keep that command fixed
    // while resolving the electrical/mechanical state with smaller physical
    // substeps. The interval-average field speed is passed separately for
    // diagnostics, so polling boundaries cannot change the physical result.
    double end_left_steps = steps_.left_steps;
    double end_right_steps = steps_.right_steps;
    if (physics_.stepper.continuous_field || !steps_.have_external_steps) {
      const auto& previous_output = stepper_phase_electrical_actuator_.output();
      end_left_steps = previous_output.left.commanded_microstep_position +
                       command_.left_target_sps * duration_s;
      end_right_steps = previous_output.right.commanded_microstep_position +
                        command_.right_target_sps * duration_s;
      steps_.left_steps = end_left_steps;
      steps_.right_steps = end_right_steps;
      steps_.avg_steps = 0.5 * (end_left_steps + end_right_steps);
      steps_.continuous_field_left_steps = end_left_steps;
      steps_.continuous_field_right_steps = end_right_steps;
      steps_.have_external_step_indices = false;
    }

    const auto& previous_output = stepper_phase_electrical_actuator_.output();
    const double field_velocity_left_mps =
        duration_s > 0.0
            ? (end_left_steps - previous_output.left.commanded_microstep_position) *
                  Nominal::stepper_phase_meters_per_step / duration_s
            : 0.0;
    const double field_velocity_right_mps =
        duration_s > 0.0
            ? (end_right_steps - previous_output.right.commanded_microstep_position) *
                  Nominal::stepper_phase_meters_per_step / duration_s
            : 0.0;

    if (duration_s <= 0.0) {
      step_stepper_electrical_once(0.0, end_left_steps, end_right_steps, 0.0, 0.0);
    } else {
      const double max_step_s = physics_.max_physical_integration_step_s;
      const double physical_step_s = max_step_s > 0.0 ? max_step_s : duration_s;
      double elapsed_s = 0.0;
      while (elapsed_s < duration_s) {
        const double step_s = std::min(duration_s - elapsed_s, physical_step_s);
        step_stepper_electrical_once(step_s, end_left_steps, end_right_steps,
                                     field_velocity_left_mps, field_velocity_right_mps);
        elapsed_s += step_s;
      }
    }
    return;
  }
  const double max_step_s = physics_.max_physical_integration_step_s;
  if (physics_.uses_stepper() && max_step_s > 0.0 && duration_s > max_step_s) {
    double remaining_s = duration_s;
    while (remaining_s > 0.0) {
      const double step_s = std::min(remaining_s, max_step_s);
      step_once(step_s);
      remaining_s -= step_s;
    }
    return;
  }
  step_once(duration_s);
}

double BalancerSimulator::ActuatorCommandState::delayedTarget(double dt_s, double target_sps,
                                                              double delay_s) {
  actuator_time_s += std::max(0.0, dt_s);
  if (delay_s > 0.0) {
    history.push_back({actuator_time_s, target_sps});
    const double target_time_s = actuator_time_s - delay_s;
    while (history.size() >= 2 && history[1].time_s <= target_time_s) history.pop_front();
    if (history.front().time_s <= target_time_s) delayed_command_sps = history.front().command_sps;
  } else {
    history.clear();
    delayed_command_sps = target_sps;
  }
  return delayed_command_sps;
}

void BalancerSimulator::WheelState::observe_phase(double unwrapped_error_rad) {
  const auto next = static_cast<std::int64_t>(std::floor((unwrapped_error_rad + kPi) / (2.0 * kPi)));
  if (cycle) slips += static_cast<std::uint64_t>(std::abs(next - *cycle));
  cycle = next;
}

void BalancerSimulator::clamp_fallen_state() {
  if (std::abs(state_.pitch) > kPi / 2.0) {
    state_.pitch = state_.pitch > 0 ? kPi / 2.0 : -kPi / 2.0;
    state_.pitch_rate = 0.0;
    state_.velocity = 0.0;
  }
}

BalancerSimulator::RigidBodyStepResult BalancerSimulator::step_rigid_body(
    const RigidBodyStepInput& input) {
  const double T = mass_.total_mass_kg;
  const double H = mass_.first_mass_moment_kg_m;
  const double J = mass_.pitch_inertia_kg_m2;
  const double Q =
      state_.pitch + cfg_.com_angle_offset_rad + disturbance_.external_com_bias_rad;
  const double Q_dot = state_.pitch_rate;
  const double sQ = std::sin(Q);
  const double cQ = std::cos(Q);
  const double d11 = input.total_wheel_inertia_kg_m2 > 0.0 && input.wheel_radius_m > 0.0
                         ? T + input.total_wheel_inertia_kg_m2 /
                                   (input.wheel_radius_m * input.wheel_radius_m)
                         : T;
  const double d12 = H * cQ;
  const double d21 = d12;
  const double d22 = J;
  const double det = d11 * d22 - d12 * d21;

  const double rhs1_without_contact =
      input.horizontal_force_n + disturbance_.external_force_n + H * Q_dot * Q_dot * sQ -
      physics_.body.cart_damping * state_.velocity;
  const double com_height_m = H / T;
  // Disturbances model a horizontal push at the robot COM, contributing both
  // translational force and a pitch moment about the axle.
  const double external_force_pitch_moment = disturbance_.external_force_n * com_height_m * cQ;
  const double rhs2 = physics_.body.gravity_mps2 * H * sQ -
                      physics_.body.pitch_damping * state_.pitch_rate - input.body_torque_nm +
                      external_force_pitch_moment;

  const ContactFrictionResult friction =
      input.enable_contact_friction
          ? compute_contact_friction(physics_.contact, state_.velocity, rhs1_without_contact, rhs2,
                                     d12, d22, det)
          : ContactFrictionResult{};
  const bool static_contact = friction.static_contact;
  const double rhs1 = rhs1_without_contact + friction.force_n;
  const double x_ddot = (d22 * rhs1 - d12 * rhs2) / det;
  const double theta_ddot = (d11 * rhs2 - d21 * rhs1) / det;

  if (input.integration == IntegrationScheme::Trapezoidal) {
    const double velocity_before = state_.velocity;
    const double position_before = state_.position;
    const double pitch_rate_before = state_.pitch_rate;
    state_.velocity += x_ddot * input.dt_s;
    state_.position += 0.5 * (velocity_before + state_.velocity) * input.dt_s;
    if (static_contact) {
      state_.velocity = 0.0;
      state_.position = position_before;
    }
    state_.pitch_rate += theta_ddot * input.dt_s;
    state_.pitch += 0.5 * (pitch_rate_before + state_.pitch_rate) * input.dt_s;
  } else {
    state_.velocity += x_ddot * input.dt_s;
    state_.position += state_.velocity * input.dt_s;
    state_.pitch_rate += theta_ddot * input.dt_s;
    state_.pitch += state_.pitch_rate * input.dt_s;
  }
  if (input.clamp_pitch_after_step) clamp_fallen_state();
  return {.x_ddot = x_ddot, .theta_ddot = theta_ddot, .static_contact = static_contact};
}

void BalancerSimulator::step_once(double dt_s) {
  using Nominal = HardwareNominal;
  if (physics_.uses_electrical_stepper()) {
    step_stepper_electrical_once(dt_s, steps_.left_steps, steps_.right_steps, 0.0, 0.0);
    return;
  }
  if (physics_.uses_stepper()) {
    step_stepper_once(dt_s);
    return;
  }
  const double avg_steps_per_sec = 0.5 * (command_.left_target_sps + command_.right_target_sps);
  const double target_wheel_velocity = steps_per_sec_to_wheel_velocity(
      avg_steps_per_sec, Nominal::steps_per_rev, Nominal::wheel_radius);
  if (physics_.uses_direct_force()) {
    step_direct_force_once(dt_s, avg_steps_per_sec, target_wheel_velocity);
    return;
  }
  step_compliant_tire_once(dt_s, avg_steps_per_sec, target_wheel_velocity);
}

void BalancerSimulator::step_stepper_once(double dt_s) {
  using Nominal = HardwareNominal;
  // The motor runner supplies cumulative STEP-edge positions. Direct
  // BalancerSimulator users do not have a runner, so retain a small fallback
  // that advances those positions from the requested SPS.
  if (physics_.stepper.continuous_field) {
    steps_.continuous_field_left_steps += command_.left_target_sps * dt_s;
    steps_.continuous_field_right_steps += command_.right_target_sps * dt_s;
    steps_.left_steps = steps_.continuous_field_left_steps;
    steps_.right_steps = steps_.continuous_field_right_steps;
    steps_.avg_steps = 0.5 * (steps_.left_steps + steps_.right_steps);
    steps_.have_external_step_indices = false;
  } else if (!steps_.have_external_steps) {
    steps_.left_steps += command_.left_target_sps * dt_s;
    steps_.right_steps += command_.right_target_sps * dt_s;
    steps_.avg_steps = 0.5 * (steps_.left_steps + steps_.right_steps);
    steps_.have_external_step_indices = false;
  }
  if (steps_.have_external_step_indices) {
    stepper_phase_actuator_.set_commanded_microstep_indices(
        static_cast<std::int64_t>(steps_.left_steps),
        static_cast<std::int64_t>(steps_.right_steps));
  } else {
    stepper_phase_actuator_.set_commanded_microstep_positions(steps_.left_steps,
                                                              steps_.right_steps);
  }
  const auto actuator = stepper_phase_actuator_.evaluate(dt_s, state_.velocity, state_.pitch_rate);
  const auto& left_snapshot = actuator.left;
  const auto& right_snapshot = actuator.right;
  const double left_phase_torque_nm = stepper_direct_torque_for_test_.has_value()
                                          ? (*stepper_direct_torque_for_test_)[0]
                                          : left_snapshot.torque_nm;
  const double right_phase_torque_nm = stepper_direct_torque_for_test_.has_value()
                                           ? (*stepper_direct_torque_for_test_)[1]
                                           : right_snapshot.torque_nm;
  const double rotor_radius = Nominal::stepper_phase_wheel_radius;
  const double left_relative_velocity_rad_s =
      left_snapshot.actual_relative_mechanical_velocity_mps / rotor_radius;
  const double right_relative_velocity_rad_s =
      right_snapshot.actual_relative_mechanical_velocity_mps / rotor_radius;
  const double damping_coefficient =
      std::max(0.0, physics_.stepper.motor_relative_damping_nm_s_per_rad);
  const double left_damping_torque_nm = -damping_coefficient * left_relative_velocity_rad_s;
  const double right_damping_torque_nm = -damping_coefficient * right_relative_velocity_rad_s;
  const double left_torque_nm = left_phase_torque_nm + left_damping_torque_nm;
  const double right_torque_nm = right_phase_torque_nm + right_damping_torque_nm;
  const double total_torque_nm = left_torque_nm + right_torque_nm;
  const double phase_torque_sum_nm = left_phase_torque_nm + right_phase_torque_nm;
  const double applied_force_n = total_torque_nm / rotor_radius;

  const double velocity_before = state_.velocity;
  const double pitch_rate_before = state_.pitch_rate;
  const double rotating_inertia = std::max(0.0, physics_.stepper.rotating_inertia_kg_m2_per_motor);
  const auto body = step_rigid_body({
      .horizontal_force_n = applied_force_n,
      .body_torque_nm = total_torque_nm,
      .total_wheel_inertia_kg_m2 = 2.0 * rotating_inertia,
      .wheel_radius_m = rotor_radius,
      .dt_s = dt_s,
      .integration = IntegrationScheme::Trapezoidal,
      .enable_contact_friction = true,
      .clamp_pitch_after_step = true,
  });
  stepper_phase_actuator_.advance_mechanical_state(dt_s, velocity_before, pitch_rate_before,
                                                   state_.velocity, state_.pitch_rate);

  const double average_phase_error =
      0.5 * (left_snapshot.electrical_phase_error_rad + right_snapshot.electrical_phase_error_rad);
  const double actual_wheel_velocity = state_.velocity - rotor_radius * state_.pitch_rate;
  const double stepper_target_wheel_velocity =
      0.5 * (left_snapshot.commanded_field_velocity_mps +
             right_snapshot.commanded_field_velocity_mps);
  const double phase_error_steps =
      average_phase_error / Nominal::stepper_phase_electrical_radians_per_step;

  diagnostics_.drive = {
      .target_wheel_velocity = stepper_target_wheel_velocity,
      .actual_wheel_velocity = actual_wheel_velocity,
      .velocity_error = stepper_target_wheel_velocity - actual_wheel_velocity,
      .f_cmd = applied_force_n,
      .f_app = applied_force_n,
      .desired_drive_force = applied_force_n,
      .limited_drive_force = applied_force_n,
      .applied_drive_force = applied_force_n,
      .desired_tire_force = 0.0,
      .phase_error_steps = phase_error_steps,
      .missed_steps = phase_error_steps,
      .traction_limit_n = Nominal::stepper_combined_force_n,
      .motor_force_limit_n = Nominal::stepper_combined_force_n,
      .command_saturated = false,
      .phase_saturated = false,
      .motor_force_saturated = false,
      .traction_saturated = false,
  };
  diagnostics_.plant = {
      .external_force_n = disturbance_.external_force_n,
      .external_com_bias_rad = disturbance_.external_com_bias_rad,
      .x_ddot = body.x_ddot,
      .theta_ddot = body.theta_ddot,
  };

  auto& stepper = diagnostics_.stepper;
  fill_stepper_side_diagnostics(stepper.left, left_snapshot, left_phase_torque_nm,
                                left_damping_torque_nm, left_torque_nm,
                                left_relative_velocity_rad_s);
  fill_stepper_side_diagnostics(stepper.right, right_snapshot, right_phase_torque_nm,
                                right_damping_torque_nm, right_torque_nm,
                                right_relative_velocity_rad_s);
  stepper.commanded_field_velocity_mps = stepper_target_wheel_velocity;
  stepper.summed_torque_nm = phase_torque_sum_nm;
  stepper.actual_wheel_velocity_mps = actual_wheel_velocity;
  stepper.chassis_velocity_mps = state_.velocity;
}

void BalancerSimulator::step_direct_force_once(double dt_s, double avg_steps_per_sec,
                                               double target_wheel_velocity) {
  using Nominal = HardwareNominal;
  const double actuator_command_sps =
      command_.delayedTarget(dt_s, avg_steps_per_sec, physics_.force.command_delay_s);
  const double delayed_target_wheel_velocity = steps_per_sec_to_wheel_velocity(
      actuator_command_sps, Nominal::steps_per_rev, Nominal::wheel_radius);
  const double relative_wheel_velocity =
      state_.velocity - Nominal::wheel_radius * state_.pitch_rate;
  const double desired_force = physics_.force.force_from_velocity_error
                                   ? physics_.force.motor_velocity_damping *
                                         (delayed_target_wheel_velocity - relative_wheel_velocity)
                                   : physics_.force.direct_force_per_sps * actuator_command_sps;
  const double traction_limit = std::max(0.0, physics_.contact.traction_coefficient) *
                                mass_.total_mass_kg * physics_.body.gravity_mps2;
  const double fixed_motor_limit = std::max(0.0, physics_.force.max_force_n);
  // Direct-force treats non-positive no_load_speed_mps as unlimited speed (0.0).
  const double speed_fraction =
      physics_.force.speed_dependent_force_limit
          ? speed_fraction_for_limit(relative_wheel_velocity, physics_.force.no_load_speed_mps, 0.0)
          : 0.0;
  const double speed_motor_limit =
      physics_.force.speed_dependent_force_limit
          ? fixed_motor_limit * std::clamp(1.0 - speed_fraction, 0.0, 1.0)
          : fixed_motor_limit;
  const double motor_limit = std::min(fixed_motor_limit, speed_motor_limit);
  const double available_force = std::min(motor_limit, traction_limit);
  const double limited_force = std::clamp(desired_force, -available_force, available_force);
  const double force_alpha = physics_.force.motor_tau_s > 0.0
                                 ? std::clamp(dt_s / (physics_.force.motor_tau_s + dt_s), 0.0, 1.0)
                                 : 1.0;
  drivetrain_.applied_drive_force +=
      force_alpha * (limited_force - drivetrain_.applied_drive_force);

  const auto body = step_rigid_body({
      .horizontal_force_n = drivetrain_.applied_drive_force,
      .body_torque_nm = drivetrain_.applied_drive_force * Nominal::wheel_radius,
      .total_wheel_inertia_kg_m2 = 0.0,
      .wheel_radius_m = Nominal::wheel_radius,
      .dt_s = dt_s,
      .integration = IntegrationScheme::SemiImplicitEuler,
      .enable_contact_friction = false,
      .clamp_pitch_after_step = true,
  });

  // In the no-slip reference, chassis translation is the completed-wheel
  // displacement seen by the outer-loop observer.
  const double actual_wheel_velocity = state_.velocity;
  diagnostics_.drive = {
      .target_wheel_velocity = target_wheel_velocity,
      .actual_wheel_velocity = actual_wheel_velocity,
      .velocity_error = target_wheel_velocity - actual_wheel_velocity,
      .f_cmd = desired_force,
      .f_app = drivetrain_.applied_drive_force,
      .desired_drive_force = desired_force,
      .limited_drive_force = limited_force,
      .applied_drive_force = drivetrain_.applied_drive_force,
      .desired_tire_force = 0.0,
      .phase_error_steps = 0.0,
      .missed_steps = 0.0,
      .traction_limit_n = traction_limit,
      .motor_force_limit_n = motor_limit,
      .command_saturated =
          available_force <= 0.0 || std::abs(desired_force) >= available_force * 0.999,
      .phase_saturated = false,
      .motor_force_saturated =
          motor_limit <= 0.0 || std::abs(desired_force) >= motor_limit * 0.999,
      .traction_saturated =
          traction_limit <= 0.0 || std::abs(desired_force) >= traction_limit * 0.999,
  };
  diagnostics_.plant = {
      .external_force_n = disturbance_.external_force_n,
      .external_com_bias_rad = disturbance_.external_com_bias_rad,
      .x_ddot = body.x_ddot,
      .theta_ddot = body.theta_ddot,
  };
}

void BalancerSimulator::step_compliant_tire_once(double dt_s, double avg_steps_per_sec,
                                                 double target_wheel_velocity) {
  using Nominal = HardwareNominal;
  if (!steps_.have_external_steps) {
    steps_.avg_steps += avg_steps_per_sec * dt_s;
  }
  const double emitted_position_m = steps_.avg_steps * Nominal::meters_per_step;
  const double initial_pitch_rad = units::deg_to_rad(cfg_.initial.pitch_deg);
  const double relative_wheel_position_m =
      drivetrain_.wheel_position_m - Nominal::wheel_radius * (state_.pitch - initial_pitch_rad);
  const double relative_wheel_velocity_mps =
      drivetrain_.wheel_velocity_mps - Nominal::wheel_radius * state_.pitch_rate;
  // Compliant-tire treats non-positive no_load_speed_mps as zero available force (1.0).
  const double speed_fraction = speed_fraction_for_limit(
      relative_wheel_velocity_mps, physics_.force.no_load_speed_mps, 1.0);
  const double motor_force_limit =
      physics_.force.max_force_n * std::clamp(1.0 - speed_fraction, 0.0, 1.0);
  const double traction_limit = std::max(0.0, physics_.contact.traction_coefficient) *
                                mass_.total_mass_kg * physics_.body.gravity_mps2;

  double effective_command_position_m = emitted_position_m - drivetrain_.missed_distance_m;
  double phase_error_m = effective_command_position_m - relative_wheel_position_m;
  const double phase_limit_m =
      std::max(1.0, physics_.force.phase_error_limit_steps) * Nominal::meters_per_step;
  const bool phase_saturated = std::abs(phase_error_m) > phase_limit_m;
  if (phase_saturated) {
    const double clamped_error = std::clamp(phase_error_m, -phase_limit_m, phase_limit_m);
    drivetrain_.missed_distance_m += phase_error_m - clamped_error;
    effective_command_position_m = emitted_position_m - drivetrain_.missed_distance_m;
    phase_error_m = effective_command_position_m - relative_wheel_position_m;
  }

  const double phase_stiffness = physics_.force.max_force_n / phase_limit_m;
  const double desired_force =
      phase_stiffness * phase_error_m +
      physics_.force.motor_velocity_damping * (target_wheel_velocity - relative_wheel_velocity_mps);
  const double limited_motor_force =
      std::clamp(desired_force, -motor_force_limit, motor_force_limit);
  const bool motor_force_saturated =
      motor_force_limit <= 0.0 || std::abs(desired_force) >= motor_force_limit * 0.999;

  const double force_alpha = physics_.force.motor_tau_s > 0.0
                                 ? std::clamp(dt_s / (physics_.force.motor_tau_s + dt_s), 0.0, 1.0)
                                 : 1.0;
  drivetrain_.applied_drive_force +=
      force_alpha * (limited_motor_force - drivetrain_.applied_drive_force);
  const double desired_tire_force =
      physics_.force.tire_stiffness_n_per_m * (drivetrain_.wheel_position_m - state_.position) +
      physics_.force.tire_damping_n_s_per_m * (drivetrain_.wheel_velocity_mps - state_.velocity);
  const double tire_force = std::clamp(desired_tire_force, -traction_limit, traction_limit);
  const bool traction_saturated =
      traction_limit <= 0.0 || std::abs(desired_tire_force) >= traction_limit * 0.999;

  // Preserve compliant-tire's pre-clamp actual_wheel_velocity timing.
  const auto body = step_rigid_body({
      .horizontal_force_n = tire_force,
      .body_torque_nm = drivetrain_.applied_drive_force * Nominal::wheel_radius,
      .total_wheel_inertia_kg_m2 = 0.0,
      .wheel_radius_m = Nominal::wheel_radius,
      .dt_s = dt_s,
      .integration = IntegrationScheme::SemiImplicitEuler,
      .enable_contact_friction = false,
      .clamp_pitch_after_step = false,
  });

  const double wheel_mass = std::max(0.01, physics_.force.wheel_equivalent_mass_kg);
  const double wheel_accel = (drivetrain_.applied_drive_force - tire_force) / wheel_mass;
  drivetrain_.wheel_velocity_mps += wheel_accel * dt_s;
  drivetrain_.wheel_position_m += drivetrain_.wheel_velocity_mps * dt_s;
  const double actual_wheel_velocity =
      drivetrain_.wheel_velocity_mps - Nominal::wheel_radius * state_.pitch_rate;
  clamp_fallen_state();

  diagnostics_.drive = {
      .target_wheel_velocity = target_wheel_velocity,
      .actual_wheel_velocity = actual_wheel_velocity,
      .velocity_error = target_wheel_velocity - actual_wheel_velocity,
      .f_cmd = desired_force,
      .f_app = tire_force,
      .desired_drive_force = desired_force,
      .limited_drive_force = limited_motor_force,
      .applied_drive_force = drivetrain_.applied_drive_force,
      .desired_tire_force = desired_tire_force,
      .phase_error_steps = phase_error_m / Nominal::meters_per_step,
      .missed_steps = drivetrain_.missed_distance_m / Nominal::meters_per_step,
      .traction_limit_n = traction_limit,
      .motor_force_limit_n = motor_force_limit,
      .command_saturated = motor_force_limit <= 0.0 ||
                           std::abs(desired_force) >= motor_force_limit * 0.999 ||
                           std::abs(desired_tire_force) >= traction_limit * 0.999,
      .phase_saturated = phase_saturated,
      .motor_force_saturated = motor_force_saturated,
      .traction_saturated = traction_saturated,
  };
  diagnostics_.plant = {
      .external_force_n = disturbance_.external_force_n,
      .external_com_bias_rad = disturbance_.external_com_bias_rad,
      .x_ddot = body.x_ddot,
      .theta_ddot = body.theta_ddot,
  };
}

ipc::ImuRawPayload BalancerSimulator::make_raw_imu_payload(uint64_t sim_time_us) const {
  const double body_pitch = state_.pitch;
  const double imu_height = std::max(0.0, cfg_.imu_height_m);
  const double inertial_x_accel =
      diagnostics_.plant.x_ddot +
      imu_height * std::cos(body_pitch) * diagnostics_.plant.theta_ddot -
      imu_height * std::sin(body_pitch) * state_.pitch_rate * state_.pitch_rate;
  const double inertial_z_accel =
      -imu_height * std::sin(body_pitch) * diagnostics_.plant.theta_ddot -
      imu_height * std::cos(body_pitch) * state_.pitch_rate * state_.pitch_rate;
  const double body_x_accel =
      std::cos(body_pitch) * inertial_x_accel - std::sin(body_pitch) * inertial_z_accel;
  const double body_z_accel =
      std::sin(body_pitch) * inertial_x_accel + std::cos(body_pitch) * inertial_z_accel;

  ipc::ImuRawPayload payload{};
  payload.acc = {
      body_x_accel - physics_.body.gravity_mps2 * std::sin(body_pitch),
      0.0,
      body_z_accel - physics_.body.gravity_mps2 * std::cos(body_pitch),
  };
  payload.gyr = {
      0.0,
      state_.pitch_rate,
      0.0,
  };
  payload.timestamp_us = sim_time_us;
  return payload;
}

BalancerSimulator::LinearizedUprightModel BalancerSimulator::linearized_upright_model(
    const SimulatorPhysics& physics) {
  (void)physics;
  LinearizedUprightModel model{};

  const double T = HardwareNominal::total_mass_kg;
  const double H = HardwareNominal::first_mass_moment_kg_m;
  const double J = HardwareNominal::pitch_inertia_about_axle_kg_m2;

  const double rotating_inertia =
      std::max(0.0, physics.stepper.rotating_inertia_kg_m2_per_motor);
  const double d11 = T +
                     (physics.uses_stepper() ? 2.0 * rotating_inertia /
                                                 (HardwareNominal::stepper_phase_wheel_radius *
                                                  HardwareNominal::stepper_phase_wheel_radius)
                                             : 0.0);
  // Attached wheel/rotor inertia has absolute wheel speed x_dot/r.  The
  // relative rotor/stator angle is a magnetic coordinate and contributes no
  // inertial cross terms when the no-slip constraint is applied.
  const double d12 = H;
  const double d21 = d12;
  const double d22 = J;
  const double det = d11 * d22 - d12 * d21;

  const double v_coeff = -(d22 * physics.body.cart_damping) / det;
  const double theta_coeff = -(d12 * physics.body.gravity_mps2 * H) / det;
  const double theta_dot_coeff = (d12 * physics.body.pitch_damping) / det;
  // Horizontal disturbances act at the COM. At upright their lever-arm
  // moment cancels the axle-force-induced angular acceleration, leaving the
  // expected translational acceleration of the complete robot mass.
  const double com_height_m = H / T;
  const double horizontal_force_to_x_ddot = d22 / det - d12 * com_height_m / det;
  const double motor_force_to_x_ddot = d12 * HardwareNominal::wheel_radius / det;

  const double q_v_coeff = (d21 * physics.body.cart_damping) / det;
  const double q_theta_coeff = (d11 * physics.body.gravity_mps2 * H) / det;
  const double q_theta_dot_coeff = -(d11 * physics.body.pitch_damping) / det;
  const double horizontal_force_to_q_ddot = -d21 / det + d11 * com_height_m / det;
  const double motor_force_to_q_ddot = -d11 * HardwareNominal::wheel_radius / det;

  model.A = {{
      {{0.0, 1.0, 0.0, 0.0}},
      {{0.0, v_coeff, theta_coeff, theta_dot_coeff}},
      {{0.0, 0.0, 0.0, 1.0}},
      {{0.0, q_v_coeff, q_theta_coeff, q_theta_dot_coeff}},
  }};
  model.horizontal_force_input =
      {{0.0, horizontal_force_to_x_ddot, 0.0, horizontal_force_to_q_ddot}};
  model.motor_force_input =
      {{0.0, motor_force_to_x_ddot, 0.0, motor_force_to_q_ddot}};
  return model;
}

std::array<double, 4> BalancerSimulator::overdamped_candidate_poles(
    const SimulatorPhysics& physics) {
  const auto model = linearized_upright_model(physics);
  const double open_loop_pitch_rate = std::sqrt(std::max(0.0, model.A[3][2]));
  const double actuator_limited_rate = 0.5 / std::max(physics.force.motor_tau_s, 0.02);
  const double base =
      std::clamp(std::min(1.25 * open_loop_pitch_rate, actuator_limited_rate), 1.0, 8.0);
  return {{-0.45 * base, -0.75 * base, -1.05 * base, -1.35 * base}};
}
