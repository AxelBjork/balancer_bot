#include "simulator/plant/balancer_simulator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

#include "simulator/plant/stepper_diagnostics.h"

namespace {

using simulator_plant_internal::fill_electrical_diagnostics;
using simulator_plant_internal::fill_stepper_side_contact;
using simulator_plant_internal::fill_stepper_side_diagnostics;
using simulator_plant_internal::solve_linear_system;

constexpr double kZeroContactVelocityMps = 1.0e-4;
constexpr double kContactEpsilon = 1.0e-10;

struct BraceReaction {
  bool active = false;
  double penetration_rad = 0.0;
  double torque_nm = 0.0;
};

struct ContactSolveContext {
  double total_mass;
  double first_mass_moment;
  double pitch_inertia;
  double wheel_inertia;
  double radius;
  double cos_q;
  double body_x_rhs;
  double body_pitch_rhs;
  double left_torque_nm;
  double right_torque_nm;
  double traction_limit_each;
  double rolling_force_each;
  double static_breakaway_force_n;
  double velocity_mps;
  double pitch_rate_rad_s;
  double left_rel_vel_mps;
  double right_rel_vel_mps;
  BalancerSimulator::StepperMassMatrix mass_matrix;
};

struct ContactSolution {
  std::array<double, 4> acceleration{};
  double requested_left_contact_n = 0.0;
  double requested_right_contact_n = 0.0;
  double actual_left_contact_n = 0.0;
  double actual_right_contact_n = 0.0;
  bool static_contact = false;
  bool sticking = false;
};

BraceReaction compute_brace_reaction(const SimulatorBrace& brace, double pitch,
                                     double pitch_rate) {
  if (!brace.enabled) return {};
  const double brace_angle_rad =
      units::deg_to_rad(std::clamp(std::abs(brace.pitch_deg), 0.0, 89.0));
  const double penetration_rad = std::max(0.0, std::abs(pitch) - brace_angle_rad);
  const double outward_rate_rad_s =
      std::abs(pitch) >= brace_angle_rad && pitch * pitch_rate > 0.0
          ? std::abs(pitch_rate)
          : 0.0;
  if (penetration_rad <= 0.0 && outward_rate_rad_s <= 0.0) return {};
  const double pitch_sign = pitch >= 0.0 ? 1.0 : -1.0;
  return {
      .active = true,
      .penetration_rad = penetration_rad,
      .torque_nm = -pitch_sign * (std::max(0.0, brace.stiffness_nm_per_rad) * penetration_rad +
                                  std::max(0.0, brace.damping_nm_s_per_rad) * outward_rate_rad_s),
  };
}

double rolling_resistance_for_step(double velocity_mps, double free_x_ddot,
                                   double rolling_force_each) {
  if (std::abs(velocity_mps) > kZeroContactVelocityMps) {
    return -std::copysign(2.0 * rolling_force_each, velocity_mps);
  }
  if (std::abs(free_x_ddot) > 1.0e-12) {
    return -std::copysign(2.0 * rolling_force_each, free_x_ddot);
  }
  return 0.0;
}

// Isolated actuator envelope fixture: pitch is held fixed externally while
// chassis translation and both independent wheel coordinates evolve.
ContactSolution solve_locked_contact(const ContactSolveContext& c) {
  const auto solve_fixed = [&](double left_contact_n, double right_contact_n,
                               double rolling_n) {
    std::array<std::array<double, 4>, 3> equations{{
        {{c.total_mass, 0.0, 0.0, c.body_x_rhs + rolling_n + left_contact_n + right_contact_n}},
        {{0.0, c.wheel_inertia, 0.0, c.left_torque_nm - c.radius * left_contact_n}},
        {{0.0, 0.0, c.wheel_inertia, c.right_torque_nm - c.radius * right_contact_n}},
    }};
    std::array<double, 3> solution{};
    const bool valid = solve_linear_system<3>(equations, &solution);
    return std::pair{valid, solution};
  };
  const auto solve_sticking = [&](double rolling_n) {
    std::array<std::array<double, 6>, 5> equations{{
        {{c.total_mass, 0.0, 0.0, -1.0, -1.0, c.body_x_rhs + rolling_n}},
        {{0.0, c.wheel_inertia, 0.0, c.radius, 0.0, c.left_torque_nm}},
        {{0.0, 0.0, c.wheel_inertia, 0.0, c.radius, c.right_torque_nm}},
        {{1.0, -c.radius, 0.0, 0.0, 0.0, 0.0}},
        {{1.0, 0.0, -c.radius, 0.0, 0.0, 0.0}},
    }};
    std::array<double, 5> solution{};
    const bool valid = solve_linear_system<5>(equations, &solution);
    return std::pair{valid, solution};
  };

  ContactSolution out{};
  const bool near_zero_velocity =
      std::abs(c.velocity_mps) <= kZeroContactVelocityMps &&
      std::abs(c.left_rel_vel_mps) <= kZeroContactVelocityMps &&
      std::abs(c.right_rel_vel_mps) <= kZeroContactVelocityMps;
  const double static_left = c.left_torque_nm / c.radius;
  const double static_right = c.right_torque_nm / c.radius;
  if (near_zero_velocity && c.static_breakaway_force_n > 0.0 &&
      std::abs(static_left) <= c.static_breakaway_force_n &&
      std::abs(static_right) <= c.static_breakaway_force_n &&
      std::abs(static_left) <= c.traction_limit_each + kContactEpsilon &&
      std::abs(static_right) <= c.traction_limit_each + kContactEpsilon) {
    out.static_contact = true;
    out.sticking = true;
    out.requested_left_contact_n = out.actual_left_contact_n = static_left;
    out.requested_right_contact_n = out.actual_right_contact_n = static_right;
    return out;
  }

  const auto free_motion = solve_fixed(0.0, 0.0, 0.0);
  const double rolling_n = rolling_resistance_for_step(
      c.velocity_mps, free_motion.first ? free_motion.second[0] : 0.0, c.rolling_force_each);
  const auto constrained = solve_sticking(rolling_n);
  if (constrained.first) {
    out.acceleration = {constrained.second[0], 0.0, constrained.second[1], constrained.second[2]};
    out.requested_left_contact_n = constrained.second[3];
    out.requested_right_contact_n = constrained.second[4];
    out.sticking =
        std::abs(out.requested_left_contact_n) <= c.traction_limit_each + kContactEpsilon &&
        std::abs(out.requested_right_contact_n) <= c.traction_limit_each + kContactEpsilon;
  }
  if (out.sticking) {
    out.actual_left_contact_n = out.requested_left_contact_n;
    out.actual_right_contact_n = out.requested_right_contact_n;
    return out;
  }

  out.actual_left_contact_n =
      std::clamp(out.requested_left_contact_n, -c.traction_limit_each, c.traction_limit_each);
  out.actual_right_contact_n =
      std::clamp(out.requested_right_contact_n, -c.traction_limit_each, c.traction_limit_each);
  const auto slipping = solve_fixed(out.actual_left_contact_n, out.actual_right_contact_n, rolling_n);
  out.acceleration = slipping.first
                         ? std::array<double, 4>{slipping.second[0], 0.0, slipping.second[1],
                                                 slipping.second[2]}
                         : std::array<double, 4>{};
  return out;
}

// Four-coordinate solve: chassis translation, body pitch, and the two
// wheel/rotor angles relative to the body (ground contact speed is
// x_dot - r * (alpha_dot + pitch_dot)).
ContactSolution solve_free_contact(const ContactSolveContext& c) {
  const auto solve_fixed = [&](double left_contact_n, double right_contact_n,
                               double rolling_n) {
    std::array<std::array<double, 5>, 4> equations{{
        {{c.total_mass, c.first_mass_moment * c.cos_q, 0.0, 0.0,
          c.body_x_rhs + rolling_n + left_contact_n + right_contact_n}},
        {{c.first_mass_moment * c.cos_q, c.pitch_inertia + 2.0 * c.wheel_inertia, c.wheel_inertia,
          c.wheel_inertia, c.body_pitch_rhs - c.radius * (left_contact_n + right_contact_n)}},
        {{0.0, c.wheel_inertia, c.wheel_inertia, 0.0,
          c.left_torque_nm - c.radius * left_contact_n}},
        {{0.0, c.wheel_inertia, 0.0, c.wheel_inertia,
          c.right_torque_nm - c.radius * right_contact_n}},
    }};
    std::array<double, 4> solution{};
    const bool valid = solve_linear_system<4>(equations, &solution);
    return std::pair{valid, solution};
  };
  const auto solve_sticking = [&](double rolling_n) {
    std::array<std::array<double, 7>, 6> equations{{
        {{c.total_mass, c.first_mass_moment * c.cos_q, 0.0, 0.0, -1.0, -1.0,
          c.body_x_rhs + rolling_n}},
        {{c.first_mass_moment * c.cos_q, c.pitch_inertia + 2.0 * c.wheel_inertia, c.wheel_inertia,
          c.wheel_inertia, c.radius, c.radius, c.body_pitch_rhs}},
        {{0.0, c.wheel_inertia, c.wheel_inertia, 0.0, c.radius, 0.0, c.left_torque_nm}},
        {{0.0, c.wheel_inertia, 0.0, c.wheel_inertia, 0.0, c.radius, c.right_torque_nm}},
        {{1.0, -c.radius, -c.radius, 0.0, 0.0, 0.0, 0.0}},
        {{1.0, -c.radius, 0.0, -c.radius, 0.0, 0.0, 0.0}},
    }};
    std::array<double, 6> solution{};
    const bool valid = solve_linear_system<6>(equations, &solution);
    return std::pair{valid, solution};
  };

  ContactSolution out{};
  const double total_torque_nm = c.left_torque_nm + c.right_torque_nm;
  const double reduced_pitch_rhs = c.body_pitch_rhs - total_torque_nm;
  const double reduced_force_rhs = c.body_x_rhs + total_torque_nm / c.radius;
  const bool near_zero_contact_velocity =
      std::abs(c.velocity_mps) <= kZeroContactVelocityMps &&
      std::abs(c.left_rel_vel_mps + c.radius * c.pitch_rate_rad_s) <= kZeroContactVelocityMps &&
      std::abs(c.right_rel_vel_mps + c.radius * c.pitch_rate_rad_s) <= kZeroContactVelocityMps;
  const double required_static_total_force_n =
      c.mass_matrix.d22 > 1.0e-12 ? c.mass_matrix.d12 * reduced_pitch_rhs / c.mass_matrix.d22
                                  : 0.0;
  const double required_static_resistance_n = required_static_total_force_n - reduced_force_rhs;
  const double total_traction_limit_n = 2.0 * c.traction_limit_each;

  // Preserve the low-speed static regime: finite static resistance holds the
  // chassis at x_ddot=0 while pitch responds freely to the net pitch moment.
  if (near_zero_contact_velocity && c.static_breakaway_force_n > 0.0 &&
      std::abs(required_static_resistance_n) <= std::max(0.0, c.static_breakaway_force_n) &&
      std::abs(required_static_total_force_n) <= total_traction_limit_n + kContactEpsilon) {
    out.static_contact = true;
    out.sticking = true;
    const double pitch_ddot = reduced_pitch_rhs / c.mass_matrix.d22;
    out.acceleration = {0.0, pitch_ddot, -pitch_ddot, -pitch_ddot};
    out.requested_left_contact_n = out.requested_right_contact_n =
        0.5 * required_static_total_force_n;
    out.actual_left_contact_n = out.actual_right_contact_n = out.requested_left_contact_n;
    return out;
  }

  const auto free_motion = solve_fixed(0.0, 0.0, 0.0);
  const double rolling_n = rolling_resistance_for_step(
      c.velocity_mps, free_motion.first ? free_motion.second[0] : 0.0, c.rolling_force_each);
  // Solve no-slip constraints with contact forces as Lagrange multipliers;
  // rolling/Coulomb resistance stays independent of the traction limit check.
  const auto constrained = solve_sticking(rolling_n);
  if (constrained.first) {
    out.acceleration = {constrained.second[0], constrained.second[1], constrained.second[2],
                        constrained.second[3]};
    out.requested_left_contact_n = constrained.second[4];
    out.requested_right_contact_n = constrained.second[5];
    out.sticking =
        std::abs(out.requested_left_contact_n) <= c.traction_limit_each + kContactEpsilon &&
        std::abs(out.requested_right_contact_n) <= c.traction_limit_each + kContactEpsilon;
  }
  if (out.sticking) {
    out.actual_left_contact_n = out.requested_left_contact_n;
    out.actual_right_contact_n = out.requested_right_contact_n;
    return out;
  }

  // Once the sticking multiplier exceeds the tire envelope, clip the contact
  // forces and allow the wheel/rotor coordinates to slip independently.
  out.actual_left_contact_n =
      std::clamp(out.requested_left_contact_n, -c.traction_limit_each, c.traction_limit_each);
  out.actual_right_contact_n =
      std::clamp(out.requested_right_contact_n, -c.traction_limit_each, c.traction_limit_each);
  const auto slipping = solve_fixed(out.actual_left_contact_n, out.actual_right_contact_n, rolling_n);
  out.acceleration = slipping.first ? slipping.second : std::array<double, 4>{};
  return out;
}

}  // namespace

void BalancerSimulator::step_stepper_electrical_once(double dt_s, double commanded_left_steps,
                                                     double commanded_right_steps,
                                                     double field_velocity_left_mps,
                                                     double field_velocity_right_mps) {
  using Nominal = HardwareNominal;

  // 1. Evaluate the electrical stepper actuator and relative motor damping.
  // The cumulative STEP position is held constant for this physical substep;
  // interval-average field speed is supplied separately for diagnostics.
  stepper_phase_electrical_actuator_.set_commanded_microstep_positions(
      commanded_left_steps, commanded_right_steps);
  const auto actuator = stepper_phase_electrical_actuator_.evaluate_relative_with_field_velocity(
      dt_s, drivetrain_.left_wheel.relative_velocity_mps,
      drivetrain_.right_wheel.relative_velocity_mps, field_velocity_left_mps,
      field_velocity_right_mps);
  const auto& left_snapshot = actuator.left;
  const auto& right_snapshot = actuator.right;

  const double left_phase_torque_nm = stepper_direct_torque_for_test_.has_value()
                                          ? (*stepper_direct_torque_for_test_)[0]
                                          : left_snapshot.torque_nm;
  const double right_phase_torque_nm = stepper_direct_torque_for_test_.has_value()
                                           ? (*stepper_direct_torque_for_test_)[1]
                                           : right_snapshot.torque_nm;
  const double radius = Nominal::stepper_phase_wheel_radius;
  const double damping_coefficient =
      std::max(0.0, physics_.stepper.motor_relative_damping_nm_s_per_rad);
  const double left_relative_rate = drivetrain_.left_wheel.relative_velocity_mps / radius;
  const double right_relative_rate = drivetrain_.right_wheel.relative_velocity_mps / radius;
  const double left_damping_torque_nm = -damping_coefficient * left_relative_rate;
  const double right_damping_torque_nm = -damping_coefficient * right_relative_rate;
  const double phase_damping_coefficient =
      stepper_direct_torque_for_test_.has_value()
          ? 0.0
          : std::max(0.0, physics_.stepper.phase_relative_damping_nm_s_per_rad);
  // Use the continuous commanded field velocity (slewed target SPS) when
  // driven, avoiding polling-interval / STEP-edge aliasing spikes.
  const double field_speed_left_mps =
      command_.left_target_sps * Nominal::stepper_phase_meters_per_step;
  const double field_speed_right_mps =
      command_.right_target_sps * Nominal::stepper_phase_meters_per_step;
  const double left_field_slip_rate =
      (field_speed_left_mps - drivetrain_.left_wheel.relative_velocity_mps) / radius;
  const double right_field_slip_rate =
      (field_speed_right_mps - drivetrain_.right_wheel.relative_velocity_mps) / radius;
  const double left_phase_damping_nm = phase_damping_coefficient * left_field_slip_rate;
  const double right_phase_damping_nm = phase_damping_coefficient * right_field_slip_rate;
  const double left_torque_nm =
      left_phase_torque_nm + left_damping_torque_nm + left_phase_damping_nm;
  const double right_torque_nm =
      right_phase_torque_nm + right_damping_torque_nm + right_phase_damping_nm;
  const double total_torque_nm = left_torque_nm + right_torque_nm;

  // 2. Assemble generalized body forces and compliant brace reaction torque.
  const double total_mass = mass_.total_mass_kg;
  const double first_mass_moment = mass_.first_mass_moment_kg_m;
  const double Q =
      state_.pitch + cfg_.com_angle_offset_rad + disturbance_.external_com_bias_rad;
  const double sQ = std::sin(Q);
  const double cQ = std::cos(Q);
  const double body_x_rhs =
      disturbance_.external_force_n + first_mass_moment * state_.pitch_rate * state_.pitch_rate * sQ -
      physics_.body.cart_damping * state_.velocity;
  const BraceReaction brace = compute_brace_reaction(cfg_.brace, state_.pitch, state_.pitch_rate);
  const double body_pitch_rhs =
      physics_.body.gravity_mps2 * first_mass_moment * sQ -
      physics_.body.pitch_damping * state_.pitch_rate +
      disturbance_.external_force_n * (first_mass_moment / total_mass) * cQ + brace.torque_nm;

  // Horizontal ground plane: use full Mg as the normal-load proxy (projecting
  // by cos(pitch) would remove ~62% of tire traction at the 67-degree brace).
  const double wheel_normal_force = total_mass * std::max(0.0, physics_.body.gravity_mps2);
  const double traction_limit_each =
      std::max(0.0, physics_.contact.traction_coefficient) * wheel_normal_force * 0.5;
  const double total_traction_limit_n = 2.0 * traction_limit_each;

  // 3. Solve contact accelerations (locked-pitch fixture vs static vs stick/slip).
  const ContactSolveContext context{
      .total_mass = total_mass,
      .first_mass_moment = first_mass_moment,
      .pitch_inertia = mass_.pitch_inertia_kg_m2,
      .wheel_inertia = std::max(1.0e-12, physics_.stepper.rotating_inertia_kg_m2_per_motor),
      .radius = radius,
      .cos_q = cQ,
      .body_x_rhs = body_x_rhs,
      .body_pitch_rhs = body_pitch_rhs,
      .left_torque_nm = left_torque_nm,
      .right_torque_nm = right_torque_nm,
      .traction_limit_each = traction_limit_each,
      .rolling_force_each = std::max(0.0, physics_.contact.rolling_resistance_force_n) * 0.5,
      .static_breakaway_force_n = physics_.contact.static_breakaway_force_n,
      .velocity_mps = state_.velocity,
      .pitch_rate_rad_s = state_.pitch_rate,
      .left_rel_vel_mps = drivetrain_.left_wheel.relative_velocity_mps,
      .right_rel_vel_mps = drivetrain_.right_wheel.relative_velocity_mps,
      .mass_matrix = stepper_mass_matrix_with_cosine(physics_, cQ, mass_),
  };
  const ContactSolution contact =
      cfg_.lock_pitch_for_test ? solve_locked_contact(context) : solve_free_contact(context);
  const auto& acceleration = contact.acceleration;

  // 4. Integrate chassis, pitch, and wheel states (trapezoidal) and track slip/phase.
  const double velocity_before = state_.velocity;
  const double position_before = state_.position;
  const double pitch_rate_before = state_.pitch_rate;
  const double left_rel_before = drivetrain_.left_wheel.relative_velocity_mps;
  const double right_rel_before = drivetrain_.right_wheel.relative_velocity_mps;
  const auto wheel_surface_speed = [&]() {
    return 0.5 * (drivetrain_.left_wheel.relative_velocity_mps +
                  drivetrain_.right_wheel.relative_velocity_mps) +
           radius * state_.pitch_rate;
  };
  const double slip_before = state_.velocity - wheel_surface_speed();

  state_.velocity += acceleration[0] * dt_s;
  state_.position += 0.5 * (velocity_before + state_.velocity) * dt_s;
  if (contact.static_contact) {
    state_.velocity = 0.0;
    state_.position = position_before;
  }
  if (!cfg_.lock_pitch_for_test) {
    state_.pitch_rate += acceleration[1] * dt_s;
    state_.pitch += 0.5 * (pitch_rate_before + state_.pitch_rate) * dt_s;
    clamp_fallen_state();
  }

  if (contact.static_contact || contact.sticking) {
    drivetrain_.left_wheel.relative_velocity_mps = state_.velocity - radius * state_.pitch_rate;
    drivetrain_.right_wheel.relative_velocity_mps = drivetrain_.left_wheel.relative_velocity_mps;
  } else {
    drivetrain_.left_wheel.relative_velocity_mps += radius * acceleration[2] * dt_s;
    drivetrain_.right_wheel.relative_velocity_mps += radius * acceleration[3] * dt_s;
  }
  const double wheel_surface_velocity = wheel_surface_speed();
  if (dt_s > 0.0) {
    const double slip_after = state_.velocity - wheel_surface_velocity;
    drivetrain_.accumulated_slip_distance_m +=
        0.5 * (std::abs(slip_before) + std::abs(slip_after)) * dt_s;
  }
  stepper_phase_electrical_actuator_.advance_relative_mechanical_state(
      dt_s, left_rel_before, right_rel_before,
      drivetrain_.left_wheel.relative_velocity_mps,
      drivetrain_.right_wheel.relative_velocity_mps);
  drivetrain_.left_wheel.observe_phase(left_snapshot.unwrapped_electrical_phase_error_rad);
  drivetrain_.right_wheel.observe_phase(right_snapshot.unwrapped_electrical_phase_error_rad);

  // 5. Populate drive, plant, stepper, and brace diagnostics.
  const double average_phase_error =
      0.5 * (left_snapshot.electrical_phase_error_rad + right_snapshot.electrical_phase_error_rad);
  const double requested_contact_total =
      contact.requested_left_contact_n + contact.requested_right_contact_n;
  const double actual_contact_total =
      contact.actual_left_contact_n + contact.actual_right_contact_n;
  const double max_requested_contact =
      std::max(std::abs(contact.requested_left_contact_n),
               std::abs(contact.requested_right_contact_n));
  const double requested_traction_utilization =
      traction_limit_each > 1.0e-12
          ? max_requested_contact / traction_limit_each
          : (max_requested_contact > 1.0e-12 ? std::numeric_limits<double>::infinity() : 0.0);
  const double target_wheel_velocity =
      0.5 * (left_snapshot.commanded_field_velocity_mps +
             right_snapshot.commanded_field_velocity_mps);
  const double phase_error_steps =
      average_phase_error / Nominal::stepper_phase_electrical_radians_per_step;
  const bool traction_saturated = max_requested_contact > traction_limit_each + kContactEpsilon;

  diagnostics_.drive = {
      .target_wheel_velocity = target_wheel_velocity,
      .actual_wheel_velocity = wheel_surface_velocity,
      .velocity_error = target_wheel_velocity - wheel_surface_velocity,
      .f_cmd = total_torque_nm / radius,
      .f_app = actual_contact_total,
      .desired_drive_force = total_torque_nm / radius,
      .limited_drive_force = total_torque_nm / radius,
      .applied_drive_force = total_torque_nm / radius,
      .desired_tire_force = requested_contact_total,
      .phase_error_steps = phase_error_steps,
      .missed_steps = phase_error_steps,
      .traction_limit_n = total_traction_limit_n,
      .motor_force_limit_n = Nominal::stepper_combined_force_n,
      .command_saturated = false,
      .phase_saturated = false,
      .motor_force_saturated = false,
      .traction_saturated = traction_saturated,
  };
  diagnostics_.plant = {
      .external_force_n = disturbance_.external_force_n,
      .external_com_bias_rad = disturbance_.external_com_bias_rad,
      .x_ddot = acceleration[0],
      .theta_ddot = acceleration[1],
  };

  auto& stepper = diagnostics_.stepper;
  fill_stepper_side_diagnostics(stepper.left, left_snapshot, left_phase_torque_nm,
                                left_damping_torque_nm, left_torque_nm, left_relative_rate);
  fill_stepper_side_diagnostics(stepper.right, right_snapshot, right_phase_torque_nm,
                                right_damping_torque_nm, right_torque_nm, right_relative_rate);
  fill_electrical_diagnostics(stepper.left, left_snapshot);
  fill_electrical_diagnostics(stepper.right, right_snapshot);
  fill_stepper_side_contact(
      stepper.left, left_snapshot, left_snapshot.actual_relative_mechanical_angle_rad + state_.pitch,
      drivetrain_.left_wheel.relative_velocity_mps / radius + state_.pitch_rate,
      contact.requested_left_contact_n, contact.actual_left_contact_n, traction_limit_each,
      *drivetrain_.left_wheel.cycle, drivetrain_.left_wheel.slips);
  fill_stepper_side_contact(
      stepper.right, right_snapshot,
      right_snapshot.actual_relative_mechanical_angle_rad + state_.pitch,
      drivetrain_.right_wheel.relative_velocity_mps / radius + state_.pitch_rate,
      contact.requested_right_contact_n, contact.actual_right_contact_n, traction_limit_each,
      *drivetrain_.right_wheel.cycle, drivetrain_.right_wheel.slips);
  stepper.commanded_field_velocity_mps = target_wheel_velocity;
  stepper.summed_torque_nm = left_phase_torque_nm + right_phase_torque_nm;
  stepper.actual_wheel_velocity_mps = wheel_surface_velocity;
  stepper.chassis_velocity_mps = state_.velocity;
  stepper.wheel_surface_velocity_mps = wheel_surface_velocity;
  stepper.chassis_ground_velocity_mps = state_.velocity;
  stepper.slip_velocity_mps = state_.velocity - wheel_surface_velocity;
  stepper.accumulated_slip_distance_m = drivetrain_.accumulated_slip_distance_m;
  stepper.wheel_acceleration_mps2 =
      0.5 * radius * (acceleration[2] + acceleration[3]) + radius * acceleration[1];
  stepper.requested_contact_force_n = requested_contact_total;
  stepper.actual_contact_force_n = actual_contact_total;
  stepper.traction_limit_n = total_traction_limit_n;
  stepper.traction_utilization = requested_traction_utilization;
  stepper.traction_saturated = traction_saturated;
  stepper.contact_sticking = contact.sticking;
  stepper.static_contact_active = contact.static_contact;

  diagnostics_.brace = {
      .contact_active = brace.active,
      .penetration_rad = brace.penetration_rad,
      .torque_nm = brace.torque_nm,
  };
}
