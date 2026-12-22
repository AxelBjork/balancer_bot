#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>

#include "simulator/plant/balancer_simulator.h"

namespace simulator_plant_internal {

inline constexpr double kPi = 3.14159265358979323846;

// The phase and electrical actuators share the same mechanical signals.
inline void fill_stepper_side_diagnostics(BalancerSimulator::StepperSideDiagnostics& side,
                                   const auto& snapshot, double phase_torque_nm,
                                   double damping_torque_nm, double applied_torque_nm,
                                   double motor_relative_velocity_rad_s) {
  side.phase.commanded_microsteps = snapshot.commanded_microstep_position;
  side.phase.commanded_field_angle_rad = snapshot.commanded_mechanical_angle_rad;
  side.phase.commanded_field_electrical_angle_rad =
      snapshot.commanded_field_electrical_angle_rad;
  side.phase.actual_relative_angle_rad = snapshot.actual_relative_mechanical_angle_rad;
  side.phase.actual_rotor_electrical_angle_rad = snapshot.actual_rotor_electrical_angle_rad;
  side.phase.electrical_phase_error_rad = snapshot.electrical_phase_error_rad;

  side.wheel.torque_nm = phase_torque_nm;
  side.wheel.damping_torque_nm = damping_torque_nm;
  side.wheel.applied_torque_nm = applied_torque_nm;
  side.wheel.motor_relative_velocity_rad_s = motor_relative_velocity_rad_s;
}

// Only the independent-wheel model reports winding and ground contact data.
inline void fill_electrical_diagnostics(BalancerSimulator::StepperSideDiagnostics& side,
                                 const stepper_phase::ElectricalMotorOutput& snapshot) {
  side.electrical = {
      .current_ref_a = snapshot.current_ref_a,
      .current_ref_b = snapshot.current_ref_b,
      .current_a = snapshot.current_a,
      .current_b = snapshot.current_b,
      .phase_voltage_a = snapshot.phase_voltage_a,
      .phase_voltage_b = snapshot.phase_voltage_b,
      .back_emf_a = snapshot.back_emf_a,
      .back_emf_b = snapshot.back_emf_b,
      .electrical_power_w = snapshot.electrical_power_w,
      .mechanical_power_w = snapshot.mechanical_power_w,
      .resistive_loss_w = snapshot.resistive_loss_w,
      .magnetic_energy_j = snapshot.magnetic_energy_j,
      .voltage_saturated = snapshot.voltage_saturated,
  };
}

inline void fill_stepper_side_contact(BalancerSimulator::StepperSideDiagnostics& side,
                               const stepper_phase::ElectricalMotorOutput& snapshot,
                               double wheel_angle_rad,
                               double wheel_angular_velocity_rad_s,
                               double requested_contact_force_n, double actual_contact_force_n,
                               double traction_limit_n, std::int64_t cycle_index,
                               std::uint64_t cycle_slips) {
  side.wheel.wheel_angle_rad = wheel_angle_rad;
  side.wheel.wheel_angular_velocity_rad_s = wheel_angular_velocity_rad_s;
  side.wheel.requested_contact_force_n = requested_contact_force_n;
  side.wheel.actual_contact_force_n = actual_contact_force_n;
  side.wheel.traction_limit_n = traction_limit_n;
  side.phase.unwrapped_electrical_phase_error_rad =
      snapshot.unwrapped_electrical_phase_error_rad;
  side.phase.field_rotor_relative_velocity_rad_s =
      snapshot.field_rotor_relative_velocity_rad_s;
  side.phase.electrical_cycle_index = static_cast<double>(cycle_index);
  side.phase.accumulated_electrical_cycle_slips = static_cast<double>(cycle_slips);
  side.phase.electrical_cycle_slipped = cycle_slips != 0;
}

template <std::size_t N>
bool solve_linear_system(std::array<std::array<double, N + 1>, N> augmented,
                         std::array<double, N>* solution) {
  for (std::size_t column = 0; column < N; ++column) {
    std::size_t pivot = column;
    double pivot_magnitude = std::abs(augmented[pivot][column]);
    for (std::size_t row = column + 1; row < N; ++row) {
      const double magnitude = std::abs(augmented[row][column]);
      if (magnitude > pivot_magnitude) {
        pivot = row;
        pivot_magnitude = magnitude;
      }
    }
    if (pivot_magnitude < 1.0e-14) return false;
    if (pivot != column) std::swap(augmented[pivot], augmented[column]);

    const double diagonal = augmented[column][column];
    for (std::size_t entry = column; entry <= N; ++entry) {
      augmented[column][entry] /= diagonal;
    }
    for (std::size_t row = 0; row < N; ++row) {
      if (row == column) continue;
      const double factor = augmented[row][column];
      if (factor == 0.0) continue;
      for (std::size_t entry = column; entry <= N; ++entry) {
        augmented[row][entry] -= factor * augmented[column][entry];
      }
    }
  }
  for (std::size_t row = 0; row < N; ++row) {
    (*solution)[row] = augmented[row][N];
  }
  return true;
}

}  // namespace simulator_plant_internal
