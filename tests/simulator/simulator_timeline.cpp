#include "simulator/simulator_timeline.h"

#include <cmath>
#include <fstream>
#include <iomanip>

#include "simulator/simulator_runner.h"

void record_plant(SimulatorTimelineRow& row, const BalancerSimulator& simulator) {
  constexpr double kPi = 3.14159265358979323846;
  const auto& state = simulator.state();
  const auto& diagnostics = simulator.diagnostics();
  row.plant_pitch_deg = state.pitch * 180.0 / kPi;
  row.plant_pitch_rate_dps = state.pitch_rate * 180.0 / kPi;
  row.plant_position = state.position;
  row.plant_velocity = state.velocity;
  row.target_wheel_velocity = diagnostics.target_wheel_velocity;
  row.actual_wheel_velocity = diagnostics.actual_wheel_velocity;
  row.velocity_error = diagnostics.velocity_error;
  row.f_cmd = diagnostics.f_cmd;
  row.f_app = diagnostics.f_app;
  row.desired_drive_force = diagnostics.desired_drive_force;
  row.limited_drive_force = diagnostics.limited_drive_force;
  row.applied_drive_force = diagnostics.applied_drive_force;
  row.desired_tire_force = diagnostics.desired_tire_force;
  row.external_force_n = diagnostics.external_force_n;
  row.external_com_bias_rad = diagnostics.external_com_bias_rad;
  row.x_ddot = diagnostics.x_ddot;
  row.theta_ddot = diagnostics.theta_ddot;
  row.force_saturated = diagnostics.command_saturated ? 1.0 : 0.0;
  row.phase_saturated = diagnostics.phase_saturated ? 1.0 : 0.0;
  row.motor_force_saturated = diagnostics.motor_force_saturated ? 1.0 : 0.0;
  row.traction_saturated = diagnostics.traction_saturated ? 1.0 : 0.0;
  row.phase_error_steps = diagnostics.phase_error_steps;
  row.missed_steps = diagnostics.missed_steps;
  row.traction_limit_n = diagnostics.traction_limit_n;
  row.motor_force_limit_n = diagnostics.motor_force_limit_n;
  row.stepper_commanded_microsteps_left = diagnostics.stepper_commanded_microsteps_left;
  row.stepper_commanded_microsteps_right = diagnostics.stepper_commanded_microsteps_right;
  row.stepper_commanded_field_angle_left_rad =
      diagnostics.stepper_commanded_field_angle_left_rad;
  row.stepper_commanded_field_angle_right_rad =
      diagnostics.stepper_commanded_field_angle_right_rad;
  row.stepper_commanded_field_electrical_angle_left_rad =
      diagnostics.stepper_commanded_field_electrical_angle_left_rad;
  row.stepper_commanded_field_electrical_angle_right_rad =
      diagnostics.stepper_commanded_field_electrical_angle_right_rad;
  row.stepper_commanded_field_velocity_mps =
      diagnostics.stepper_commanded_field_velocity_mps;
  row.stepper_actual_relative_angle_left_rad =
      diagnostics.stepper_actual_relative_angle_left_rad;
  row.stepper_actual_relative_angle_right_rad =
      diagnostics.stepper_actual_relative_angle_right_rad;
  row.stepper_actual_rotor_electrical_angle_left_rad =
      diagnostics.stepper_actual_rotor_electrical_angle_left_rad;
  row.stepper_actual_rotor_electrical_angle_right_rad =
      diagnostics.stepper_actual_rotor_electrical_angle_right_rad;
  row.stepper_electrical_phase_error_left_rad =
      diagnostics.stepper_electrical_phase_error_left_rad;
  row.stepper_electrical_phase_error_right_rad =
      diagnostics.stepper_electrical_phase_error_right_rad;
  row.stepper_torque_left_nm = diagnostics.stepper_torque_left_nm;
  row.stepper_torque_right_nm = diagnostics.stepper_torque_right_nm;
  row.stepper_summed_torque_nm = diagnostics.stepper_summed_torque_nm;
  row.stepper_actual_wheel_velocity_mps = diagnostics.stepper_actual_wheel_velocity_mps;
  row.stepper_chassis_velocity_mps = diagnostics.stepper_chassis_velocity_mps;
  row.stepper_wheel_surface_velocity_mps = diagnostics.stepper_wheel_surface_velocity_mps;
  row.stepper_wheel_angle_left_rad = diagnostics.stepper_wheel_angle_left_rad;
  row.stepper_wheel_angle_right_rad = diagnostics.stepper_wheel_angle_right_rad;
  row.stepper_wheel_angular_velocity_left_rad_s =
      diagnostics.stepper_wheel_angular_velocity_left_rad_s;
  row.stepper_wheel_angular_velocity_right_rad_s =
      diagnostics.stepper_wheel_angular_velocity_right_rad_s;
  row.stepper_chassis_ground_velocity_mps = diagnostics.stepper_chassis_ground_velocity_mps;
  row.stepper_slip_velocity_mps = diagnostics.stepper_slip_velocity_mps;
  row.stepper_accumulated_slip_distance_m = diagnostics.stepper_accumulated_slip_distance_m;
  row.stepper_wheel_acceleration_mps2 = diagnostics.stepper_wheel_acceleration_mps2;
  row.stepper_requested_contact_force_n = diagnostics.stepper_requested_contact_force_n;
  row.stepper_actual_contact_force_n = diagnostics.stepper_actual_contact_force_n;
  row.stepper_traction_limit_n = diagnostics.stepper_traction_limit_n;
  row.stepper_traction_utilization = diagnostics.stepper_traction_utilization;
  row.stepper_requested_contact_force_left_n =
      diagnostics.stepper_requested_contact_force_left_n;
  row.stepper_requested_contact_force_right_n =
      diagnostics.stepper_requested_contact_force_right_n;
  row.stepper_actual_contact_force_left_n = diagnostics.stepper_actual_contact_force_left_n;
  row.stepper_actual_contact_force_right_n = diagnostics.stepper_actual_contact_force_right_n;
  row.stepper_traction_limit_left_n = diagnostics.stepper_traction_limit_left_n;
  row.stepper_traction_limit_right_n = diagnostics.stepper_traction_limit_right_n;
  row.stepper_traction_saturated = diagnostics.stepper_traction_saturated ? 1.0 : 0.0;
  row.stepper_contact_sticking = diagnostics.stepper_contact_sticking ? 1.0 : 0.0;
  row.stepper_static_contact_active = diagnostics.stepper_static_contact_active ? 1.0 : 0.0;
  row.stepper_unwrapped_electrical_phase_error_left_rad =
      diagnostics.stepper_unwrapped_electrical_phase_error_left_rad;
  row.stepper_unwrapped_electrical_phase_error_right_rad =
      diagnostics.stepper_unwrapped_electrical_phase_error_right_rad;
  row.stepper_field_rotor_relative_velocity_left_rad_s =
      diagnostics.stepper_field_rotor_relative_velocity_left_rad_s;
  row.stepper_field_rotor_relative_velocity_right_rad_s =
      diagnostics.stepper_field_rotor_relative_velocity_right_rad_s;
  row.stepper_electrical_cycle_index_left = diagnostics.stepper_electrical_cycle_index_left;
  row.stepper_electrical_cycle_index_right = diagnostics.stepper_electrical_cycle_index_right;
  row.stepper_accumulated_electrical_cycle_slips_left =
      diagnostics.stepper_accumulated_electrical_cycle_slips_left;
  row.stepper_accumulated_electrical_cycle_slips_right =
      diagnostics.stepper_accumulated_electrical_cycle_slips_right;
  row.stepper_electrical_cycle_slipped_left =
      diagnostics.stepper_electrical_cycle_slipped_left ? 1.0 : 0.0;
  row.stepper_electrical_cycle_slipped_right =
      diagnostics.stepper_electrical_cycle_slipped_right ? 1.0 : 0.0;
  row.stepper_current_ref_a_left = diagnostics.stepper_current_ref_a_left;
  row.stepper_current_ref_b_left = diagnostics.stepper_current_ref_b_left;
  row.stepper_current_a_left = diagnostics.stepper_current_a_left;
  row.stepper_current_b_left = diagnostics.stepper_current_b_left;
  row.stepper_phase_voltage_a_left = diagnostics.stepper_phase_voltage_a_left;
  row.stepper_phase_voltage_b_left = diagnostics.stepper_phase_voltage_b_left;
  row.stepper_back_emf_a_left = diagnostics.stepper_back_emf_a_left;
  row.stepper_back_emf_b_left = diagnostics.stepper_back_emf_b_left;
  row.stepper_electrical_power_left_w = diagnostics.stepper_electrical_power_left_w;
  row.stepper_mechanical_power_left_w = diagnostics.stepper_mechanical_power_left_w;
  row.stepper_resistive_loss_left_w = diagnostics.stepper_resistive_loss_left_w;
  row.stepper_magnetic_energy_left_j = diagnostics.stepper_magnetic_energy_left_j;
  row.stepper_current_ref_a_right = diagnostics.stepper_current_ref_a_right;
  row.stepper_current_ref_b_right = diagnostics.stepper_current_ref_b_right;
  row.stepper_current_a_right = diagnostics.stepper_current_a_right;
  row.stepper_current_b_right = diagnostics.stepper_current_b_right;
  row.stepper_phase_voltage_a_right = diagnostics.stepper_phase_voltage_a_right;
  row.stepper_phase_voltage_b_right = diagnostics.stepper_phase_voltage_b_right;
  row.stepper_back_emf_a_right = diagnostics.stepper_back_emf_a_right;
  row.stepper_back_emf_b_right = diagnostics.stepper_back_emf_b_right;
  row.stepper_electrical_power_right_w = diagnostics.stepper_electrical_power_right_w;
  row.stepper_mechanical_power_right_w = diagnostics.stepper_mechanical_power_right_w;
  row.stepper_resistive_loss_right_w = diagnostics.stepper_resistive_loss_right_w;
  row.stepper_magnetic_energy_right_j = diagnostics.stepper_magnetic_energy_right_j;
  row.stepper_voltage_saturated_left = diagnostics.stepper_voltage_saturated_left ? 1.0 : 0.0;
  row.stepper_voltage_saturated_right = diagnostics.stepper_voltage_saturated_right ? 1.0 : 0.0;
  row.brace_contact_active = diagnostics.brace_contact_active ? 1.0 : 0.0;
  row.brace_penetration_deg = diagnostics.brace_penetration_rad * 180.0 / kPi;
  row.brace_torque_nm = diagnostics.brace_torque_nm;
}

void record_controller(SimulatorTimelineRow& row, const ipc::SystemTelemetryPayload& telemetry) {
  row.pitch_deg = telemetry.pitch_deg;
  row.pitch_rate_dps = telemetry.pitch_rate_dps;
  row.filtered_pitch_rate_dps = telemetry.filtered_pitch_rate_dps;
  row.fused_pitch_deg = telemetry.fused_pitch_deg;
  row.pitch_sp_deg = telemetry.pitch_sp_deg;
  row.u_sps = telemetry.u_sps;
  row.turn_sps = telemetry.turn_sps;
  row.nominal_acceleration_mps2 = telemetry.nominal_acceleration_mps2;
  row.raw_completed_velocity_sps = telemetry.raw_completed_velocity_sps;
  row.completed_step_acceleration_sps2 = telemetry.completed_step_acceleration_sps2;
  row.corrected_axle_velocity_sps = telemetry.corrected_axle_velocity_sps;
  row.velocity_control_sps = telemetry.velocity_control_sps;
  row.velocity_damping_acceleration_mps2 = telemetry.velocity_damping_acceleration_mps2;
  row.com_trim_deg = telemetry.com_trim_deg;
  row.user_velocity_mps = telemetry.user_velocity_mps;
  row.reference_velocity_mps = telemetry.reference_velocity_mps;
  row.reference_acceleration_mps2 = telemetry.reference_acceleration_mps2;
  row.reference_jerk_mps3 = telemetry.reference_jerk_mps3;
  row.velocity_feedback_estimate_mps = telemetry.velocity_feedback_estimate_mps;
  row.velocity_error_mps = telemetry.velocity_error_mps;
  row.velocity_feedback_acceleration_mps2 =
      telemetry.velocity_feedback_acceleration_mps2;
  row.velocity_p_acceleration_mps2 = telemetry.velocity_p_acceleration_mps2;
  row.velocity_i_acceleration_mps2 = telemetry.velocity_i_acceleration_mps2;
  row.velocity_integral_state_mps_s = telemetry.velocity_integral_state_mps_s;
  row.acceleration_raw_mps2 = telemetry.acceleration_raw_mps2;
  row.acceleration_cmd_mps2 = telemetry.acceleration_cmd_mps2;
  row.drive_pitch_target_deg = telemetry.drive_pitch_target_deg;
  row.fixed_com_trim_deg = telemetry.fixed_com_trim_deg;
  row.velocity_feedback_valid = telemetry.velocity_feedback_valid ? 1.0 : 0.0;
  row.velocity_feedback_active = telemetry.velocity_feedback_active ? 1.0 : 0.0;
  row.outer_acceleration_limited = telemetry.outer_acceleration_limited ? 1.0 : 0.0;
  row.outer_pitch_target_limited = telemetry.outer_pitch_target_limited ? 1.0 : 0.0;
  row.active_drive_max_velocity_mps = telemetry.active_drive_max_velocity_mps;
  row.active_drive_max_acceleration_mps2 = telemetry.active_drive_max_acceleration_mps2;
  row.active_drive_max_deceleration_mps2 = telemetry.active_drive_max_deceleration_mps2;
  row.active_velocity_gain_per_s = telemetry.active_velocity_gain_per_s;
  row.active_velocity_feedback_cutoff_hz = telemetry.active_velocity_feedback_cutoff_hz;
  row.active_outer_pitch_limit_deg = telemetry.active_outer_pitch_limit_deg;
  row.active_fixed_com_trim_deg = telemetry.active_fixed_com_trim_deg;
  row.adaptive_com_trim_enabled = telemetry.adaptive_com_trim_enabled ? 1.0 : 0.0;
  row.legacy_outer_fields_valid = telemetry.legacy_outer_fields_valid ? 1.0 : 0.0;
  row.final_pitch_target_deg = telemetry.final_pitch_target_deg;
  row.active_planner_max_acceleration_mps2 =
      telemetry.active_planner_max_acceleration_mps2;
  row.active_planner_max_deceleration_mps2 =
      telemetry.active_planner_max_deceleration_mps2;
  row.active_planner_max_jerk_mps3 = telemetry.active_planner_max_jerk_mps3;
  row.active_velocity_i_gain_per_s2 = telemetry.active_velocity_i_gain_per_s2;
  row.active_velocity_i_leak_time_s = telemetry.active_velocity_i_leak_time_s;
  row.active_velocity_i_acceleration_limit_mps2 =
      telemetry.active_velocity_i_acceleration_limit_mps2;
  row.planner_acceleration_limited = telemetry.planner_acceleration_limited ? 1.0 : 0.0;
  row.planner_jerk_limited = telemetry.planner_jerk_limited ? 1.0 : 0.0;
  row.velocity_integral_limited = telemetry.velocity_integral_limited ? 1.0 : 0.0;
  row.velocity_anti_windup_active = telemetry.velocity_anti_windup_active ? 1.0 : 0.0;
  row.trim_learning_enabled = telemetry.trim_learning_enabled ? 1.0 : 0.0;
  row.trim_learning_block_reason = telemetry.trim_learning_block_reason;
  row.pitch_error_deg = telemetry.pitch_error_deg;
  row.pitch_feedback_sps = telemetry.pitch_feedback_sps;
  row.pitch_rate_feedback_sps = telemetry.pitch_rate_feedback_sps;
  row.pitch_accel_feedback_sps = telemetry.pitch_accel_feedback_sps;
  row.velocity_pitch_target_deg = telemetry.velocity_pitch_target_deg;
  row.balance_unclamped_sps = telemetry.balance_unclamped_sps;
  row.active_pitch_gain_sps_per_rad = telemetry.active_pitch_gain_sps_per_rad;
  row.active_pitch_rate_gain_sps_per_rad_s = telemetry.active_pitch_rate_gain_sps_per_rad_s;
  row.active_pitch_accel_gain_sps_per_rad_s2 =
      telemetry.active_pitch_accel_gain_sps_per_rad_s2;
  row.active_velocity_pitch_gain_rad_per_sps =
      telemetry.active_velocity_pitch_gain_rad_per_sps;
  row.active_velocity_control_cutoff_hz = telemetry.active_velocity_control_cutoff_hz;
  row.active_velocity_observer_cutoff_hz = telemetry.active_velocity_observer_cutoff_hz;
  row.active_com_trim_gain_deg_per_sps_s = telemetry.active_com_trim_gain_deg_per_sps_s;
  row.active_com_trim_limit_deg = telemetry.active_com_trim_limit_deg;
  row.active_velocity_pitch_limit_deg = telemetry.active_velocity_pitch_limit_deg;
  row.active_accel_lpf_hz = telemetry.active_accel_lpf_hz;
  row.active_gyro_derivative_lpf_hz = telemetry.active_gyro_derivative_lpf_hz;
  row.active_config_generation = telemetry.active_config_generation;
  row.velocity_pitch_request_unclamped_deg =
      telemetry.velocity_pitch_request_unclamped_deg;
  row.velocity_pitch_request_limited_deg = telemetry.velocity_pitch_request_limited_deg;
  row.velocity_authority_limited = telemetry.velocity_authority_limited ? 1.0 : 0.0;
  row.pitch_target_unclamped_deg = telemetry.pitch_target_unclamped_deg;
  row.pitch_target_limit_reason = telemetry.pitch_target_limit_reason;
  row.trim_trusted = telemetry.trim_trusted ? 1.0 : 0.0;
  row.trim_learning_allowed = telemetry.trim_learning_allowed ? 1.0 : 0.0;
  row.trim_quiet_rate_rms_dps = telemetry.trim_quiet_rate_rms_dps;
  row.command_saturated = telemetry.command_saturated;
  row.controller_fault_flags = telemetry.controller_fault_flags;
  row.controller_saturation_flags = telemetry.controller_saturation_flags;
  row.actuator_saturation_flags = telemetry.actuator_saturation_flags;
  row.actuator_fault = telemetry.actuator_fault;
}

void write_simulator_timeline(const std::filesystem::path& path,
                              const std::vector<SimulatorTimelineRow>& rows) {
  std::ofstream output(path);
  output.exceptions(std::ios::failbit | std::ios::badbit);
  output << "time_s,user_velocity_mps,reference_velocity_mps,"
            "velocity_feedback_reference_mps,reference_acceleration_mps2,reference_jerk_mps3,"
            "plant_position_m,plant_velocity_mps,velocity_feedback_estimate_mps,velocity_error_mps,"
            "velocity_feedback_acceleration_mps2,velocity_p_acceleration_mps2,"
            "velocity_i_acceleration_mps2,acceleration_raw_mps2,acceleration_cmd_mps2,"
            "drive_pitch_target_deg,drive_feedforward_sps,balance_correction_sps,"
            "common_unclamped_sps,pitch_feedback_sps,pitch_rate_feedback_sps,"
            "pitch_accel_feedback_sps,final_pitch_target_deg,pitch_error_deg,"
            "plant_pitch_deg,plant_pitch_rate_dps,pitch_rate_dps,"
            "filtered_pitch_rate_dps,u_sps,"
            "balance_unclamped_sps,left_sps,left_slewed_sps,right_slewed_sps,"
            "command_saturated,actuator_saturation_flags,controller_fault_flags,"
            "outer_acceleration_limited,outer_pitch_target_limited,"
            "stepper_actual_wheel_velocity_mps,stepper_chassis_velocity_mps,"
            "stepper_electrical_phase_error_left_rad,stepper_electrical_phase_error_right_rad,"
            "stepper_voltage_saturated_left,stepper_voltage_saturated_right,"
            "stepper_traction_utilization,stepper_traction_saturated,"
            "stepper_accumulated_slip_distance_m,phase_error_steps,"
            "stepper_accumulated_cycle_slips_left,stepper_accumulated_cycle_slips_right,"
            "controller_saturation_flags,actuator_fault,brace_contact_active,"
            "fused_pitch_deg,emitted_step_velocity_sps,raw_completed_velocity_sps,"
            "corrected_axle_velocity_sps,velocity_feedback_valid,active_drive_max_velocity_mps,"
            "active_outer_pitch_limit_deg,stepper_summed_torque_nm,brace_torque_nm,"
            "brace_pitch_deg,recovery_command_active,actual_wheel_velocity,f_cmd,f_app,"
            "right_sps,stepper_traction_limit_n,planner_acceleration_limited,planner_jerk_limited,"
            "velocity_integral_limited,velocity_anti_windup_active\n";
  output << std::setprecision(12);
  for (const auto& row : rows) {
    output << row.sim_time_s << ',' << row.user_velocity_mps << ',' << row.reference_velocity_mps
           << ',' << row.velocity_feedback_reference_mps << ',' << row.reference_acceleration_mps2
           << ',' << row.reference_jerk_mps3 << ',' << row.plant_position << ','
           << row.plant_velocity << ',' << row.velocity_feedback_estimate_mps << ','
           << row.velocity_error_mps << ',' << row.velocity_feedback_acceleration_mps2 << ','
           << row.velocity_p_acceleration_mps2 << ',' << row.velocity_i_acceleration_mps2 << ','
           << row.acceleration_raw_mps2 << ',' << row.acceleration_cmd_mps2 << ','
           << row.drive_pitch_target_deg << ',' << row.drive_feedforward_sps << ','
           << row.balance_correction_sps << ',' << row.common_unclamped_sps << ','
           << row.pitch_feedback_sps << ',' << row.pitch_rate_feedback_sps << ','
           << row.pitch_accel_feedback_sps << ',' << row.final_pitch_target_deg << ','
           << row.pitch_error_deg << ',' << row.plant_pitch_deg << ',' << row.plant_pitch_rate_dps
           << ',' << row.pitch_rate_dps << ',' << row.filtered_pitch_rate_dps << ',' << row.u_sps
           << ',' << row.balance_unclamped_sps << ',' << row.left_sps << ',' << row.left_slewed_sps
           << ',' << row.right_slewed_sps << ',' << row.command_saturated << ','
           << row.actuator_saturation_flags << ',' << row.controller_fault_flags << ','
           << row.outer_acceleration_limited << ',' << row.outer_pitch_target_limited << ','
           << row.stepper_actual_wheel_velocity_mps << ',' << row.stepper_chassis_velocity_mps
           << ',' << row.stepper_electrical_phase_error_left_rad << ','
           << row.stepper_electrical_phase_error_right_rad << ','
           << row.stepper_voltage_saturated_left << ',' << row.stepper_voltage_saturated_right
           << ',' << row.stepper_traction_utilization << ',' << row.stepper_traction_saturated
           << ',' << row.stepper_accumulated_slip_distance_m << ',' << row.phase_error_steps << ','
           << row.stepper_accumulated_electrical_cycle_slips_left << ','
           << row.stepper_accumulated_electrical_cycle_slips_right << ','
           << row.controller_saturation_flags << ',' << row.actuator_fault << ','
           << row.brace_contact_active << ',' << row.fused_pitch_deg << ','
           << row.emitted_step_velocity_sps << ',' << row.raw_completed_velocity_sps << ','
           << row.corrected_axle_velocity_sps << ',' << row.velocity_feedback_valid << ','
           << row.active_drive_max_velocity_mps << ',' << row.active_outer_pitch_limit_deg << ','
           << row.stepper_summed_torque_nm << ',' << row.brace_torque_nm << ','
           << row.brace_pitch_deg << ',' << row.recovery_command_active << ','
           << row.actual_wheel_velocity << ',' << row.f_cmd << ',' << row.f_app << ','
           << row.right_sps << ',' << row.stepper_traction_limit_n << ','
           << row.planner_acceleration_limited << ',' << row.planner_jerk_limited << ','
           << row.velocity_integral_limited << ',' << row.velocity_anti_windup_active << '\n';
  }
  output.close();
}
