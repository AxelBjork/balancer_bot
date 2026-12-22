#include "simulator/runtime/simulator_timeline.h"

#include <fstream>
#include <iomanip>

#include "simulator/evaluation/simulator_runner.h"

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
    const auto& controller = row.controller;
    const auto& attitude = controller.attitude;
    const auto& observer = controller.observer;
    const auto& motion = controller.motion;
    const auto& balance = controller.balance;
    const auto& pid = controller.active_pid;
    const auto& extras = row.sim_controller;
    const auto& stepper = row.diagnostics.stepper;
    const auto& drive = row.diagnostics.drive;
    output << row.sim_time_s << ',' << motion.user_velocity_mps
           << ',' << motion.reference_velocity_mps << ',' << extras.velocity_feedback_reference_mps
           << ',' << motion.reference_acceleration_mps2 << ',' << motion.reference_jerk_mps3
           << ',' << row.plant.position_m << ',' << row.plant.velocity_mps
           << ',' << motion.velocity_feedback_estimate_mps << ',' << motion.velocity_error_mps
           << ',' << motion.velocity_feedback_acceleration_mps2
           << ',' << motion.velocity_p_acceleration_mps2
           << ',' << motion.velocity_i_acceleration_mps2 << ',' << motion.acceleration_raw_mps2
           << ',' << motion.acceleration_cmd_mps2 << ',' << attitude.drive_pitch_target_deg
           << ',' << extras.drive_feedforward_sps << ',' << extras.balance_correction_sps
           << ',' << extras.common_unclamped_sps << ',' << balance.pitch_feedback_sps
           << ',' << balance.pitch_rate_feedback_sps << ',' << balance.pitch_accel_feedback_sps
           << ',' << attitude.final_pitch_target_deg << ',' << attitude.pitch_error_deg
           << ',' << row.plant.pitch_deg << ',' << row.plant.pitch_rate_dps
           << ',' << attitude.pitch_rate_dps << ',' << controller.imu.filtered_pitch_rate_dps
           << ',' << controller.u_sps << ',' << balance.balance_unclamped_sps
           << ',' << row.motors.left_target_sps << ',' << row.motors.left_slewed_sps
           << ',' << row.motors.right_slewed_sps << ',' << row.command_saturated
           << ',' << row.motors.actuator_saturation_flags
           << ',' << controller.controller_fault_flags << ',' << motion.outer_acceleration_limited
           << ',' << motion.outer_pitch_target_limited << ',' << stepper.actual_wheel_velocity_mps
           << ',' << stepper.chassis_velocity_mps
           << ',' << stepper.left.phase.electrical_phase_error_rad
           << ',' << stepper.right.phase.electrical_phase_error_rad
           << ',' << stepper.left.electrical.voltage_saturated
           << ',' << stepper.right.electrical.voltage_saturated
           << ',' << stepper.traction_utilization << ',' << stepper.traction_saturated
           << ',' << stepper.accumulated_slip_distance_m << ',' << drive.phase_error_steps
           << ',' << stepper.left.phase.accumulated_electrical_cycle_slips
           << ',' << stepper.right.phase.accumulated_electrical_cycle_slips
           << ',' << controller.controller_saturation_flags << ',' << controller.actuator_fault
           << ',' << row.diagnostics.brace.contact_active << ',' << controller.imu.fused_pitch_deg
           << ',' << row.velocity.emitted_step_velocity_sps << ',' << observer.raw_completed_velocity_sps
           << ',' << observer.corrected_axle_velocity_sps << ',' << motion.velocity_feedback_valid
           << ',' << pid.drive_max_velocity_mps << ',' << pid.outer_pitch_limit_deg
           << ',' << stepper.summed_torque_nm << ',' << row.diagnostics.brace.torque_nm
           << ',' << row.fixture.brace_pitch_deg << ',' << row.fixture.recovery_command_active
           << ',' << drive.actual_wheel_velocity << ',' << drive.f_cmd << ',' << drive.f_app
           << ',' << row.motors.right_target_sps << ',' << stepper.traction_limit_n
           << ',' << motion.planner_acceleration_limited << ',' << motion.planner_jerk_limited
           << ',' << motion.velocity_integral_limited << ',' << motion.velocity_anti_windup_active << '\n';
  }
  output.close();
}
