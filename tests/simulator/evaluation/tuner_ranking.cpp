#include "simulator/evaluation/tuner_support.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

double normalized_tuning_metric(double value, double baseline) {
  if (!std::isfinite(value)) return 10.0;
  return value / std::max(1e-6, std::abs(baseline));
}

bool tuning_metrics_dominate(const std::vector<double>& left, const std::vector<double>& right) {
  if (left.size() != right.size() || left.empty()) return false;
  bool strictly_better = false;
  for (size_t index = 0; index < left.size(); ++index) {
    if (left[index] > right[index]) return false;
    strictly_better = strictly_better || left[index] < right[index];
  }
  return strictly_better;
}

std::vector<double> tuning_pareto_objectives(TunerRankingStage stage,
                                             const TunerRankingSummary& value) {
  switch (stage) {
    case TunerRankingStage::Inner:
      return {value.worst_settling_time_s, value.total_pitch_iae_deg_s,
              value.worst_peak_pitch_deg, value.worst_peak_rate_dps,
              value.neutral_command_variation_sps};
    case TunerRankingStage::Authority:
      return {value.worst_arrest_time_s, value.worst_settling_time_s,
              value.worst_rebound_ratio, value.max_continuous_saturation_s,
              value.residual_velocity_sps, value.post_recovery_command_variation_sps};
    case TunerRankingStage::Velocity:
      return {value.total_velocity_iae_sps_s, value.total_drive_tracking_mae_sps,
              value.worst_settling_time_s, value.worst_peak_pitch_deg,
              value.post_recovery_command_variation_sps};
    case TunerRankingStage::Drive:
      return {value.total_drive_tracking_mae_sps, value.total_stop_speed_rms_sps,
              value.worst_peak_pitch_deg, value.max_continuous_saturation_s,
              value.post_recovery_command_variation_sps};
    case TunerRankingStage::Trim:
      return {value.trim_speed_magnitude_sps, value.trim_symmetry_sps,
              value.post_recovery_command_variation_sps, value.worst_settling_time_s};
    case TunerRankingStage::Joint:
      return {value.worst_settling_time_s, value.total_pitch_iae_deg_s,
              value.neutral_command_variation_sps, value.total_velocity_iae_sps_s,
              value.total_drive_tracking_mae_sps};
  }
  return {};
}

bool tuning_velocity_scores_equivalent(double score, double best_score) {
  return std::isfinite(score) && std::isfinite(best_score) &&
         score <= best_score * 1.05 + 1e-12;
}

bool tuning_stage_tie_break_less(TunerRankingStage stage, const TunerRankingSummary& left,
                                 const TunerRankingSummary& right) {
  if (stage == TunerRankingStage::Velocity &&
      left.velocity_gain_per_s != right.velocity_gain_per_s) {
    return left.velocity_gain_per_s < right.velocity_gain_per_s;
  }
  return left.score < right.score;
}

std::string tuning_metrics_csv_header() {
  return "peak_pitch_deg,peak_rate_dps,pitch_iae_deg_s,velocity_iae_sps_s,arrest_time_s,"
         "settling_time_s,command_rms_sps,command_total_variation_sps,saturation_time_s,"
         "max_continuous_saturation_s,command_near_rail_time_s,"
         "outer_acceleration_limited_time_s,outer_pitch_target_limited_time_s,rebound_ratio,"
         "rebound_velocity_mps,release_distance_m,drive_tracking_mae_sps,stop_speed_rms_sps,"
         "final_velocity_mean_sps,final_velocity_mean_mps,velocity_feedback_mae_mps,"
         "velocity_feedback_bias_mps,velocity_feedback_rms_mps,"
         "mechanical_velocity_target_iae_m_s,mechanical_velocity_late_error_mps,"
         "mechanical_velocity_peak_mps,mechanical_velocity_direction_fraction,"
         "mechanical_velocity_target_fraction,mechanical_velocity_hold_user_mean_mps,"
         "mechanical_velocity_hold_reference_mean_mps,mechanical_velocity_hold_actual_mean_mps,"
         "mechanical_velocity_hold_abs_error_mps,mechanical_velocity_hold_direction_fraction,"
         "mechanical_velocity_hold_target_fraction,mechanical_velocity_hold_duration_s,"
         "active_command_start_s,active_command_end_s,signed_distance_m,reference_distance_m,"
         "distance_tracking_fraction,active_mean_reference_velocity_mps,"
         "active_mean_mechanical_velocity_mps,active_peak_mechanical_velocity_mps,"
         "active_final_mechanical_velocity_mps,active_mean_a_ref_mps2,active_mean_a_p_mps2,"
         "active_mean_a_i_mps2,active_peak_a_ref_mps2,active_peak_a_p_mps2,"
         "active_peak_a_i_mps2,active_distance_valid,"
         "drive_pitch_peak_deg,outer_limit_fraction,"
         "slew_active_fraction,requested_applied_error_rms_sps,"
         "requested_applied_error_p95_sps,requested_applied_error_peak_sps,"
         "requested_command_delta_p95_sps,requested_command_delta_p99_sps,"
         "requested_command_delta_peak_sps,pitch_error_command_delta_p95_sps,"
         "pitch_error_command_delta_p99_sps,pitch_error_command_delta_peak_sps,"
         "pitch_rate_command_delta_p95_sps,pitch_rate_command_delta_p99_sps,"
         "pitch_rate_command_delta_peak_sps,pitch_accel_command_delta_p95_sps,"
         "pitch_accel_command_delta_p99_sps,pitch_accel_command_delta_peak_sps,"
         "pitch_target_command_delta_p95_sps,pitch_target_command_delta_p99_sps,"
         "pitch_target_command_delta_peak_sps,integrated_slew_excess_sps,"
         "longest_slew_limited_interval_s,"
         "growing_oscillation,settled,safe";
}

std::string tuning_metrics_csv_row(const ScenarioMetrics& m) {
  std::ostringstream output;
  output << std::setprecision(12) << m.peak_pitch_deg << ',' << m.peak_rate_dps << ','
         << m.pitch_iae_deg_s << ',' << m.velocity_iae_sps_s << ',' << m.arrest_time_s << ','
         << m.settling_time_s << ',' << m.command_rms_sps << ',' << m.command_total_variation_sps
         << ',' << m.saturation_time_s << ',' << m.max_continuous_saturation_s << ','
         << m.command_near_rail_time_s << ',' << m.outer_acceleration_limited_time_s << ','
         << m.outer_pitch_target_limited_time_s << ',' << m.rebound_ratio << ','
         << m.rebound_velocity_mps << ',' << m.release_distance_m << ','
         << m.drive_tracking_mae_sps << ',' << m.stop_speed_rms_sps << ','
         << m.final_velocity_mean_sps << ',' << m.final_velocity_mean_mps << ','
         << m.velocity_feedback_mae_mps << ',' << m.velocity_feedback_bias_mps << ','
         << m.velocity_feedback_rms_mps << ',' << m.mechanical_velocity_target_iae_m_s << ','
         << m.mechanical_velocity_late_error_mps << ',' << m.mechanical_velocity_peak_mps << ','
         << m.mechanical_velocity_direction_fraction << ','
         << m.mechanical_velocity_target_fraction << ','
         << m.mechanical_velocity_hold_user_mean_mps << ','
         << m.mechanical_velocity_hold_reference_mean_mps << ','
         << m.mechanical_velocity_hold_actual_mean_mps << ','
         << m.mechanical_velocity_hold_abs_error_mps << ','
         << m.mechanical_velocity_hold_direction_fraction << ','
         << m.mechanical_velocity_hold_target_fraction << ','
         << m.mechanical_velocity_hold_duration_s << ',' << m.active_command_start_s << ','
         << m.active_command_end_s << ',' << m.signed_distance_m << ','
         << m.reference_distance_m << ',' << m.distance_tracking_fraction << ','
         << m.active_mean_reference_velocity_mps << ','
         << m.active_mean_mechanical_velocity_mps << ','
         << m.active_peak_mechanical_velocity_mps << ','
         << m.active_final_mechanical_velocity_mps << ',' << m.active_mean_a_ref_mps2 << ','
         << m.active_mean_a_p_mps2 << ',' << m.active_mean_a_i_mps2 << ','
         << m.active_peak_a_ref_mps2 << ',' << m.active_peak_a_p_mps2 << ','
         << m.active_peak_a_i_mps2 << ',' << m.active_distance_valid << ','
         << m.drive_pitch_peak_deg << ',' << m.outer_limit_fraction << ','
         << m.slew_active_fraction << ',' << m.requested_applied_error_rms_sps << ','
         << m.requested_applied_error_p95_sps << ',' << m.requested_applied_error_peak_sps << ','
         << m.requested_command_delta_p95_sps << ',' << m.requested_command_delta_p99_sps << ','
         << m.requested_command_delta_peak_sps << ','
         << m.pitch_error_command_delta_p95_sps << ','
         << m.pitch_error_command_delta_p99_sps << ','
         << m.pitch_error_command_delta_peak_sps << ','
         << m.pitch_rate_command_delta_p95_sps << ','
         << m.pitch_rate_command_delta_p99_sps << ','
         << m.pitch_rate_command_delta_peak_sps << ','
         << m.pitch_accel_command_delta_p95_sps << ','
         << m.pitch_accel_command_delta_p99_sps << ','
         << m.pitch_accel_command_delta_peak_sps << ','
         << m.pitch_target_command_delta_p95_sps << ','
         << m.pitch_target_command_delta_p99_sps << ','
         << m.pitch_target_command_delta_peak_sps << ','
         << m.integrated_slew_excess_sps << ','
         << m.longest_slew_limited_interval_s << ','
         << m.growing_oscillation << ',' << m.settled << ','
         << m.safe;
  return output.str();
}
