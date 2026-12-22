#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

#include "messages/balancer_msgs.h"
#include "services/control/velocity_reference_planner.h"
#include "services/main/config.h"

// Plain state structs shared directly between RateControllerCore and its
// internal Telemetry snapshot so control and telemetry use one representation.

struct VelocityFilter {
  double measured{};
  double filtered{};
};

struct StepObserver {
  std::optional<double> previous_steps;
  double previous_pitch_rad{};
  bool valid{};
  double raw_sps{};
  double acceleration_sps2{};
  VelocityFilter axle{};

  ipc::ObserverTelemetryPayload toTelemetry() const {
    return {
        .raw_completed_velocity_sps = raw_sps,
        .corrected_axle_velocity_sps = axle.measured,
        .velocity_control_sps = axle.filtered,
        .completed_step_acceleration_sps2 = acceleration_sps2,
    };
  }
};

struct VelocityPI {
  double integral_mps_s{};
  double p_mps2{};
  double i_mps2{};
  bool limited{};
  bool anti_windup{};

  double total_mps2() const {
    return p_mps2 + i_mps2;
  }
};

// The 100 Hz loop holds motion pitch between balance ticks. Fixed trim
// enters the target at the balance rate, independently of planner updates.
struct VelocityLoop {
  static constexpr double kMaxPitchSetpointRad =
      units::deg_to_rad(Config::max_motion_pitch_setpoint_deg);

  StepObserver observer{};
  VelocityFilter reference{};
  bool reference_seeded{};
  VelocityPI pi{};
  double raw_mps2{};
  double command_mps2{};
  double pitch_rad{};
  std::optional<double> applied_trim_rad;
  bool limited{};

  double pitchTargetRad() const {
    return pitch_rad + applied_trim_rad.value_or(0.0);
  }

  double pitchSetpoint() const {
    return std::clamp(pitchTargetRad(), -kMaxPitchSetpointRad, kMaxPitchSetpointRad);
  }

  bool pitchLimited() const {
    return std::abs(pitchTargetRad()) > kMaxPitchSetpointRad;
  }

  bool pitchTargetLimited() const {
    return limited || pitchLimited();
  }

  void resetReference() {
    reference = {};
    reference_seeded = false;
  }

  double error_mps() const {
    return reference.filtered - estimate_mps();
  }

  double estimate_mps() const {
    return observer.axle.filtered * Config::meters_per_step;
  }

  ipc::MotionTelemetryPayload toMotionTelemetry(const VelocityReferenceState& plan) const {
    return {
        .user_velocity_mps = plan.user_velocity_mps,
        .reference_velocity_mps = plan.reference_velocity_mps,
        .reference_acceleration_mps2 = plan.reference_acceleration_mps2,
        .reference_jerk_mps3 = plan.reference_jerk_mps3,
        .velocity_feedback_estimate_mps = estimate_mps(),
        .velocity_error_mps = error_mps(),
        .velocity_p_acceleration_mps2 = pi.p_mps2,
        .velocity_i_acceleration_mps2 = pi.i_mps2,
        .velocity_integral_state_mps_s = pi.integral_mps_s,
        .velocity_feedback_acceleration_mps2 = pi.total_mps2(),
        .acceleration_raw_mps2 = raw_mps2,
        .acceleration_cmd_mps2 = command_mps2,
        .velocity_feedback_valid = observer.valid,
        .planner_acceleration_limited = plan.acceleration_limited,
        .planner_jerk_limited = plan.jerk_limited,
        .velocity_integral_limited = pi.limited,
        .velocity_anti_windup_active = pi.anti_windup,
        .outer_acceleration_limited = limited,
        .outer_pitch_target_limited = pitchTargetLimited(),
    };
  }
};

struct AttitudeFeedback {
  double pitch_sps{};
  double rate_sps{};
  double accel_sps{};

  double sum() const {
    return pitch_sps + rate_sps + accel_sps;
  }

  ipc::BalanceTelemetryPayload toTelemetry() const {
    return {
        .pitch_feedback_sps = pitch_sps,
        .pitch_rate_feedback_sps = rate_sps,
        .pitch_accel_feedback_sps = accel_sps,
        .balance_unclamped_sps = sum(),
    };
  }
};

struct MotorCommand {
  AttitudeFeedback feedback{};
  double drive_sps{};
  double requested_sps{};
  double common_sps{};
  double turn_sps{};
  bool saturated{};
  uint32_t flags{0};

  bool wasSaturated() const {
    return saturated || flags != 0;
  }

  void setRunupTarget(double target_sps, double balance_limit_sps) {
    drive_sps = target_sps;
    requested_sps = target_sps;
    common_sps = target_sps;
    saturated = std::abs(target_sps) >= 0.99 * balance_limit_sps;
  }
};
