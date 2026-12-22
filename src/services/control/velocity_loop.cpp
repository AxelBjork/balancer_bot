#include "services/control/velocity_loop.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "messages/types.h"
#include "services/control/rate_controller_core.h"
#include "services/main/config.h"

namespace rate_controller_detail {
double wrap_angle_delta(double angle_rad) {
  return std::remainder(angle_rad, 2.0 * units::kPi);
}
}  // namespace rate_controller_detail

namespace {

constexpr double kStepsPerRad = Config::steps_per_rev / (2.0 * units::kPi);
constexpr double kVelocityLoopPeriodS = 1.0 / 100.0;

// Both sides of the velocity error see the same poles, in their native units
// (completed steps/s for the observer and m/s for the reference).
struct VelocityPoles {
  double measurement;
  double control;

  explicit VelocityPoles(double dt) {
    const double cutoff = std::max(0.001, ConfigPid::values.velocity_feedback_cutoff_hz);
    measurement = std::exp(-2.0 * units::kPi * Config::fc_velocity_hz * dt);
    control = std::abs(cutoff - Config::fc_velocity_hz) < 1e-9
                  ? 0.0
                  : std::exp(-2.0 * units::kPi * cutoff * dt);
  }
};

void updateVelocityFilter(VelocityFilter& filter, double input, VelocityPoles poles) {
  filter.measured = poles.measurement * filter.measured + (1.0 - poles.measurement) * input;
  filter.filtered = poles.control * filter.filtered + (1.0 - poles.control) * filter.measured;
}

void updateStepObserver(StepObserver& observer, std::optional<double> steps, double pitch_rad,
                        double dt, VelocityPoles poles) {
  if (!steps) {
    observer = {};
    return;
  }
  const auto previous = std::exchange(observer.previous_steps, steps);
  const double old_pitch = std::exchange(observer.previous_pitch_rad, pitch_rad);
  if (!previous) return;

  const double delta = *steps - *previous;
  // A counter reset invalidates the filters. Keep this sample as the new origin.
  if (std::abs(delta) > std::max(64.0, 4.0 * kMaxSps * dt)) {
    observer = {};
    observer.previous_steps = steps;
    observer.previous_pitch_rad = pitch_rad;
    return;
  }
  const double pitch_delta = rate_controller_detail::wrap_angle_delta(pitch_rad - old_pitch);
  const double corrected = (delta + kStepsPerRad * pitch_delta) / dt;
  if (!observer.valid) {
    observer.valid = true;
    observer.raw_sps = delta / dt;
    observer.axle = {corrected, corrected};
    return;
  }
  const double old_sps = observer.raw_sps;
  observer.raw_sps = poles.measurement * old_sps + (1.0 - poles.measurement) * (delta / dt);
  observer.acceleration_sps2 = (observer.raw_sps - old_sps) / dt;
  updateVelocityFilter(observer.axle, corrected, poles);
}

void updateVelocityPI(VelocityPI& pi, double error, double dt, double reference_accel,
                      double accel_limit, bool saturated) {
  const auto& pid = ConfigPid::values;
  const double gain = pid.velocity_i_gain_per_s2;
  const double proportional = pid.velocity_gain_per_s * error;
  if (gain <= 0.0) {
    pi = {.p_mps2 = proportional};
    return;
  }
  pi.p_mps2 = proportional;
  // Exact leaky integral. Retain the leak even when saturation blocks accumulation.
  const double tau = std::max(1e-6, pid.velocity_i_leak_time_s);
  const double leak = std::exp(-dt / tau);
  const double decayed = pi.integral_mps_s * leak;
  const double integral_limit_mps2 = pid.velocity_i_acceleration_limit_mps2;
  const double integral_bound = integral_limit_mps2 / gain;
  const double proposed_integral = decayed + error * tau * (1.0 - leak);
  const double bounded_integral = std::clamp(proposed_integral, -integral_bound, integral_bound);
  const double predicted_accel = reference_accel + pi.p_mps2 + gain * bounded_integral;
  pi.anti_windup = (saturated && std::abs(error) > 1e-12) ||
                   (predicted_accel > accel_limit && error > 0.0) ||
                   (predicted_accel < -accel_limit && error < 0.0);
  pi.integral_mps_s =
      pi.anti_windup ? std::clamp(decayed, -integral_bound, integral_bound) : bounded_integral;
  pi.i_mps2 = std::clamp(gain * pi.integral_mps_s, -integral_limit_mps2, integral_limit_mps2);
  pi.limited = proposed_integral != bounded_integral ||
               std::abs(pi.i_mps2) >= integral_limit_mps2 - 1e-12;
}

void updateVelocityLoop(VelocityLoop& loop, const VelocityReferenceState& plan,
                        std::optional<double> steps, double pitch, double dt, bool matched,
                        bool saturated) {
  const auto& pid = ConfigPid::values;
  const VelocityPoles poles(dt);

  // 1. Observe pitch-compensated axle speed from completed motor steps.
  updateStepObserver(loop.observer, steps, pitch, dt, poles);

  // 2. Filter reference velocity with matching poles (unfiltered for A/B tests).
  if (!matched || !loop.reference_seeded || !loop.observer.valid) {
    loop.reference = {plan.reference_velocity_mps, plan.reference_velocity_mps};
  } else {
    updateVelocityFilter(loop.reference, plan.reference_velocity_mps, poles);
  }
  loop.reference_seeded = loop.observer.valid;

  // 3. Apply shared acceleration authority and leaky velocity PI.
  const double angle = units::deg_to_rad(
      std::clamp(pid.outer_pitch_limit_deg, 0.0, Config::max_motion_pitch_setpoint_deg));
  const double limit = Config::g0 * std::tan(angle);
  if (loop.observer.valid) {
    updateVelocityPI(loop.pi, loop.error_mps(), dt, plan.reference_acceleration_mps2, limit,
                     saturated);
  } else {
    loop.pi = {};
  }
  loop.raw_mps2 = plan.reference_acceleration_mps2 + (loop.pi.p_mps2 + loop.pi.i_mps2);
  loop.command_mps2 = std::clamp(loop.raw_mps2, -limit, limit);
  loop.limited = std::abs(loop.command_mps2 - loop.raw_mps2) > 1e-12;

  // 4. Hold only the motion pitch between velocity updates.
  loop.pitch_rad = std::atan2(loop.command_mps2, Config::g0);
}

}  // namespace

namespace rate_controller_internal {

void OuterLoopState::reset() {
  planner.reset();
  loop = {};
  elapsed_s = 0.0;
}

void OuterLoopState::resetForConfigReload() {
  planner.reset();
  loop.resetReference();
  loop.pi = {};
}

void OuterLoopState::step(double dt_s, double normalized_forward, double pitch_rad,
                          const StepFeedback& feedback, bool controller_was_saturated) {
  elapsed_s += dt_s;
  if (!(elapsed_s + 1e-12 >= kVelocityLoopPeriodS)) return;
  const double outer_dt = std::exchange(elapsed_s, 0.0);
  const auto& pid = ConfigPid::values;
  const auto plan = planner.update(normalized_forward * pid.drive_max_velocity_mps, outer_dt,
                                   pid.planner_max_acceleration_mps2,
                                   pid.planner_max_deceleration_mps2,
                                   pid.planner_max_jerk_mps3);
  updateVelocityLoop(loop, plan, feedback.averageSteps(), pitch_rad, outer_dt,
                     matched_reference_filter_enabled, controller_was_saturated);
}

double OuterLoopState::driveSps() const {
  return drive_feedforward_enabled
             ? planner.state().reference_velocity_mps / Config::meters_per_step
             : 0.0;
}

}  // namespace rate_controller_internal
