#include "velocity_reference_planner.h"

#include <algorithm>
#include <cmath>

namespace {

double nonnegative_finite(double value) {
  return std::isfinite(value) ? std::max(0.0, value) : 0.0;
}

double move_toward(double value, double target, double max_delta) {
  if (value < target) return std::min(value + max_delta, target);
  if (value > target) return std::max(value - max_delta, target);
  return value;
}

double signed_limit(double limit, double delta) {
  if (delta > 0.0) return limit;
  if (delta < 0.0) return -limit;
  return 0.0;
}

// Maximum next acceleration toward the target that can still ramp to zero.
// Trapezoidal velocity integration spends a half tick of the old acceleration.
// After that, a proposed acceleration b needs dt * sum(max(b - i*h, 0))
// of remaining speed change, with h = jerk * dt. Invert that triangular sum
// on its n-tick segment. This includes the final fractional jerk step.
double arrival_acceleration(double delta_velocity, double acceleration, double dt,
                            double acceleration_step) {
  const double direction = std::copysign(1.0, delta_velocity);
  const double budget = std::abs(delta_velocity) / dt - 0.5 * direction * acceleration;
  if (budget <= 0.0) return 0.0;
  const double ticks = std::max(
      1.0, std::ceil((std::sqrt(1.0 + 8.0 * budget / acceleration_step) - 1.0) / 2.0));
  return budget / ticks + 0.5 * acceleration_step * (ticks - 1.0);
}

}  // namespace

void VelocityReferencePlanner::reset(double reference_velocity_mps) {
  state_ = {.user_velocity_mps = reference_velocity_mps,
            .reference_velocity_mps = reference_velocity_mps};
  acceleration_command_mps2_ = 0.0;
}

VelocityReferenceState VelocityReferencePlanner::update(double user_velocity_mps, double dt_s,
                                                        double max_acceleration_mps2,
                                                        double max_deceleration_mps2,
                                                        double max_jerk_mps3) {
  // 1. Sanitize inputs and limits.
  const double finite_user_velocity = std::isfinite(user_velocity_mps) ? user_velocity_mps : 0.0;
  const double dt = nonnegative_finite(dt_s);
  const double acceleration_limit = nonnegative_finite(max_acceleration_mps2);
  const double deceleration_limit = nonnegative_finite(max_deceleration_mps2);
  const double jerk_limit = nonnegative_finite(max_jerk_mps3);

  const double old_reference_velocity = state_.reference_velocity_mps;
  double active_target = finite_user_velocity;

  // 2. Split sign reversals into two legs: brake to zero, then accelerate.
  //    This is why deceleration is selected by speed magnitude, not dv sign.
  if (old_reference_velocity != 0.0 && finite_user_velocity != 0.0 &&
      std::signbit(old_reference_velocity) != std::signbit(finite_user_velocity)) {
    active_target = 0.0;
  }

  state_.user_velocity_mps = finite_user_velocity;
  state_.acceleration_limited = false;
  state_.jerk_limited = false;

  if (dt == 0.0) {
    state_.reference_acceleration_mps2 =
        endpoint_continuity_enabled_ ? acceleration_command_mps2_ : 0.0;
    state_.reference_jerk_mps3 = 0.0;
    return state_;
  }

  // 3. Select acceleration vs. deceleration limit for this leg.
  const double delta = active_target - old_reference_velocity;
  const bool slowing_down = std::abs(active_target) < std::abs(old_reference_velocity);
  const double limit = slowing_down ? deceleration_limit : acceleration_limit;
  if (!endpoint_continuity_enabled_) {
    return updateLegacy(active_target, dt, limit, jerk_limit);
  }

  // 4. Advance acceleration within jerk and arrival bounds, then integrate velocity.

  const double previous = acceleration_command_mps2_;
  double next = signed_limit(limit, delta);
  double velocity = old_reference_velocity + next * dt;
  if (jerk_limit > 0.0) {
    const double step = jerk_limit * dt;
    const double arrival = arrival_acceleration(delta, previous, dt, step);
    // A changed target can move inside the minimum stopping distance. In
    // that case unwind at the allowed jerk instead of snapping to zero.
    next = move_toward(previous, signed_limit(std::min(limit, arrival), delta), step);
    velocity = old_reference_velocity + 0.5 * (previous + next) * dt;
    if (std::abs(next) < 1e-12 && std::abs(active_target - velocity) < 1e-12) {
      next = 0.0;
      velocity = active_target;
    }
  } else if (std::abs(delta) <= limit * dt) {
    velocity = active_target;
    next = 0.0;
  }

  acceleration_command_mps2_ = next;
  state_.reference_velocity_mps = velocity;
  state_.reference_acceleration_mps2 = next;
  state_.reference_jerk_mps3 = (next - previous) / dt;
  state_.acceleration_limited = limit > 0.0 && std::abs(next) >= limit - 1e-12;
  state_.jerk_limited = jerk_limit > 0.0 && std::abs(next - previous) >= jerk_limit * dt - 1e-12;
  return state_;
}

VelocityReferenceState VelocityReferencePlanner::updateLegacy(
    double active_target, double dt, double limit, double jerk_limit) {
  const double old_reference_velocity = state_.reference_velocity_mps;
  const double old_acceleration_command = acceleration_command_mps2_;
  const double velocity_delta = active_target - old_reference_velocity;
  const double desired_acceleration = signed_limit(limit, velocity_delta);
  if (velocity_delta == 0.0) {
    const double next_acceleration_command =
        jerk_limit > 0.0 ? move_toward(old_acceleration_command, 0.0, jerk_limit * dt) : 0.0;
    acceleration_command_mps2_ = next_acceleration_command;
    state_.reference_acceleration_mps2 = 0.0;
    state_.reference_jerk_mps3 =
        (next_acceleration_command - old_acceleration_command) / dt;
    state_.jerk_limited = std::abs(next_acceleration_command) > 1e-12;
    return state_;
  }

  double next_acceleration_command = desired_acceleration;
  if (jerk_limit > 0.0) {
    next_acceleration_command = move_toward(
        old_acceleration_command, desired_acceleration, jerk_limit * dt);
    state_.jerk_limited = std::abs(next_acceleration_command - desired_acceleration) > 1e-12;
  }
  next_acceleration_command = std::clamp(next_acceleration_command, -limit, limit);
  const double commanded_jerk_mps3 =
      (next_acceleration_command - old_acceleration_command) / dt;
  state_.acceleration_limited = limit > 0.0 &&
                                std::abs(next_acceleration_command) >= limit - 1e-12;
  double next_reference_velocity = old_reference_velocity + next_acceleration_command * dt;
  const bool crossed_target =
      (velocity_delta > 0.0 && next_reference_velocity > active_target) ||
      (velocity_delta < 0.0 && next_reference_velocity < active_target);
  if (crossed_target || next_reference_velocity == active_target) {
    next_reference_velocity = active_target;
    acceleration_command_mps2_ =
        (next_reference_velocity - old_reference_velocity) / dt;
  } else {
    acceleration_command_mps2_ = next_acceleration_command;
  }
  state_.reference_velocity_mps = next_reference_velocity;
  state_.reference_acceleration_mps2 =
      (next_reference_velocity - old_reference_velocity) / dt;
  state_.reference_jerk_mps3 = commanded_jerk_mps3;
  return state_;
}
