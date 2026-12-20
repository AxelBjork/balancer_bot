#include "rate_controller_core.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

#include "services/control/velocity_reference_planner.h"
#include "services/main/config.h"

namespace rate_controller_detail {
double wrap_angle_delta(double angle_rad) {
  return std::remainder(angle_rad, 2.0 * M_PI);
}
}  // namespace rate_controller_detail

namespace {

constexpr double kMaxImuAgeS = 0.030;
constexpr double kMaxImuFutureS = 0.002;
constexpr double kFalloverRearmPitchRad = 10.0 * M_PI / 180.0;
constexpr double kFalloverRearmRateRadS = 30.0 * M_PI / 180.0;
constexpr double kFallenRecoveryStartMinPitchRad = 60.0 * M_PI / 180.0;
constexpr double kFallenRecoveryStartMaxPitchRad = 70.0 * M_PI / 180.0;
constexpr double kFallenRecoveryOutwardRateToleranceRadS = 5.0 * M_PI / 180.0;
constexpr double kChassisRotationFeedforwardMinFieldCapSps = 32000.0;
constexpr double kPitchRateKinematicFeedforwardFraction = 0.88;
constexpr double kRateCorrectionBlendStartPitchRad = 5.0 * M_PI / 180.0;
constexpr double kRateCorrectionFullPitchRad = 10.0 * M_PI / 180.0;
constexpr double kRateCorrectionBlendStartRateRadS = 15.0 * M_PI / 180.0;
constexpr double kRateCorrectionFullRateRadS = 30.0 * M_PI / 180.0;
constexpr double kVelocityLoopPeriodS = 1.0 / 100.0;

// One bounded attempt per neutral-to-held command. Only the run-up owns
// motor targets. The existing attitude controller performs the reversal.
struct MomentumRecovery {
  using Time = std::chrono::steady_clock::time_point;
  static constexpr double kSpeedSps = 36000.0;
  static constexpr double kRampSpsPerS = 80000.0;
  enum class Phase { Waiting, Runup, Catch };
  Phase phase{Phase::Waiting};
  bool fresh_feedback{false};
  std::optional<Time> neutral_since;
  Time start{};
  Time sample{};
  double direction{};
  int64_t left_steps{}, right_steps{};
  double target_sps{};

  void update(Time now, double pitch, double rate, JoyCmd joy, int64_t left, int64_t right,
              bool valid) {
    using namespace std::chrono_literals;
    const bool settled = std::abs(pitch) >= kFallenRecoveryStartMinPitchRad &&
                         std::abs(rate) <= kFalloverRearmRateRadS;
    if (!valid || !std::exchange(fresh_feedback, false) ||
        std::abs(pitch) > kFallenRecoveryStartMaxPitchRad ||
        !(std::abs(joy.forward) <= 1.0 && std::abs(joy.turn) <= Config::deadzone)) {
      *this = {};
      return;
    }

    if (phase == Phase::Waiting) {
      if (!settled || left != left_steps || right != right_steps || direction * pitch < 0 ||
          now - sample > 20ms || now < sample) {
        neutral_since.reset();
      }
      sample = now;
      direction = std::copysign(1.0, pitch);
      left_steps = left;
      right_steps = right;
      if (std::abs(joy.forward) <= Config::deadzone) {
        if (settled && !neutral_since) neutral_since = now;
        return;
      }
      if (!neutral_since || now - *neutral_since < 250ms) {
        neutral_since.reset();
        return;
      }
      start = now;
      phase = Phase::Runup;
    }
    if (direction * joy.forward <= Config::deadzone || direction * pitch <= 0 || now < sample ||
        now - start >= 1s || (phase == Phase::Runup && !settled)) {
      *this = {};
      return;
    }
    if (phase == Phase::Catch) return;

    const double elapsed = std::chrono::duration<double>(now - start).count();
    target_sps = -direction * std::min(kSpeedSps, kRampSpsPerS * elapsed);
    const double interval = std::chrono::duration<double>(now - sample).count();
    if (interval < kVelocityLoopPeriodS) return;

    // Check each completed-step counter at the observer cadence. Allow for
    // pulse scheduling lag and integer quantization. This cannot detect slip.
    const auto tracking = [&](int64_t current, int64_t previous) {
      const double speed =
          (static_cast<double>(current) - static_cast<double>(previous)) / interval;
      return std::abs(speed - target_sps) <= 2 * kRampSpsPerS * interval + 1 / interval;
    };
    if (interval > 2 * kVelocityLoopPeriodS || !tracking(left, left_steps) ||
        !tracking(right, right_steps)) {
      *this = {};
      return;
    }
    // Reverse after one full speed sample. Do not coast on the brace.
    if (std::chrono::duration<double>(sample - start).count() >= kSpeedSps / kRampSpsPerS) {
      phase = Phase::Catch;
    }
    sample = now;
    left_steps = left;
    right_steps = right;
  }
};

double normalized_forward_command(double command) {
  const double magnitude = std::abs(command);
  if (magnitude <= Config::deadzone) return 0.0;
  const double normalized =
      std::clamp((magnitude - Config::deadzone) / (1.0 - Config::deadzone), 0.0, 1.0);
  return std::copysign(normalized, command);
}

constexpr double kStepsPerRad = Config::steps_per_rev / (2.0 * M_PI);

double chassis_rotation_field_feedforward_gain(double field_cap_sps, double absolute_pitch_rad,
                                               double absolute_pitch_rate_rad_s,
                                               bool recovery_envelope_requested) {
  // The stepper field is expressed in the rotating chassis frame. During a
  // high-authority held maneuver, feed its known chassis-rotation component
  // forward instead of disguising that coordinate conversion as a retuned
  // pitch-rate gain. Low-authority reference configurations never enter this
  // high-field coordinate regime and retain their configured controller.
  if (!recovery_envelope_requested || field_cap_sps < kChassisRotationFeedforwardMinFieldCapSps) {
    return 0.0;
  }
  const double pitch_blend =
      std::clamp((absolute_pitch_rad - kRateCorrectionBlendStartPitchRad) /
                     (kRateCorrectionFullPitchRad - kRateCorrectionBlendStartPitchRad),
                 0.0, 1.0);
  const double rate_blend =
      std::clamp((absolute_pitch_rate_rad_s - kRateCorrectionBlendStartRateRadS) /
                     (kRateCorrectionFullRateRadS - kRateCorrectionBlendStartRateRadS),
                 0.0, 1.0);
  const double recovery_envelope_blend = std::max(pitch_blend, rate_blend);
  return -recovery_envelope_blend * kPitchRateKinematicFeedforwardFraction * kStepsPerRad;
}

// Both sides of the velocity error see the same poles, in their native units
// (completed steps/s for the observer and m/s for the reference).
struct VelocityPoles {
  double measurement;
  double control;

  explicit VelocityPoles(double dt) {
    const double cutoff = std::max(0.001, ConfigPid::values.velocity_feedback_cutoff_hz);
    measurement = std::exp(-2.0 * M_PI * Config::fc_velocity_hz * dt);
    control = std::abs(cutoff - Config::fc_velocity_hz) < 1e-9
                  ? 0.0
                  : std::exp(-2.0 * M_PI * cutoff * dt);
  }
};

struct VelocityFilter {
  double measured{};
  double filtered{};

  void update(double input, VelocityPoles poles) {
    measured = poles.measurement * measured + (1.0 - poles.measurement) * input;
    filtered = poles.control * filtered + (1.0 - poles.control) * measured;
  }
};

struct StepObserver {
  std::optional<double> previous_steps;
  double previous_pitch_rad{};
  bool valid{};
  double raw_sps{};
  double acceleration_sps2{};
  VelocityFilter axle;

  void update(std::optional<double> steps, double pitch_rad, double dt, VelocityPoles poles) {
    if (!steps) {
      *this = {};
      return;
    }
    const auto previous = std::exchange(previous_steps, steps);
    const double old_pitch = std::exchange(previous_pitch_rad, pitch_rad);
    if (!previous) return;

    const double delta = *steps - *previous;
    // A counter reset invalidates the filters. Keep this sample as the new origin.
    if (std::abs(delta) > std::max(64.0, 4.0 * kMaxSps * dt)) {
      *this = {};
      previous_steps = steps;
      previous_pitch_rad = pitch_rad;
      return;
    }
    const double pitch_delta = rate_controller_detail::wrap_angle_delta(pitch_rad - old_pitch);
    const double corrected = (delta + kStepsPerRad * pitch_delta) / dt;
    if (!valid) {
      valid = true;
      raw_sps = delta / dt;
      axle = {corrected, corrected};
      return;
    }
    const double old_sps = raw_sps;
    raw_sps = poles.measurement * old_sps + (1.0 - poles.measurement) * (delta / dt);
    acceleration_sps2 = (raw_sps - old_sps) / dt;
    axle.update(corrected, poles);
  }
};

struct VelocityPI {
  double integral_mps_s{};
  double p_mps2{};
  double i_mps2{};
  bool limited{};
  bool anti_windup{};

  void update(double error, double dt, double reference_accel, double accel_limit, bool saturated) {
    const auto& pid = ConfigPid::values;
    const double gain = pid.velocity_i_gain_per_s2;
    const double proportional = pid.velocity_gain_per_s * error;
    if (gain <= 0.0) {
      *this = {.p_mps2 = proportional};
      return;
    }
    p_mps2 = proportional;
    // Exact leaky integral. Retain the leak even when saturation blocks accumulation.
    const double tau = std::max(1e-6, pid.velocity_i_leak_time_s);
    const double leak = std::exp(-dt / tau);
    const double decayed = integral_mps_s * leak;
    const double limit = pid.velocity_i_acceleration_limit_mps2;
    const double bound = limit / gain;
    const double proposed = decayed + error * tau * (1.0 - leak);
    const double bounded = std::clamp(proposed, -bound, bound);
    const double acceleration = reference_accel + p_mps2 + gain * bounded;
    anti_windup = (saturated && std::abs(error) > 1e-12) ||
                  (acceleration > accel_limit && error > 0.0) ||
                  (acceleration < -accel_limit && error < 0.0);
    integral_mps_s = anti_windup ? std::clamp(decayed, -bound, bound) : bounded;
    i_mps2 = std::clamp(gain * integral_mps_s, -limit, limit);
    limited = proposed != bounded || std::abs(i_mps2) >= limit - 1e-12;
  }
};

// The 100 Hz loop owns all state held between balance ticks. The planner
// remains separate so an observer reset never restarts a commanded maneuver.
struct VelocityLoop {
  StepObserver observer;
  VelocityFilter reference;
  bool reference_seeded{};
  VelocityPI pi;
  double raw_mps2{};
  double command_mps2{};
  double pitch_rad{};
  double target_rad{};
  bool limited{};

  double pitchSetpoint() const {
    return std::clamp(target_rad, -kMaxPitchSetpointRad, kMaxPitchSetpointRad);
  }

  bool pitchLimited() const {
    return std::abs(target_rad) > kMaxPitchSetpointRad;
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

  void update(const VelocityReferenceState& plan, std::optional<double> steps, double pitch,
              double dt, bool matched, bool saturated) {
    const auto& pid = ConfigPid::values;
    const VelocityPoles poles(dt);
    observer.update(steps, pitch, dt, poles);
    // Seed both paths on the first valid delta. The unfiltered reference
    // remains available for the simulator's historical A/B comparison.
    if (!matched || !reference_seeded || !observer.valid) {
      reference = {plan.reference_velocity_mps, plan.reference_velocity_mps};
    } else {
      reference.update(plan.reference_velocity_mps, poles);
    }
    reference_seeded = observer.valid;

    const double angle =
        std::clamp(pid.outer_pitch_limit_deg, 0.0, Config::max_motion_pitch_setpoint_deg) * M_PI /
        180.0;
    const double limit = Config::g0 * std::tan(angle);
    if (observer.valid) {
      pi.update(error_mps(), dt, plan.reference_acceleration_mps2, limit, saturated);
    } else {
      pi = {};
    }
    raw_mps2 = plan.reference_acceleration_mps2 + (pi.p_mps2 + pi.i_mps2);
    command_mps2 = std::clamp(raw_mps2, -limit, limit);
    limited = std::abs(command_mps2 - raw_mps2) > 1e-12;
    pitch_rad = std::atan2(command_mps2, Config::g0);
    target_rad = pitch_rad + pid.fixed_com_trim_deg * M_PI / 180.0;
  }
};

struct AttitudeFeedback {
  double pitch_sps{};
  double rate_sps{};
  double accel_sps{};

  double sum() const {
    return pitch_sps + rate_sps + accel_sps;
  }
};

struct MotorCommand {
  AttitudeFeedback feedback;
  double drive_sps{};
  double requested_sps{};
  double common_sps{};
  double turn_sps{};
  bool saturated{};
  uint32_t flags{ControllerSaturationNone};
};

}  // namespace

struct RateControllerCore::Impl {
  std::function<void(double, double)> motors_cb;
  std::function<void(const Telemetry&)> tel_cb;

  ImuSample latest_imu{};
  JoyCmd latest_joy{0.0, 0.0};
  bool have_imu{false};
  bool initialized{false};
  bool balance_armed{false};
  std::optional<MomentumRecovery> momentum;

  std::chrono::steady_clock::time_point start_ts{};
  uint64_t pid_generation{0};

  int64_t left_actual_steps{0};
  int64_t right_actual_steps{0};
  bool have_motor_feedback{false};
  VelocityReferencePlanner velocity_planner;
  VelocityLoop velocity;
  double outer_elapsed_s{};
  MotorCommand command;
  bool actuator_fault{};
  uint32_t controller_fault_flags{ControllerFaultNone};
  bool matched_reference_filter_enabled{true};
  bool simulation_drive_feedforward_enabled{true};
  bool simulation_controller_enabled{true};

  bool balanceAllowed(double forward, double fallover_limit_rad) const {
    const double pitch = latest_imu.angle_rad;
    const double rate = latest_imu.gyro_rad_s;
    const double angle = std::abs(pitch);
    const bool slow = std::abs(rate) <= kFalloverRearmRateRadS;
    if (angle > fallover_limit_rad) {
      // Only a live command into the lean may start or continue a catch.
      if ((momentum && momentum->phase != MomentumRecovery::Phase::Catch) ||
          !(forward * pitch > 0.0) || angle > kFallenRecoveryStartMaxPitchRad) {
        return false;
      }
      const bool start = angle >= kFallenRecoveryStartMinPitchRad && slow;
      const bool continuing =
          balance_armed && pitch * rate <= angle * kFallenRecoveryOutwardRateToleranceRadS;
      return start || continuing;
    }
    return balance_armed || (angle <= kFalloverRearmPitchRad && slow);
  }

  void resetOutputs() {
    velocity_planner.reset();
    velocity = {};
    command = {};
    outer_elapsed_s = 0.0;
  }

  void publish(std::chrono::steady_clock::time_point now, double pitch_rad, double pitch_rate_rad_s,
               double age_ms, double rate_gain) const;
};

RateControllerCore::RateControllerCore() : p_(new Impl) {
  applyPidConfig();
}

void RateControllerCore::applyPidConfig() {
  if (p_->momentum) p_->momentum.emplace();
  // A configuration reload changes the outer-loop state-space. Start the
  // reference and integral states from zero so a stale command or integral
  // cannot become a reload-induced acceleration kick.
  p_->velocity_planner.reset();
  p_->velocity.resetReference();
  p_->velocity.pi = {};
  p_->pid_generation = ConfigPid::generation();
}

RateControllerCore::~RateControllerCore() {
  stop();
  delete p_;
}

void RateControllerCore::setSimulationOuterLoopOptions(bool endpoint_continuity_enabled,
                                                       bool matched_reference_filter_enabled) {
  p_->velocity_planner.setEndpointContinuityEnabled(endpoint_continuity_enabled);
  p_->matched_reference_filter_enabled = matched_reference_filter_enabled;
  p_->velocity.resetReference();
}

void RateControllerCore::setSimulationDriveFeedforwardEnabled(bool enabled) {
  p_->simulation_drive_feedforward_enabled = enabled;
}

void RateControllerCore::setSimulationControllerEnabled(bool enabled) {
  p_->simulation_controller_enabled = enabled;
  if (!enabled) {
    p_->balance_armed = false;
    if (p_->momentum) p_->momentum.emplace();
  }
}

void RateControllerCore::enableMomentumRecoveryForSimulation() {
  p_->momentum.emplace();
}

void RateControllerCore::start() {
}
void RateControllerCore::stop() {
}

void RateControllerCore::setMotorFeedback(int64_t left_actual_steps, int64_t right_actual_steps,
                                          bool actuator_fault) {
  p_->left_actual_steps = left_actual_steps;
  p_->right_actual_steps = right_actual_steps;
  p_->have_motor_feedback = true;
  if (p_->momentum) p_->momentum->fresh_feedback = true;
  p_->actuator_fault = actuator_fault;
}

void RateControllerCore::Impl::publish(std::chrono::steady_clock::time_point now, double pitch_rad,
                                       double pitch_rate_rad_s, double age_ms,
                                       double rate_gain) const {
  if (!tel_cb) return;
  const auto& plan = velocity_planner.state();
  const auto& v = velocity;
  const auto& pid = ConfigPid::values;
  Telemetry t{};
  t.t_sec = std::chrono::duration<double>(now - start_ts).count();
  t.age_ms = age_ms;
  t.pitch_deg = pitch_rad * 180.0 / M_PI;
  t.pitch_rate_dps = pitch_rate_rad_s * 180.0 / M_PI;
  t.filtered_pitch_rate_dps = t.pitch_rate_dps;
  t.u_sps = command.common_sps;
  t.turn_sps = command.turn_sps;
  // The old acceleration/damping aliases remain zero and deprecated. The
  // canonical SI fields below are the only authoritative outer-loop data.
  t.raw_completed_velocity_sps = v.observer.raw_sps;
  t.completed_step_acceleration_sps2 = v.observer.acceleration_sps2;
  t.corrected_axle_velocity_sps = v.observer.axle.measured;
  t.velocity_control_sps = v.observer.axle.filtered;
  t.user_velocity_mps = plan.user_velocity_mps;
  t.reference_velocity_mps = plan.reference_velocity_mps;
  t.velocity_feedback_reference_mps = v.reference.filtered;
  t.reference_acceleration_mps2 = plan.reference_acceleration_mps2;
  t.reference_jerk_mps3 = plan.reference_jerk_mps3;
  t.velocity_feedback_estimate_mps = v.estimate_mps();
  t.velocity_error_mps = v.error_mps();
  t.velocity_feedback_acceleration_mps2 = v.pi.p_mps2 + v.pi.i_mps2;
  t.velocity_p_acceleration_mps2 = v.pi.p_mps2;
  t.velocity_i_acceleration_mps2 = v.pi.i_mps2;
  t.velocity_integral_state_mps_s = v.pi.integral_mps_s;
  t.velocity_integral_limited = v.pi.limited;
  t.velocity_anti_windup_active = v.pi.anti_windup;
  t.acceleration_raw_mps2 = v.raw_mps2;
  t.acceleration_cmd_mps2 = v.command_mps2;
  t.drive_pitch_target_deg = v.pitch_rad * 180.0 / M_PI;
  t.fixed_com_trim_deg = pid.fixed_com_trim_deg;
  t.com_trim_deg = t.fixed_com_trim_deg;
  t.velocity_feedback_valid = v.observer.valid;
  t.velocity_feedback_active = v.observer.valid;
  t.outer_acceleration_limited = v.limited;
  t.outer_pitch_target_limited = v.limited || v.pitchLimited();
  t.active_drive_max_velocity_mps = pid.drive_max_velocity_mps;
  t.active_planner_max_acceleration_mps2 = pid.planner_max_acceleration_mps2;
  t.active_planner_max_deceleration_mps2 = pid.planner_max_deceleration_mps2;
  t.active_planner_max_jerk_mps3 = pid.planner_max_jerk_mps3;
  t.active_velocity_gain_per_s = pid.velocity_gain_per_s;
  t.active_velocity_i_gain_per_s2 = pid.velocity_i_gain_per_s2;
  t.active_velocity_i_leak_time_s = pid.velocity_i_leak_time_s;
  t.active_velocity_i_acceleration_limit_mps2 = pid.velocity_i_acceleration_limit_mps2;
  t.active_velocity_feedback_cutoff_hz = pid.velocity_feedback_cutoff_hz;
  t.active_outer_pitch_limit_deg = pid.outer_pitch_limit_deg;
  t.active_fixed_com_trim_deg = pid.fixed_com_trim_deg;
  t.planner_acceleration_limited = plan.acceleration_limited;
  t.planner_jerk_limited = plan.jerk_limited;
  const double pitch_setpoint_rad = v.pitchSetpoint();
  t.final_pitch_target_deg = pitch_setpoint_rad * 180.0 / M_PI;
  t.pitch_error_deg = (pitch_setpoint_rad - pitch_rad) * 180.0 / M_PI;
  t.pitch_sp_deg = t.final_pitch_target_deg;
  t.command_saturated = command.saturated;
  t.actuator_fault = actuator_fault;
  t.controller_fault_flags = controller_fault_flags;
  t.controller_saturation_flags = command.flags;
  t.pitch_feedback_sps = command.feedback.pitch_sps;
  t.pitch_rate_feedback_sps = command.feedback.rate_sps;
  t.pitch_accel_feedback_sps = command.feedback.accel_sps;
  t.drive_feedforward_sps = command.drive_sps;
  t.balance_correction_sps = command.feedback.sum();
  t.common_unclamped_sps = command.requested_sps;
  t.balance_unclamped_sps = t.balance_correction_sps;
  t.active_pitch_gain_sps_per_rad = pid.pitch_gain;
  t.active_pitch_rate_gain_sps_per_rad_s = rate_gain;
  t.active_pitch_accel_gain_sps_per_rad_s2 = pid.pitch_accel_gain;
  t.active_velocity_observer_cutoff_hz = Config::fc_velocity_hz;
  t.active_accel_lpf_hz = Config::imu_accel_lpf_hz;
  t.active_gyro_derivative_lpf_hz = Config::imu_gyro_derivative_lpf_hz;
  t.active_config_generation = ConfigPid::generation();
  t.pitch_target_unclamped_deg = v.target_rad * 180.0 / M_PI;
  if (v.limited) t.pitch_target_limit_reason |= PitchTargetLimitVelocityAuthority;
  if (v.pitchLimited()) t.pitch_target_limit_reason |= PitchTargetLimitTotalPitch;
  tel_cb(std::move(t));
}

void RateControllerCore::step(double dt_s, std::chrono::steady_clock::time_point now) {
  if (p_->pid_generation != ConfigPid::generation()) {
    applyPidConfig();
  }
  const double dt = std::clamp(dt_s, 1.0 / 2000.0, 0.05);
  if (!p_->initialized) {
    p_->initialized = true;
    p_->start_ts = now;
  }

  if (!p_->have_imu || (p_->momentum && (!std::isfinite(p_->latest_imu.angle_rad) ||
                                         !std::isfinite(p_->latest_imu.gyro_rad_s) ||
                                         !std::isfinite(p_->latest_imu.pitch_accel_rad_s2)))) {
    if (p_->momentum) p_->momentum.emplace();
    p_->resetOutputs();
    p_->controller_fault_flags = ControllerFaultNoImu;
    if (p_->motors_cb) p_->motors_cb(0.0, 0.0);
    p_->publish(now, 0.0, 0.0, 0.0, ConfigPid::values.pitch_rate_gain);
    return;
  }

  const double pitch_rad = p_->latest_imu.angle_rad;
  const double pitch_rate_rad_s = p_->latest_imu.gyro_rad_s;
  const double pitch_accel_rad_s2 = p_->latest_imu.pitch_accel_rad_s2;
  const JoyCmd joy = p_->latest_joy;
  const double forward_command =
      std::isfinite(joy.forward) ? normalized_forward_command(joy.forward) : 0.0;
  const auto& pid = ConfigPid::values;
  const double active_pitch_rate_gain =
      pid.pitch_rate_gain +
      chassis_rotation_field_feedforward_gain(pid.balance_max_sps, std::abs(pitch_rad),
                                              std::abs(pitch_rate_rad_s), forward_command != 0.0);
  const double imu_age_s = std::chrono::duration<double>(now - p_->latest_imu.t).count();
  const double balance_limit_sps = std::clamp(pid.balance_max_sps, 0.0, kMaxSps);
  const double fallover_limit_rad = Config::fallover_shutdown_deg * M_PI / 180.0;
  uint32_t fault_flags = ControllerFaultNone;
  if (imu_age_s > kMaxImuAgeS) fault_flags |= ControllerFaultStaleImu;
  if (imu_age_s < -kMaxImuFutureS) fault_flags |= ControllerFaultFutureImu;
  if (p_->actuator_fault) fault_flags |= ControllerFaultActuator;
  const double absolute_pitch_rad = std::abs(pitch_rad);
  if (p_->momentum) {
    const bool eligible = fault_flags == ControllerFaultNone &&
                          (p_->simulation_controller_enabled || forward_command == 0.0) &&
                          absolute_pitch_rad > fallover_limit_rad &&
                          balance_limit_sps >= MomentumRecovery::kSpeedSps;
    p_->momentum->update(now, pitch_rad, pitch_rate_rad_s, joy, p_->left_actual_steps,
                         p_->right_actual_steps, eligible);
  }
  // The inhibited fixture can observe neutral and stillness, never drive.
  const bool running_up = p_->simulation_controller_enabled && p_->momentum &&
                          p_->momentum->phase == MomentumRecovery::Phase::Runup;
  if (!p_->simulation_controller_enabled || running_up) {
    p_->balance_armed = false;
    p_->resetOutputs();
    p_->controller_fault_flags = ControllerFaultNone;
    const double target = running_up ? p_->momentum->target_sps : 0.0;
    p_->command.drive_sps = target;
    p_->command.requested_sps = target;
    p_->command.common_sps = target;
    p_->command.saturated = running_up && std::abs(target) >= 0.99 * balance_limit_sps;
    if (p_->motors_cb) p_->motors_cb(target, target);
    p_->publish(now, pitch_rad, pitch_rate_rad_s, running_up ? imu_age_s * 1000.0 : 0.0,
                active_pitch_rate_gain);
    return;
  }
  p_->balance_armed = p_->balanceAllowed(forward_command, fallover_limit_rad);
  if (!p_->balance_armed) fault_flags |= ControllerFaultFallover;
  if (fault_flags != ControllerFaultNone) {
    if (p_->momentum && p_->momentum->phase == MomentumRecovery::Phase::Catch) {
      p_->momentum.emplace();
    }
    p_->resetOutputs();
    p_->controller_fault_flags = fault_flags;
    if (p_->motors_cb) p_->motors_cb(0.0, 0.0);
    p_->publish(now, pitch_rad, pitch_rate_rad_s, imu_age_s * 1000.0, active_pitch_rate_gain);
    return;
  }

  p_->controller_fault_flags = ControllerFaultNone;
  const bool controller_was_saturated =
      p_->command.saturated || p_->command.flags != ControllerSaturationNone;
  p_->command.flags = ControllerSaturationNone;

  p_->outer_elapsed_s += dt;
  if (p_->outer_elapsed_s + 1e-12 >= kVelocityLoopPeriodS) {
    const double outer_dt = p_->outer_elapsed_s;
    p_->outer_elapsed_s = 0.0;
    std::optional<double> steps;
    if (p_->have_motor_feedback) {
      steps = 0.5 * (static_cast<double>(p_->left_actual_steps) +
                     static_cast<double>(p_->right_actual_steps));
    }
    const auto plan = p_->velocity_planner.update(
        forward_command * pid.drive_max_velocity_mps, outer_dt, pid.planner_max_acceleration_mps2,
        pid.planner_max_deceleration_mps2, pid.planner_max_jerk_mps3);
    p_->velocity.update(plan, steps, pitch_rad, outer_dt, p_->matched_reference_filter_enabled,
                        controller_was_saturated);
  }
  if (p_->velocity.pitchLimited()) {
    p_->command.flags |= ControllerSaturationPitch;
  }

  // Compose drive and balance before applying the common rail. Steering
  // receives only the remaining headroom on both wheels.
  auto& cmd = p_->command;
  cmd.drive_sps =
      p_->simulation_drive_feedforward_enabled
          ? p_->velocity_planner.state().reference_velocity_mps / Config::meters_per_step
          : 0.0;
  // Forward wheel motion counters forward lean, so positive pitch error,
  // rate and acceleration each command positive wheel SPS.
  cmd.feedback = {
      pid.pitch_gain * (pitch_rad - p_->velocity.pitchSetpoint()),
      active_pitch_rate_gain * pitch_rate_rad_s,
      pid.pitch_accel_gain * pitch_accel_rad_s2,
  };
  cmd.requested_sps = cmd.drive_sps + cmd.feedback.sum();
  cmd.common_sps = std::clamp(cmd.requested_sps, -balance_limit_sps, balance_limit_sps);
  const double raw_turn = std::clamp(joy.turn, -1.0, 1.0) * pid.turn_max_sps;
  const double headroom = std::max(0.0, balance_limit_sps - std::abs(cmd.common_sps));
  cmd.turn_sps = std::clamp(raw_turn, -headroom, headroom);
  if (cmd.common_sps != cmd.requested_sps) cmd.flags |= ControllerSaturationBalance;
  if (cmd.turn_sps != raw_turn) cmd.flags |= ControllerSaturationTurn;

  const double left_sps =
      std::clamp(cmd.common_sps + cmd.turn_sps, -balance_limit_sps, balance_limit_sps);
  const double right_sps =
      std::clamp(cmd.common_sps - cmd.turn_sps, -balance_limit_sps, balance_limit_sps);
  cmd.saturated = std::abs(left_sps) >= 0.99 * balance_limit_sps ||
                  std::abs(right_sps) >= 0.99 * balance_limit_sps;

  if (p_->motors_cb) p_->motors_cb(left_sps, right_sps);
  p_->publish(now, pitch_rad, pitch_rate_rad_s, imu_age_s * 1000.0, active_pitch_rate_gain);
}

void RateControllerCore::pushImu(const ImuSample& s) {
  p_->latest_imu = s;
  p_->have_imu = true;
}

void RateControllerCore::clearImu() {
  p_->latest_imu = ImuSample{};
  p_->have_imu = false;
}

void RateControllerCore::setJoystick(const JoyCmd& j) {
  p_->latest_joy = j;
}

void RateControllerCore::setTelemetrySink(std::function<void(const Telemetry&)> cb) {
  p_->tel_cb = std::move(cb);
}

void RateControllerCore::setMotorOutputs(std::function<void(double, double)> motors_cb) {
  p_->motors_cb = std::move(motors_cb);
}
