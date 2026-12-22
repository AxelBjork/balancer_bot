#include "rate_controller_core.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "services/control/balance_gate.h"
#include "services/control/velocity_loop.h"
#include "services/main/config.h"

namespace {

using rate_controller_internal::BalanceGate;
using rate_controller_internal::OuterLoopState;
using rate_controller_internal::StepFeedback;

constexpr double kChassisRotationFeedforwardMinFieldCapSps = 32000.0;
constexpr double kPitchRateKinematicFeedforwardFraction = 0.88;
constexpr double kRateCorrectionBlendStartPitchRad = units::deg_to_rad(7.0);
constexpr double kRateCorrectionFullPitchRad = units::deg_to_rad(11.0);
constexpr double kStepsPerRad = Config::steps_per_rev / (2.0 * units::kPi);

double normalized_forward_command(double command) {
  const double magnitude = std::abs(command);
  if (magnitude <= Config::deadzone) return 0.0;
  const double normalized =
      std::clamp((magnitude - Config::deadzone) / (1.0 - Config::deadzone), 0.0, 1.0);
  return std::copysign(normalized, command);
}

double chassis_rotation_field_feedforward_gain(double field_cap_sps, double absolute_pitch_rad,
                                               bool recovery_envelope_requested) {
  // The stepper field is expressed in the rotating chassis frame. During a
  // high-pitch recovery maneuver, feed its known chassis-rotation component
  // forward so the catch stays within traction limits. Activate purely on
  // displacement from the calibrated equilibrium (7-11 deg). The fallover
  // and brace gates still use the physical chassis angle.
  if (!recovery_envelope_requested || field_cap_sps < kChassisRotationFeedforwardMinFieldCapSps) {
    return 0.0;
  }
  const double pitch_blend =
      std::clamp((absolute_pitch_rad - kRateCorrectionBlendStartPitchRad) /
                     (kRateCorrectionFullPitchRad - kRateCorrectionBlendStartPitchRad),
                 0.0, 1.0);
  return -pitch_blend * kPitchRateKinematicFeedforwardFraction * kStepsPerRad;
}

// Pure snapshot of raw sensor, command, and limit inputs for this tick.
struct ControlInput {
  ImuSample imu{};
  JoyCmd joy{};
  double normalized_forward{};
  double trim_rad{};
  double age_s{};
  double balance_limit_sps{};
};

ControlInput readInput(std::chrono::steady_clock::time_point now, const ImuSample& imu,
                       JoyCmd joy, const ConfigPidValues& pid) {
  const double forward = std::isfinite(joy.forward) ? normalized_forward_command(joy.forward) : 0.0;
  return {
      .imu = imu,
      .joy = joy,
      .normalized_forward = forward,
      .trim_rad = units::deg_to_rad(pid.fixed_com_trim_deg),
      .age_s = std::chrono::duration<double>(now - imu.t).count(),
      .balance_limit_sps = std::clamp(pid.balance_max_sps, 0.0, kMaxSps),
  };
}

double effective_rate_gain(const ControlInput& input, const ConfigPidValues& pid) {
  const double lean = rate_controller_detail::wrap_angle_delta(input.imu.angle_rad - input.trim_rad);
  return pid.pitch_rate_gain +
         chassis_rotation_field_feedforward_gain(pid.balance_max_sps, std::abs(lean),
                                                input.normalized_forward != 0.0);
}

void applyFixedTrim(VelocityLoop& loop, const ControlInput& input, double dt_s) {
  const double trim = input.trim_rad;
  // On arming, accept the part of the configured lean already present.
  // Never absorb a tilt outside the interval from upright to equilibrium.
  if (!loop.applied_trim_rad) {
    loop.applied_trim_rad = std::clamp(input.imu.angle_rad, std::min(0.0, trim),
                                      std::max(0.0, trim));
  }
  // Fused pitch starts at zero on a cold IMU. Bring in the remaining trim
  // no faster than the maximum gravity correction. This also bounds live
  // trim changes without rate-limiting motion or balance feedback.
  constexpr double max_rate = 2.0 * units::kPi * Config::imu_attitude_correction_hz *
                              Config::imu_gravity_innovation_limit_rad;
  const double step = max_rate * dt_s;
  const double previous = *loop.applied_trim_rad;
  loop.applied_trim_rad = std::clamp(trim, previous - step, previous + step);
}

struct WheelOutputs {
  double left_sps{};
  double right_sps{};
};

WheelOutputs composeWheelCommand(MotorCommand& command, const ControlInput& input,
                                 const OuterLoopState& outer, double rate_gain) {
  const auto& pid = ConfigPid::values;
  const auto& imu = input.imu;
  const double balance_limit_sps = input.balance_limit_sps;
  command.flags = outer.loop.pitchLimited() ? ControllerSaturationPitch : ControllerSaturationNone;
  // Compose drive and balance before applying the common rail. Steering
  // receives only the remaining headroom on both wheels.
  command.drive_sps = outer.driveSps();
  // Forward wheel motion counters forward lean, so positive pitch error,
  // rate and acceleration each command positive wheel SPS.
  command.feedback = {
      pid.pitch_gain * (imu.angle_rad - outer.loop.pitchSetpoint()),
      rate_gain * imu.gyro_rad_s,
      pid.pitch_accel_gain * imu.pitch_accel_rad_s2,
  };
  command.requested_sps = command.drive_sps + command.feedback.sum();
  command.common_sps = std::clamp(command.requested_sps, -balance_limit_sps, balance_limit_sps);
  const double raw_turn = std::clamp(input.joy.turn, -1.0, 1.0) * pid.turn_max_sps;
  const double headroom = std::max(0.0, balance_limit_sps - std::abs(command.common_sps));
  command.turn_sps = std::clamp(raw_turn, -headroom, headroom);
  if (command.common_sps != command.requested_sps) command.flags |= ControllerSaturationBalance;
  if (command.turn_sps != raw_turn) command.flags |= ControllerSaturationTurn;

  const double left_sps =
      std::clamp(command.common_sps + command.turn_sps, -balance_limit_sps, balance_limit_sps);
  const double right_sps =
      std::clamp(command.common_sps - command.turn_sps, -balance_limit_sps, balance_limit_sps);
  command.saturated = std::abs(left_sps) >= 0.99 * balance_limit_sps ||
                      std::abs(right_sps) >= 0.99 * balance_limit_sps;
  return {left_sps, right_sps};
}

TelemetryTiming makeTimingTelemetry(std::chrono::steady_clock::time_point now,
                                    std::chrono::steady_clock::time_point start_ts,
                                    double age_ms) {
  return {
      .t_sec = std::chrono::duration<double>(now - start_ts).count(),
      .age_ms = age_ms,
  };
}

TelemetryAttitude makeAttitudeTelemetry(double pitch_rad, double pitch_rate_rad_s,
                                        const VelocityLoop& v) {
  const double pitch_setpoint_rad = v.pitchSetpoint();
  uint8_t limit_reason = PitchTargetLimitNone;
  if (v.limited) limit_reason |= PitchTargetLimitVelocityAuthority;
  if (v.pitchLimited()) limit_reason |= PitchTargetLimitTotalPitch;
  return {
      .pitch_deg = units::rad_to_deg(pitch_rad),
      .pitch_rate_dps = units::rad_to_deg(pitch_rate_rad_s),
      .drive_pitch_target_deg = units::rad_to_deg(v.pitch_rad),
      .final_pitch_target_deg = units::rad_to_deg(pitch_setpoint_rad),
      .pitch_target_unclamped_deg = units::rad_to_deg(v.pitchTargetRad()),
      .pitch_error_deg = units::rad_to_deg(pitch_setpoint_rad - pitch_rad),
      .pitch_target_limit_reason = limit_reason,
  };
}

}  // namespace

struct RateControllerCore::Impl {
  std::function<void(double, double)> motors_cb;
  std::function<void(const Telemetry&)> tel_cb;

  ImuSample latest_imu{};
  JoyCmd latest_joy{0.0, 0.0};
  bool have_imu{false};
  bool initialized{false};
  BalanceGate balance;

  std::chrono::steady_clock::time_point start_ts{};
  uint64_t pid_generation{0};

  StepFeedback feedback;
  OuterLoopState outer;
  MotorCommand command;
  uint32_t controller_fault_flags{ControllerFaultNone};

  void resetOutputs() {
    outer.reset();
    command = {};
  }

  void publish(std::chrono::steady_clock::time_point now, const ControlInput& input,
               double rate_gain, WheelOutputs wheels) const;
};

RateControllerCore::RateControllerCore() : p_(new Impl) {
  applyPidConfig();
}

void RateControllerCore::applyPidConfig() {
  p_->balance.resetMomentum();
  // A configuration reload changes the outer-loop state-space. Start the
  // reference and integral states from zero so a stale command or integral
  // cannot become a reload-induced acceleration kick.
  p_->outer.resetForConfigReload();
  p_->pid_generation = ConfigPid::generation();
}

RateControllerCore::~RateControllerCore() {
  stop();
  delete p_;
}

void RateControllerCore::setSimulationOuterLoopOptions(bool endpoint_continuity_enabled,
                                                       bool matched_reference_filter_enabled) {
  p_->outer.planner.setEndpointContinuityEnabled(endpoint_continuity_enabled);
  p_->outer.matched_reference_filter_enabled = matched_reference_filter_enabled;
  p_->outer.loop.resetReference();
}

void RateControllerCore::setSimulationDriveFeedforwardEnabled(bool enabled) {
  p_->outer.drive_feedforward_enabled = enabled;
}

void RateControllerCore::setSimulationControllerEnabled(bool enabled) {
  p_->balance.enabled = enabled;
  if (!enabled) {
    p_->balance.armed = false;
    p_->balance.resetMomentum();
  }
}

void RateControllerCore::enableMomentumRecoveryForSimulation() {
  p_->balance.momentum.emplace();
}

void RateControllerCore::start() {
}
void RateControllerCore::stop() {
}

void RateControllerCore::setMotorFeedback(int64_t left_actual_steps, int64_t right_actual_steps,
                                          bool actuator_fault) {
  p_->feedback = {left_actual_steps, right_actual_steps, true, actuator_fault};
  if (p_->balance.momentum) p_->balance.momentum->fresh_feedback = true;
}

void RateControllerCore::Impl::publish(std::chrono::steady_clock::time_point now,
                                       const ControlInput& input, double rate_gain,
                                       WheelOutputs wheels) const {
  if (motors_cb) motors_cb(wheels.left_sps, wheels.right_sps);
  if (!tel_cb) return;
  ConfigPidValues active_pid = ConfigPid::values;
  // Telemetry records the effective pitch-rate gain including feedforward.
  active_pid.pitch_rate_gain = rate_gain;
  Telemetry t{
      .timing = makeTimingTelemetry(now, start_ts, balance.enabled ? input.age_s * 1000.0 : 0.0),
      .attitude = makeAttitudeTelemetry(input.imu.angle_rad, input.imu.gyro_rad_s, outer.loop),
      .plan = outer.planner.state(),
      .outer = outer.loop,
      .command = command,
      .status = {feedback.actuator_fault, controller_fault_flags},
      .active_pid = active_pid,
      .active_config_generation = ConfigPid::generation(),
  };
  tel_cb(t);
}

void RateControllerCore::step(double dt_s, std::chrono::steady_clock::time_point now) {
  // 1. Config reload and bounded tick period.
  if (p_->pid_generation != ConfigPid::generation()) {
    applyPidConfig();
  }
  const double dt = std::clamp(dt_s, 1.0 / 2000.0, 0.05);
  if (!p_->initialized) {
    p_->initialized = true;
    p_->start_ts = now;
  }

  // 2. Reject missing or non-finite IMU before touching controller state.
  if (!p_->have_imu || !p_->balance.acceptsImu(p_->latest_imu)) {
    p_->balance.resetMomentum();
    p_->resetOutputs();
    p_->controller_fault_flags = ControllerFaultNoImu;
    p_->publish(now, {}, ConfigPid::values.pitch_rate_gain, {});
    return;
  }

  // 3. Read inputs, compute effective rate gain, and evaluate safety/arming gate.
  const auto input = readInput(now, p_->latest_imu, p_->latest_joy, ConfigPid::values);
  const double rate_gain = effective_rate_gain(input, ConfigPid::values);
  p_->controller_fault_flags = p_->balance.update(now, input.imu, input.joy,
                                                  input.normalized_forward, input.age_s,
                                                  input.balance_limit_sps, p_->feedback);

  // 4. Select exactly one output mode: faulted, disarmed (optional brace run-up), or balancing.
  WheelOutputs wheels{};
  if (p_->controller_fault_flags != ControllerFaultNone) {
    p_->resetOutputs();
  } else if (!p_->balance.armed) {
    p_->resetOutputs();
    if (const auto target = p_->balance.runupTarget()) {
      p_->command.setRunupTarget(*target, input.balance_limit_sps);
      wheels = {*target, *target};
    }
  } else {
    // Decimated 100 Hz outer loop (accumulates dt internally); uses previous
    // tick's saturation state for anti-windup before recomposing wheel targets.
    p_->outer.step(dt, input.normalized_forward, input.imu.angle_rad, p_->feedback,
                   p_->command.wasSaturated());
    applyFixedTrim(p_->outer.loop, input, dt);
    wheels = composeWheelCommand(p_->command, input, p_->outer, rate_gain);
  }

  // 5. Emit motor outputs before telemetry so subscribers observe consistent state.
  p_->publish(now, input, rate_gain, wheels);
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
