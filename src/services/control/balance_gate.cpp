#include "services/control/balance_gate.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "services/main/config.h"

namespace {

constexpr double kMaxImuAgeS = 0.030;
constexpr double kMaxImuFutureS = 0.002;
constexpr double kFalloverLimitRad = units::deg_to_rad(Config::fallover_shutdown_deg);
constexpr double kFalloverRearmPitchRad = units::deg_to_rad(10.0);
constexpr double kFalloverRearmRateRadS = units::deg_to_rad(30.0);
constexpr double kFallenRecoveryStartMinPitchRad = units::deg_to_rad(60.0);
constexpr double kFallenRecoveryStartMaxPitchRad = units::deg_to_rad(70.0);
constexpr double kFallenRecoveryOutwardRateToleranceRadS = units::deg_to_rad(5.0);
constexpr double kVelocityLoopPeriodS = 1.0 / 100.0;

// Returns true once neutral stillness dwell completes and run-up begins.
bool advanceWaiting(rate_controller_internal::MomentumRecovery& state,
                    std::chrono::steady_clock::time_point now, double pitch, bool settled,
                    JoyCmd joy, int64_t left, int64_t right) {
  using namespace std::chrono_literals;
  if (!settled || left != state.left_steps || right != state.right_steps ||
      state.direction * pitch < 0 || now - state.sample > 20ms || now < state.sample) {
    state.neutral_since.reset();
  }
  state.sample = now;
  state.direction = std::copysign(1.0, pitch);
  state.left_steps = left;
  state.right_steps = right;
  if (std::abs(joy.forward) <= Config::deadzone) {
    if (settled && !state.neutral_since) state.neutral_since = now;
    return false;
  }
  if (!state.neutral_since || now - *state.neutral_since < 250ms) {
    state.neutral_since.reset();
    return false;
  }
  state.start = now;
  state.phase = rate_controller_internal::MomentumRecovery::Phase::Runup;
  return true;
}

void advanceRunup(rate_controller_internal::MomentumRecovery& state,
                  std::chrono::steady_clock::time_point now, int64_t left, int64_t right) {
  using Recovery = rate_controller_internal::MomentumRecovery;
  const double elapsed = std::chrono::duration<double>(now - state.start).count();
  state.target_sps = -state.direction * std::min(Recovery::kSpeedSps, Recovery::kRampSpsPerS * elapsed);
  const double interval = std::chrono::duration<double>(now - state.sample).count();
  if (interval < kVelocityLoopPeriodS) return;

  // Check each completed-step counter at the observer cadence. Allow for
  // pulse scheduling lag and integer quantization. This cannot detect slip.
  const auto tracking = [&](int64_t current, int64_t previous) {
    const double speed =
        (static_cast<double>(current) - static_cast<double>(previous)) / interval;
    return std::abs(speed - state.target_sps) <=
           2 * Recovery::kRampSpsPerS * interval + 1 / interval;
  };
  if (interval > 2 * kVelocityLoopPeriodS || !tracking(left, state.left_steps) ||
      !tracking(right, state.right_steps)) {
    state = {};
    return;
  }
  // Reverse after one full speed sample. Do not coast on the brace.
  if (std::chrono::duration<double>(state.sample - state.start).count() >=
      Recovery::kSpeedSps / Recovery::kRampSpsPerS) {
    state.phase = Recovery::Phase::Catch;
  }
  state.sample = now;
  state.left_steps = left;
  state.right_steps = right;
}

}  // namespace

namespace rate_controller_internal {

void MomentumRecovery::update(Time now, double pitch, double rate, JoyCmd joy, int64_t left,
                              int64_t right, bool valid) {
  using namespace std::chrono_literals;
  const bool settled = std::abs(pitch) >= kFallenRecoveryStartMinPitchRad &&
                       std::abs(rate) <= kFalloverRearmRateRadS;
  if (!valid || !std::exchange(fresh_feedback, false) ||
      std::abs(pitch) > kFallenRecoveryStartMaxPitchRad ||
      !(std::abs(joy.forward) <= 1.0 && std::abs(joy.turn) <= Config::deadzone)) {
    *this = {};
    return;
  }

  if (phase == Phase::Waiting && !advanceWaiting(*this, now, pitch, settled, joy, left, right)) {
    return;
  }
  if (direction * joy.forward <= Config::deadzone || direction * pitch <= 0 || now < sample ||
      now - start >= 1s || (phase == Phase::Runup && !settled)) {
    *this = {};
    return;
  }
  if (phase == Phase::Runup) advanceRunup(*this, now, left, right);
}

void BalanceGate::resetMomentum() {
  if (momentum) momentum.emplace();
}

bool BalanceGate::acceptsImu(const ImuSample& imu) const {
  // The simulation-only momentum fixture also rejects non-finite samples.
  return !momentum || (std::isfinite(imu.angle_rad) && std::isfinite(imu.gyro_rad_s) &&
                       std::isfinite(imu.pitch_accel_rad_s2));
}

std::optional<double> BalanceGate::runupTarget() const {
  if (!enabled || !momentum || momentum->phase != MomentumRecovery::Phase::Runup) {
    return std::nullopt;
  }
  return momentum->target_sps;
}

uint32_t BalanceGate::update(std::chrono::steady_clock::time_point now, const ImuSample& imu,
                             JoyCmd joy, double normalized_forward, double age_s,
                             double balance_limit_sps, const StepFeedback& feedback) {
  uint32_t faults = ControllerFaultNone;
  if (age_s > kMaxImuAgeS) faults |= ControllerFaultStaleImu;
  if (age_s < -kMaxImuFutureS) faults |= ControllerFaultFutureImu;
  if (feedback.actuator_fault) faults |= ControllerFaultActuator;

  if (momentum) {
    // The inhibited fixture can observe neutral and stillness, never drive.
    const bool eligible = faults == ControllerFaultNone &&
                          (enabled || normalized_forward == 0.0) &&
                          std::abs(imu.angle_rad) > kFalloverLimitRad &&
                          balance_limit_sps >= MomentumRecovery::kSpeedSps;
    momentum->update(now, imu.angle_rad, imu.gyro_rad_s, joy, feedback.left_steps,
                     feedback.right_steps, eligible);
  }
  // Inhibited simulation fixtures and active brace run-up stay disarmed and
  // suppress fault reporting after feeding fault eligibility to momentum above.
  if (!enabled || runupTarget()) {
    armed = false;
    return ControllerFaultNone;
  }

  armed = balanceAllowed(imu, normalized_forward);
  if (!armed) faults |= ControllerFaultFallover;
  if (faults != ControllerFaultNone && momentum &&
      momentum->phase == MomentumRecovery::Phase::Catch) {
    resetMomentum();
  }
  return faults;
}

bool BalanceGate::balanceAllowed(const ImuSample& imu, double forward) const {
  const double pitch = imu.angle_rad;
  const double rate = imu.gyro_rad_s;
  const double angle = std::abs(pitch);
  const bool slow = std::abs(rate) <= kFalloverRearmRateRadS;
  if (angle > kFalloverLimitRad) {
    // Only a live command into the lean may start or continue a catch.
    if ((momentum && momentum->phase != MomentumRecovery::Phase::Catch) ||
        !(forward * pitch > 0.0) || angle > kFallenRecoveryStartMaxPitchRad) {
      return false;
    }
    const bool start = angle >= kFallenRecoveryStartMinPitchRad && slow;
    const bool continuing =
        armed && pitch * rate <= angle * kFallenRecoveryOutwardRateToleranceRadS;
    return start || continuing;
  }
  return armed || (angle <= kFalloverRearmPitchRad && slow);
}

}  // namespace rate_controller_internal
