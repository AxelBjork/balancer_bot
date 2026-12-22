#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "messages/types.h"
#include "services/control/velocity_loop.h"

namespace rate_controller_internal {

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
              bool valid);
};

struct BalanceGate {
  bool enabled{true};
  bool armed{false};
  std::optional<MomentumRecovery> momentum;

  void resetMomentum();
  bool acceptsImu(const ImuSample& imu) const;
  std::optional<double> runupTarget() const;
  uint32_t update(std::chrono::steady_clock::time_point now, const ImuSample& imu, JoyCmd joy,
                  double normalized_forward, double age_s, double balance_limit_sps,
                  const StepFeedback& feedback);
  bool balanceAllowed(const ImuSample& imu, double forward) const;
};

}  // namespace rate_controller_internal
