#pragma once

#include <cstdint>
#include <optional>

#include "services/control/controller_state.h"
#include "services/control/velocity_reference_planner.h"

namespace rate_controller_internal {

struct StepFeedback {
  int64_t left_steps{0};
  int64_t right_steps{0};
  bool valid{false};
  bool actuator_fault{false};

  std::optional<double> averageSteps() const {
    if (!valid) return std::nullopt;
    return 0.5 * (static_cast<double>(left_steps) + static_cast<double>(right_steps));
  }
};

struct OuterLoopState {
  bool matched_reference_filter_enabled{true};
  bool drive_feedforward_enabled{true};
  VelocityReferencePlanner planner{};
  VelocityLoop loop{};
  double elapsed_s{};

  void reset();
  void resetForConfigReload();
  void step(double dt_s, double normalized_forward, double pitch_rad,
            const StepFeedback& feedback, bool controller_was_saturated);
  double driveSps() const;
};

}  // namespace rate_controller_internal
