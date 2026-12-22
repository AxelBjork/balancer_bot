#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "messages/balancer_msgs.h"
#include "simulator/plant/simulator_config.h"

enum class SimulatorDisturbanceKind : uint8_t {
  Step = 0,
  Ramp = 1,
  HoldBias = 2,
};

struct SimulatorDisturbance {
  SimulatorDisturbanceKind kind = SimulatorDisturbanceKind::Step;
  double start_s = 0.0;
  double duration_s = 0.0;
  double force_n = 0.0;
  double com_bias_rad = 0.0;
  double force_n_end = 0.0;
  double com_bias_rad_end = 0.0;
};

inline SimulatorDisturbance to_scenario_disturbance(const ipc::SimDisturbancePayload& wire) {
  SimulatorDisturbanceKind kind = SimulatorDisturbanceKind::Step;
  if (wire.kind == ipc::kSimDisturbanceRamp) kind = SimulatorDisturbanceKind::Ramp;
  if (wire.kind == ipc::kSimDisturbanceHoldBias) kind = SimulatorDisturbanceKind::HoldBias;
  return {
      .kind = kind,
      .start_s = wire.start_s,
      .duration_s = wire.duration_s,
      .force_n = wire.force_n,
      .com_bias_rad = wire.com_bias_rad,
      .force_n_end = wire.force_n_end,
      .com_bias_rad_end = wire.com_bias_rad_end,
  };
}

using SimulatorJoySegment = ipc::SimJoySegmentPayload;
using SimulatorBraceRestEvent = ipc::SimBraceRestEventPayload;

struct SimulatorInputs {
  std::vector<SimulatorDisturbance> disturbances;
  std::vector<SimulatorJoySegment> joy_segments;
  // Place the running plant on the brace without resetting the controller.
  std::vector<SimulatorBraceRestEvent> brace_rest_events;
};

struct SimulatorGyroTone {
  double frequency_hz = 0.0;
  double amplitude_rad_s = 0.0;  // Peak, before quantization and filtering.
  double start_s = 0.0;
  double end_s = std::numeric_limits<double>::infinity();
  double phase_rad = 0.0;
  double fade_s = 0.0;  // Raised cosine at each edge of a burst.
};

struct SimulatorImuConfig {
  // Estimator seed is independent of the physical release angle.
  double initial_fused_pitch_deg = 0.0;
  uint32_t noise_seed = 0;
  double accel_noise_std_mps2 = 0.0;
  double gyro_noise_std_rad_s = 0.0;
  std::array<double, 3> accel_bias_mps2{};
  std::array<double, 3> gyro_bias_rad_s{};
  // Transport delay excludes the production estimator's own filter delay.
  double transport_delay_s = 0.0;
  double timestamp_jitter_us = 0.0;
  double sample_loss_rate = 0.0;
  // Offline pitch-axis sensitivity fixture.
  std::vector<SimulatorGyroTone> pitch_tones;
};

// Perturb only the feedback delivered to control. Physical STEP counts
// and the actuator's phase continue to follow the motor runner.
struct SimulatorFeedbackConfig {
  double bias_mps = 0.0;
  double bias_drift_mps_per_s = 0.0;
  double scale = 1.0;
  double latency_s = 0.0;
};

// Offline experiments only. These switches are absent from hardware PID files.
struct SimulatorControlOptions {
  bool endpoint_continuity_enabled = true;
  bool matched_reference_filter_enabled = true;
  bool drive_feedforward_enabled = true;
  bool momentum_recovery = false;
};

struct SimulatorScenario {
  std::string name;
  double duration_s = 5.0;
  SimulatorConfig plant{.profile = PhysicsProfile::Simplified,
                        .initial = {},
                        .com_angle_offset_rad = 0.0};
  SimulatorImuConfig imu;
  SimulatorFeedbackConfig feedback;
  SimulatorControlOptions control;
  SimulatorInputs inputs;
};
