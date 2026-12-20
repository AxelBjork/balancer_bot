#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "simulator/simulator_config.h"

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

struct SimulatorJoySegment {
  double start_s = 0.0;
  double duration_s = 0.0;
  double forward = 0.0;
  double turn = 0.0;
  double forward_end = 0.0;
  double turn_end = 0.0;
};

struct SimulatorBraceRestEvent {
  double start_s = 0.0;
  double pitch_deg = 67.0;
};

struct SimulatorInputs {
  std::vector<SimulatorDisturbance> disturbances;
  std::vector<SimulatorJoySegment> joy_segments;
  // Place the running plant on the brace without resetting the controller.
  std::vector<SimulatorBraceRestEvent> brace_rest_events;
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
  double gyro_pitch_disturbance_frequency_hz = 0.0;
  double gyro_pitch_disturbance_amplitude_rad_s = 0.0;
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
