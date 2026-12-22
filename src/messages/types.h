#pragma once
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>

#include "balancer_msgs.h"
#include "config_pid_values.h"
#include "services/control/controller_state.h"

// ---- IMU sample (from ISM330DHCX conditioning) ----
// angle_rad: bounded gyro/gravity pitch (+ forward), gyro_rad_s: filtered pitch rate used by control.
struct ImuSample {
  double angle_rad = 0.0;
  double gyro_rad_s = 0.0;
  double pitch_accel_rad_s2 = 0.0;
  double yaw_rate_z = 0.0;
  std::chrono::steady_clock::time_point t{};
};

// ---- Joystick command (forward/turn normalized to [-1, 1]) ----
using JoyCmd = ipc::JoystickCommandPayload;

enum ControllerFaultFlag : uint32_t {
  ControllerFaultNone = 0,
  ControllerFaultNoImu = 1u << 0,
  ControllerFaultStaleImu = 1u << 1,
  ControllerFaultFutureImu = 1u << 2,
  ControllerFaultFallover = 1u << 3,
  ControllerFaultActuator = 1u << 4,
};

enum ControllerSaturationFlag : uint32_t {
  ControllerSaturationNone = 0,
  ControllerSaturationPitch = 1u << 0,
  ControllerSaturationBalance = 1u << 2,
  ControllerSaturationTurn = 1u << 3,
};

// Bitmask explaining why the total pitch target was limited. A velocity bit
// means the dedicated velocity contribution was limited before composition;
// the total bit means the final pitch safety envelope was also reached.
enum PitchTargetLimitReason : uint8_t {
  PitchTargetLimitNone = 0,
  PitchTargetLimitVelocityAuthority = 1u << 0,
  PitchTargetLimitTotalPitch = 1u << 1,
};

enum ActuatorSaturationFlag : uint32_t {
  ActuatorSaturationNone = 0,
  ActuatorSaturationLeftSlew = 1u << 0,
  ActuatorSaturationRightSlew = 1u << 1,
};

// ---- Telemetry (controller diagnostics, grouped by loop stage) ----
struct TelemetryTiming {
  double t_sec{};
  double age_ms{};
};

using TelemetryAttitude = ipc::AttitudeTelemetryPayload;

// Shared boundary projections so ControlService, SimulatorEngine, and
// SimulatorService never duplicate unit conversions or field copying.
inline ImuSample to_imu_sample(const ipc::ImuSamplePayload& p) {
  return {
      .angle_rad = p.pitch_rad,
      .gyro_rad_s = p.pitch_rate_rad_s,
      .pitch_accel_rad_s2 = p.pitch_accel_rad_s2,
      .yaw_rate_z = p.gyr[2],
      .t = std::chrono::steady_clock::time_point(std::chrono::microseconds(p.timestamp_us)),
  };
}

inline ipc::ImuTelemetryPayload make_imu_telemetry(const ipc::ImuSamplePayload& p) {
  return {
      .raw_acc_pitch_deg = units::rad_to_deg(std::atan2(-p.acc[0], -p.acc[2])),
      .fused_pitch_deg = p.estimate_valid ? units::rad_to_deg(p.pitch_rad) : 0.0,
      .gyro_pitch_rate_dps = units::rad_to_deg(p.gyr[1]),
      .filtered_pitch_rate_dps = p.estimate_valid ? units::rad_to_deg(p.pitch_rate_rad_s) : 0.0,
  };
}

inline void apply_motor_targets(ipc::MotorTelemetryPayload& out, double left_sps,
                                double right_sps, bool have_feedback) {
  out.left_target_sps = left_sps;
  out.right_target_sps = right_sps;
  if (!have_feedback) {
    out.left_slewed_sps = left_sps;
    out.right_slewed_sps = right_sps;
  }
}

inline void apply_motor_feedback(ipc::MotorTelemetryPayload& out,
                                 const ipc::MotorFeedbackPayload& p) {
  out.left_slewed_sps = p.left_slewed_sps;
  out.right_slewed_sps = p.right_slewed_sps;
  out.motor_update_dt_ms = p.update_dt_ms;
  out.motor_feedback_age_ms = p.feedback_age_ms;
  out.left_actual_steps = p.left_actual_steps;
  out.right_actual_steps = p.right_actual_steps;
  out.actuator_saturation_flags = p.actuator_saturation_flags;
}

struct TelemetryStatus {
  bool actuator_fault{};
  uint32_t fault_flags{};
};

using ConfigPidValues = ipc::ConfigPidValuesPayload;

struct Telemetry {
  TelemetryTiming timing{};
  TelemetryAttitude attitude{};
  VelocityReferenceState plan{};
  VelocityLoop outer{};
  MotorCommand command{};
  TelemetryStatus status{};
  ConfigPidValues active_pid{};
  uint64_t active_config_generation{};
};

enum class ConfigPidValidationCode : uint8_t {
  Accepted = 0,
  NonFinite = 1,
  Negative = 2,
  NonPositive = 3,
  OutOfRange = 4,
};

// ---- Controller Configuration ----
// Runtime-configurable controller values loaded from pid.conf. The process starts with a
// zero-initialized block; the application must load pid.conf before enabling control.
#define BALANCER_STRINGIFY_DETAIL(value) #value
#define BALANCER_STRINGIFY(value) BALANCER_STRINGIFY_DETAIL(value)
#define BALANCER_PID_CONFIG_VERSION 12

struct ConfigPid {
  inline static constexpr int config_version = BALANCER_PID_CONFIG_VERSION;
  inline static constexpr char config_version_marker[] =
      "BALANCER_PID_CONFIG_VERSION=" BALANCER_STRINGIFY(BALANCER_PID_CONFIG_VERSION);

  // One complete runtime snapshot avoids a second set of scalar storage and makes
  // configuration updates atomic at the configuration-block boundary.
  inline static ConfigPidValues values{};
  // Optional safety mode for passive IMU/telemetry measurements. This is intentionally
  // separate because it is not part of the numeric live-override payload.
  inline static bool controller_enabled{};

  static std::string resolve_path(const std::string& default_path) {
    if (const char* env = std::getenv("BALANCER_PID_CONF")) {
      if (*env != '\0') {
        return env;
      }
    }
    return default_path;
  }

  static ConfigPidValues numeric_values();
  static ConfigPidValidationCode validate_numeric(const ConfigPidValues& values);
  static void apply_numeric(const ConfigPidValues& values);
  static uint64_t generation();
  static void load(const std::string& path);
  static void save(const std::string& path);
};

#undef BALANCER_PID_CONFIG_VERSION
#undef BALANCER_STRINGIFY
#undef BALANCER_STRINGIFY_DETAIL
