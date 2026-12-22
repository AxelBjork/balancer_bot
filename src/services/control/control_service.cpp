#include "services/control/control_service.h"

#include <chrono>
#include <unistd.h>

namespace {

uint32_t make_run_id() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  const auto ticks = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
  const auto pid = static_cast<uint32_t>(::getpid());
  const uint32_t value = static_cast<uint32_t>(ticks) ^ static_cast<uint32_t>(ticks >> 32) ^ pid;
  return value == 0 ? 1u : value;
}

}  // namespace

namespace sil {

ControlService::ControlService(ipc::MessageBus& bus) : bus_(bus), run_id_(make_run_id()) {
  core_.setMotorOutputs([this](double left, double right) {
    apply_motor_targets(motor_telemetry_, left, right, have_motor_feedback_);
    bus_.publish<MsgId::MotorTargets>(ipc::MotorTargetsPayload{left, right});
  });

  // Compose subsystem snapshots without mirroring individual wire fields here.
  core_.setTelemetrySink([this](const Telemetry& telemetry) {
    if (simulation_telemetry_sink_) simulation_telemetry_sink_(telemetry);
    const ipc::SystemTelemetryPayload payload{
        .run_id = run_id_,
        .controller_fault_flags = telemetry.status.fault_flags,
        .controller_saturation_flags = telemetry.command.flags,
        .imu_timestamp_us = 0,
        .packet_seq = ++packet_seq_,
        .loop_seq = loop_seq_,
        .sender_monotonic_ns = current_tick_timestamp_us_ * 1000ULL,
        .active_config_generation = telemetry.active_config_generation,
        .t_sec = telemetry.timing.t_sec,
        .age_ms = telemetry.timing.age_ms,
        .u_sps = telemetry.command.common_sps,
        .turn_sps = telemetry.command.turn_sps,
        .command_saturated = telemetry.command.saturated,
        .actuator_fault = telemetry.status.actuator_fault,
        .imu = imu_telemetry_,
        .motors = motor_telemetry_,
        .attitude = telemetry.attitude,
        .observer = telemetry.outer.observer.toTelemetry(),
        .balance = telemetry.command.feedback.toTelemetry(),
        .motion = telemetry.outer.toMotionTelemetry(telemetry.plan),
        .active_pid = telemetry.active_pid,
    };
    bus_.publish<MsgId::SystemTelemetry>(payload);
  });
}

}  // namespace sil
