#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <random>
#include <stdexcept>
#include <utility>

#include <lib/mathlib/math/filter/LowPassFilter2p.hpp>

#include "messages/balancer_msgs.h"
#include "publisher.h"
#include "services/control/control_service.h"
#include "services/imu/imu_service.h"
#include "services/main/config.h"
#include "services/motor/motor_service.h"
#include "services/time/time_service.h"
#include "simulator/runtime/simulator_scheduler.h"
#include "simulator/evaluation/simulator_runner.h"
#include "simulator/runtime/simulator_timeline.h"

namespace {

constexpr double kControlDtS = 1.0 / Config::control_hz;
constexpr double kImuPeriodUs = 1e6 / Config::sampling_hz;
constexpr double kAccelQuantum = 0.000598205;
// Match ISM330 +/-500 deg/s nominal scale (exact st_lsm6dsx entry).
constexpr double kGyroQuantum = 0.000305432;

struct DisturbanceValue {
  double force_n{0.0};
  double com_bias_rad{0.0};
};

DisturbanceValue disturbanceAt(const SimulatorInputs& inputs, double time_s) {
  DisturbanceValue total{};
  for (const auto& disturbance : inputs.disturbances) {
    if (time_s < disturbance.start_s) continue;
    const double end_s = disturbance.start_s + disturbance.duration_s;
    switch (disturbance.kind) {
      case SimulatorDisturbanceKind::Step:
        if (disturbance.duration_s > 0.0 && time_s < end_s) {
          total.force_n += disturbance.force_n;
          total.com_bias_rad += disturbance.com_bias_rad;
        }
        break;
      case SimulatorDisturbanceKind::Ramp:
        if (disturbance.duration_s > 0.0 && time_s < end_s) {
          const double progress =
              std::clamp((time_s - disturbance.start_s) / disturbance.duration_s, 0.0, 1.0);
          total.force_n +=
              disturbance.force_n + (disturbance.force_n_end - disturbance.force_n) * progress;
          total.com_bias_rad +=
              disturbance.com_bias_rad +
              (disturbance.com_bias_rad_end - disturbance.com_bias_rad) * progress;
        }
        break;
      case SimulatorDisturbanceKind::HoldBias:
        if (disturbance.duration_s <= 0.0 || time_s < end_s) {
          total.force_n += disturbance.force_n;
          total.com_bias_rad += disturbance.com_bias_rad;
        }
        break;
    }
  }
  return total;
}

ipc::JoystickCommandPayload joystickAt(const SimulatorInputs& inputs, double time_s) {
  ipc::JoystickCommandPayload command{};
  for (const auto& segment : inputs.joy_segments) {
    if (time_s < segment.start_s) continue;
    const bool active = segment.duration_s <= 0.0 || time_s < segment.start_s + segment.duration_s;
    if (!active) continue;
    double progress = 0.0;
    if (segment.duration_s > 0.0) {
      progress = std::clamp((time_s - segment.start_s) / segment.duration_s, 0.0, 1.0);
    }
    command.forward =
        std::clamp(segment.forward + (segment.forward_end - segment.forward) * progress, -1.0, 1.0);
    command.turn =
        std::clamp(segment.turn + (segment.turn_end - segment.turn) * progress, -1.0, 1.0);
  }
  return command;
}

double rawPitchDeg(const std::array<double, 3>& acc) {
  return units::rad_to_deg(std::atan2(-acc[0], -acc[2]));
}

class SimulationWaveBackend final : public WaveFrameBackend {
 public:
  int queueFrame(unsigned, unsigned, bool) override {
    return next_id_++;
  }
  void deleteFrame(int) override {
  }
  void stop() override {
  }

  uint64_t directionChangeDelayUs() const override {
    // Match MotorRunner's production GPIO DIR-settle interval in virtual
    // time.  Do not use a wall-clock sleep in the simulator.
    return 50;
  }

  void waitForDirectionChange() const override {
    // The 50 us direction setup interval is represented by the simulator's
    // virtual timestamp above. Never block wall-clock execution of a run.
  }

 private:
  int next_id_{1};
};

struct EngineObserver {
  using Subscribes =
      ipc::MsgList<MsgId::SystemTelemetry, MsgId::MotorFeedback, MsgId::MotorTargets>;

  template <MsgId Id>
  void on_message(const typename MessageTraits<Id>::Payload&) {
  }

  ipc::SystemTelemetryPayload telemetry{};
  ipc::MotorFeedbackPayload feedback{};
  ipc::MotorTargetsPayload targets{};
  bool have_telemetry{false};
  bool have_feedback{false};
};

template <>
void EngineObserver::on_message<MsgId::SystemTelemetry>(
    const ipc::SystemTelemetryPayload& payload) {
  telemetry = payload;
  have_telemetry = true;
}

template <>
void EngineObserver::on_message<MsgId::MotorFeedback>(const ipc::MotorFeedbackPayload& payload) {
  feedback = payload;
  have_feedback = true;
}

template <>
void EngineObserver::on_message<MsgId::MotorTargets>(const ipc::MotorTargetsPayload& payload) {
  targets = payload;
}

struct EngineServices {
  SimulationWaveBackend wave_backend;
  Stepper left;
  Stepper right;
  MotorRunner motors;
  sil::ImuService imu;
  sil::ControlService control;
  sil::MotorService motor;
  sil::TimeService time;
  EngineObserver observer;
  Telemetry simulation_telemetry{};
  bool have_simulation_telemetry{false};
  bool controller_enabled{false};

  EngineServices(ipc::MessageBus& bus, const SimulatorConfig& plant,
                 const SimulatorControlOptions& options)
      : left(1, Stepper::Pins{12, 19, 13}, false, false),
        right(1, Stepper::Pins{4, 18, 24}, false, false),
        motors(left, right, Config::control_hz, Config::motor_slew_sps_per_s, &wave_backend),
        imu(bus, false),
        control(bus),
        motor(bus, &motors),
        time(bus, kControlDtS) {
    control.setSimulationOuterLoopOptions(options.endpoint_continuity_enabled,
                                          options.matched_reference_filter_enabled);
    // DirectActuator is a frozen reference fixture.
    control.setSimulationDriveFeedforwardEnabled(
        options.drive_feedforward_enabled &&
        plant.profile != PhysicsProfile::DirectActuator);
    controller_enabled = !plant.brace.enabled && !plant.lock_pitch_for_test;
    control.setSimulationControllerEnabled(controller_enabled);
    if (options.momentum_recovery) control.enableMomentumRecoveryForSimulation();
    control.setSimulationTelemetrySink([this](const Telemetry& telemetry) {
      simulation_telemetry = telemetry;
      have_simulation_telemetry = true;
    });
  }
};

// Keep the physical STEP counters intact. Only explicit estimator experiments
// inject a rolling displacement into the controller-facing copy.
struct SimulatedStepFeedback {
  SimulatorFeedbackConfig config;
  std::deque<std::pair<double, double>> history;
  double residual_mps{};
  double residual_steps{};
  double emitted_sps{};
  double controller_sps{};
  std::optional<double> previous_emitted;
  double previous_controller{};

  SimulatedStepFeedback(const SimulatorFeedbackConfig& input, double initial_velocity)
      : config(input) {
    if (config.latency_s > 0.0) history.emplace_back(0.0, initial_velocity);
  }

  double delayedVelocity(double now, double velocity) {
    const double latency = config.latency_s;
    if (latency <= 0.0) return velocity;
    history.emplace_back(now, velocity);
    const double requested = now - latency;
    // Keep only the samples needed to bracket this and future queries.
    while (history.size() > 1 && history[1].first <= requested) history.pop_front();
    const auto [t, v] = history.front();
    if (requested <= t || history.size() == 1) return v;
    const auto [next_t, next_v] = history[1];
    return v + (requested - t) / (next_t - t) * (next_v - v);
  }

  void setResidual(double now, double velocity) {
    if (std::abs(config.bias_mps) <= 1e-12 &&
        std::abs(config.bias_drift_mps_per_s) <= 1e-12 &&
        std::abs(config.scale - 1.0) <= 1e-12 &&
        config.latency_s <= 1e-12) return;
    const double delayed = delayedVelocity(now, velocity);
    residual_mps = config.bias_mps +
                   config.bias_drift_mps_per_s * now +
                   config.scale * delayed - emitted_sps * Config::meters_per_step;
  }

  ipc::MotorFeedbackPayload update(ipc::MotorFeedbackPayload feedback) {
    const double dt_s = std::max(1e-6, feedback.update_dt_ms) / 1000.0;
    const auto commonSteps = [&]() {
      return 0.5 * (static_cast<double>(feedback.left_actual_steps) +
                    static_cast<double>(feedback.right_actual_steps));
    };
    const double emitted = commonSteps();
    residual_steps += residual_mps * dt_s / Config::meters_per_step;
    const auto offset = static_cast<int64_t>(std::llround(residual_steps));
    feedback.left_actual_steps += offset;
    feedback.right_actual_steps += offset;
    const double controller = commonSteps();
    if (previous_emitted) {
      emitted_sps = (emitted - *previous_emitted) / dt_s;
      controller_sps = (controller - previous_controller) / dt_s;
    }
    previous_emitted = emitted;
    previous_controller = controller;
    return feedback;
  }
};

struct EnginePipeline {
  ipc::MessageBus bus;
  // The hardware ISM330 applies gyro LPF1 before the samples reach the
  // estimator.  Keep that sensor-side stage in the SIL input path as well;
  // the estimator applies the same locked structural notches.
  // The ISM330 has one LPF state per gyro axis. Sharing one software filter
  // across x/y/z would make each zero/non-pitch axis overwrite the pitch
  // history three times per sample and corrupt the controller-facing rate.
  std::array<math::LowPassFilter2p<float>, 3> chip_gyro_lpf1;
  bool use_chip_gyro_lpf1{false};
  EngineServices services;
  std::optional<double> fixture_sps;
  SimulatedStepFeedback steps;

  EnginePipeline(const SimulatorScenario& scenario, double initial_velocity)
      : bus(this, &EnginePipeline::dispatch),
        use_chip_gyro_lpf1(scenario.plant.profile == PhysicsProfile::StepperPhaseElectrical),
        services(bus, scenario.plant, scenario.control),
        steps(scenario.feedback, initial_velocity) {
    for (auto& filter : chip_gyro_lpf1) {
      filter.set_cutoff_frequency(static_cast<float>(Config::sampling_hz),
                                  static_cast<float>(Config::imu_gyro_lpf1_bandwidth_hz));
    }
    if (std::abs(scenario.imu.initial_fused_pitch_deg) > 1e-12) {
      services.imu.setInitialPitchForSimulation(
          units::deg_to_rad(scenario.imu.initial_fused_pitch_deg));
    }
    // Seed the production observer at the physical zero-time wheel position.
    // Initial chassis velocity is then represented by the first subsequent
    // rolling displacement rather than being silently invisible to control.
    ipc::MotorFeedbackPayload initial_feedback{};
    services.control.on_message<MsgId::MotorFeedback>(initial_feedback);
  }

  void applyChipGyroFilter(ipc::ImuRawPayload& raw) {
    if (!use_chip_gyro_lpf1) return;
    for (std::size_t axis = 0; axis < raw.gyr.size(); ++axis) {
      raw.gyr[axis] = chip_gyro_lpf1[axis].apply(static_cast<float>(raw.gyr[axis]));
    }
  }

  static void dispatch(void* context, MsgId id, const void* payload) {
    auto* self = static_cast<EnginePipeline*>(context);
    if (id == MsgId::ImuRawData) {
      // The bus owns the published payload, so condition a copy before
      // delivering it to the same estimator used by the hardware service.
      // Timeline raw gyro fields intentionally remain the pre-chip-filter
      // simulator sensor values for diagnostics.
      auto raw = unpack_payload<MsgId::ImuRawData>(payload);
      self->applyChipGyroFilter(raw);
      ipc::dispatch_to_service(self->services.imu, id, &raw);
    } else {
      ipc::dispatch_to_service(self->services.imu, id, payload);
    }
    ipc::MotorTargetsPayload fixture{};
    if (id == MsgId::MotorTargets && self->fixture_sps) {
      // Replace the inert controller's zero target before scheduling STEP
      // events. Preserve the runner, feedback path and all actuator state.
      fixture.left_sps = fixture.right_sps = *self->fixture_sps;
      payload = &fixture;
    }
    if (id == MsgId::MotorTargets) {
      const auto targets = unpack_payload<MsgId::MotorTargets>(payload);
      self->services.motors.primeInitialDirectionsForSimulation(targets.left_sps,
                                                                targets.right_sps);
    }
    ipc::dispatch_to_service(self->services.motor, id, payload);

    if (id == MsgId::MotorFeedback) {
      const auto feedback = unpack_payload<MsgId::MotorFeedback>(payload);
      // The observer records the physical feedback. Only the controller-facing
      // copy is delivered after the plant/actuator has published it, so the
      // telemetry remains a ground truth.
      self->services.observer.on_message<MsgId::MotorFeedback>(feedback);
      self->services.control.on_message<MsgId::MotorFeedback>(self->steps.update(feedback));
      return;
    }

    ipc::dispatch_to_service(self->services.control, id, payload);
    ipc::dispatch_to_service(self->services.observer, id, payload);
  }
};

// Sampling and transport have their own clock and state. Keep the RNG sequence
// local to this sensor so scheduling and plant code never draw random samples.
struct SimulatedImu {
  struct DelayedImu {
    uint64_t release_us{0};
    ipc::ImuRawPayload payload{};
  };

  SimulatorImuConfig config;
  std::mt19937 rng;
  std::normal_distribution<double> accel_noise;
  std::normal_distribution<double> gyro_noise;
  std::uniform_real_distribution<double> jitter_unit{-1.0, 1.0};
  std::uniform_real_distribution<double> loss_unit{0.0, 1.0};
  std::deque<DelayedImu> delayed_imu;
  ipc::ImuRawPayload latest_raw{};
  double next_imu_time_us{kImuPeriodUs};
  uint64_t last_imu_timestamp_us{0};

  explicit SimulatedImu(const SimulatorImuConfig& input)
      : config(input),
        rng(config.noise_seed),
        accel_noise(0.0, config.accel_noise_std_mps2 > 0.0 ? config.accel_noise_std_mps2 : 1.0),
        gyro_noise(0.0, config.gyro_noise_std_rad_s > 0.0 ? config.gyro_noise_std_rad_s : 1.0) {}

  void publish(uint64_t now_us, ipc::MessageBus& bus) {
    while (!delayed_imu.empty() && delayed_imu.front().release_us <= now_us) {
      latest_raw = delayed_imu.front().payload;
      bus.publish<MsgId::ImuRawData>(latest_raw);
      delayed_imu.pop_front();
    }
  }

  void sample(uint64_t base_timestamp_us, const BalancerSimulator& simulator) {
    if (config.sample_loss_rate > 0.0 &&
        loss_unit(rng) < std::clamp(config.sample_loss_rate, 0.0, 1.0)) {
      return;
    }

    auto raw = simulator.make_raw_imu_payload(base_timestamp_us);
    const double time_s = static_cast<double>(base_timestamp_us) / 1e6;
    for (const auto& tone : config.pitch_tones) {
      if (time_s < tone.start_s || time_s >= tone.end_s) continue;
      const double elapsed = time_s - tone.start_s;
      const double edge = std::min(elapsed, tone.end_s - time_s);
      const double gain = edge < tone.fade_s
                              ? 0.5 * (1.0 - std::cos(units::kPi * edge / tone.fade_s))
                              : 1.0;
      raw.gyr[1] += gain * tone.amplitude_rad_s *
                    std::sin(2.0 * units::kPi * tone.frequency_hz * elapsed + tone.phase_rad);
    }
    for (size_t axis = 0; axis < 3; ++axis) {
      raw.acc[axis] += config.accel_bias_mps2[axis];
      raw.gyr[axis] += config.gyro_bias_rad_s[axis];
      if (config.accel_noise_std_mps2 > 0.0) raw.acc[axis] += accel_noise(rng);
      if (config.gyro_noise_std_rad_s > 0.0) raw.gyr[axis] += gyro_noise(rng);
      raw.acc[axis] = std::round(raw.acc[axis] / kAccelQuantum) * kAccelQuantum;
      raw.gyr[axis] = std::round(raw.gyr[axis] / kGyroQuantum) * kGyroQuantum;
    }

    const double jitter = jitter_unit(rng) * std::max(0.0, config.timestamp_jitter_us);
    const int64_t jittered =
        static_cast<int64_t>(base_timestamp_us) + static_cast<int64_t>(std::llround(jitter));
    raw.timestamp_us =
        std::max(last_imu_timestamp_us + 1, static_cast<uint64_t>(std::max<int64_t>(1, jittered)));
    last_imu_timestamp_us = raw.timestamp_us;
    const uint64_t lag_us =
        static_cast<uint64_t>(std::llround(std::max(0.0, config.transport_delay_s) * 1e6));
    delayed_imu.push_back(DelayedImu{base_timestamp_us + lag_us, raw});
  }
};

}  // namespace

struct SimulatorEngine::Impl {
  SimulatorInputs inputs;
  BalancerSimulator simulator;
  EnginePipeline pipeline;
  SimulatedImu imu;
  SimulatorTimeScheduler scheduler{static_cast<uint64_t>(std::llround(kControlDtS * 1e6))};
  std::vector<ScheduledStepEvent> scheduled_step_events;
  std::vector<SimulatorEvent> events_at_time;
  std::optional<ipc::JoystickCommandPayload> external_joystick;

  explicit Impl(const SimulatorScenario& input)
      : inputs(input.inputs),
        simulator(input.plant),
        pipeline(input, simulator.state().velocity),
        imu(input.imu) {
    // Publish the ordinary time-zero sensor sample before integrating the
    // plant, matching the hardware filter's first-sample initialization.
    imu.latest_raw = simulator.make_raw_imu_payload(0);
    pipeline.bus.publish<MsgId::ImuRawData>(imu.latest_raw);
  }

  void setDisturbance(double time_s) {
    const auto disturbance = disturbanceAt(inputs, time_s);
    simulator.set_external_force_n(disturbance.force_n);
    simulator.set_external_com_bias_rad(disturbance.com_bias_rad);
  }

  void scheduleScenarioBoundaries(uint64_t start_us, uint64_t target_us) {
    for (const auto& disturbance : inputs.disturbances) {
      const auto schedule_boundary = [&](double time_s) {
        if (time_s <= 0.0) return;
        const uint64_t timestamp_us =
            static_cast<uint64_t>(std::llround(time_s * 1e6));
        if (timestamp_us > start_us && timestamp_us <= target_us) {
          scheduler.schedule(
              SimulatorEvent{timestamp_us, SimulatorEventKind::Scenario, 0, 0});
        }
      };
      schedule_boundary(disturbance.start_s);
      if (disturbance.duration_s > 0.0) {
        schedule_boundary(disturbance.start_s + disturbance.duration_s);
      }
    }
    for (const auto& rest : inputs.brace_rest_events) {
      if (rest.start_s <= 0.0) continue;
      const uint64_t timestamp_us =
          static_cast<uint64_t>(std::llround(rest.start_s * 1e6));
      if (timestamp_us > start_us && timestamp_us <= target_us) {
        scheduler.schedule(SimulatorEvent{timestamp_us, SimulatorEventKind::BraceRest,
                                          0, 0, rest.pitch_deg});
      }
    }
  }

  void scheduleImuSamples(uint64_t start_us, uint64_t target_us) {
    while (true) {
      const uint64_t timestamp_us =
          static_cast<uint64_t>(std::llround(imu.next_imu_time_us));
      if (timestamp_us > target_us) {
        break;
      }
      // Preserve the legacy behavior when rounding places an IMU sample
      // exactly on the current plant boundary.  The old polling loop emitted
      // that zero-duration sample before continuing; the event scheduler
      // intentionally rejects events at or before its current timestamp.
      if (timestamp_us <= start_us) {
        imu.sample(timestamp_us, simulator);
        imu.publish(timestamp_us, pipeline.bus);
      } else {
        scheduler.schedule(
            SimulatorEvent{timestamp_us, SimulatorEventKind::ImuSample, 0, 0});
      }
      imu.next_imu_time_us += kImuPeriodUs;
    }
  }

  void advancePlantTo(uint64_t target_us) {
    const uint64_t start_us = scheduler.current_time_us();
    scheduler.clear_pending_events();
    const bool uses_step_events = !simulator.physics().uses_direct_force();
    if (uses_step_events) {
      pipeline.services.motors.getScheduledStepEvents(start_us, target_us,
                                                      scheduled_step_events);
      scheduler.schedule_step_events(scheduled_step_events);
    }
    scheduleScenarioBoundaries(start_us, target_us);
    scheduleImuSamples(start_us, target_us);

    // The cumulative position at the interval start includes all events that
    // were retired by MotorRunner before this interval.  Subsequent updates
    // are then driven only by individual timestamped STEP events.
    ScheduledStepPosition emitted;
    const auto apply_position = [&]() {
      if (simulator.physics().stepper.continuous_field) {
        simulator.set_emitted_motor_steps(emitted.left_steps, emitted.right_steps);
      } else {
        simulator.set_emitted_motor_step_indices(static_cast<std::int64_t>(emitted.left_steps),
                                                 static_cast<std::int64_t>(emitted.right_steps));
      }
    };
    if (uses_step_events) {
      emitted = pipeline.services.motors.getScheduledStepPosition(start_us);
      apply_position();
    }

    while (scheduler.current_time_us() < target_us) {
      const uint64_t current_us = scheduler.current_time_us();
      const uint64_t next_us = scheduler.next_event_time_us(target_us).value_or(target_us);
      if (next_us > current_us) {
        setDisturbance(static_cast<double>(current_us) / 1e6);
        if (uses_step_events && simulator.physics().stepper.continuous_field) {
          apply_position();
        }
        simulator.step(static_cast<double>(next_us - current_us) / 1e6);
        scheduler.advance_to(next_us);
      }

      scheduler.pop_events_at(scheduler.current_time_us(), events_at_time);
      for (const auto& event : events_at_time) {
        switch (event.kind) {
          case SimulatorEventKind::Step:
            emitted.left_steps += event.left_step_delta;
            emitted.right_steps += event.right_step_delta;
            apply_position();
            break;
          case SimulatorEventKind::Scenario:
            setDisturbance(static_cast<double>(scheduler.current_time_us()) / 1e6);
            break;
          case SimulatorEventKind::BraceRest:
            simulator.place_on_brace_for_test(event.scalar);
            break;
          case SimulatorEventKind::ImuSample: {
            const uint64_t timestamp_us = scheduler.current_time_us();
            imu.sample(timestamp_us, simulator);
            imu.publish(timestamp_us, pipeline.bus);
            break;
          }
        }
      }
    }

    imu.publish(target_us, pipeline.bus);
  }

  SimulatorTimelineRow step(std::optional<double> fixture_sps) {
    const uint64_t end_us = scheduler.next_controller_time_us();
    const auto joystick = external_joystick
                              ? *external_joystick
                              : joystickAt(inputs, static_cast<double>(end_us) / 1e6);
    const auto& plant = simulator.config();
    const bool enable = plant.brace.enabled && !pipeline.services.controller_enabled &&
                        !plant.lock_pitch_for_test &&
                        std::abs(joystick.forward) > Config::deadzone;
    if (fixture_sps && (pipeline.services.controller_enabled || enable ||
                        !std::isfinite(*fixture_sps) || std::abs(*fixture_sps) > kMaxSps)) {
      throw std::invalid_argument("Invalid motor fixture target or active controller");
    }
    pipeline.fixture_sps = fixture_sps;
    advancePlantTo(end_us);
    // Keep the residual current for the next control interval.  It represents
    // the difference between physical ground displacement and the commanded
    // wheel-step displacement in the no-slip reference.
    pipeline.steps.setResidual(static_cast<double>(end_us) / 1e6, simulator.state().velocity);
    if (enable) {
      // The first post-settle recovery command is the explicit handoff from
      // the inert brace state. The controller then uses its ordinary
      // fallover/re-arm semantics; this is not a production selector.
      pipeline.services.controller_enabled = true;
      pipeline.services.control.setSimulationControllerEnabled(true);
    }
    pipeline.bus.publish<MsgId::JoystickCommand>(joystick);
    pipeline.services.time.advance(kControlDtS);
    scheduler.controller_sample_processed(end_us);

    if (pipeline.services.observer.have_feedback) {
      const auto& feedback = pipeline.services.observer.feedback;
      // The continuous post-slew command drives the motor's field-speed term.
      // Exact pulse-frame quantization already enters the plant independently
      // through set_emitted_motor_steps(), so using the active-frame average here
      // would count the same quantization twice.
      simulator.set_motor_targets(feedback.left_slewed_sps, feedback.right_slewed_sps);
    }
    return timelineRow(joystick);
  }

  SimulatorTimelineRow timelineRow(const ipc::JoystickCommandPayload& joystick) const {
    const auto& observer = pipeline.services.observer;
    const auto& state = simulator.state();
    const auto& plant = simulator.config();
    SimulatorTimelineRow row{};
    row.sim_time_s = static_cast<double>(pipeline.services.time.current_time_us()) / 1e6;
    row.seed = imu.config.noise_seed;
    row.imu_timestamp_us = imu.latest_raw.timestamp_us;
    row.plant = {
        .pitch_deg = units::rad_to_deg(state.pitch),
        .pitch_rate_dps = units::rad_to_deg(state.pitch_rate),
        .position_m = state.position,
        .velocity_mps = state.velocity,
    };
    row.raw_imu = {
        .acc_pitch_deg = rawPitchDeg(imu.latest_raw.acc),
        .gyro_pitch_rate_dps = units::rad_to_deg(imu.latest_raw.gyr[1]),
    };
    row.fixture = {
        .brace_pitch_deg = plant.brace.pitch_deg,
        .recovery_command_active = std::abs(joystick.forward) > Config::deadzone,
    };
    apply_motor_targets(row.motors, observer.targets.left_sps, observer.targets.right_sps,
                        observer.have_feedback);
    row.command_saturated =
        std::abs(row.motors.left_target_sps) >= 0.99 * kMaxSps ||
        std::abs(row.motors.right_target_sps) >= 0.99 * kMaxSps;
    if (observer.have_feedback) {
      apply_motor_feedback(row.motors, observer.feedback);
    }
    row.velocity = {
        .emitted_step_velocity_sps = pipeline.steps.emitted_sps,
        .synthetic_estimator_velocity_sps = pipeline.steps.residual_mps / Config::meters_per_step,
        .controller_feedback_velocity_sps = pipeline.steps.controller_sps,
    };
    row.diagnostics = simulator.diagnostics();
    if (observer.have_telemetry) {
      row.controller = observer.telemetry;
      row.command_saturated = observer.telemetry.command_saturated;
      row.motors.actuator_saturation_flags =
          observer.telemetry.motors.actuator_saturation_flags;
    }
    if (pipeline.services.have_simulation_telemetry) {
      const auto& telemetry = pipeline.services.simulation_telemetry;
      row.sim_controller = {
          .velocity_feedback_reference_mps = telemetry.outer.reference.filtered,
          .drive_feedforward_sps = telemetry.command.drive_sps,
          .balance_correction_sps = telemetry.command.feedback.sum(),
          .common_unclamped_sps = telemetry.command.requested_sps,
      };
    }
    return row;
  }
};

SimulatorEngine::SimulatorEngine(const SimulatorScenario& scenario)
    : impl_(std::make_unique<Impl>(scenario)) {
}
SimulatorEngine::~SimulatorEngine() = default;
SimulatorEngine::SimulatorEngine(SimulatorEngine&&) noexcept = default;
SimulatorEngine& SimulatorEngine::operator=(SimulatorEngine&&) noexcept = default;

SimulatorTimelineRow SimulatorEngine::step(std::optional<double> fixture_sps) {
  return impl_->step(fixture_sps);
}

void SimulatorEngine::set_joystick(double forward, double turn) {
  auto& joystick = impl_->external_joystick.emplace();
  joystick.forward = std::clamp(forward, -1.0, 1.0);
  joystick.turn = std::clamp(turn, -1.0, 1.0);
}

uint64_t SimulatorEngine::current_time_us() const {
  return impl_->pipeline.services.time.current_time_us();
}

const BalancerSimulator& SimulatorEngine::simulator() const {
  return impl_->simulator;
}
const SimulatorPhysics& SimulatorEngine::physics() const {
  return impl_->simulator.physics();
}
