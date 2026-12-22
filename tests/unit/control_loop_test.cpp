#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "services/control/control_service.h"
#include "services/control/rate_controller_core.h"
#include "services/control/velocity_reference_planner.h"
#include "services/imu/imu_service.h"
#include "services/input/input_service.h"
#include "services/main/config.h"
#include "services/motor/motor_runner.h"
#include "services/motor/motor_service.h"

// The legacy outer-loop tests below are retained as regression documentation
// while their assertions are migrated. Map their old member spellings to the
// corresponding current fields at compile time; production code has no legacy
// outer-loop selector or configuration parser.
#define velocity_control_cutoff_hz velocity_feedback_cutoff_hz
#define velocity_damping_per_s velocity_gain_per_s
#define velocity_pitch_limit_deg outer_pitch_limit_deg
#define drive_max_acceleration_mps2 planner_max_acceleration_mps2
#define drive_max_deceleration_mps2 planner_max_deceleration_mps2

namespace {

class ConfigPidTestEnvironment final : public ::testing::Environment {
 public:
  void SetUp() override {
    ConfigPid::load(std::string(BALANCER_REPO_ROOT) + "/pid.conf");
  }
};

::testing::Environment* const kConfigPidTestEnvironment =
    ::testing::AddGlobalTestEnvironment(new ConfigPidTestEnvironment());

std::array<double, 3> accel_for_pitch(double angle_rad) {
  return {
      -9.81 * std::sin(angle_rad),
      0.0,
      -9.81 * std::cos(angle_rad),
  };
}

class FakeMotorRunner {
 public:
  void setTargets(double left_sps, double right_sps, uint64_t /*timestamp_us*/) {
    last_left_ = left_sps;
    last_right_ = right_sps;
    ++calls_;
  }

  double getActualSpeedSps() const {
    return actual_speed_sps_;
  }

  void setActualSpeedSps(double v) {
    actual_speed_sps_ = v;
  }

  void advance(double dt_s) {
    actual_steps_ += actual_speed_sps_ * dt_s;
  }

  int64_t actualSteps() const {
    return static_cast<int64_t>(std::llround(actual_steps_));
  }

  void setActualSteps(double steps) {
    actual_steps_ = steps;
  }

  double lastLeft() const {
    return last_left_;
  }
  double lastRight() const {
    return last_right_;
  }
  int callCount() const {
    return calls_;
  }

 private:
  double last_left_{0.0};
  double last_right_{0.0};
  double actual_speed_sps_{0.0};
  double actual_steps_{0.0};
  int calls_{0};
};

class RateControllerHarness {
 public:
  RateControllerHarness() {
    core_.setMotorOutputs(
        [this](double left, double right) { runner_.setTargets(left, right, current_time_us_); });
    core_.setTelemetrySink([this](const Telemetry& t) { telemetry_.push_back(t); });
  }

  void setJoystick(double forward, double turn) {
    core_.setJoystick(JoyCmd{static_cast<float>(forward), static_cast<float>(turn)});
  }

  void setImu(double angle_rad, double gyro_rad_s, uint64_t sim_time_us,
              double pitch_accel_rad_s2 = 0.0) {
    ImuSample s{};
    s.angle_rad = angle_rad;
    s.gyro_rad_s = gyro_rad_s;
    s.pitch_accel_rad_s2 = pitch_accel_rad_s2;
    s.t = std::chrono::steady_clock::time_point(std::chrono::microseconds(sim_time_us));
    core_.pushImu(s);
  }

  void tick(double dt_s, uint64_t sim_time_us) {
    const auto now = std::chrono::steady_clock::time_point(std::chrono::microseconds(sim_time_us));
    current_time_us_ = sim_time_us;
    runner_.advance(dt_s);
    core_.setMotorFeedback(runner_.actualSteps(), runner_.actualSteps(), actuator_fault_);
    core_.step(dt_s, now);
  }

  void setActuatorFault(bool fault) {
    actuator_fault_ = fault;
  }

  void enableMomentumRecovery() {
    core_.enableMomentumRecoveryForSimulation();
  }

  void setSimulationOuterLoopOptions(bool endpoint_continuity_enabled,
                                     bool matched_reference_filter_enabled) {
    core_.setSimulationOuterLoopOptions(endpoint_continuity_enabled,
                                         matched_reference_filter_enabled);
  }

  void run_steps(int count, double dt_s, double angle_rad = 0.0, double gyro_rad_s = 0.0) {
    for (int i = 0; i < count; ++i) {
      const uint64_t sim_time_us =
          current_time_us_ + static_cast<uint64_t>(std::llround(dt_s * 1e6));
      setImu(angle_rad, gyro_rad_s, sim_time_us);
      tick(dt_s, sim_time_us);
    }
  }

  const std::vector<Telemetry>& telemetry() const {
    return telemetry_;
  }
  const FakeMotorRunner& runner() const {
    return runner_;
  }
  FakeMotorRunner& runner() {
    return runner_;
  }

 private:
  FakeMotorRunner runner_;
  RateControllerCore core_;
  std::vector<Telemetry> telemetry_;
  uint64_t current_time_us_{0};
  bool actuator_fault_{false};
};

class ControlServiceHarness {
 public:
  ControlServiceHarness()
      : bus_(this, &ControlServiceHarness::dispatch), control_(bus_) {
  }

  void sendJoystick(double forward, double turn) {
    control_.on_message<MsgId::JoystickCommand>(
        ipc::JoystickCommandPayload{static_cast<float>(forward), static_cast<float>(turn)});
  }

  void sendPidOverride(uint32_t request_id, const ConfigPidValues& values) {
    ipc::PidConfigOverridePayload payload{};
    payload.request_id = request_id;
    payload.values = values;
    control_.on_message<MsgId::PidConfigOverride>(payload);
  }

  void sendMotorFeedback(double left_command_sps, double right_command_sps, double measured_avg_sps,
                         int64_t left_actual_steps, int64_t right_actual_steps,
                         double update_dt_ms = 1000.0 / 400.0,
                         double left_slewed_sps = std::numeric_limits<double>::quiet_NaN(),
                         double right_slewed_sps = std::numeric_limits<double>::quiet_NaN(),
                         uint32_t actuator_saturation_flags = 0) {
    ipc::MotorFeedbackPayload payload{};
    payload.left_slewed_sps =
        std::isfinite(left_slewed_sps) ? left_slewed_sps : left_command_sps;
    payload.right_slewed_sps =
        std::isfinite(right_slewed_sps) ? right_slewed_sps : right_command_sps;
    payload.measured_avg_sps = measured_avg_sps;
    payload.update_dt_ms = update_dt_ms;
    payload.left_actual_steps = left_actual_steps;
    payload.right_actual_steps = right_actual_steps;
    payload.actuator_saturation_flags = actuator_saturation_flags;
    control_.on_message<MsgId::MotorFeedback>(payload);
  }

  void step_with_imu(double dt_s, uint64_t sim_time_us, double angle_rad = 0.0,
                     double pitch_rate_rad_s = 0.0, double raw_pitch_rate_rad_s = 0.0,
                     double pitch_accel_rad_s2 = 0.0, bool estimate_valid = true) {
    ipc::ImuSamplePayload imu{};
    imu.pitch_rad = angle_rad;
    imu.pitch_rate_rad_s = pitch_rate_rad_s;
    imu.pitch_accel_rad_s2 = pitch_accel_rad_s2;
    imu.acc = accel_for_pitch(angle_rad);
    if (raw_pitch_rate_rad_s == 0.0) {
      raw_pitch_rate_rad_s = pitch_rate_rad_s;
    }
    imu.gyr = {0.0, raw_pitch_rate_rad_s, 0.0};
    imu.timestamp_us = sim_time_us;
    imu.estimate_valid = estimate_valid;
    control_.on_message<MsgId::ImuData>(imu);

    PhysicsTickPayload tick{};
    tick.dt_s = dt_s;
    tick.timestamp_us = sim_time_us;
    control_.on_message<MsgId::PhysicsTick>(tick);
  }

  const std::vector<ipc::MotorTargetsPayload>& motor_targets() const {
    return motor_targets_;
  }
  const std::vector<ipc::SystemTelemetryPayload>& telemetry() const {
    return telemetry_;
  }
  const std::vector<ipc::PidConfigStatusPayload>& pid_status() const {
    return pid_status_;
  }

 private:
  static void dispatch(void* ctx, MsgId id, const void* payload) {
    auto* self = static_cast<ControlServiceHarness*>(ctx);
    if (id == MsgId::MotorTargets) {
      self->motor_targets_.push_back(unpack_payload<MsgId::MotorTargets>(payload));
    } else if (id == MsgId::SystemTelemetry) {
      self->telemetry_.push_back(unpack_payload<MsgId::SystemTelemetry>(payload));
    } else if (id == MsgId::PidConfigStatus) {
      self->pid_status_.push_back(unpack_payload<MsgId::PidConfigStatus>(payload));
    }
  }

  ipc::MessageBus bus_;
  sil::ControlService control_;
  std::vector<ipc::MotorTargetsPayload> motor_targets_;
  std::vector<ipc::SystemTelemetryPayload> telemetry_;
  std::vector<ipc::PidConfigStatusPayload> pid_status_;
};

class ImuServiceHarness {
 public:
  ImuServiceHarness() : bus_(this, &ImuServiceHarness::dispatch), imu_(bus_, false) {
  }

  void publish_raw(const ipc::ImuRawPayload& payload) {
    bus_.publish<MsgId::ImuRawData>(payload);
  }

  void publish_feedback(const ipc::MotorFeedbackPayload& payload) {
    bus_.publish<MsgId::MotorFeedback>(payload);
  }

  const std::vector<ipc::ImuSamplePayload>& fused_samples() const {
    return fused_samples_;
  }

 private:
  static void dispatch(void* ctx, MsgId id, const void* payload) {
    auto* self = static_cast<ImuServiceHarness*>(ctx);
    if (id == MsgId::ImuData) {
      self->fused_samples_.push_back(unpack_payload<MsgId::ImuData>(payload));
    }
    ipc::dispatch_to_service(self->imu_, id, payload);
  }

  ipc::MessageBus bus_;
  sil::ImuService imu_;
  std::vector<ipc::ImuSamplePayload> fused_samples_;
};

class ServiceBusHarness {
 public:
  ServiceBusHarness()
      : left_(1, Stepper::Pins{5, 6, 13}),
        right_(1, Stepper::Pins{7, 8, 14}),
        runner_(left_, right_, 400.0, 100.0),
        bus_(this, &ServiceBusHarness::dispatch),
        control_(bus_),
        imu_(bus_, false),
        motor_(bus_, &runner_) {
  }

  void sendJoystick(double forward, double turn) {
    ipc::JoystickCommandPayload payload{};
    payload.forward = static_cast<float>(forward);
    payload.turn = static_cast<float>(turn);
    bus_.publish<MsgId::JoystickCommand>(payload);
  }

  void sendStep(double dt_s, uint64_t sim_time_us, double angle_rad = 0.0,
                double gyro_rad_s = 0.0) {
    ipc::ImuSamplePayload imu{};
    imu.pitch_rad = angle_rad;
    imu.pitch_rate_rad_s = gyro_rad_s;
    imu.pitch_accel_rad_s2 = 0.0;
    imu.acc = accel_for_pitch(angle_rad);
    imu.gyr = {0.0, gyro_rad_s, 0.0};
    imu.timestamp_us = sim_time_us;
    imu.estimate_valid = true;
    bus_.publish<MsgId::ImuData>(imu);

    PhysicsTickPayload tick{};
    tick.dt_s = dt_s;
    tick.timestamp_us = sim_time_us;
    bus_.publish<MsgId::PhysicsTick>(tick);
  }

  void sendRawStep(double dt_s, uint64_t sim_time_us, const std::array<double, 3>& acc,
                   const std::array<double, 3>& gyr = {0.0, 0.0, 0.0}) {
    ipc::ImuRawPayload imu{};
    imu.acc = acc;
    imu.gyr = gyr;
    imu.timestamp_us = sim_time_us;
    bus_.publish<MsgId::ImuRawData>(imu);

    PhysicsTickPayload tick{};
    tick.dt_s = dt_s;
    tick.timestamp_us = sim_time_us;
    bus_.publish<MsgId::PhysicsTick>(tick);
  }

  const std::vector<ipc::MotorTargetsPayload>& motor_targets() const {
    return motor_targets_;
  }
  const std::vector<ipc::MotorFeedbackPayload>& feedback() const {
    return feedback_;
  }
  const std::vector<ipc::SystemTelemetryPayload>& telemetry() const {
    return telemetry_;
  }
  MotorRunner& runner() {
    return runner_;
  }

 private:
  static void dispatch(void* ctx, MsgId id, const void* payload) {
    auto* self = static_cast<ServiceBusHarness*>(ctx);

    // Explicitly handle vector collection for tests
    if (id == MsgId::MotorTargets) {
      self->motor_targets_.push_back(unpack_payload<MsgId::MotorTargets>(payload));
    } else if (id == MsgId::MotorFeedback) {
      self->feedback_.push_back(unpack_payload<MsgId::MotorFeedback>(payload));
    } else if (id == MsgId::SystemTelemetry) {
      self->telemetry_.push_back(unpack_payload<MsgId::SystemTelemetry>(payload));
    }

    ipc::dispatch_to_services(id, payload, self->imu_, self->motor_, self->control_);
  }

  Stepper left_;
  Stepper right_;
  MotorRunner runner_;
  ipc::MessageBus bus_;
  sil::ControlService control_;
  sil::ImuService imu_;
  sil::MotorService motor_;
  std::vector<ipc::MotorTargetsPayload> motor_targets_;
  std::vector<ipc::MotorFeedbackPayload> feedback_;
  std::vector<ipc::SystemTelemetryPayload> telemetry_;
};

struct ConfigPidSnapshot {
  ConfigPidValues values = ConfigPid::values;
  bool controller_enabled = ConfigPid::controller_enabled;

  void restore() const {
    ConfigPid::values = values;
    ConfigPid::controller_enabled = controller_enabled;
  }
};

struct ScopedConfigPidRestore {
  ConfigPidSnapshot snapshot{};
  ~ScopedConfigPidRestore() {
    snapshot.restore();
  }
};

void set_zeroed_gain_audit_config() {
  ConfigPid::values = ConfigPidValues{
      .drive_max_velocity_mps = 0.05,
      .velocity_gain_per_s = 0.0,
      .velocity_feedback_cutoff_hz = 10.0,
      .outer_pitch_limit_deg = 4.0,
      .fixed_com_trim_deg = 0.0,
      .adaptive_com_trim_enabled = 0.0,
      .adaptive_com_trim_gain_deg_per_mps_s = 0.0,
      .adaptive_com_trim_limit_deg = 4.0,
      .turn_max_sps = 1000.0,
      .balance_max_sps = 12000.0,
      .pitch_gain = 0.0,
      .pitch_rate_gain = 0.0,
      .pitch_accel_gain = 0.0,
      .planner_max_acceleration_mps2 = 1.0,
      .planner_max_deceleration_mps2 = 1.0,
      .planner_max_jerk_mps3 = 1.0e9,
      .velocity_i_gain_per_s2 = 0.0,
      .velocity_i_leak_time_s = 2.0,
      .velocity_i_acceleration_limit_mps2 = 0.25,
  };
  ConfigPid::controller_enabled = true;
}

struct ControllerSineFit {
  double amplitude{0.0};
  double phase_rad{0.0};
};

ControllerSineFit fit_controller_sine(const std::vector<double>& samples, double dt_s,
                                      double frequency_hz) {
  double sine_sum = 0.0;
  double cosine_sum = 0.0;
  for (size_t index = 0; index < samples.size(); ++index) {
    const double phase =
        2.0 * M_PI * frequency_hz * dt_s * static_cast<double>(index + 1);
    sine_sum += samples[index] * std::sin(phase);
    cosine_sum += samples[index] * std::cos(phase);
  }
  const double scale = 2.0 / static_cast<double>(samples.size());
  return {
      std::hypot(scale * sine_sum, scale * cosine_sum),
      std::atan2(scale * cosine_sum, scale * sine_sum),
  };
}

double controller_phase_lag_deg(const ControllerSineFit& source,
                                const ControllerSineFit& response) {
  double lag = std::remainder(source.phase_rad - response.phase_rad, 2.0 * M_PI);
  if (lag < 0.0) {
    lag += 2.0 * M_PI;
  }
  return lag * 180.0 / M_PI;
}

double run_fresh_core_once(double angle_rad, double gyro_rad_s, double velocity_sps = 0.0) {
  RateControllerHarness h;
  h.runner().setActualSpeedSps(velocity_sps);
  h.setJoystick(0.0, 0.0);
  h.setImu(angle_rad, gyro_rad_s, 2500);
  h.tick(1.0 / 400.0, 2500);
  return h.runner().lastLeft();
}

std::filesystem::path write_temp_pid_config(std::string contents) {
  const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto path = std::filesystem::temp_directory_path() /
                    ("balancer_pid_v12_" + std::to_string(suffix) + ".conf");
  std::ofstream output(path);
  output << contents;
  output.close();
  return path;
}

const char* valid_pid_v12_config() {
  return R"(config_version = 12
pitch_gain = 9600
pitch_rate_gain = 1000
pitch_accel_gain = 0
drive_max_velocity_mps = 0.05
velocity_gain_per_s = 0.5
velocity_feedback_cutoff_hz = 3
outer_pitch_limit_deg = 4
fixed_com_trim_deg = 0
adaptive_com_trim_enabled = 0
adaptive_com_trim_gain_deg_per_mps_s = 0
adaptive_com_trim_limit_deg = 4
turn_max_sps = 1600
balance_max_sps = 12000
planner_max_acceleration_mps2 = 1.5
planner_max_deceleration_mps2 = 1.5
planner_max_jerk_mps3 = 5
velocity_i_gain_per_s2 = 0
velocity_i_leak_time_s = 2
velocity_i_acceleration_limit_mps2 = 0.25
)";
}

TEST(ConfigPidV12Test, LoadsCompleteStrictSchema) {
  ScopedConfigPidRestore restore;
  const auto path = write_temp_pid_config(valid_pid_v12_config());
  EXPECT_NO_THROW(ConfigPid::load(path.string()));
  EXPECT_DOUBLE_EQ(ConfigPid::values.planner_max_acceleration_mps2, 1.5);
  EXPECT_DOUBLE_EQ(ConfigPid::values.balance_max_sps, 12000.0);
  EXPECT_TRUE(ConfigPid::controller_enabled);
  std::filesystem::remove(path);
}

TEST(ConfigPidV12Test, LoadsCheckedInConfigAsValidDefault) {
  ScopedConfigPidRestore restore;
  ASSERT_NO_THROW(ConfigPid::load(std::string(BALANCER_REPO_ROOT) + "/pid.conf"));
  EXPECT_EQ(ConfigPid::validate_numeric(ConfigPid::numeric_values()),
            ConfigPidValidationCode::Accepted);
  EXPECT_TRUE(ConfigPid::controller_enabled);
}

TEST(ConfigPidV12Test, OptionalControllerEnabledDisablesActuationMode) {
  ScopedConfigPidRestore restore;
  const auto path = write_temp_pid_config(std::string(valid_pid_v12_config()) + "controller_enabled = 0\n");
  ASSERT_NO_THROW(ConfigPid::load(path.string()));
  EXPECT_FALSE(ConfigPid::controller_enabled);
  std::filesystem::remove(path);
}

TEST(ConfigPidV12Test, RejectsRetiredAdaptiveTrimWithoutApplyingOtherChanges) {
  ScopedConfigPidRestore restore;
  ASSERT_NO_THROW(ConfigPid::load(std::string(BALANCER_REPO_ROOT) + "/pid.conf"));
  const auto generation = ConfigPid::generation();
  const double initial_gain = ConfigPid::values.pitch_gain;
  auto updated = ConfigPid::numeric_values();
  updated.pitch_gain += 1.0;
  updated.adaptive_com_trim_enabled = 1.0;
  EXPECT_EQ(ConfigPid::validate_numeric(updated), ConfigPidValidationCode::OutOfRange);
  EXPECT_THROW(ConfigPid::apply_numeric(updated), std::invalid_argument);

  std::string contents(valid_pid_v12_config());
  const std::string key = "adaptive_com_trim_enabled = ";
  const auto pos = contents.find(key);
  ASSERT_NE(pos, std::string::npos);
  contents.at(pos + key.size()) = '1';
  const auto path = write_temp_pid_config(contents);
  EXPECT_THROW(ConfigPid::load(path.string()), std::runtime_error);
  std::filesystem::remove(path);
  EXPECT_EQ(ConfigPid::generation(), generation);
  EXPECT_EQ(ConfigPid::values.pitch_gain, initial_gain);
  EXPECT_EQ(ConfigPid::values.adaptive_com_trim_enabled, 0.0);
}

TEST(ConfigPidV12Test, RejectsUnknownDuplicateMissingNonFiniteAndInvalidValues) {
  const std::vector<std::string> invalid = {
      std::string(valid_pid_v12_config()) + "legacy_gain = 1\n",
      std::string(valid_pid_v12_config()) + "rate_P = 1\n",
      std::string(valid_pid_v12_config()) + "output_scale_sps = 3200\n",
      "config_version = 9\n",
      std::string(valid_pid_v12_config())
          .replace(std::string(valid_pid_v12_config()).find("pitch_gain = 9600"), 19,
                   "pitch_gain = nan"),
      std::string(valid_pid_v12_config()) + "pitch_max_deg = 10\n",
          std::string(valid_pid_v12_config()).replace(0, std::string("config_version = 12").size(),
                                                 "config_version = 6"),
  };
  for (const auto& contents : invalid) {
    const auto path = write_temp_pid_config(contents);
    EXPECT_THROW(ConfigPid::load(path.string()), std::runtime_error) << contents;
    std::filesystem::remove(path);
  }
}

TEST(ConfigPidV12Test, RejectsOldVersionBeforeNewSchemaKey) {
  const auto path = write_temp_pid_config(
      std::string(valid_pid_v12_config()).replace(0, std::string("config_version = 12").size(),
                                                 "config_version = 2") +
      "future_only_key = 1\n");
  try {
    ConfigPid::load(path.string());
    FAIL() << "Expected config version mismatch";
  } catch (const std::runtime_error& error) {
    EXPECT_STREQ(error.what(), "PID configuration version mismatch: expected 12, got 2");
  }
  std::filesystem::remove(path);
}

TEST(ConfigPidV12Test, SaveEmitsExplicitControllerFieldsAndNoOutputScale) {
  ScopedConfigPidRestore restore;
  const auto path = write_temp_pid_config("");
  ASSERT_NO_THROW(ConfigPid::save(path.string()));

  std::ifstream input(path);
  const std::string contents((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  EXPECT_NE(contents.find("config_version       = 12"), std::string::npos);
  const size_t attitude_section = contents.find("# --- Explicit attitude state feedback ---");
  const size_t pitch_gain = contents.find("pitch_gain");
  const size_t velocity_section = contents.find("# --- Velocity-reference outer loop");
  EXPECT_NE(attitude_section, std::string::npos);
  EXPECT_NE(pitch_gain, std::string::npos);
  EXPECT_LT(attitude_section, pitch_gain);
  EXPECT_LT(pitch_gain, velocity_section);
  EXPECT_EQ(contents.find("pitch_rate_max_sps"), std::string::npos);
  EXPECT_EQ(contents.find("output_scale_sps"), std::string::npos);
  std::filesystem::remove(path);
}

TEST(ConfigPidV12Test, RuntimeNumericSnapshotValidatesAndAppliesAtomically) {
  ScopedConfigPidRestore restore;
  ASSERT_NO_THROW(ConfigPid::load(std::string(BALANCER_REPO_ROOT) + "/pid.conf"));
  const ConfigPidValues original = ConfigPid::numeric_values();
  ConfigPidValues updated = original;
  updated.pitch_gain = 4200.0;
  updated.planner_max_acceleration_mps2 = 2.25;
  updated.balance_max_sps = 9000.0;
  // Keep the explicit v12 user-speed headroom rule valid while exercising an
  // atomic runtime update with a lower balance ceiling.
  updated.drive_max_velocity_mps = 0.05;

  EXPECT_EQ(ConfigPid::validate_numeric(updated), ConfigPidValidationCode::Accepted);
  ASSERT_NO_THROW(ConfigPid::apply_numeric(updated));
  EXPECT_DOUBLE_EQ(ConfigPid::values.pitch_gain, 4200.0);
  EXPECT_DOUBLE_EQ(ConfigPid::values.planner_max_acceleration_mps2, 2.25);
  EXPECT_DOUBLE_EQ(ConfigPid::values.balance_max_sps, 9000.0);

  const ConfigPidValues before_invalid = ConfigPid::numeric_values();
  ConfigPidValues invalid = updated;
  invalid.adaptive_com_trim_gain_deg_per_mps_s = -0.1;
  EXPECT_EQ(ConfigPid::validate_numeric(invalid), ConfigPidValidationCode::Negative);
  EXPECT_THROW(ConfigPid::apply_numeric(invalid), std::invalid_argument);
  const ConfigPidValues after_invalid = ConfigPid::numeric_values();
  EXPECT_DOUBLE_EQ(after_invalid.pitch_gain, before_invalid.pitch_gain);
  EXPECT_DOUBLE_EQ(after_invalid.adaptive_com_trim_gain_deg_per_mps_s,
                   before_invalid.adaptive_com_trim_gain_deg_per_mps_s);
  EXPECT_DOUBLE_EQ(after_invalid.balance_max_sps, before_invalid.balance_max_sps);
}

TEST(ControlServicePidConfigTest, PublishesStatusAndRejectsAtomically) {
  ScopedConfigPidRestore restore;
  ASSERT_NO_THROW(ConfigPid::load(std::string(BALANCER_REPO_ROOT) + "/pid.conf"));
  ControlServiceHarness harness;
  ConfigPidValues updated = ConfigPid::numeric_values();
  updated.pitch_rate_gain = 370.0;
  harness.sendPidOverride(17, updated);

  ASSERT_EQ(harness.pid_status().size(), 1u);
  EXPECT_EQ(harness.pid_status().back().request_id, 17u);
  EXPECT_EQ(harness.pid_status().back().accepted, 1u);
  EXPECT_DOUBLE_EQ(ConfigPid::values.pitch_rate_gain, 370.0);

  ConfigPidValues invalid = updated;
  invalid.turn_max_sps = Config::max_step_rate_sps + 1.0;
  harness.sendPidOverride(18, invalid);
  ASSERT_EQ(harness.pid_status().size(), 2u);
  EXPECT_EQ(harness.pid_status().back().request_id, 18u);
  EXPECT_EQ(harness.pid_status().back().accepted, 0u);
  EXPECT_EQ(harness.pid_status().back().result_code,
            static_cast<uint8_t>(ConfigPidValidationCode::OutOfRange));
  EXPECT_DOUBLE_EQ(ConfigPid::values.pitch_rate_gain, 370.0);
}

TEST(RateControllerCoreTest, BraceRunupRequiresRestAndFreshCommandIntoLean) {
  for (const double sign : {-1.0, 1.0}) {
    RateControllerHarness h;
    h.enableMomentumRecovery();
    const double pitch = sign * 67.0 * M_PI / 180.0;
    h.setJoystick(sign, 0.0);
    h.run_steps(120, 0.0025, pitch);
    EXPECT_DOUBLE_EQ(h.runner().lastLeft(), 0.0);
    h.setJoystick(0.0, 0.0);
    h.run_steps(110, 0.0025, pitch);
    h.setJoystick(-sign, 0.0);
    h.run_steps(2, 0.0025, pitch);
    EXPECT_DOUBLE_EQ(h.runner().lastLeft(), 0.0);
    h.setJoystick(0.0, 0.0);
    h.runner().setActualSpeedSps(1000);
    h.run_steps(110, 0.0025, pitch);
    h.setJoystick(sign, 0.0);
    h.run_steps(2, 0.0025, pitch);
    EXPECT_DOUBLE_EQ(h.runner().lastLeft(), 0.0);
  }
}

TEST(RateControllerCoreTest, BraceRunupAbortsWithoutRetryWhileHeld) {
  for (const double sign : {-1.0, 1.0}) {
    for (const std::string action : {"release", "turn", "reverse", "stale", "fault", "rate",
                                     "no steps", "outside band"}) {
      SCOPED_TRACE(action);
      RateControllerHarness h;
      h.enableMomentumRecovery();
      const double pitch = sign * 67.0 * M_PI / 180.0;
      h.run_steps(110, 0.0025, pitch);
      h.setJoystick(sign, 0.0);
      h.run_steps(3, 0.0025, pitch);
      ASSERT_LT(sign * h.runner().lastLeft(), 0.0);
      ASSERT_EQ(h.runner().lastRight(), h.runner().lastLeft());
      if (action == "release") h.setJoystick(0.0, 0.0);
      if (action == "turn") h.setJoystick(sign, 0.5);
      if (action == "reverse") h.setJoystick(-sign, 0.0);
      if (action == "fault") h.setActuatorFault(true);
      if (action == "stale") {
        h.tick(0.0025, 325000);
        EXPECT_TRUE(h.telemetry().back().status.fault_flags & ControllerFaultStaleImu);
      } else {
        const double angle = action == "outside band" ? sign * 71.0 * M_PI / 180.0 : pitch;
        h.run_steps(action == "no steps" ? 16 : 1, 0.0025, angle, action == "rate" ? sign : 0.0);
      }
      EXPECT_DOUBLE_EQ(h.runner().lastLeft(), 0.0);
      EXPECT_DOUBLE_EQ(h.runner().lastRight(), 0.0);
      EXPECT_TRUE(h.telemetry().back().status.fault_flags & ControllerFaultFallover);
      h.setActuatorFault(false);
      h.setJoystick(sign, 0.0);
      h.run_steps(4, 0.0025, pitch);
      EXPECT_DOUBLE_EQ(h.runner().lastLeft(), 0.0);
    }
  }
}

TEST(RateControllerCoreTest, BraceRunupChecksBothCountersAndFreshFeedback) {
  for (const std::string fault : {"left", "right", "missing", "invalid imu"}) {
    SCOPED_TRACE(fault);
    RateControllerCore core;
    core.enableMomentumRecoveryForSimulation();
    Telemetry latest{};
    core.setTelemetrySink([&](const Telemetry& sample) { latest = sample; });
    double steps = 0.0;
    for (int tick = 0; tick <= 310; ++tick) {
      ImuSample imu{};
      imu.t = std::chrono::steady_clock::time_point(std::chrono::microseconds(2500 * tick));
      imu.angle_rad = 67.0 * M_PI / 180.0;
      if (tick == 200 && fault == "invalid imu") {
        imu.angle_rad = std::numeric_limits<double>::quiet_NaN();
      }
      core.pushImu(imu);
      core.setJoystick({tick < 110 ? 0.0 : 0.06, 0.0});
      steps += latest.command.common_sps * 0.0025;
      const auto count = std::llround(steps);
      if (tick != 200 || fault != "missing") {
        core.setMotorFeedback(tick >= 200 && fault == "left" ? 0 : count,
                              tick >= 200 && fault == "right" ? 0 : count, false);
      }
      core.step(0.0025, imu.t);
      if (tick == 199) {
        ASSERT_LT(latest.command.common_sps, -15000.0);
      }
      // Missing inputs abort on the control tick. Counter deltas are checked
      // every four ticks from tick 110, so the first check after 200 is 202.
      const bool counter_fault = fault == "left" || fault == "right";
      if (tick >= (counter_fault ? 202 : 200)) {
        EXPECT_DOUBLE_EQ(latest.command.common_sps, 0.0);
        EXPECT_NE(latest.status.fault_flags, ControllerFaultNone);
      }
    }
  }
}

TEST(RateControllerCoreTest, BraceCatchTimesOutIfBodyStaysFallen) {
  RateControllerHarness h;
  h.enableMomentumRecovery();
  constexpr double pitch = 67.0 * M_PI / 180.0;
  h.run_steps(110, 0.0025, pitch);
  h.setJoystick(0.06, 0.0);
  for (int tick = 0; tick < 190; ++tick) {
    h.runner().setActualSpeedSps(h.runner().lastLeft());
    h.run_steps(1, 0.0025, pitch);
  }
  ASSERT_GT(h.runner().lastLeft(), 0.0);
  h.run_steps(220, 0.0025, pitch);
  EXPECT_DOUBLE_EQ(h.runner().lastLeft(), 0.0);
  EXPECT_TRUE(h.telemetry().back().status.fault_flags & ControllerFaultFallover);
}

TEST(VelocityReferencePlannerTest, AcceleratesAndReportsTheActualTransition) {
  VelocityReferencePlanner planner;

  const auto state = planner.update(0.5, 0.1, 2.0, 1.0);

  EXPECT_DOUBLE_EQ(state.user_velocity_mps, 0.5);
  EXPECT_DOUBLE_EQ(state.reference_velocity_mps, 0.2);
  EXPECT_DOUBLE_EQ(state.reference_acceleration_mps2, 2.0);
}

TEST(VelocityReferencePlannerTest, ReleaseUsesDecelerationLimit) {
  VelocityReferencePlanner planner;
  planner.update(0.5, 0.1, 2.0, 1.0);

  const auto state = planner.update(0.0, 0.1, 2.0, 1.0);

  EXPECT_DOUBLE_EQ(state.reference_velocity_mps, 0.1);
  EXPECT_DOUBLE_EQ(state.reference_acceleration_mps2, -1.0);
}

TEST(VelocityReferencePlannerTest, ReversalBrakesThroughZeroBeforeAcceleratingOpposite) {
  VelocityReferencePlanner planner;
  planner.update(0.5, 0.1, 2.0, 1.0);

  const auto braking = planner.update(-0.5, 0.1, 2.0, 1.0);
  EXPECT_DOUBLE_EQ(braking.reference_velocity_mps, 0.1);
  EXPECT_DOUBLE_EQ(braking.reference_acceleration_mps2, -1.0);

  const auto zero = planner.update(-0.5, 0.1, 2.0, 1.0);
  EXPECT_DOUBLE_EQ(zero.reference_velocity_mps, 0.0);
  EXPECT_DOUBLE_EQ(zero.reference_acceleration_mps2, 0.0);

  const auto opposite = planner.update(-0.5, 0.1, 2.0, 1.0);
  EXPECT_DOUBLE_EQ(opposite.reference_velocity_mps, -0.2);
  EXPECT_DOUBLE_EQ(opposite.reference_acceleration_mps2, -2.0);
}

TEST(VelocityReferencePlannerTest, NegativeToPositiveReversalIsSymmetric) {
  VelocityReferencePlanner planner;
  planner.reset(-0.2);

  const auto braking = planner.update(0.5, 0.1, 3.0, 1.0);
  EXPECT_DOUBLE_EQ(braking.reference_velocity_mps, -0.1);
  EXPECT_DOUBLE_EQ(braking.reference_acceleration_mps2, 1.0);

  const auto zero = planner.update(0.5, 0.1, 3.0, 1.0);
  EXPECT_DOUBLE_EQ(zero.reference_velocity_mps, 0.0);
  EXPECT_DOUBLE_EQ(zero.reference_acceleration_mps2, 0.0);

  const auto opposite = planner.update(0.5, 0.1, 3.0, 1.0);
  EXPECT_DOUBLE_EQ(opposite.reference_velocity_mps, 0.3);
  EXPECT_DOUBLE_EQ(opposite.reference_acceleration_mps2, 3.0);
}

TEST(VelocityReferencePlannerTest, BothPlannerModesBrakeToZeroOnSignedReversal) {
  for (const bool continuous : {false, true}) {
    for (const double sign : {-1.0, 1.0}) {
      VelocityReferencePlanner planner;
      planner.setEndpointContinuityEnabled(continuous);
      planner.reset(sign * 0.5);
      const auto brake = planner.update(-sign, 0.125, 1.0, 2.0);
      EXPECT_EQ(brake.reference_velocity_mps, sign * 0.25);
      const auto paused = planner.update(-sign, 0.0, 1.0, 2.0);
      EXPECT_EQ(paused.reference_velocity_mps, brake.reference_velocity_mps);
      EXPECT_EQ(paused.reference_acceleration_mps2, continuous ? -sign * 2.0 : 0.0);
      EXPECT_EQ(planner.update(-sign, 0.125, 1.0, 2.0).reference_velocity_mps, 0.0);
      EXPECT_EQ(planner.update(-sign, 0.125, 1.0, 2.0).reference_velocity_mps, -sign * 0.125);
    }
  }
}

TEST(VelocityReferencePlannerTest, NeverOvershootsTargetAndHandlesVariableDt) {
  VelocityReferencePlanner planner;
  planner.update(0.05, 0.1, 1.0, 1.0);
  const auto exact = planner.update(0.05, 0.01, 1.0, 1.0);
  EXPECT_DOUBLE_EQ(exact.reference_velocity_mps, 0.05);
  EXPECT_DOUBLE_EQ(exact.reference_acceleration_mps2, 0.0);

  const auto no_time = planner.update(-0.05, 0.0, 1.0, 1.0);
  EXPECT_DOUBLE_EQ(no_time.reference_velocity_mps, 0.05);
  EXPECT_DOUBLE_EQ(no_time.reference_acceleration_mps2, 0.0);
}

TEST(VelocityReferencePlannerTest, JerkBoundsAccelerationTransitionsAndReversal) {
  VelocityReferencePlanner planner;
  constexpr double dt_s = 0.1;
  constexpr double max_acceleration = 1.0;
  constexpr double max_deceleration = 0.5;
  constexpr double max_jerk = 2.0;

  double previous_acceleration = 0.0;
  double previous_velocity = 0.0;
  for (int index = 0; index < 50; ++index) {
    const auto state = planner.update(0.12, dt_s, max_acceleration, max_deceleration, max_jerk);
    EXPECT_LE(std::abs(state.reference_acceleration_mps2), max_acceleration + 1e-12);
    EXPECT_LE(std::abs(state.reference_jerk_mps3), max_jerk + 1e-12);
    EXPECT_GE(state.reference_velocity_mps, previous_velocity - 1e-12);
    EXPECT_LE(state.reference_velocity_mps, 0.12 + 1e-12);
    EXPECT_NEAR(state.reference_velocity_mps - previous_velocity,
                0.5 * (previous_acceleration + state.reference_acceleration_mps2) * dt_s,
                1e-12);
    previous_velocity = state.reference_velocity_mps;
    previous_acceleration = state.reference_acceleration_mps2;
  }

  bool crossed_zero = false;
  double previous_reference = planner.state().reference_velocity_mps;
  for (int index = 0; index < 100; ++index) {
    const auto state = planner.update(-0.12, dt_s, max_acceleration, max_deceleration, max_jerk);
    const double active_limit = crossed_zero ? max_acceleration : max_deceleration;
    EXPECT_LE(std::abs(state.reference_acceleration_mps2), active_limit + 1e-12);
    EXPECT_LE(std::abs(state.reference_jerk_mps3), max_jerk + 1e-12);
    EXPECT_LE(state.reference_velocity_mps, previous_reference + 1e-12);
    EXPECT_GE(state.reference_velocity_mps, -0.12 - 1e-12);
    if (state.reference_velocity_mps == 0.0) crossed_zero = true;
    previous_reference = state.reference_velocity_mps;
    previous_acceleration = state.reference_acceleration_mps2;
  }
  EXPECT_TRUE(crossed_zero);
  EXPECT_LE(previous_acceleration, 0.0);
}

TEST(VelocityReferencePlannerTest, JerkLimitedArrivalEndsVelocityAndAccelerationTogether) {
  VelocityReferencePlanner planner;
  constexpr double dt_s = 0.01;
  constexpr double target = 0.12;
  constexpr double max_acceleration = 1.0;
  constexpr double max_deceleration = 0.5;
  constexpr double max_jerk = 2.0;

  double previous_acceleration = 0.0;
  double previous_velocity = 0.0;
  bool reached_target = false;
  for (int index = 0; index < 1000; ++index) {
    const auto state = planner.update(target, dt_s, max_acceleration, max_deceleration,
                                      max_jerk);
    EXPECT_LE(std::abs(state.reference_acceleration_mps2), max_acceleration + 1e-10);
    EXPECT_LE(std::abs(state.reference_jerk_mps3), max_jerk + 1e-10);
    EXPECT_GE(state.reference_velocity_mps, previous_velocity - 1e-10);
    EXPECT_LE(state.reference_velocity_mps, target + 1e-10);
    if (state.reference_velocity_mps == target) {
      EXPECT_DOUBLE_EQ(state.reference_acceleration_mps2, 0.0);
      EXPECT_LE(std::abs(previous_acceleration), max_jerk * dt_s + 1e-10);
      reached_target = true;
      break;
    }
    previous_velocity = state.reference_velocity_mps;
    previous_acceleration = state.reference_acceleration_mps2;
  }
  EXPECT_TRUE(reached_target);
}

TEST(VelocityReferencePlannerTest, FractionalBrakingRampArrivesWithoutJerkSpike) {
  // 1.5 / (4 * 0.01) = 37.5 ticks. The old cubic search missed this
  // landing and dropped the full 1.5 m/s^2 in one tick (150 m/s^3).
  for (const double sign : {-1.0, 1.0}) {
    VelocityReferencePlanner planner;
    planner.reset(sign * 1.5);
    auto previous = planner.state();
    for (int tick = 0; tick < 140; ++tick) {
      const auto next = planner.update(0.0, 0.01, 1.0, 1.5, 4.0);
      EXPECT_GE(sign * next.reference_velocity_mps, 0.0);
      EXPECT_LE(sign * next.reference_acceleration_mps2, 1e-12);
      EXPECT_LE(std::abs(next.reference_acceleration_mps2), 1.5);
      EXPECT_LE(std::abs(next.reference_jerk_mps3), 4.0 + 1e-10);
      EXPECT_NEAR(next.reference_velocity_mps - previous.reference_velocity_mps,
                  0.005 * (previous.reference_acceleration_mps2 +
                           next.reference_acceleration_mps2), 1e-12);
      previous = next;
    }
    EXPECT_DOUBLE_EQ(previous.reference_velocity_mps, 0.0);
    EXPECT_DOUBLE_EQ(previous.reference_acceleration_mps2, 0.0);
  }
}

TEST(VelocityReferencePlannerTest, RetargetInsideStoppingDistanceUnwindsAtBoundedJerk) {
  for (const double sign : {-1.0, 1.0}) {
    VelocityReferencePlanner planner;
    for (int tick = 0; tick < 25; ++tick) {
      planner.update(sign * 1.5, 0.01, 1.0, 1.5, 4.0);
    }
    const double target = planner.state().reference_velocity_mps + sign * 0.001;
    for (int tick = 0; tick < 150; ++tick) {
      const auto next = planner.update(target, 0.01, 1.0, 1.5, 4.0);
      EXPECT_LE(std::abs(next.reference_jerk_mps3), 4.0 + 1e-10);
    }
    EXPECT_DOUBLE_EQ(planner.state().reference_velocity_mps, target);
    EXPECT_DOUBLE_EQ(planner.state().reference_acceleration_mps2, 0.0);
  }
}

TEST(RateControllerCoreTest, MatchedReferenceFilterIsUsedForVelocityPError) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_velocity_mps = 0.05;
  ConfigPid::values.velocity_gain_per_s = 1.0;
  ConfigPid::values.velocity_feedback_cutoff_hz = 2.0;
  ConfigPid::values.planner_max_acceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_deceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_jerk_mps3 = 1.0;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.run_steps(24, 1.0 / 400.0);
  ASSERT_FALSE(h.telemetry().empty());
  const auto& ramp = h.telemetry().back();
  EXPECT_LE(ramp.outer.reference.filtered,
            ramp.plan.reference_velocity_mps + 1e-12);
  EXPECT_NEAR(ramp.outer.pi.p_mps2,
              ConfigPid::values.velocity_gain_per_s *
                  (ramp.outer.reference.filtered - ramp.outer.estimate_mps()),
              1e-12);

  h.runner().setActualSpeedSps(ConfigPid::values.drive_max_velocity_mps /
                               Config::meters_per_step);
  h.run_steps(2400, 1.0 / 400.0);
  const auto& steady = h.telemetry().back();
  EXPECT_NEAR(steady.plan.reference_velocity_mps, ConfigPid::values.drive_max_velocity_mps, 1e-9);
  EXPECT_NEAR(steady.outer.reference.filtered,
              ConfigPid::values.drive_max_velocity_mps, 1e-4);
  EXPECT_NEAR(steady.outer.estimate_mps(),
              ConfigPid::values.drive_max_velocity_mps, 1e-4);
  EXPECT_NEAR(steady.outer.error_mps(), 0.0, 1e-4);
}

TEST(RateControllerCoreTest, MatchedReferenceFilterTracksAnIdealReferenceTrajectory) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_velocity_mps = 0.05;
  ConfigPid::values.velocity_gain_per_s = 1.0;
  ConfigPid::values.velocity_feedback_cutoff_hz = 2.0;
  ConfigPid::values.planner_max_acceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_deceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_jerk_mps3 = 1.0;

  RateControllerHarness harness;
  RateControllerHarness reference_capture;
  reference_capture.setJoystick(1.0, 0.0);
  harness.setJoystick(1.0, 0.0);
  constexpr double tick_dt_s = 1.0 / 400.0;
  constexpr int ticks_per_outer_update = 4;
  constexpr int outer_updates = 80;
  reference_capture.run_steps(outer_updates * ticks_per_outer_update, tick_dt_s);
  std::vector<double> reference_trajectory;
  reference_trajectory.reserve(outer_updates);
  for (int outer_index = 0; outer_index < outer_updates; ++outer_index) {
    reference_trajectory.push_back(
        reference_capture.telemetry()[(outer_index + 1) * ticks_per_outer_update - 1]
            .plan.reference_velocity_mps);
  }
  for (int outer_index = 0; outer_index < outer_updates; ++outer_index) {
    SCOPED_TRACE(outer_index);
    harness.runner().setActualSpeedSps(reference_trajectory[outer_index] /
                                       Config::meters_per_step);
    harness.run_steps(ticks_per_outer_update, tick_dt_s);
    const auto& telemetry = harness.telemetry().back();
    if (outer_index < 2) continue;  // first observer sample seeds its counter.
    EXPECT_NEAR(telemetry.plan.reference_velocity_mps, reference_trajectory[outer_index], 1e-9);
    // Both paths intentionally lag the raw planner trajectory by the same
    // poles. The invariant being tested here is that an ideal measured
    // trajectory does not create a spurious P error, not that either filtered
    // signal equals the unfiltered reference sample.
    EXPECT_NEAR(telemetry.outer.reference.filtered,
                telemetry.outer.estimate_mps(), 3e-4);
    EXPECT_NEAR(telemetry.outer.error_mps(), 0.0, 3e-4);
  }
}

TEST(RateControllerCoreTest, RuntimePidGenerationUpdatesFixedTrim) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  RateControllerHarness harness;
  harness.run_steps(4, 1.0 / 400.0);
  EXPECT_DOUBLE_EQ(harness.telemetry().back().attitude.final_pitch_target_deg, 0.0);

  ConfigPidValues updated = ConfigPid::numeric_values();
  updated.fixed_com_trim_deg = -0.5;
  ASSERT_NO_THROW(ConfigPid::apply_numeric(updated));
  harness.run_steps(1, 1.0 / 400.0);
  EXPECT_DOUBLE_EQ(harness.telemetry().back().active_pid.fixed_com_trim_deg, -0.5);
  EXPECT_LT(harness.telemetry().back().attitude.final_pitch_target_deg, 0.0);
  EXPECT_GT(harness.telemetry().back().attitude.final_pitch_target_deg, -0.025);
  harness.run_steps(40, 1.0 / 400.0);
  EXPECT_NEAR(harness.telemetry().back().attitude.final_pitch_target_deg, -0.5, 1e-9);
}

TEST(InputServiceTest, ExternalCommandFallsBackButXboxPriorityClearsIt) {
  sil::JoystickInputArbiter arbiter;
  const auto start = std::chrono::steady_clock::now();
  const ipc::JoystickCommandPayload external{0.4, -0.2};

  arbiter.accept_external(external, false, start);
  EXPECT_DOUBLE_EQ(arbiter.resolve(false, {0.0, 0.0}, start + std::chrono::milliseconds(1)).forward,
                   0.4);

  arbiter.accept_external(external, true, start + std::chrono::milliseconds(2));
  const JoyCmd xbox{0.1, 0.3};
  const JoyCmd selected = arbiter.resolve(true, xbox, start + std::chrono::milliseconds(3));
  EXPECT_DOUBLE_EQ(selected.forward, xbox.forward);
  EXPECT_DOUBLE_EQ(selected.turn, xbox.turn);

  const JoyCmd after_xbox = arbiter.resolve(false, {0.0, 0.0}, start + std::chrono::milliseconds(4));
  EXPECT_DOUBLE_EQ(after_xbox.forward, 0.0);
  EXPECT_DOUBLE_EQ(after_xbox.turn, 0.0);

  arbiter.accept_external(external, false, start + std::chrono::milliseconds(5));
  EXPECT_DOUBLE_EQ(arbiter.resolve(false, {0.0, 0.0}, start + std::chrono::milliseconds(100)).turn,
                   -0.2);

  // Dashboard heartbeats refresh the nonzero command; neutral is an explicit
  // release and must clear it immediately.
  arbiter.accept_external(external, false, start + std::chrono::milliseconds(105));
  EXPECT_DOUBLE_EQ(arbiter.resolve(false, {0.0, 0.0}, start + std::chrono::milliseconds(106)).forward,
                   0.4);

  arbiter.accept_external({0.0, 0.0}, false, start + std::chrono::milliseconds(107));
  const JoyCmd after_release =
      arbiter.resolve(false, {0.0, 0.0}, start + std::chrono::milliseconds(108));
  EXPECT_DOUBLE_EQ(after_release.forward, 0.0);
  EXPECT_DOUBLE_EQ(after_release.turn, 0.0);

  arbiter.accept_external(external, false, start + std::chrono::milliseconds(300));
  const JoyCmd before_watchdog =
      arbiter.resolve(false, {0.0, 0.0}, start + std::chrono::milliseconds(549));
  EXPECT_DOUBLE_EQ(before_watchdog.forward, 0.4);

  const JoyCmd expired = arbiter.resolve(false, {0.0, 0.0}, start + std::chrono::milliseconds(551));
  EXPECT_DOUBLE_EQ(expired.forward, 0.0);
  EXPECT_DOUBLE_EQ(expired.turn, 0.0);

  arbiter.accept_external({std::numeric_limits<double>::quiet_NaN(), 0.0}, false,
                          start + std::chrono::milliseconds(300));
  EXPECT_DOUBLE_EQ(arbiter.resolve(false, {0.0, 0.0}, start + std::chrono::milliseconds(301)).forward,
                   0.0);
}

TEST(InputServiceTest, DisabledLocalXboxPreservesExternalControlAndWatchdog) {
  struct Capture {
    std::mutex mutex;
    JoyCmd last{0.0, 0.0};
    int count{0};
    static void dispatch(void* ctx, MsgId id, const void* payload) {
      if (id != MsgId::JoystickCommand) return;
      auto* self = static_cast<Capture*>(ctx);
      std::lock_guard lock(self->mutex);
      self->last = unpack_payload<MsgId::JoystickCommand>(payload);
      ++self->count;
    }
    JoyCmd latest() {
      std::lock_guard lock(mutex);
      return last;
    }
    int total() {
      std::lock_guard lock(mutex);
      return count;
    }
  };

  Capture capture;
  ipc::MessageBus bus(&capture, &Capture::dispatch);
  sil::InputService service(bus);
  service.start();

  service.on_message<MsgId::ExternalJoystickCommand>({0.4, -0.2});
  EXPECT_DOUBLE_EQ(capture.latest().forward, 0.4);
  EXPECT_DOUBLE_EQ(capture.latest().turn, -0.2);

  // Worker ticks must not switch to a local Xbox source or clobber the active command.
  const int count_after_send = capture.total();
  const auto tick_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while (capture.total() <= count_after_send && std::chrono::steady_clock::now() < tick_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_GT(capture.total(), count_after_send);
  EXPECT_DOUBLE_EQ(capture.latest().forward, 0.4);
  EXPECT_DOUBLE_EQ(capture.latest().turn, -0.2);

  // Explicit neutral release clears immediately.
  service.on_message<MsgId::ExternalJoystickCommand>({0.0, 0.0});
  EXPECT_DOUBLE_EQ(capture.latest().forward, 0.0);
  EXPECT_DOUBLE_EQ(capture.latest().turn, 0.0);

  // Watchdog returns to neutral if external updates stop.
  service.on_message<MsgId::ExternalJoystickCommand>({0.3, 0.1});
  EXPECT_DOUBLE_EQ(capture.latest().forward, 0.3);
  const auto watchdog_deadline =
      std::chrono::steady_clock::now() + sil::kExternalJoystickWatchdog + std::chrono::milliseconds(300);
  while ((capture.latest().forward != 0.0 || capture.latest().turn != 0.0) &&
         std::chrono::steady_clock::now() < watchdog_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_DOUBLE_EQ(capture.latest().forward, 0.0);
  EXPECT_DOUBLE_EQ(capture.latest().turn, 0.0);

  service.stop();
}

TEST(RateControllerCoreTest, ZeroInputsStayNearZero) {
  ScopedConfigPidRestore restore;
  ConfigPid::values.fixed_com_trim_deg = 0.0;
  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  h.run_steps(120, 1.0 / 400.0);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-3);
  EXPECT_NEAR(h.runner().lastRight(), 0.0, 1e-3);
}

TEST(RateControllerCoreTest, MissingImuPublishesSafeTelemetryAndZeroCommand) {
  RateControllerHarness h;
  h.setJoystick(1.0, 0.5);
  h.tick(1.0 / 400.0, 2500);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-9);
  EXPECT_NEAR(h.runner().lastRight(), 0.0, 1e-9);
  EXPECT_EQ(h.telemetry().back().status.fault_flags, ControllerFaultNoImu);
  EXPECT_EQ(h.telemetry().back().command.flags, ControllerSaturationNone);
}

TEST(RateControllerCoreTest, MotorOutputPrecedesMatchingTelemetryAcrossFaultAndRearm) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 1000.0;
  RateControllerCore core;
  int outputs = 0;
  int reports = 0;
  double left = 0.0;
  double right = 0.0;
  Telemetry latest;
  core.setMotorOutputs([&](double l, double r) {
    EXPECT_EQ(outputs, reports);
    ++outputs;
    left = l;
    right = r;
  });
  core.setTelemetrySink([&](const Telemetry& sample) {
    EXPECT_EQ(outputs, ++reports);
    EXPECT_DOUBLE_EQ(left, sample.command.common_sps + sample.command.turn_sps);
    EXPECT_DOUBLE_EQ(right, sample.command.common_sps - sample.command.turn_sps);
    latest = sample;
  });

  using namespace std::chrono_literals;
  const auto start = std::chrono::steady_clock::time_point{};
  core.setJoystick({0.0, 0.25});
  core.step(0.0025, start);
  EXPECT_EQ(latest.status.fault_flags, ControllerFaultNoImu);
  core.pushImu({.angle_rad = 0.05, .t = start + 2500us});
  core.step(0.0025, start + 2500us);
  EXPECT_GT(left, 0.0);
  EXPECT_LT(right, 0.0);

  core.setMotorFeedback(0, 0, true);
  core.step(0.0025, start + 40ms);
  EXPECT_EQ(latest.status.fault_flags, ControllerFaultStaleImu | ControllerFaultActuator);
  EXPECT_DOUBLE_EQ(left, 0.0);
  EXPECT_DOUBLE_EQ(right, 0.0);
  core.setMotorFeedback(0, 0, false);
  core.pushImu({.angle_rad = -0.05, .t = start + 42500us});
  core.step(0.0025, start + 42500us);
  EXPECT_EQ(latest.status.fault_flags, ControllerFaultNone);
  EXPECT_LT(latest.command.common_sps, 0.0);
  EXPECT_EQ(outputs, 4);
  EXPECT_EQ(reports, 4);
}

TEST(RateControllerCoreGainAuditTest, PitchGainIsConnectedAndScalesOutput) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();

  ConfigPid::values.pitch_gain = 0.0;
  const double no_p = run_fresh_core_once(1.0 * M_PI / 180.0, 0.0);

  ConfigPid::values.pitch_gain = 1000.0;
  const double low_p = run_fresh_core_once(1.0 * M_PI / 180.0, 0.0);

  ConfigPid::values.pitch_gain = 2000.0;
  const double high_p = run_fresh_core_once(1.0 * M_PI / 180.0, 0.0);

  EXPECT_NEAR(no_p, 0.0, 1e-6);
  EXPECT_GT(low_p, 0.0);
  EXPECT_NEAR(high_p, 2.0 * low_p, std::abs(low_p) * 0.05);
}

TEST(RateControllerCoreGainAuditTest, PitchRateGainAdjustsKinematicRateFeedback) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_rate_gain = 100.0;
  const double low_damping = run_fresh_core_once(0.0, 0.2);
  ConfigPid::values.pitch_rate_gain = 200.0;
  const double high_damping = run_fresh_core_once(0.0, 0.2);
  EXPECT_GT(high_damping, low_damping);
  EXPECT_NEAR(high_damping - low_damping, 100.0 * 0.2, 1e-9);
}

TEST(RateControllerCoreGainAuditTest, PitchAccelerationGainConsumesImuPitchAcceleration) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_accel_gain = 4.0;

  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  h.setImu(0.0, 0.0, 2500, 25.0);
  h.tick(1.0 / 400.0, 2500);

  EXPECT_GT(h.runner().lastLeft(), 0.0);
  EXPECT_NEAR(h.runner().lastLeft(), h.runner().lastRight(), 1e-6);
}

TEST(RateControllerCoreStateFeedbackTest, IndependentTermsUseRobotForwardPolarity) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 1000.0;
  ConfigPid::values.pitch_rate_gain = 200.0;
  ConfigPid::values.pitch_accel_gain = 4.0;

  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  h.setImu(0.10, 0.20, 2500, 0.30);
  h.tick(1.0 / 400.0, 2500);

  ASSERT_FALSE(h.telemetry().empty());
  const auto& t = h.telemetry().back();
  const double active_rate_gain = 200.0;
  EXPECT_NEAR(t.command.feedback.pitch_sps, 100.0, 1e-9);
  EXPECT_NEAR(t.command.feedback.rate_sps, active_rate_gain * 0.20, 1e-9);
  EXPECT_NEAR(t.command.feedback.accel_sps, 1.2, 1e-9);
  const double expected = 100.0 + active_rate_gain * 0.20 + 1.2;
  EXPECT_NEAR(t.command.feedback.sum(), expected, 1e-9);
  EXPECT_NEAR(t.command.common_sps, expected, 1e-9);
  EXPECT_NEAR(h.runner().lastLeft(), h.runner().lastRight(), 1e-9);
  EXPECT_NEAR(h.runner().lastLeft(), expected, 1e-9);
  EXPECT_DOUBLE_EQ(t.active_pid.pitch_gain, 1000.0);
  EXPECT_NEAR(t.active_pid.pitch_rate_gain, active_rate_gain, 1e-12);
  EXPECT_DOUBLE_EQ(t.active_pid.pitch_accel_gain, 4.0);
}

TEST(RateControllerCoreStateFeedbackTest, GainsConsumeRadiansAndRadiansPerSecondWithoutDtScale) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 6000.0;
  ConfigPid::values.pitch_rate_gain = 350.0;

  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  const double pitch_rad = 1.0 * M_PI / 180.0;
  const double rate_rad_s = 1.0 * M_PI / 180.0;
  h.setImu(pitch_rad, rate_rad_s, 2500);
  h.tick(1.0 / 400.0, 2500);
  ASSERT_FALSE(h.telemetry().empty());
  const auto& first = h.telemetry().back();
  const double active_rate_gain = 350.0;
  const double expected = (6000.0 + active_rate_gain) * M_PI / 180.0;
  EXPECT_NEAR(first.command.feedback.pitch_sps, 6000.0 * M_PI / 180.0, 1e-12);
  EXPECT_NEAR(first.command.feedback.rate_sps,
              active_rate_gain * M_PI / 180.0, 1e-12);
  EXPECT_NEAR(first.command.common_sps, expected, 1e-12);

  h.setImu(pitch_rad, rate_rad_s, 7500);
  h.tick(1.0 / 200.0, 7500);
  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NEAR(h.telemetry().back().command.common_sps, expected, 1e-12);
}

TEST(RateControllerCoreStateFeedbackTest,
     HighAuthorityStepperTuneFeedsChassisRotationIntoFieldRate) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 173018.0;
  ConfigPid::values.pitch_rate_gain = 150.0;
  ConfigPid::values.balance_max_sps = 48000.0;

  const double full_compensation = -0.88 * Config::steps_per_rev / (2.0 * M_PI);
  const auto sample = [](double joy_forward, double pitch_deg, double rate_rad_s) {
    RateControllerHarness h;
    h.setJoystick(joy_forward, 0.0);
    h.setImu(0.0, 0.0, 2500);
    h.tick(1.0 / 400.0, 2500);
    h.setImu(pitch_deg * M_PI / 180.0, rate_rad_s, 5000);
    h.tick(1.0 / 400.0, 5000);
    EXPECT_FALSE(h.telemetry().empty());
    return h.telemetry().back();
  };

  // High pitch rate at small pitch must not activate negative rate feedback.
  for (const double sign : {1.0, -1.0}) {
    const auto upright_fast = sample(0.50 * sign, 3.0 * sign, 1.0 * sign);
    EXPECT_DOUBLE_EQ(upright_fast.active_pid.pitch_rate_gain, 150.0);
    EXPECT_NEAR(upright_fast.command.feedback.rate_sps, 150.0 * sign, 1e-9);

    const auto at_start = sample(0.50 * sign, 7.0 * sign, 1.0 * sign);
    EXPECT_NEAR(at_start.active_pid.pitch_rate_gain, 150.0, 1e-12);

    const auto midpoint = sample(0.50 * sign, 9.0 * sign, 0.20 * sign);
    EXPECT_NEAR(midpoint.active_pid.pitch_rate_gain,
                150.0 + 0.5 * full_compensation, 1e-12);

    const auto full = sample(0.10 * sign, 12.0 * sign, 0.20 * sign);
    EXPECT_NEAR(full.active_pid.pitch_rate_gain,
                150.0 + full_compensation, 1e-12);
    EXPECT_NEAR(full.command.feedback.rate_sps,
                (150.0 + full_compensation) * (0.20 * sign), 1e-9);

    const auto neutral_high_pitch = sample(0.0, 12.0 * sign, 0.20 * sign);
    EXPECT_DOUBLE_EQ(neutral_high_pitch.active_pid.pitch_rate_gain, 150.0);
  }
}

TEST(RateControllerCoreStateFeedbackTest, StateFeedbackDoesNotDependOnNestedPidProducts) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 700.0;
  ConfigPid::values.pitch_rate_gain = 300.0;

  const double positive = run_fresh_core_once(0.05, 0.0);
  const double negative = run_fresh_core_once(-0.05, 0.0);
  EXPECT_GT(positive, 0.0);
  EXPECT_LT(negative, 0.0);
  EXPECT_NEAR(positive, -negative, 1e-9);
}

TEST(RateControllerCoreTest, PlannedVelocityProducesDirectSignedDriveFeedforward) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.planner_max_acceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_deceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_jerk_mps3 = 1.0e9;

  const auto observe = [](double direction) {
    RateControllerHarness h;
    h.setJoystick(direction, 0.0);
    h.run_steps(400, 1.0 / 400.0);
    return h.telemetry().back();
  };

  const auto positive = observe(1.0);
  const auto negative = observe(-1.0);
  const double expected = ConfigPid::values.drive_max_velocity_mps / Config::meters_per_step;
  EXPECT_NEAR(positive.plan.reference_velocity_mps, ConfigPid::values.drive_max_velocity_mps, 1e-9);
  EXPECT_NEAR(positive.command.drive_sps, expected, 1e-9);
  EXPECT_NEAR(positive.command.feedback.sum(), 0.0, 1e-9);
  EXPECT_NEAR(positive.command.common_sps, expected, 1e-9);
  EXPECT_NEAR(negative.command.drive_sps, -expected, 1e-9);
  EXPECT_NEAR(negative.command.common_sps, -expected, 1e-9);
}

TEST(RateControllerCoreTest, DriveFeedforwardFollowsPlannedVelocityNotRawTarget) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.planner_max_acceleration_mps2 = 0.25;
  ConfigPid::values.planner_max_deceleration_mps2 = 0.25;
  ConfigPid::values.planner_max_jerk_mps3 = 1.0;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.run_steps(4, 1.0 / 400.0);
  ASSERT_FALSE(h.telemetry().empty());
  const auto& t = h.telemetry().back();
  const double raw_target_sps = ConfigPid::values.drive_max_velocity_mps / Config::meters_per_step;
  EXPECT_GT(t.plan.reference_velocity_mps, 0.0);
  EXPECT_LT(t.plan.reference_velocity_mps, ConfigPid::values.drive_max_velocity_mps);
  EXPECT_GT(t.command.drive_sps, 0.0);
  EXPECT_LT(t.command.drive_sps, raw_target_sps);
  EXPECT_NEAR(t.command.drive_sps,
              t.plan.reference_velocity_mps / Config::meters_per_step, 1e-9);
}

TEST(RateControllerCoreTest, BalanceCorrectionCanCancelAndReverseDriveFeedforward) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 100000.0;
  ConfigPid::values.planner_max_acceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_deceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_jerk_mps3 = 1.0e9;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.run_steps(400, 1.0 / 400.0);
  h.run_steps(4, 1.0 / 400.0, -0.03, 0.0);
  ASSERT_FALSE(h.telemetry().empty());
  const auto& t = h.telemetry().back();
  EXPECT_GT(t.command.drive_sps, 0.0);
  EXPECT_LT(t.command.feedback.sum(), 0.0);
  EXPECT_LT(t.command.common_sps, 0.0);
  EXPECT_NEAR(t.command.requested_sps,
              t.command.drive_sps + t.command.feedback.sum(), 1e-9);
}

TEST(RateControllerCoreTest, BalancePriorityTrimsTurnAtRail) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 100000.0;
  ConfigPid::values.balance_max_sps = 8000.0;

  RateControllerHarness h;
  h.setJoystick(0.0, 0.6);
  h.setImu(10.0 * M_PI / 180.0, 0.0, 2500);
  h.tick(1.0 / 400.0, 2500);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_LE(std::abs(h.runner().lastLeft()), ConfigPid::values.balance_max_sps);
  EXPECT_LE(std::abs(h.runner().lastRight()), ConfigPid::values.balance_max_sps);
  EXPECT_NEAR(h.telemetry().back().command.common_sps, ConfigPid::values.balance_max_sps, 1e-6);
  EXPECT_NEAR(h.telemetry().back().command.turn_sps, 0.0, 1e-6);
  EXPECT_NEAR(h.runner().lastLeft(), ConfigPid::values.balance_max_sps, 1e-6);
  EXPECT_NEAR(h.runner().lastRight(), ConfigPid::values.balance_max_sps, 1e-6);
}

TEST(RateControllerCoreTest, AccelerationOuterLoopRunsAtOneHundredHertzAndJerkLimitsForwardCommand) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_acceleration_mps2 = 1.5;
  ConfigPid::values.drive_max_deceleration_mps2 = 1.5;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.run_steps(3, 1.0 / 400.0);
  EXPECT_NEAR(h.telemetry().back().plan.reference_acceleration_mps2, 0.0, 1e-9);
  h.run_steps(1, 1.0 / 400.0);
  EXPECT_NEAR(h.telemetry().back().plan.reference_acceleration_mps2,
              ConfigPid::values.drive_max_acceleration_mps2, 1e-9);
  EXPECT_NEAR(h.telemetry().back().outer.pi.total_mps2(), 0.0, 1e-9);
  EXPECT_NEAR(h.telemetry().back().active_pid.fixed_com_trim_deg, 0.0, 1e-9);
  EXPECT_GT(h.telemetry().back().attitude.drive_pitch_target_deg, 0.0);
  EXPECT_GT(h.runner().lastLeft(), 0.0);
  EXPECT_GT(h.runner().lastRight(), 0.0);
  EXPECT_NEAR(h.runner().lastLeft(), h.runner().lastRight(), 1e-6);

  h.run_steps(96, 1.0 / 400.0);
  EXPECT_NEAR(h.telemetry().back().plan.reference_velocity_mps,
              ConfigPid::values.drive_max_velocity_mps, 1e-9);
  EXPECT_NEAR(h.telemetry().back().plan.reference_acceleration_mps2, 0.0, 1e-9);
  EXPECT_GT(h.runner().lastLeft(), 0.0);
  EXPECT_GT(h.runner().lastRight(), 0.0);
  EXPECT_NEAR(h.runner().lastLeft(), h.runner().lastRight(), 1e-6);
}

TEST(RateControllerCoreTest, OuterLoopUsesAccumulatedElapsedTimeUnderTickJitter) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_acceleration_mps2 = 1.5;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  uint64_t time_us = 0;
  for (const double dt_s : {0.003, 0.002, 0.004}) {
    time_us += static_cast<uint64_t>(std::llround(dt_s * 1e6));
    h.setImu(0.0, 0.0, time_us);
    h.tick(dt_s, time_us);
  }
  EXPECT_NEAR(h.telemetry().back().plan.reference_acceleration_mps2, 0.0, 1e-12);

  constexpr double kFinalDtS = 0.003;
  time_us += static_cast<uint64_t>(std::llround(kFinalDtS * 1e6));
  h.setImu(0.0, 0.0, time_us);
  h.tick(kFinalDtS, time_us);
  EXPECT_NEAR(h.telemetry().back().plan.reference_acceleration_mps2,
              ConfigPid::values.drive_max_acceleration_mps2, 1e-12);
}

TEST(RateControllerCoreTest, LeakyVelocityIntegralHasSignedBoundedContribution) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.planner_max_acceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_deceleration_mps2 = 1.0;
  ConfigPid::values.planner_max_jerk_mps3 = 1.0e9;
  ConfigPid::values.velocity_gain_per_s = 2.0;
  ConfigPid::values.velocity_i_gain_per_s2 = 1.0;
  ConfigPid::values.velocity_i_leak_time_s = 2.0;
  ConfigPid::values.velocity_i_acceleration_limit_mps2 = 0.10;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.run_steps(400, 1.0 / 400.0);
  ASSERT_FALSE(h.telemetry().empty());
  const auto& positive = h.telemetry().back();
  ASSERT_TRUE(positive.outer.observer.valid);
  EXPECT_GT(positive.outer.error_mps(), 0.0);
  EXPECT_GT(positive.outer.pi.p_mps2, 0.0);
  EXPECT_GT(positive.outer.pi.i_mps2, 0.0);
  EXPECT_LE(std::abs(positive.outer.pi.i_mps2), 0.10 + 1e-12);
  EXPECT_LE(std::abs(positive.outer.pi.integral_mps_s), 0.10 + 1e-12);

  h.runner().setActualSpeedSps(12000.0);
  h.setJoystick(0.0, 0.0);
  h.run_steps(40, 1.0 / 400.0);
  const auto& negative_error = h.telemetry().back();
  EXPECT_LT(negative_error.outer.error_mps(), 0.0);
  EXPECT_LT(negative_error.outer.pi.p_mps2, 0.0);
}

TEST(RateControllerCoreTest, OuterLoopUsesPreviousBalanceTickForAntiWindup) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_rate_gain = 20000.0;
  ConfigPid::values.velocity_i_gain_per_s2 = 1.0;
  constexpr double dt = 1.0 / 400.0;
  for (const double sign : {-1.0, 1.0}) {
    RateControllerHarness h;
    h.runner().setActualSpeedSps(sign * 1000.0);
    h.run_steps(6, dt);
    // Saturate tick seven only. Tick eight gets the first valid encoder delta.
    h.run_steps(1, dt, 0.0, sign);
    ASSERT_TRUE(h.telemetry().back().command.saturated);
    h.run_steps(1, dt);
    const auto& blocked = h.telemetry().back();
    EXPECT_FALSE(blocked.command.saturated);
    EXPECT_TRUE(blocked.outer.observer.valid);
    EXPECT_TRUE(blocked.outer.pi.anti_windup);
    EXPECT_DOUBLE_EQ(blocked.outer.pi.integral_mps_s, 0.0);

    h.run_steps(4, dt);
    const auto& resumed = h.telemetry().back().outer;
    EXPECT_FALSE(resumed.pi.anti_windup);
    EXPECT_LT(sign * resumed.pi.integral_mps_s, 0.0);
  }
}

TEST(RateControllerCoreTest, InvalidVelocityObserverGatesFeedbackAndClearsIntegral) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.velocity_gain_per_s = 1.0;
  ConfigPid::values.velocity_i_gain_per_s2 = 1.0;
  ConfigPid::values.velocity_i_leak_time_s = 2.0;
  ConfigPid::values.velocity_i_acceleration_limit_mps2 = 0.25;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.run_steps(300, 1.0 / 400.0);
  ASSERT_TRUE(h.telemetry().back().outer.observer.valid);
  EXPECT_GT(std::abs(h.telemetry().back().outer.pi.integral_mps_s), 0.0);

  h.runner().setActualSteps(1'000'000.0);
  h.run_steps(4, 1.0 / 400.0);
  const auto& invalid = h.telemetry().back();
  EXPECT_FALSE(invalid.outer.observer.valid);
  EXPECT_FALSE(invalid.outer.observer.valid);
  EXPECT_NEAR(invalid.outer.pi.total_mps2(), 0.0, 1e-12);
  EXPECT_NEAR(invalid.outer.pi.i_mps2, 0.0, 1e-12);
  EXPECT_NEAR(invalid.outer.pi.integral_mps_s, 0.0, 1e-12);
}

TEST(RateControllerCoreTest, PlannerAndFeedbackShareOuterAccelerationAuthority) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.planner_max_acceleration_mps2 = 2.0;
  ConfigPid::values.planner_max_deceleration_mps2 = 2.0;
  ConfigPid::values.planner_max_jerk_mps3 = 1.0e9;
  ConfigPid::values.velocity_gain_per_s = 20.0;
  ConfigPid::values.velocity_i_gain_per_s2 = 1.0;
  ConfigPid::values.velocity_i_leak_time_s = 1.0;
  ConfigPid::values.velocity_i_acceleration_limit_mps2 = 0.5;
  ConfigPid::values.outer_pitch_limit_deg = 2.0;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.runner().setActualSpeedSps(-4000.0);
  h.run_steps(200, 1.0 / 400.0);
  const auto& telemetry = h.telemetry().back();
  const double authority = Config::g0 * std::tan(2.0 * M_PI / 180.0);
  EXPECT_TRUE(telemetry.outer.limited);
  EXPECT_NEAR(std::abs(telemetry.outer.command_mps2), authority, 1e-9);
  EXPECT_LE(std::abs(telemetry.outer.command_mps2), authority + 1e-12);
  EXPECT_TRUE(telemetry.outer.pi.anti_windup || telemetry.outer.pi.limited);
}

TEST(RateControllerCoreTest, NineHertzCompletedStepObserverPhaseRemainsBelowSixtyFiveDegrees) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.velocity_damping_per_s = 8.0;
  constexpr double kControlDtS = 1.0 / 400.0;
  constexpr double kOuterDtS = 1.0 / 100.0;
  constexpr double kFrequencyHz = 9.0;
  constexpr double kAmplitudeSps = 3000.0;
  constexpr int kTicks = 2000;
  constexpr int kWarmupTicks = 400;

  RateControllerHarness h;
  std::vector<double> requested_velocity;
  std::vector<double> observed_velocity;
  std::vector<double> feedback_acceleration;
  for (int tick = 0; tick < kTicks; ++tick) {
    const uint64_t time_us = static_cast<uint64_t>((tick + 1) * 2500);
    const double time_s = static_cast<double>(time_us) / 1e6;
    const double velocity = kAmplitudeSps * std::sin(2.0 * M_PI * kFrequencyHz * time_s);
    h.runner().setActualSpeedSps(velocity);
    h.setImu(0.0, 0.0, time_us);
    h.tick(kControlDtS, time_us);
    if (tick >= kWarmupTicks && (tick + 1) % 4 == 0) {
      requested_velocity.push_back(velocity);
      observed_velocity.push_back(h.telemetry().back().outer.observer.axle.measured);
      feedback_acceleration.push_back(
          h.telemetry().back().outer.pi.total_mps2());
    }
  }

  ASSERT_GT(requested_velocity.size(), 300U);
  const ControllerSineFit source_fit =
      fit_controller_sine(requested_velocity, kOuterDtS, kFrequencyHz);
  const ControllerSineFit response_fit =
      fit_controller_sine(observed_velocity, kOuterDtS, kFrequencyHz);
  EXPECT_GT(response_fit.amplitude, 100.0);
  EXPECT_LT(controller_phase_lag_deg(source_fit, response_fit), 65.0);
  for (size_t index = 0; index < feedback_acceleration.size(); ++index) {
    EXPECT_TRUE(std::isfinite(observed_velocity[index]));
    EXPECT_TRUE(std::isfinite(feedback_acceleration[index]));
    EXPECT_NEAR(feedback_acceleration[index],
                -ConfigPid::values.velocity_damping_per_s * Config::meters_per_step *
                    observed_velocity[index],
                1e-12);
  }
  const auto [minimum, maximum] = std::minmax_element(observed_velocity.begin(),
                                                      observed_velocity.end());
  EXPECT_GT(*maximum, 0.0);
  EXPECT_LT(*minimum, 0.0);
  EXPECT_NEAR(*maximum, -*minimum, 0.05 * response_fit.amplitude);
}

TEST(RateControllerCoreTest, AccelerationRequestBrakesThroughZeroBeforeReversing) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_acceleration_mps2 = 1.5;
  ConfigPid::values.drive_max_deceleration_mps2 = 0.5;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.run_steps(40, 1.0 / 400.0);
  ASSERT_NEAR(h.telemetry().back().plan.reference_velocity_mps,
              ConfigPid::values.drive_max_velocity_mps, 1e-9);

  h.setJoystick(-1.0, 0.0);
  h.run_steps(4, 1.0 / 400.0);
  EXPECT_GT(h.telemetry().back().plan.reference_velocity_mps, 0.0);
  EXPECT_LT(h.telemetry().back().plan.reference_velocity_mps,
            ConfigPid::values.drive_max_velocity_mps);
  bool reached_zero = false;
  bool accelerated_opposite = false;
  for (int index = 0; index < 200; ++index) {
    h.run_steps(4, 1.0 / 400.0);
    const auto& state = h.telemetry().back();
    if (std::abs(state.plan.reference_velocity_mps) <= 1e-12) {
      reached_zero = true;
      EXPECT_NEAR(state.plan.reference_acceleration_mps2, 0.0, 1e-12);
    }
    if (reached_zero && state.plan.reference_velocity_mps < -1e-12) {
      accelerated_opposite = true;
      break;
    }
  }
  EXPECT_TRUE(reached_zero);
  EXPECT_TRUE(accelerated_opposite);
}

TEST(RateControllerCoreTest, PositiveAndNegativeAccelerationRequestsProduceSymmetricPitchReferences) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_acceleration_mps2 = 1.5;
  ConfigPid::values.drive_max_deceleration_mps2 = 1.5;

  const auto run_direction = [](double direction) {
    RateControllerHarness h;
    h.setJoystick(direction, 0.0);
    h.runner().setActualSpeedSps(0.0);
    h.run_steps(8, 1.0 / 400.0);
    return h.telemetry().back();
  };

  const auto positive_telemetry = run_direction(1.0);
  const auto negative_telemetry = run_direction(-1.0);
  EXPECT_GT(positive_telemetry.plan.reference_velocity_mps, 0.0);
  EXPECT_LT(negative_telemetry.plan.reference_velocity_mps, 0.0);
  EXPECT_NEAR(positive_telemetry.outer.pi.total_mps2(), 0.0, 1e-9);
  EXPECT_NEAR(negative_telemetry.outer.pi.total_mps2(), 0.0, 1e-9);
  EXPECT_GT(positive_telemetry.attitude.drive_pitch_target_deg, 0.0);
  EXPECT_LT(negative_telemetry.attitude.drive_pitch_target_deg, 0.0);
  EXPECT_NEAR(positive_telemetry.attitude.drive_pitch_target_deg,
              -negative_telemetry.attitude.drive_pitch_target_deg, 1e-6);
}

TEST(RateControllerCoreTest, TargetAccelerationPitchFeedForwardMatchesPlantPolarity) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_acceleration_mps2 = 1.5;
  ConfigPid::values.drive_max_deceleration_mps2 = 1.5;

  const auto run_direction = [](double direction) {
    RateControllerHarness h;
    h.setJoystick(direction, 0.0);
    h.runner().setActualSpeedSps(0.0);
    h.run_steps(8, 1.0 / 400.0);
    return h.telemetry().back();
  };

  const auto positive = run_direction(1.0);
  const auto negative = run_direction(-1.0);
  const double expected_pitch_deg = ConfigPid::values.outer_pitch_limit_deg;
  EXPECT_GT(positive.plan.reference_acceleration_mps2, 0.0);
  EXPECT_LT(negative.plan.reference_acceleration_mps2, 0.0);
  EXPECT_NEAR(positive.outer.pi.total_mps2(), 0.0, 1e-9);
  EXPECT_NEAR(negative.outer.pi.total_mps2(), 0.0, 1e-9);
  EXPECT_NEAR(positive.attitude.drive_pitch_target_deg, expected_pitch_deg, 1e-6);
  EXPECT_NEAR(negative.attitude.drive_pitch_target_deg, -expected_pitch_deg, 1e-6);
}

TEST(RateControllerCoreTest, CorrectedAxleVelocityRemovesPitchOnlyCompletedStepMotion) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  constexpr double kPitchRateRadS = 0.4;
  constexpr double kStepsPerRad = Config::steps_per_rev / (2.0 * M_PI);

  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  // q = u - r theta: fixed axle motion therefore has qdot = -r thetadot.
  h.runner().setActualSpeedSps(-kStepsPerRad * kPitchRateRadS);
  for (int i = 0; i < 400; ++i) {
    const uint64_t time_us = static_cast<uint64_t>((i + 1) * 2500);
    const double pitch = kPitchRateRadS * static_cast<double>(time_us) / 1e6;
    h.setImu(pitch, kPitchRateRadS, time_us);
    h.tick(1.0 / 400.0, time_us);
  }

  const auto& t = h.telemetry().back();
  EXPECT_GT(std::abs(t.outer.observer.raw_sps), 100.0);
  // At 1/32, the completed-step quantization is twice as fine in distance
  // per pulse but the same raw SPS fixture still leaves a small residual in
  // this synthetic pitch-only sequence. Keep the assertion tied to the
  // physical conversion without making it an exact-zero quantization test.
  EXPECT_NEAR(t.outer.observer.axle.measured, 0.0, 10.0);
}

TEST(RateControllerCoreTest, CorrectedAxleVelocityUsesWrappedPitchDifference) {
  const double delta = rate_controller_detail::wrap_angle_delta(-358.0 * M_PI / 180.0);
  EXPECT_NEAR(delta, 2.0 * M_PI / 180.0, 1e-12);
  EXPECT_NEAR(rate_controller_detail::wrap_angle_delta(-delta), -delta, 1e-12);
}

TEST(RateControllerCoreTest, CorrectedVelocityUpdatesEveryFourTicksWithSymmetricMotion) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();

  const auto observe_step = [](double completed_steps) {
    RateControllerHarness h;
    h.run_steps(4, 1.0 / 400.0);
    h.runner().setActualSteps(completed_steps);
    h.run_steps(3, 1.0 / 400.0);
    EXPECT_NEAR(h.telemetry().back().outer.observer.axle.measured, 0.0, 1e-12);
    h.run_steps(1, 1.0 / 400.0);
    return h.telemetry().back().outer.observer.axle.measured;
  };

  const double positive = observe_step(40.0);
  const double negative = observe_step(-40.0);
  EXPECT_GT(positive, 0.0);
  EXPECT_LT(negative, 0.0);
  EXPECT_NEAR(positive, -negative, 1e-12);
}

TEST(RateControllerCoreTest, CorrectedVelocityRejectsCompletedStepCounterReset) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();

  RateControllerHarness h;
  h.run_steps(4, 1.0 / 400.0);
  h.runner().setActualSteps(40.0);
  h.run_steps(4, 1.0 / 400.0);
  ASSERT_GT(h.telemetry().back().outer.observer.axle.measured, 0.0);

  h.runner().setActualSteps(1'000'000.0);
  h.run_steps(4, 1.0 / 400.0);
  EXPECT_NEAR(h.telemetry().back().outer.observer.raw_sps, 0.0, 1e-12);
  EXPECT_NEAR(h.telemetry().back().outer.observer.axle.measured, 0.0, 1e-12);
}

TEST(RateControllerCoreTest, CounterResetReseedsBothFilterPathsWithoutRestartingPlanner) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.planner_max_jerk_mps3 = 1.0;
  ConfigPid::values.velocity_gain_per_s = 1.0;
  ConfigPid::values.velocity_i_gain_per_s2 = 1.0;
  for (const double cutoff : {1.0, static_cast<double>(Config::fc_velocity_hz)}) {
    ConfigPid::values.velocity_feedback_cutoff_hz = cutoff;
    for (const double sign : {-1.0, 1.0}) {
      RateControllerHarness h;
      h.setJoystick(sign, 0.0);
      h.run_steps(40, 1.0 / 400.0);
      const double before = h.telemetry().back().plan.reference_velocity_mps;

      h.runner().setActualSteps(sign * 1'000'000.0);
      h.run_steps(4, 1.0 / 400.0);
      const auto& reset = h.telemetry().back();
      EXPECT_FALSE(reset.outer.observer.valid);
      EXPECT_DOUBLE_EQ(reset.outer.pi.integral_mps_s, 0.0);
      EXPECT_GT(sign * (reset.plan.reference_velocity_mps - before), 0.0);

      h.runner().setActualSpeedSps(sign * 500.0);
      h.run_steps(4, 1.0 / 400.0);
      const auto& seeded = h.telemetry().back();
      EXPECT_TRUE(seeded.outer.observer.valid);
      EXPECT_NEAR(seeded.outer.observer.axle.filtered, sign * 500.0, 1e-10);
      EXPECT_DOUBLE_EQ(seeded.outer.observer.acceleration_sps2, 0.0);
      EXPECT_DOUBLE_EQ(seeded.outer.reference.filtered, seeded.plan.reference_velocity_mps);
      EXPECT_NEAR(seeded.outer.error_mps(),
                  seeded.plan.reference_velocity_mps - sign * 500.0 * Config::meters_per_step, 1e-12);
    }
  }
}

TEST(RateControllerCoreTest, ReloadClearsPlannerAndPiButPreservesMeasuredVelocity) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.velocity_gain_per_s = 1.0;
  ConfigPid::values.velocity_i_gain_per_s2 = 1.0;
  ConfigPid::values.planner_max_jerk_mps3 = 1.0;
  RateControllerHarness h;
  h.runner().setActualSpeedSps(500.0);
  h.setJoystick(1.0, 0.0);
  h.run_steps(40, 1.0 / 400.0);
  const auto before = h.telemetry().back();
  ASSERT_TRUE(before.plan.jerk_limited);
  ASSERT_NE(before.outer.pi.integral_mps_s, 0.0);

  ConfigPid::apply_numeric(ConfigPid::numeric_values());
  h.run_steps(1, 1.0 / 400.0);  // Between outer-loop updates.
  const auto& reloaded = h.telemetry().back();
  EXPECT_TRUE(reloaded.outer.observer.valid);
  EXPECT_DOUBLE_EQ(reloaded.outer.observer.axle.filtered, before.outer.observer.axle.filtered);
  EXPECT_DOUBLE_EQ(reloaded.plan.reference_velocity_mps, 0.0);
  EXPECT_DOUBLE_EQ(reloaded.outer.reference.filtered, 0.0);
  EXPECT_DOUBLE_EQ(reloaded.outer.error_mps(), -before.outer.estimate_mps());
  EXPECT_DOUBLE_EQ(reloaded.outer.pi.integral_mps_s, 0.0);
  EXPECT_DOUBLE_EQ(reloaded.outer.pi.total_mps2(), 0.0);
  EXPECT_FALSE(reloaded.plan.jerk_limited);
  EXPECT_DOUBLE_EQ(reloaded.command.drive_sps, 0.0);
}

TEST(RateControllerCoreTest, AccelerationRequestIsJerkLimitedAndVelocityDampingBrakes) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_acceleration_mps2 = 1.5;
  ConfigPid::values.drive_max_deceleration_mps2 = 1.5;
  ConfigPid::values.velocity_damping_per_s = 2.0;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.run_steps(8, 1.0 / 400.0);
  EXPECT_NEAR(h.telemetry().back().plan.reference_acceleration_mps2, 1.5, 1e-9);
  h.runner().setActualSpeedSps(4000.0);
  h.run_steps(8, 1.0 / 400.0);
  EXPECT_LT(h.telemetry().back().outer.pi.total_mps2(), 0.0);
}

TEST(RateControllerCoreTest, FixedTrimAtEquilibriumIsImmediateOnFirstTickAndRearm) {
  ScopedConfigPidRestore restore;
  for (const double sign : {-1.0, 1.0}) {
    set_zeroed_gain_audit_config();
    ConfigPid::values.fixed_com_trim_deg = sign * 3.0;
    ConfigPid::values.pitch_gain = 152500.0;
    RateControllerHarness h;
    const double equilibrium = units::deg_to_rad(sign * 3.0);
    for (int attempt = 0; attempt < 2; ++attempt) {
      h.run_steps(1, 0.0025, equilibrium);
      const auto& t = h.telemetry().back();
      EXPECT_EQ(t.status.fault_flags, ControllerFaultNone);
      EXPECT_NEAR(t.attitude.final_pitch_target_deg, sign * 3.0, 1e-9);
      EXPECT_NEAR(t.attitude.pitch_error_deg, 0.0, 1e-9);
      EXPECT_NEAR(t.command.common_sps, 0.0, 1e-9);
      // Body tilt still trips the physical cutoff even when trim reduces lean.
      h.run_steps(1, 0.0025, units::deg_to_rad(sign * (Config::fallover_shutdown_deg + 1.0)));
      EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
      EXPECT_DOUBLE_EQ(h.runner().lastLeft(), 0.0);
    }
  }
}

TEST(RateControllerCoreTest, RotationFeedforwardUsesLeanRelativeToFixedTrim) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.balance_max_sps = 48000.0;
  ConfigPid::values.pitch_rate_gain = 175.0;
  for (const double sign : {-1.0, 1.0}) {
    ConfigPid::values.fixed_com_trim_deg = sign * 3.0;
    RateControllerHarness h;
    h.setJoystick(sign, 0.0);
    h.run_steps(1, 0.0025, units::deg_to_rad(sign * 3.0));
    h.run_steps(1, 0.0025, units::deg_to_rad(sign * 9.0));
    EXPECT_DOUBLE_EQ(h.telemetry().back().active_pid.pitch_rate_gain, 175.0);
    h.run_steps(1, 0.0025, units::deg_to_rad(-sign * 6.0));
    EXPECT_NEAR(h.telemetry().back().active_pid.pitch_rate_gain,
                175.0 - 0.5 * 0.88 * Config::steps_per_rev / (2.0 * units::kPi), 1e-9);
  }
}

TEST(RateControllerCoreTest, FixedTrimIsConstantDuringDriftCommandsAndSaturation) {
  ScopedConfigPidRestore restore;
  for (const double sign : {-1.0, 1.0}) {
    set_zeroed_gain_audit_config();
    ConfigPid::values.fixed_com_trim_deg = sign * 0.25;
    ConfigPid::values.adaptive_com_trim_gain_deg_per_mps_s = 4.0;  // Inert v12 field.
    ConfigPid::values.pitch_gain = 100000.0;
    RateControllerHarness h;
    h.runner().setActualSpeedSps(sign * 100.0);
    h.run_steps(1600, 1.0 / 400.0);
    h.setJoystick(sign, 0.0);
    h.run_steps(100, 1.0 / 400.0, sign * 10.0 * M_PI / 180.0);
    ASSERT_NE(h.telemetry().back().command.flags & ControllerSaturationBalance, 0u);
    for (const auto& t : h.telemetry()) {
      EXPECT_DOUBLE_EQ(t.active_pid.fixed_com_trim_deg, sign * 0.25);
    }
    const auto& t = h.telemetry().back();
    EXPECT_NEAR(t.attitude.final_pitch_target_deg, t.attitude.drive_pitch_target_deg + sign * 0.25, 1e-6);
  }
}

TEST(RateControllerCoreTest, CombinedMotionAndFixedTrimRespectPitchRail) {
  ScopedConfigPidRestore restore;
  for (const double sign : {-1.0, 1.0}) {
    set_zeroed_gain_audit_config();
    ConfigPid::values.fixed_com_trim_deg = sign * (Config::max_motion_pitch_setpoint_deg - 1.0);
    ConfigPid::values.velocity_gain_per_s = 200.0;
    RateControllerHarness h;
    h.setJoystick(sign, 0.0);
    h.runner().setActualSpeedSps(-sign * 4000.0);
    h.run_steps(2500, 1.0 / 400.0);  // Allow the near-rail trim to settle.
    const auto& t = h.telemetry().back();
    EXPECT_NEAR(t.attitude.drive_pitch_target_deg, sign * 4.0, 1e-6);
    EXPECT_NEAR(t.attitude.final_pitch_target_deg, sign * Config::max_motion_pitch_setpoint_deg, 1e-6);
    EXPECT_NE(t.command.flags & ControllerSaturationPitch, 0u);
  }
}

TEST(RateControllerCoreTest, CommandPitchClampsToMotionLimit) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.drive_max_acceleration_mps2 = 1.5;
  ConfigPid::values.velocity_damping_per_s = 200.0;

  RateControllerHarness h;
  h.setJoystick(1.0, 0.0);
  h.runner().setActualSpeedSps(4000.0);
  h.run_steps(400, 1.0 / 400.0);
  const double expected_limit_deg =
      std::atan2(ConfigPid::values.drive_max_acceleration_mps2, Config::g0) * 180.0 / M_PI;
  const auto& telemetry = h.telemetry().back();
  EXPECT_NEAR(std::abs(telemetry.attitude.drive_pitch_target_deg), 4.0, 1e-6);
  EXPECT_TRUE(telemetry.outer.limited);
  EXPECT_TRUE(telemetry.outer.pitchTargetLimited());
  EXPECT_GT(std::abs(telemetry.outer.raw_mps2),
            Config::g0 * std::tan(4.0 * M_PI / 180.0));
  EXPECT_NEAR(std::abs(telemetry.outer.command_mps2),
              Config::g0 * std::tan(4.0 * M_PI / 180.0), 1e-9);
  EXPECT_GT(expected_limit_deg, 4.0);
  EXPECT_NEAR(telemetry.active_pid.fixed_com_trim_deg, 0.0, 1e-6);
}

TEST(RateControllerCoreTest, StaleImuCommandsZeroAndPreservesComTrim) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 100000.0;
  ConfigPid::values.fixed_com_trim_deg = -0.25;

  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  h.runner().setActualSpeedSps(100.0);
  h.run_steps(800, 1.0 / 400.0);
  ASSERT_DOUBLE_EQ(h.telemetry().back().active_pid.fixed_com_trim_deg, -0.25);
  h.tick(1.0 / 400.0, 3'000'000);

  EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NEAR(h.runner().lastRight(), 0.0, 1e-6);
  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultStaleImu, 0u);
  h.setJoystick(0.0, 0.0);
  h.setImu(0.0, 0.0, 3'002'500);
  h.tick(1.0 / 400.0, 3'002'500);
  EXPECT_DOUBLE_EQ(h.telemetry().back().active_pid.fixed_com_trim_deg, -0.25);
}

TEST(RateControllerCoreTest, FalloverResetPreservesComTrimUntilRearm) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.fixed_com_trim_deg = -0.25;

  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  h.runner().setActualSpeedSps(100.0);
  h.run_steps(800, 1.0 / 400.0);
  ASSERT_DOUBLE_EQ(h.telemetry().back().active_pid.fixed_com_trim_deg, -0.25);

  h.setImu(55.0 * M_PI / 180.0, 0.0, 2'002'500);
  h.tick(1.0 / 400.0, 2'002'500);
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
  EXPECT_DOUBLE_EQ(h.telemetry().back().active_pid.fixed_com_trim_deg, -0.25);

  h.runner().setActualSpeedSps(0.0);
  h.setImu(0.0, 0.0, 2'005'000);
  h.tick(1.0 / 400.0, 2'005'000);
  EXPECT_EQ(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
  EXPECT_DOUBLE_EQ(h.telemetry().back().active_pid.fixed_com_trim_deg, -0.25);
}

TEST(RateControllerCoreTest, FutureImuBeyondClockToleranceCommandsZero) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 100000.0;

  RateControllerHarness h;
  h.setImu(1.0 * M_PI / 180.0, 0.0, 2500);
  h.tick(1.0 / 400.0, 2500);
  ASSERT_GT(std::abs(h.runner().lastLeft()), 1.0);

  h.setImu(0.0, 0.0, 10'000);
  h.tick(1.0 / 400.0, 5000);

  EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NEAR(h.runner().lastRight(), 0.0, 1e-6);
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFutureImu, 0u);
}

TEST(RateControllerCoreTest, FalloverAndActuatorFaultCommandZero) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 100000.0;

  RateControllerHarness h;
  h.setImu(1.0 * M_PI / 180.0, 0.0, 2500);
  h.tick(1.0 / 400.0, 2500);
  ASSERT_GT(std::abs(h.runner().lastLeft()), 1.0);
  h.setImu(24.0 * M_PI / 180.0, 0.0, 5000);
  h.tick(1.0 / 400.0, 5000);
  EXPECT_EQ(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);

  h.setImu(55.0 * M_PI / 180.0, 0.0, 7500);
  h.tick(1.0 / 400.0, 7500);
  EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
  EXPECT_EQ(h.telemetry().back().command.flags, ControllerSaturationNone);

  h.setImu(-24.0 * M_PI / 180.0, 0.0, 10'000);
  h.tick(1.0 / 400.0, 10'000);
  EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);

  h.setImu(1.0 * M_PI / 180.0, 40.0 * M_PI / 180.0, 12'500);
  h.tick(1.0 / 400.0, 12'500);
  EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);

  h.setImu(1.0 * M_PI / 180.0, 0.0, 15'000);
  h.tick(1.0 / 400.0, 15'000);
  EXPECT_EQ(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);

  h.setActuatorFault(true);
  h.tick(1.0 / 400.0, 17'500);
  EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultActuator, 0u);
}

TEST(RateControllerCoreTest, FalloverRecoveryRequiresLiveForwardCommand) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 10000.0;

  for (const double pitch_deg : {26.0, -26.0, 67.0, -67.0}) {
    RateControllerHarness h;
    h.setJoystick(0.0, 0.0);
    h.setImu(pitch_deg * M_PI / 180.0, 0.0, 2500);
    h.tick(1.0 / 400.0, 2500);
    EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-6) << pitch_deg;
    EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u)
        << pitch_deg;
  }

  for (const auto command : {JoyCmd{0.0, 1.0}, JoyCmd{Config::deadzone * 0.5, 0.0}}) {
    RateControllerHarness h;
    h.setJoystick(command.forward, command.turn);
    h.setImu(67.0 * M_PI / 180.0, 0.0, 2500);
    h.tick(1.0 / 400.0, 2500);
    EXPECT_NEAR(h.runner().lastLeft(), 0.0, 1e-6);
    EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
  }
}

TEST(RateControllerCoreTest, ForwardCommandEnablesSymmetricFalloverRecoveryAuthority) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 10000.0;

  const auto recovery_output = [](double direction) {
    RateControllerHarness h;
    h.setJoystick(direction * 0.10, 0.0);
    h.setImu(direction * 67.0 * M_PI / 180.0, 0.0, 2500);
    h.tick(1.0 / 400.0, 2500);
    EXPECT_EQ(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
    return h.runner().lastLeft();
  };

  const double positive_output = recovery_output(1.0);
  const double negative_output = recovery_output(-1.0);
  EXPECT_GT(positive_output, 0.0);
  EXPECT_LT(negative_output, 0.0);
  EXPECT_NEAR(positive_output, -negative_output, 1e-3);
}

TEST(RateControllerCoreTest, FalloverRecoveryRequiresLowRateAndStopsOnRelease) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 10000.0;

  RateControllerHarness moving;
  moving.setJoystick(0.10, 0.0);
  moving.setImu(67.0 * M_PI / 180.0, 31.0 * M_PI / 180.0, 2500);
  moving.tick(1.0 / 400.0, 2500);
  EXPECT_NEAR(moving.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NE(moving.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);

  RateControllerHarness released;
  released.setJoystick(0.10, 0.0);
  released.setImu(67.0 * M_PI / 180.0, 0.0, 2500);
  released.tick(1.0 / 400.0, 2500);
  ASSERT_GT(std::abs(released.runner().lastLeft()), 1.0);

  released.setJoystick(0.0, 0.0);
  released.setImu(67.0 * M_PI / 180.0, 0.0, 5000);
  released.tick(1.0 / 400.0, 5000);
  EXPECT_NEAR(released.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NEAR(released.runner().lastRight(), 0.0, 1e-6);
  EXPECT_NE(released.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
}

TEST(RateControllerCoreTest, HeldCommandUsesInternalFalloverRecoveryPath) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 10000.0;

  RateControllerHarness h;
  h.setJoystick(0.10, 0.0);
  h.setImu(0.0, 0.0, 2500);
  h.tick(1.0 / 400.0, 2500);
  ASSERT_EQ(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);

  // The restored production behavior treats a nonzero forward command as an
  // explicit fallover-recovery request. The internal shutdown still applies
  // after command release, while a held command may rearm the controller.
  h.setImu(55.0 * M_PI / 180.0, 0.0, 5000);
  h.tick(1.0 / 400.0, 5000);
  EXPECT_EQ(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
  EXPECT_GT(h.runner().lastLeft(), 0.0);

  h.setImu(55.0 * M_PI / 180.0, 0.0, 7500);
  h.tick(1.0 / 400.0, 7500);
  EXPECT_EQ(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
  EXPECT_GT(h.runner().lastLeft(), 0.0);

  // Releasing the command invokes the internal shutdown again.
  h.setJoystick(0.0, 0.0);
  h.setImu(55.0 * M_PI / 180.0, 0.0, 10000);
  h.tick(1.0 / 400.0, 10000);
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);

  // A fresh high-angle rearm is limited to the known fallen geometry; the
  // 40--60 degree band is continuation authority for an already-armed catch.
  h.setJoystick(0.10, 0.0);
  h.setImu(55.0 * M_PI / 180.0, 0.0, 12500);
  h.tick(1.0 / 400.0, 12500);
  EXPECT_NE(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);

  h.setImu(67.0 * M_PI / 180.0, 0.0, 15000);
  h.tick(1.0 / 400.0, 15000);
  EXPECT_EQ(h.telemetry().back().status.fault_flags & ControllerFaultFallover, 0u);
  EXPECT_GT(h.runner().lastLeft(), 0.0);
}

TEST(RateControllerCoreTest, HighPitchRecoveryRequiresCorrectCommandDirectionAndInwardContinuation) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 10000.0;

  RateControllerHarness wrong_direction;
  wrong_direction.setJoystick(-0.25, 0.0);
  wrong_direction.setImu(67.0 * M_PI / 180.0, 0.0, 2500);
  wrong_direction.tick(1.0 / 400.0, 2500);
  EXPECT_NE(wrong_direction.telemetry().back().status.fault_flags &
                ControllerFaultFallover,
            0u);

  RateControllerHarness recovering;
  recovering.setJoystick(0.25, 0.0);
  recovering.setImu(67.0 * M_PI / 180.0, 0.0, 2500);
  recovering.tick(1.0 / 400.0, 2500);
  ASSERT_EQ(recovering.telemetry().back().status.fault_flags &
                ControllerFaultFallover,
            0u);

  // Inward motion at 50 degrees retains authority through the ordinary
  // shutdown region.  A clear outward return at the same angle inhibits it.
  recovering.setImu(50.0 * M_PI / 180.0, -20.0 * M_PI / 180.0, 5000);
  recovering.tick(1.0 / 400.0, 5000);
  EXPECT_EQ(recovering.telemetry().back().status.fault_flags &
                ControllerFaultFallover,
            0u);
  recovering.setImu(50.0 * M_PI / 180.0, 10.0 * M_PI / 180.0, 7500);
  recovering.tick(1.0 / 400.0, 7500);
  EXPECT_NE(recovering.telemetry().back().status.fault_flags &
                ControllerFaultFallover,
            0u);
}

TEST(RateControllerCoreTest, ImuAndActuatorFaultsOverrideFalloverRecoveryCommand) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.pitch_gain = 10000.0;

  RateControllerHarness stale;
  stale.setJoystick(0.10, 0.0);
  stale.setImu(67.0 * M_PI / 180.0, 0.0, 2500);
  stale.tick(1.0 / 400.0, 40'000);
  EXPECT_NEAR(stale.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NE(stale.telemetry().back().status.fault_flags & ControllerFaultStaleImu, 0u);

  RateControllerHarness actuator;
  actuator.setJoystick(0.10, 0.0);
  actuator.setActuatorFault(true);
  actuator.setImu(-67.0 * M_PI / 180.0, 0.0, 2500);
  actuator.tick(1.0 / 400.0, 2500);
  EXPECT_NEAR(actuator.runner().lastLeft(), 0.0, 1e-6);
  EXPECT_NE(actuator.telemetry().back().status.fault_flags & ControllerFaultActuator, 0u);
}

TEST(RateControllerCoreTest, SteeringSplitsWheelCommands) {
  RateControllerHarness h;
  h.setJoystick(0.0, 0.6);
  h.run_steps(120, 1.0 / 400.0);

  EXPECT_LT(h.runner().lastRight(), h.runner().lastLeft());
  EXPECT_NE(h.runner().lastLeft(), h.runner().lastRight());
}

TEST(RateControllerCoreTest, SmallResidualVelocityProducesOnlySmallCorrectivePitchRef) {
  ScopedConfigPidRestore restore;
  RateControllerHarness h;
  ConfigPid::values.fixed_com_trim_deg = 0.0;
  h.setJoystick(0.0, 0.0);
  h.run_steps(40, 1.0 / 400.0);

  h.runner().setActualSpeedSps(50.0);
  h.run_steps(80, 1.0 / 400.0);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_LT(h.telemetry().back().outer.error_mps(), 0.0);
  EXPECT_LT(h.telemetry().back().outer.pi.total_mps2(), 0.0);
  EXPECT_LT(std::abs(h.telemetry().back().attitude.final_pitch_target_deg), 1.0);
}

TEST(RateControllerCoreTest, LargeResidualVelocityIsBrakedWithoutCommand) {
  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  h.run_steps(40, 1.0 / 400.0);

  h.runner().setActualSpeedSps(4000.0);
  h.run_steps(80, 1.0 / 400.0);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_LT(h.telemetry().back().outer.error_mps(), 0.0);
  EXPECT_LT(h.telemetry().back().outer.pi.total_mps2(), 0.0);
  EXPECT_GT(std::abs(h.telemetry().back().attitude.final_pitch_target_deg), 1e-3);
  EXPECT_LE(std::abs(h.telemetry().back().attitude.drive_pitch_target_deg),
            ConfigPid::values.outer_pitch_limit_deg + 0.1);
}

TEST(RateControllerCoreTest, VelocityPitchAuthorityIsExplicitAndSymmetric) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.velocity_damping_per_s = 16.0;
  ConfigPid::values.velocity_pitch_limit_deg = 4.0;

  const auto observe = [](double speed_sps) {
    RateControllerHarness h;
    h.setJoystick(0.0, 0.0);
    h.run_steps(40, 1.0 / 400.0);
    h.runner().setActualSpeedSps(speed_sps);
    h.run_steps(80, 1.0 / 400.0);
    return h.telemetry().back();
  };

  const auto positive = observe(4000.0);
  const auto negative = observe(-4000.0);
  EXPECT_LT(positive.outer.raw_mps2, 0.0);
  EXPECT_GT(negative.outer.raw_mps2, 0.0);
  EXPECT_NEAR(positive.outer.command_mps2,
              -negative.outer.command_mps2, 1e-9);
  EXPECT_NEAR(positive.attitude.drive_pitch_target_deg,
              -negative.attitude.drive_pitch_target_deg, 1e-6);
  EXPECT_TRUE(positive.outer.limited);
  EXPECT_TRUE(negative.outer.limited);
  EXPECT_LE(std::abs(positive.attitude.drive_pitch_target_deg), 4.0 + 1e-6);
  EXPECT_LE(std::abs(negative.attitude.drive_pitch_target_deg), 4.0 + 1e-6);
}

TEST(RateControllerCoreTest, NegativeResidualVelocityProducesPositiveCatchPitchRef) {
  RateControllerHarness h;
  h.setJoystick(0.0, 0.0);
  h.run_steps(40, 1.0 / 400.0);

  h.runner().setActualSpeedSps(-400.0);
  h.run_steps(80, 1.0 / 400.0);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_GT(h.telemetry().back().outer.error_mps(), 0.0);
  EXPECT_GT(h.telemetry().back().outer.pi.total_mps2(), 0.0);
}

TEST(RateControllerCoreTest, CorrectedVelocityDampingAffectsTelemetryWhenCommanded) {
  ScopedConfigPidRestore restore;
  ConfigPid::values.drive_max_velocity_mps = 0.3;
  RateControllerHarness h;
  h.setJoystick(0.2, 0.0);
  h.run_steps(40, 1.0 / 400.0);

  constexpr double kMeasuredVelocitySps = 1234.0;
  h.runner().setActualSpeedSps(kMeasuredVelocitySps);
  // Allow the 100 Hz completed-step observer and the configured outer
  // feedback pole to settle before checking the feedback sign.  This keeps
  // the assertion about the controller algebra independent of the root
  // configuration's chosen cutoff.
  h.run_steps(400, 1.0 / 400.0);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_GT(h.telemetry().back().plan.reference_velocity_mps, 0.0);
  EXPECT_GT(h.telemetry().back().outer.observer.axle.measured, 0.0);
  EXPECT_LT(h.telemetry().back().outer.pi.total_mps2(), 0.0);
  EXPECT_NE(h.telemetry().back().attitude.final_pitch_target_deg, 0.0);
}

TEST(ControlServiceTest, UsesZeroCorrectedAxleVelocityWhenNoFeedbackExists) {
  ControlServiceHarness h;
  h.sendJoystick(0.2, 0.0);

  for (int i = 0; i < 200; ++i) {
    const uint64_t sim_time_us = static_cast<uint64_t>((i + 1) * 2500);
    h.step_with_imu(1.0 / 400.0, sim_time_us);
  }

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_GT(h.telemetry().back().motion.reference_velocity_mps, 0.0);
  EXPECT_FALSE(h.telemetry().back().motion.velocity_feedback_valid);
  EXPECT_NEAR(h.telemetry().back().observer.corrected_axle_velocity_sps, 0.0, 1e-6);
}

TEST(ImuServiceTest, ConditionsRawImuAndPreservesRawVectors) {
  ImuServiceHarness h;
  const double pitch_rad = 4.0 * M_PI / 180.0;
  ipc::ImuRawPayload raw{};
  raw.gyr = {0.1, 0.0, 0.3};
  raw.acc = accel_for_pitch(pitch_rad);

  for (int sample = 0;
       sample <= static_cast<int>(4.0 * Config::sampling_hz); ++sample) {
    raw.timestamp_us = 123456 + static_cast<uint64_t>(sample * 1200);
    h.publish_raw(raw);
  }

  ASSERT_EQ(h.fused_samples().size(),
            static_cast<size_t>(4.0 * Config::sampling_hz) + 1u);
  EXPECT_DOUBLE_EQ(h.fused_samples().front().pitch_rad, 0.0);
  const auto& fused = h.fused_samples().back();
  EXPECT_TRUE(fused.estimate_valid);
  EXPECT_NEAR(fused.pitch_rad, pitch_rad, 1e-4);
  EXPECT_NEAR(fused.pitch_rate_rad_s, 0.0, 3e-6);
  EXPECT_NEAR(fused.pitch_accel_rad_s2, 0.0, 2e-5);
  EXPECT_EQ(fused.acc, raw.acc);
  EXPECT_EQ(fused.gyr, raw.gyr);
  EXPECT_EQ(fused.timestamp_us, raw.timestamp_us);
}

TEST(ControlServiceTest, InvalidEstimateImmediatelyClearsImuAndSafeZeroesNextTick) {
  ControlServiceHarness h;
  h.step_with_imu(1.0 / 400.0, 2500, 5.0 * M_PI / 180.0);
  ASSERT_FALSE(h.motor_targets().empty());
  ASSERT_NE(h.motor_targets().back().left_sps, 0.0);

  h.step_with_imu(1.0 / 400.0, 5000, 0.0, 0.0, 0.0, 0.0, false);
  ASSERT_GE(h.motor_targets().size(), 2u);
  EXPECT_EQ(h.motor_targets().back().left_sps, 0.0);
  EXPECT_EQ(h.motor_targets().back().right_sps, 0.0);
  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NE(h.telemetry().back().controller_fault_flags & ControllerFaultNoImu, 0u);
}

TEST(ImuServiceTest, MotorFeedbackCannotAffectPureImuPitch) {
  ImuServiceHarness without_feedback;
  ImuServiceHarness with_feedback;
  ipc::ImuRawPayload raw{};
  raw.acc = accel_for_pitch(6.0 * M_PI / 180.0);

  for (int sample = 0; sample <= 10; ++sample) {
    raw.timestamp_us = 2000 + static_cast<uint64_t>(sample * 2000);
    ipc::MotorFeedbackPayload feedback{};
    feedback.left_actual_steps = sample * sample * 1000;
    feedback.right_actual_steps = sample * sample * 1000;
    with_feedback.publish_feedback(feedback);
    without_feedback.publish_raw(raw);
    with_feedback.publish_raw(raw);
  }

  ASSERT_FALSE(without_feedback.fused_samples().empty());
  ASSERT_EQ(without_feedback.fused_samples().size(), with_feedback.fused_samples().size());
  const auto& expected = without_feedback.fused_samples().back();
  const auto& actual = with_feedback.fused_samples().back();
  ASSERT_TRUE(expected.estimate_valid);
  ASSERT_TRUE(actual.estimate_valid);
  EXPECT_EQ(actual.pitch_rad, expected.pitch_rad);
  EXPECT_EQ(actual.pitch_rate_rad_s, expected.pitch_rate_rad_s);
  EXPECT_EQ(actual.pitch_accel_rad_s2, expected.pitch_accel_rad_s2);
}

TEST(ControlServiceTest, KeepsMotorSpeedProxyOutOfCorrectedVelocity) {
  ControlServiceHarness h;
  h.sendJoystick(0.2, 0.0);

  for (int i = 0; i < 200; ++i) {
    const uint64_t sim_time_us = static_cast<uint64_t>((i + 1) * 2500);
    h.sendMotorFeedback(200.0, 46.0, 123.0, 0, 0);
    h.step_with_imu(1.0 / 400.0, sim_time_us);
  }

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NEAR(h.telemetry().back().observer.corrected_axle_velocity_sps, 0.0, 1e-6);
  EXPECT_NEAR(h.telemetry().back().observer.raw_completed_velocity_sps, 0.0, 1e-6);
  EXPECT_GT(h.telemetry().back().motion.reference_velocity_mps, 0.0);
  EXPECT_TRUE(h.telemetry().back().motion.velocity_feedback_valid);
  EXPECT_EQ(h.telemetry().back().motors.left_actual_steps, 0);
  EXPECT_EQ(h.telemetry().back().motors.right_actual_steps, 0);
}

TEST(ControlServiceTest, VelocityObserverSeedsWithoutCounterSpike) {
  ControlServiceHarness h;
  h.sendJoystick(0.0, 0.0);
  h.sendMotorFeedback(0.0, 0.0, 0.0, 0, 0);

  h.step_with_imu(1.0 / 400.0, 2500);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NEAR(h.telemetry().back().observer.corrected_axle_velocity_sps, 0.0, 1e-6);

  for (int i = 1; i <= 8; ++i) {
    h.sendMotorFeedback(0.0, 0.0, 1000.0, 0, 0);
    h.step_with_imu(1.0 / 400.0, static_cast<uint64_t>((i + 1) * 2500));
  }
  EXPECT_NEAR(h.telemetry().back().observer.corrected_axle_velocity_sps, 0.0, 1e-6);
}

TEST(ControlServiceTest, VelocityObserverRejectsDifferentialTurningSteps) {
  ControlServiceHarness h;
  h.sendJoystick(0.0, 0.5);
  h.sendMotorFeedback(0.0, 0.0, 0.0, 0, 0);
  for (int i = 1; i <= 8; ++i) {
    h.step_with_imu(1.0 / 400.0, static_cast<uint64_t>(i * 2500));
  }
  h.sendMotorFeedback(0.0, 0.0, 0.0, 100, -100);
  for (int i = 9; i <= 16; ++i) {
    h.step_with_imu(1.0 / 400.0, static_cast<uint64_t>(i * 2500));
  }

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NEAR(h.telemetry().back().observer.raw_completed_velocity_sps, 0.0, 1e-6);
  EXPECT_NEAR(h.telemetry().back().observer.corrected_axle_velocity_sps, 0.0, 1e-6);
}

TEST(ControlServiceTest, UsesFilteredPitchRateForControlAndKeepsRawGyroForDiagnostics) {
  ControlServiceHarness h;
  h.sendJoystick(0.0, 0.0);
  h.step_with_imu(1.0 / 400.0, 2500, 0.0, 0.25, 1.0);

  ASSERT_FALSE(h.telemetry().empty());
  EXPECT_NEAR(h.telemetry().back().attitude.pitch_rate_dps, 0.25 * 180.0 / M_PI, 1e-3);
  EXPECT_NEAR(h.telemetry().back().imu.filtered_pitch_rate_dps, 0.25 * 180.0 / M_PI, 1e-3);
  EXPECT_NEAR(h.telemetry().back().imu.gyro_pitch_rate_dps, 1.0 * 180.0 / M_PI, 1e-3);
}

TEST(ControlServiceTest, TelemetryCarriesImuDiagnostics) {
  ControlServiceHarness h;
  h.sendJoystick(0.0, 0.0);

  const double angle_rad = 5.0 * M_PI / 180.0;
  const double gyro_rad_s = 0.2;
  h.step_with_imu(1.0 / 400.0, 2500, angle_rad, gyro_rad_s);

  ASSERT_FALSE(h.telemetry().empty());
  const auto& t = h.telemetry().back();
  EXPECT_NEAR(t.imu.raw_acc_pitch_deg, 5.0, 0.1);
  EXPECT_NEAR(t.imu.fused_pitch_deg, 5.0, 0.1);
  EXPECT_NEAR(t.imu.gyro_pitch_rate_dps, gyro_rad_s * 180.0 / M_PI, 0.1);
}

TEST(ControlServiceTest, InvalidEstimateClearsFusedTelemetryAndKeepsRawSample) {
  ControlServiceHarness h;
  h.step_with_imu(1.0 / 400.0, 2500, 0.1, 0.2);
  h.step_with_imu(1.0 / 400.0, 5000, -0.1, -0.2, -0.3, 0.0, false);

  ASSERT_EQ(h.telemetry().size(), 2u);
  const auto& t = h.telemetry().back();
  EXPECT_NE(t.controller_fault_flags & ControllerFaultNoImu, 0u);
  EXPECT_NEAR(t.imu.raw_acc_pitch_deg, -0.1 * 180.0 / M_PI, 1e-4);
  EXPECT_NEAR(t.imu.gyro_pitch_rate_dps, -0.3 * 180.0 / M_PI, 1e-4);
  EXPECT_EQ(t.imu.fused_pitch_deg, 0.0);
  EXPECT_EQ(t.imu.filtered_pitch_rate_dps, 0.0);
}

TEST(ControlServiceTest, MotorTelemetryUsesTargetsOnlyUntilFirstFeedback) {
  ControlServiceHarness h;
  h.step_with_imu(1.0 / 400.0, 2500, 0.02);
  ASSERT_FALSE(h.telemetry().empty());
  const auto initial = h.telemetry().back().motors;
  EXPECT_NE(initial.left_target_sps, 0.0);
  EXPECT_EQ(initial.left_slewed_sps, initial.left_target_sps);
  EXPECT_EQ(initial.right_slewed_sps, initial.right_target_sps);
  EXPECT_EQ(initial.motor_update_dt_ms, 0.0);

  h.sendMotorFeedback(0.0, 0.0, 0.0, -123, 87, 2.5, -160.0, 120.0, ActuatorSaturationLeftSlew);
  h.step_with_imu(1.0 / 400.0, 5000, -0.02);
  const auto& motors = h.telemetry().back().motors;
  EXPECT_EQ(motors.left_target_sps, h.motor_targets().back().left_sps);
  EXPECT_EQ(motors.left_slewed_sps, -160.0);
  EXPECT_EQ(motors.right_slewed_sps, 120.0);
  EXPECT_EQ(motors.left_actual_steps, -123);
  EXPECT_EQ(motors.right_actual_steps, 87);
  EXPECT_EQ(motors.motor_update_dt_ms, 2.5);
  EXPECT_EQ(motors.actuator_saturation_flags, ActuatorSaturationLeftSlew);
}

TEST(ControlServiceTest, FixedTrimAliasesAndRetiredFieldsRemainWireCompatible) {
  ScopedConfigPidRestore restore;
  set_zeroed_gain_audit_config();
  ConfigPid::values.adaptive_com_trim_gain_deg_per_mps_s = 4.0;
  ConfigPid::values.pitch_gain = 100000.0;
  for (const double sign : {-1.0, 1.0}) {
    ConfigPid::values.fixed_com_trim_deg = sign * 0.25;
    ControlServiceHarness h;
    h.step_with_imu(1.0 / 400.0, 2500);
    // Oppose the lean so the motion target increases the balance demand.
    h.sendJoystick(-sign, 0.0);
    for (int tick = 2; tick <= 16; ++tick) {
      h.step_with_imu(1.0 / 400.0, tick * 2500, sign * 10.0 * M_PI / 180.0);
    }
    ASSERT_FALSE(h.telemetry().empty());
    const auto& t = h.telemetry().back();
    EXPECT_NE(t.controller_saturation_flags & ControllerSaturationBalance, 0u);
    EXPECT_EQ(t.active_pid.fixed_com_trim_deg, sign * 0.25);
    EXPECT_NEAR(t.attitude.final_pitch_target_deg,
                t.attitude.drive_pitch_target_deg + sign * 0.25, 1e-12);
    EXPECT_EQ(t.active_pid.adaptive_com_trim_enabled, 0.0);
  }
}

TEST(ControlServiceTest, TelemetryCarriesMonotonicSenderIdentityAndTiming) {
  ControlServiceHarness h;
  h.sendJoystick(0.0, 0.0);
  h.step_with_imu(1.0 / 400.0, 2500);
  h.step_with_imu(1.0 / 400.0, 5000);

  ASSERT_GE(h.telemetry().size(), 2U);
  const auto& first = h.telemetry()[h.telemetry().size() - 2];
  const auto& second = h.telemetry().back();
  EXPECT_NE(first.run_id, 0U);
  EXPECT_EQ(second.run_id, first.run_id);
  EXPECT_EQ(first.packet_seq + 1U, second.packet_seq);
  EXPECT_EQ(first.loop_seq + 1U, second.loop_seq);
  EXPECT_EQ(first.sender_monotonic_ns, 2'500'000U);
  EXPECT_EQ(second.sender_monotonic_ns, 5'000'000U);
}

TEST(ControlServiceTest, TelemetryCarriesOuterLoopBreakdownAndMotorFeedback) {
  ControlServiceHarness h;
  h.sendJoystick(0.2, 0.0);

  for (int i = 0; i < 80; ++i) {
    const uint64_t sim_time_us = static_cast<uint64_t>((i + 1) * 2500);
    h.sendMotorFeedback(140.0, 100.0, 120.0, 123, 87, 2.5, 160.0, 120.0,
                        ActuatorSaturationLeftSlew);
    h.step_with_imu(1.0 / 400.0, sim_time_us, 2.0 * M_PI / 180.0, 0.1);
  }

  ASSERT_FALSE(h.telemetry().empty());
  const auto& t = h.telemetry().back();
  EXPECT_GT(t.motion.reference_velocity_mps, 0.0);
  EXPECT_GT(t.motion.acceleration_raw_mps2, 0.0);
  EXPECT_GT(t.attitude.drive_pitch_target_deg, 0.0);
  EXPECT_NEAR(t.active_pid.fixed_com_trim_deg, ConfigPid::values.fixed_com_trim_deg, 1e-9);
  EXPECT_NE(t.attitude.pitch_error_deg, 0.0);
  EXPECT_NEAR(t.motors.left_slewed_sps, 160.0, 1e-3);
  EXPECT_NEAR(t.motors.right_slewed_sps, 120.0, 1e-3);
  EXPECT_EQ(t.motors.actuator_saturation_flags, ActuatorSaturationLeftSlew);
  EXPECT_EQ(t.motors.left_actual_steps, 123);
  EXPECT_EQ(t.motors.right_actual_steps, 87);
}

TEST(ServiceBusIntegrationTest, TickPublishesMotorTargetsAndImmediateMotorFeedback) {
  ServiceBusHarness h;
  h.sendJoystick(0.2, 0.0);

  h.sendStep(1.0 / 400.0, 2500);

  ASSERT_FALSE(h.motor_targets().empty());
  ASSERT_FALSE(h.feedback().empty());

  const auto expected = h.runner().getFeedbackSample();
  EXPECT_NEAR(h.feedback().back().left_slewed_sps, expected.left_slewed_sps, 1e-3);
  EXPECT_NEAR(h.feedback().back().right_slewed_sps, expected.right_slewed_sps, 1e-3);
  EXPECT_GE(h.feedback().back().update_dt_ms, 0.0);
  EXPECT_GE(h.feedback().back().feedback_age_ms, 0.0);
  EXPECT_EQ(h.feedback().back().left_actual_steps, expected.left_actual_steps);
  EXPECT_EQ(h.feedback().back().right_actual_steps, expected.right_actual_steps);
  EXPECT_EQ(h.feedback().back().actuator_saturation_flags,
            expected.actuator_saturation_flags);
}

}  // namespace
