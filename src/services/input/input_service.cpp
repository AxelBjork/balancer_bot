#include "services/input/input_service.h"
#include "services/main/config.h"

namespace sil {

InputService::InputService(ipc::MessageBus& bus)
    : bus_(bus) {
  // Local SDL Xbox polling is disabled; external joystick input remains
  // available via MsgId::ExternalJoystickCommand with the watchdog.
}

InputService::~InputService() {
  stop();
}

void InputService::start() {
  if (running_.exchange(true)) return;
  arbiter_.clear();
  worker_ = std::thread(&InputService::run, this);
}

void InputService::stop() {
  if (!running_.exchange(false)) return;
  arbiter_.clear();
  if (worker_.joinable()) {
    worker_.join();
  }
  publish_command({0.0, 0.0});
}

void InputService::accept_external_command(const ipc::JoystickCommandPayload& payload) {
  if (!running_.load(std::memory_order_acquire)) return;
  const auto now = std::chrono::steady_clock::now();
  arbiter_.accept_external(payload, false, now);

  if (!running_.load(std::memory_order_acquire)) {
    arbiter_.clear();
    return;
  }

  // Publish accepted external input immediately. The periodic worker still renews the
  // resolved stream and enforces the watchdog, but a packet must not wait for the next
  // command-service tick before reaching the control loop.
  publish_command(arbiter_.resolve(false, {0.0, 0.0}, now));
}

void InputService::publish_command(JoyCmd command) {
  bus_.publish<MsgId::JoystickCommand>(command);
}

void InputService::run() {
  const auto tick = std::chrono::duration<double, std::milli>(1000.0 / Config::command_hz);

  while (running_) {
    const JoyCmd command = arbiter_.resolve(false, {0.0, 0.0},
                                            std::chrono::steady_clock::now());
    publish_command(command);

    std::this_thread::sleep_for(tick);
  }
}

}  // namespace sil
