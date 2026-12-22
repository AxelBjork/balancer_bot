// XboxController.cpp  (all the heavy stuff lives here)
#include "services/input/xbox_controller.h"

#include <SDL2/SDL.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

struct XboxController::Impl {
  SDL_Joystick* joystick{nullptr};
  bool available{false};
  int axis_leftX{0};
  int axis_leftY{1};
  int axis_rightX{3};
  int axis_rightY{4};
  double deadzone{0.05};

  static double normalize(Sint16 v) {
    return static_cast<double>(v) / 32768.0;  // [-1, 1]
  }

  double apply_deadzone(double v) const {
    double a = std::fabs(v);
    if (a < deadzone) {
      return 0.0;
    }
    double s = (a - deadzone) / (1.0 - deadzone);
    return (v < 0.0) ? -s : s;
  }
};

XboxController::XboxController() : impl_(std::make_unique<Impl>()) {
  if (SDL_Init(SDL_INIT_JOYSTICK) < 0) {
    throw std::runtime_error("SDL_Init failed");
  }
  if (SDL_NumJoysticks() < 1) {
    printf("No joystick found\n");
    return;
  }
  impl_->joystick = SDL_JoystickOpen(0);
  if (!impl_->joystick) {
    throw std::runtime_error("Failed to open joystick 0");
  }
  impl_->available = true;
}

XboxController::~XboxController() {
  if (impl_ && impl_->joystick) {
    SDL_JoystickClose(impl_->joystick);
  }
  SDL_Quit();
}

XboxController::XboxController(XboxController&& other) noexcept : impl_(std::move(other.impl_)) {
}

XboxController& XboxController::operator=(XboxController&& other) noexcept {
  if (this != &other) {
    impl_ = std::move(other.impl_);
  }
  return *this;
}

void XboxController::update() {
  if (!impl_ || !impl_->available) {
    return;
  }
  SDL_JoystickUpdate();
}

void XboxController::setDeadzone(double dz) {
  impl_->deadzone = std::clamp(dz, 0.0, 0.9);
}

void XboxController::setAxisMap(int leftY_axis, int rightY_axis) {
  impl_->axis_leftY = leftY_axis;
  impl_->axis_rightY = rightY_axis;
}

double XboxController::leftX() const {
  if (!impl_ || !impl_->available) {
    return 0.0;
  }
  Sint16 raw = SDL_JoystickGetAxis(impl_->joystick, impl_->axis_leftX);
  return impl_->apply_deadzone(Impl::normalize(raw));
}

double XboxController::rightX() const {
  if (!impl_ || !impl_->available) {
    return 0.0;
  }
  Sint16 raw = SDL_JoystickGetAxis(impl_->joystick, impl_->axis_rightX);
  return impl_->apply_deadzone(Impl::normalize(raw));
}

double XboxController::leftY() const {
  if (!impl_ || !impl_->available) {
    return 0.0;
  }
  Sint16 raw = SDL_JoystickGetAxis(impl_->joystick, impl_->axis_leftY);
  return impl_->apply_deadzone(Impl::normalize(raw));
}

double XboxController::rightY() const {
  if (!impl_ || !impl_->available) {
    return 0.0;
  }
  Sint16 raw = SDL_JoystickGetAxis(impl_->joystick, impl_->axis_rightY);
  return impl_->apply_deadzone(Impl::normalize(raw));
}

bool XboxController::isAvailable() const {
  return impl_ && impl_->available;
}
