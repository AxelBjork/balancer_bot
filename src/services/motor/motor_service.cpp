#include "motor_service.h"

namespace sil {

void MotorService::handle_motor_targets(const ipc::MotorTargetsPayload& p) {
  if (!runner_) {
    return;
  }

  runner_->setTargets(p.left_sps, p.right_sps, current_tick_us_);
  bus_.publish<MsgId::MotorFeedback>(runner_->getFeedbackSample());
}

template <>
void MotorService::on_message<MsgId::PhysicsTick>(const PhysicsTickPayload& p) {
  current_tick_us_ = p.timestamp_us;
}

template <>
void MotorService::on_message<MsgId::MotorTargets>(const ipc::MotorTargetsPayload& p) {
  handle_motor_targets(p);
}

}  // namespace sil
