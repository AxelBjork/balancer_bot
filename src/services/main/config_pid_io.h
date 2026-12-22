#pragma once

#include "messages/balancer_msgs.h"
#include "messages/types.h"

namespace sil {

ipc::PidConfigStatusPayload apply_pid_config_override(const ipc::PidConfigOverridePayload& payload);

}  // namespace sil
