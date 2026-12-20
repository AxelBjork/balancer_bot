#pragma once

#include <filesystem>
#include <vector>

#include "messages/balancer_msgs.h"

class BalancerSimulator;
struct SimulatorTimelineRow;

void record_plant(SimulatorTimelineRow& row, const BalancerSimulator& simulator);
void record_controller(SimulatorTimelineRow& row, const ipc::SystemTelemetryPayload& telemetry);

void write_simulator_timeline(const std::filesystem::path& path,
                              const std::vector<SimulatorTimelineRow>& rows);
