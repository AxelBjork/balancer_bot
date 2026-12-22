#pragma once

#include <filesystem>
#include <vector>

struct SimulatorTimelineRow;

void write_simulator_timeline(const std::filesystem::path& path,
                              const std::vector<SimulatorTimelineRow>& rows);
