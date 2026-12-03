#pragma once

#include <cstdint>
#include <vector>

#include "gncsim/core/Config.hpp"
#include "gncsim/core/Types.hpp"

namespace gncsim {

struct EntitySchedulerConfig {
  double start_time_s = 0.0;
  double end_time_s = 60.0;
  double dt_s = 0.005;
};

enum class EntityUpdateStage : std::uint8_t {
  Environment = 0,
  EntityDynamics = 1,
  ModelSubsystem = 2,
  Event = 3,
};

constexpr std::uint8_t kEntityUpdateStageCount = 4;

struct EntityScheduler {
  std::uint64_t step_ticks = 0;
  std::uint64_t end_tick = 0;
  std::vector<std::uint64_t> timestamps_ticks;
};

EntityScheduler makeEntityScheduler(const EntitySchedulerConfig& config);
double schedulerTickToSeconds(std::uint64_t tick, std::uint64_t step_ticks);
EntityUpdateStage entityUpdateStage(std::uint8_t index);

struct EntityRandomStreams {
  static std::uint64_t streamSeed(std::uint64_t scenario_seed, std::uint64_t entity_index,
                                  std::uint64_t subsystem = 0);
};

std::vector<double> authoritativeEntityTimestamps(const SimConfig& config);

}  // namespace gncsim
