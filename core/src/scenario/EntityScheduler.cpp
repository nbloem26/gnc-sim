#include "gncsim/scenario/EntityScheduler.hpp"

#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace gncsim {

namespace {
constexpr std::uint64_t kSecondsScale = 1000000000ull;

std::uint64_t secondsToTicks(double time_s) {
  if (!std::isfinite(time_s) || time_s < 0.0) {
    throw std::runtime_error("scheduler time must be finite and non-negative");
  }
  const long double ticks_ld = static_cast<long double>(time_s) * kSecondsScale;
  const long double nearest = std::round(ticks_ld);
  if (nearest > static_cast<long double>(UINT64_MAX)) {
    throw std::runtime_error("scheduler time exceeds supported tick range");
  }
  return static_cast<std::uint64_t>(nearest);
}

std::uint64_t mix64(std::uint64_t value) {
  value += 0x9e3779b97f4a7c15ULL;
  value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
  value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
  return value ^ (value >> 31);
}
}  // namespace

EntityScheduler makeEntityScheduler(const EntitySchedulerConfig& config) {
  if (!std::isfinite(config.dt_s) || config.dt_s <= 0.0) {
    throw std::runtime_error("entity dt_s must be finite and positive");
  }
  if (!std::isfinite(config.start_time_s) || config.start_time_s < 0.0 ||
      !std::isfinite(config.end_time_s) || config.end_time_s < config.start_time_s) {
    throw std::runtime_error("entity start/end time_s is invalid");
  }

  EntityScheduler scheduler;
  scheduler.step_ticks = secondsToTicks(config.dt_s);
  if (scheduler.step_ticks == 0) {
    throw std::runtime_error("entity dt_s is too small for nanosecond tick resolution");
  }
  scheduler.end_tick = secondsToTicks(config.end_time_s);

  const std::uint64_t start_tick = secondsToTicks(config.start_time_s);
  for (std::uint64_t tick = start_tick; tick <= scheduler.end_tick;) {
    scheduler.timestamps_ticks.push_back(tick);
    if (scheduler.end_tick - tick < scheduler.step_ticks) break;
    tick += scheduler.step_ticks;
  }
  if (scheduler.timestamps_ticks.empty() ||
      scheduler.timestamps_ticks.back() != scheduler.end_tick) {
    scheduler.timestamps_ticks.push_back(scheduler.end_tick);
  }
  return scheduler;
}

EntityUpdateStage entityUpdateStage(std::uint8_t index) {
  if (index >= kEntityUpdateStageCount) {
    throw std::runtime_error("invalid entity update stage index");
  }
  return static_cast<EntityUpdateStage>(index);
}

double schedulerTickToSeconds(std::uint64_t tick, std::uint64_t step_ticks) {
  (void)step_ticks;
  return static_cast<double>(tick) / static_cast<double>(kSecondsScale);
}

std::uint64_t EntityRandomStreams::streamSeed(std::uint64_t scenario_seed,
                                              std::uint64_t entity_index, std::uint64_t subsystem) {
  return mix64(scenario_seed ^ mix64(entity_index + 1) ^ mix64(subsystem + 2));
}

std::vector<double> authoritativeEntityTimestamps(const SimConfig& config) {
  EntitySchedulerConfig schedule;
  schedule.start_time_s = config.start_time_s;
  schedule.end_time_s = config.t_end;
  schedule.dt_s = config.dt;
  const EntityScheduler scheduler = makeEntityScheduler(schedule);
  std::vector<double> timestamps;
  timestamps.reserve(scheduler.timestamps_ticks.size());
  for (const std::uint64_t tick : scheduler.timestamps_ticks) {
    timestamps.push_back(schedulerTickToSeconds(tick, scheduler.step_ticks));
  }
  return timestamps;
}

}  // namespace gncsim
