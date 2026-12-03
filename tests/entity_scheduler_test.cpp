#include <gtest/gtest.h>

#include <cstdint>
#include <unordered_set>

#include "gncsim/core/Config.hpp"
#include "gncsim/core/Schema.hpp"
#include "gncsim/scenario/EntityScheduler.hpp"
#include "gncsim/scenario/Runner.hpp"

using namespace gncsim;

TEST(EntityScheduler, ExactTickConversion) {
  EntitySchedulerConfig config;
  config.start_time_s = 0.0;
  config.end_time_s = 1.0;
  config.dt_s = 0.1;

  const EntityScheduler scheduler = makeEntityScheduler(config);
  ASSERT_EQ(scheduler.timestamps_ticks.size(), 11u);
  EXPECT_DOUBLE_EQ(schedulerTickToSeconds(scheduler.timestamps_ticks.front(), scheduler.step_ticks),
                   0.0);
  EXPECT_NEAR(schedulerTickToSeconds(scheduler.timestamps_ticks.back(), scheduler.step_ticks), 1.0,
              1e-12);
  EXPECT_EQ(scheduler.step_ticks, 100000000ull);
}

TEST(EntityScheduler, RepeatableOrderAndRandomStreams) {
  const EntitySchedulerConfig config{0.0, 0.5, 0.01};
  const EntityScheduler a = makeEntityScheduler(config);
  const EntityScheduler b = makeEntityScheduler(config);
  EXPECT_EQ(a.timestamps_ticks, b.timestamps_ticks);

  std::vector<EntityUpdateStage> stages;
  for (std::uint8_t i = 0; i < kEntityUpdateStageCount; ++i) {
    stages.push_back(entityUpdateStage(i));
  }
  ASSERT_EQ(stages.size(), 4u);
  EXPECT_EQ(stages[0], EntityUpdateStage::Environment);
  EXPECT_EQ(stages[3], EntityUpdateStage::Event);

  const std::uint64_t s0 = EntityRandomStreams::streamSeed(123, 0, 0);
  const std::uint64_t s1 = EntityRandomStreams::streamSeed(123, 1, 0);
  EXPECT_NE(s0, s1);
  EXPECT_EQ(s0, EntityRandomStreams::streamSeed(123, 0, 0));
}

TEST(EntityScheduler, InvalidStepAndTerminalFixture) {
  EXPECT_THROW(makeEntityScheduler({0.0, 1.0, 0.0}), std::runtime_error);
  EXPECT_THROW(makeEntityScheduler({1.0, 0.0, 0.01}), std::runtime_error);

  SimConfig config;
  config.schema_version = kConfigSchemaVersion;
  config.scenario_id = "scheduler-fixture";
  config.seed = 42;
  config.dt = 0.01;
  config.t_end = 0.03;
  config.start_time_s = 0.0;
  config.entities = {
      {"entity-a", "aircraft", "fixed_wing_3dof", {{0.0, 0.0, 100.0}, {20.0, 0.0, 0.0}}},
      {"entity-b", "ground_vehicle", "kinematic_bicycle", {{100.0, 0.0, 0.0}, {5.0, 0.0, 0.0}}}};

  const SimResult first = runSimulation(config);
  const SimResult second = runSimulation(config);
  ASSERT_EQ(first.entities.size(), 2u);
  EXPECT_EQ(first.timestamps_s, second.timestamps_s);
  EXPECT_EQ(first.timestamps_s.size(), 4u);
  EXPECT_DOUBLE_EQ(first.timestamps_s.back(), 0.03);
  EXPECT_EQ(first.entities[0].entity_id, "entity-a");
  EXPECT_TRUE(first.entities[0].terminated);
  EXPECT_EQ(first.entities[0].terminal.code, "simulation_end");
}
