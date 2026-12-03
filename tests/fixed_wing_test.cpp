#include <gtest/gtest.h>

#include <cmath>

#include "gncsim/core/Config.hpp"
#include "gncsim/model/EntityRegistry.hpp"
#include "gncsim/model/FixedWing.hpp"

using namespace gncsim;

TEST(FixedWing, ArchetypesHaveDistinctLimits) {
  const auto& transport = fixedWingArchetype("transport");
  const auto& trainer = fixedWingArchetype("trainer");
  const auto& uav = fixedWingArchetype("small_uav");
  EXPECT_GT(transport.max_speed_mps, trainer.max_speed_mps);
  EXPECT_GT(trainer.max_speed_mps, uav.max_speed_mps);
  EXPECT_GT(uav.max_turn_radps, trainer.max_turn_radps);
}

TEST(FixedWing, StraightAndTurnRateLimits) {
  EntityConfig config;
  config.entity_id = "plane";
  config.kind = "aircraft";
  config.model = "fixed_wing_3dof";
  config.initial.archetype = "transport";
  config.initial.position_m = {0.0, 0.0, 1000.0};
  config.initial.velocity_mps = {100.0, 0.0, 0.0};

  FixedWingEntityModel model("transport");
  EntityRuntimeState state = model.initialize(config);
  state = model.update(state, 1.0);
  EXPECT_NEAR(state.position_m.x, 100.0, 1e-9);
  EXPECT_NEAR(state.position_m.z, 1000.0, 1e-9);

  state.desired_heading_rad = M_PI / 2.0;
  state = model.update(state, 1.0);
  EXPECT_NEAR(state.heading_rad, 0.15, 1e-9);
}

TEST(FixedWing, SpeedAndClimbSaturation) {
  EntityConfig config;
  config.initial.archetype = "small_uav";
  config.initial.position_m = {0.0, 0.0, 100.0};
  config.initial.velocity_mps = {10.0, 0.0, 0.0};
  config.initial.desired_speed_mps = 1000.0;
  config.initial.desired_fpa_rad = 0.5;

  FixedWingEntityModel model("small_uav");
  EntityRuntimeState state = model.initialize(config);
  state = model.update(state, 10.0);
  EXPECT_LE(state.speed_mps, 55.0);
  EXPECT_LE(std::fabs(state.flight_path_angle_rad), 0.5);
}

TEST(FixedWing, RegistryAndGroundTerminal) {
  EntityModelRegistry registry;
  EntityConfig config;
  config.entity_id = "trainer";
  config.kind = "aircraft";
  config.model = "fixed_wing_3dof";
  config.initial.archetype = "trainer";
  config.initial.position_m = {0.0, 0.0, 1.0};
  config.initial.velocity_mps = {30.0, 0.0, -10.0};

  auto model = registry.create(config, "enu-wgs84", "fast");
  EntityRuntimeState state = model->initialize(config);
  state.position_m.z = 0.0;
  const EntityModelTerminalState terminal = model->terminal(state, 60.0);
  EXPECT_TRUE(terminal.terminated);
  EXPECT_EQ(terminal.code, "ground_impact");
}
