#include <gtest/gtest.h>

#include <cmath>

#include "gncsim/core/Config.hpp"
#include "gncsim/model/EntityRegistry.hpp"
#include "gncsim/model/SurfaceVessel.hpp"

using namespace gncsim;

TEST(SurfaceVessel, StraightMotion) {
  EntityConfig config;
  config.initial.position_m = {0.0, 0.0, 0.0};
  config.initial.velocity_mps = {10.0, 0.0, 0.0};
  config.initial.desired_speed_mps = 10.0;
  config.initial.desired_heading_rad = 0.0;

  SurfaceVesselEntityModel model;
  EntityRuntimeState state = model.initialize(config);
  state = model.update(state, 1.0);
  EXPECT_DOUBLE_EQ(state.position_m.x, 10.0);
  EXPECT_DOUBLE_EQ(state.position_m.y, 0.0);
}

TEST(SurfaceVessel, ConstantTurnAndTurnSaturation) {
  SurfaceVesselParameters parameters;
  parameters.max_turn_radps = 0.25;
  SurfaceVesselEntityModel model(parameters);

  EntityConfig config;
  config.initial.position_m = {0.0, 0.0, 0.0};
  config.initial.velocity_mps = {10.0, 0.0, 0.0};
  config.initial.desired_speed_mps = 10.0;
  config.initial.desired_heading_rad = 3.0;

  EntityRuntimeState state = model.initialize(config);
  state = model.update(state, 1.0);
  EXPECT_NEAR(state.heading_rad, 0.25, 1e-12);
  state = model.update(state, 1.0);
  EXPECT_NEAR(state.heading_rad, 0.5, 1e-12);
}

TEST(SurfaceVessel, ConstantCurrentAdvection) {
  SurfaceVesselParameters parameters;
  parameters.current_east_mps = 1.5;
  parameters.current_north_mps = -0.5;
  SurfaceVesselEntityModel model(parameters);

  EntityConfig config;
  config.initial.position_m = {0.0, 0.0, 0.0};
  config.initial.velocity_mps = {10.0, 0.0, 0.0};
  config.initial.desired_speed_mps = 10.0;
  config.initial.desired_heading_rad = 0.0;

  EntityRuntimeState state = model.initialize(config);
  state = model.update(state, 2.0);
  EXPECT_NEAR(state.position_m.x, 23.0, 1e-12);
  EXPECT_NEAR(state.position_m.y, -1.0, 1e-12);
}

TEST(SurfaceVessel, SpeedSaturationAndRegistry) {
  SurfaceVesselParameters parameters;
  parameters.max_speed_mps = 12.0;
  SurfaceVesselEntityModel model(parameters);

  EntityConfig config;
  config.initial.position_m = {0.0, 0.0, 0.0};
  config.initial.velocity_mps = {100.0, 0.0, 0.0};
  config.initial.desired_speed_mps = 100.0;
  config.initial.desired_heading_rad = 0.0;

  EntityRuntimeState state = model.initialize(config);
  EXPECT_LE(state.desired_speed_mps, 12.0);
  state = model.update(state, 1.0);
  EXPECT_LE(state.speed_mps, 12.0);

  EntityModelRegistry registry;
  config.entity_id = "boat";
  config.kind = "surface_vessel";
  config.model = "surface_vessel_kinematic";
  auto registered = registry.create(config, "enu-wgs84", "fast");
  EXPECT_EQ(registered->metadata().domain, "surface_vessel");
}
