#include <gtest/gtest.h>

#include <cmath>

#include "gncsim/core/Config.hpp"
#include "gncsim/model/EntityRegistry.hpp"
#include "gncsim/model/KinematicBicycle.hpp"

using namespace gncsim;

TEST(KinematicBicycle, StraightMotion) {
  EntityConfig config;
  config.initial.position_m = {0.0, 0.0, 0.0};
  config.initial.velocity_mps = {10.0, 0.0, 0.0};
  config.initial.heading_rad = 0.0;

  KinematicBicycleEntityModel model;
  EntityRuntimeState state = model.initialize(config);
  state.desired_heading_rad = 0.0;
  state.desired_speed_mps = 10.0;
  state = model.update(state, 1.0);

  EXPECT_DOUBLE_EQ(state.position_m.x, 10.0);
  EXPECT_DOUBLE_EQ(state.position_m.y, 0.0);
  EXPECT_DOUBLE_EQ(state.heading_rad, 0.0);
}

TEST(KinematicBicycle, ConstantRadiusTurn) {
  EntityConfig config;
  config.initial.position_m = {0.0, 0.0, 0.0};
  config.initial.velocity_mps = {10.0, 0.0, 0.0};
  config.initial.heading_rad = 0.0;

  KinematicBicycleEntityModel model;
  EntityRuntimeState state = model.initialize(config);
  state.desired_heading_rad = 0.2;
  state.desired_speed_mps = 10.0;
  state = model.update(state, 1.0);

  const double radius_m = 2.7 / std::tan(0.2);
  const double expected_heading_rad = 10.0 * std::tan(0.2) / 2.7;
  EXPECT_NEAR(state.heading_rad, expected_heading_rad, 1e-12);
  EXPECT_NEAR(state.position_m.x, 10.0 * std::cos(expected_heading_rad), 1e-12);
  EXPECT_NEAR(state.position_m.y, 10.0 * std::sin(expected_heading_rad), 1e-12);
  EXPECT_GT(radius_m, 2.7);
}

TEST(KinematicBicycle, SaturatesSteeringSpeedAndAcceleration) {
  EntityConfig config;
  config.initial.position_m = {0.0, 0.0, 0.0};
  config.initial.velocity_mps = {0.0, 0.0, 0.0};

  KinematicBicycleEntityModel model;
  EntityRuntimeState state = model.initialize(config);
  state.desired_speed_mps = 100.0;
  state.desired_heading_rad = 5.0;
  state = model.update(state, 1.0);
  EXPECT_LE(state.speed_mps, 35.0);
  EXPECT_NEAR(state.speed_mps, 3.0, 1e-12);
  EXPECT_GT(std::fabs(state.heading_rad), 0.7);
  EXPECT_LE(std::fabs(state.heading_rad), 0.8);
}

TEST(KinematicBicycle, RegistryCreatesGroundModel) {
  EntityModelRegistry registry;
  EntityConfig config;
  config.entity_id = "car";
  config.kind = "ground_vehicle";
  config.model = "kinematic_bicycle";
  config.initial.position_m = {0.0, 0.0, 0.0};
  config.initial.velocity_mps = {5.0, 0.0, 0.0};

  auto model = registry.create(config, "enu-wgs84", "fast");
  EntityRuntimeState state = model->initialize(config);
  state.desired_speed_mps = 5.0;
  state = model->update(state, 0.1);
  EXPECT_GT(state.position_m.x, 0.0);
}
