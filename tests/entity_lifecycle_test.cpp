#include <gtest/gtest.h>

#include <set>
#include <string>
#include <utility>

#include "gncsim/core/Config.hpp"
#include "gncsim/core/Schema.hpp"
#include "gncsim/model/EntityRegistry.hpp"
#include "gncsim/scenario/Runner.hpp"

using namespace gncsim;

TEST(EntityLifecycle, RegistryCreatesIndependentModels) {
  EntityModelRegistry registry;
  EntityConfig stationary;
  stationary.entity_id = "stationary";
  stationary.kind = "test";
  stationary.model = "stationary_test";
  stationary.initial.position_m = {10.0, 20.0, 30.0};

  EntityConfig moving;
  moving.entity_id = "moving";
  moving.kind = "test";
  moving.model = "constant_velocity_test";
  moving.initial.position_m = {0.0, 0.0, 0.0};
  moving.initial.velocity_mps = {2.0, 0.0, 0.0};

  auto a = registry.create(stationary, "enu-wgs84", "fast");
  auto b = registry.create(moving, "enu-wgs84", "fast");
  const EntityRuntimeState sa = a->initialize(stationary);
  const EntityRuntimeState sb = b->initialize(moving);

  const EntityRuntimeState sb1 = b->update(sb, 0.5);
  EXPECT_DOUBLE_EQ(sb1.position_m.x, 1.0);
  EXPECT_DOUBLE_EQ(a->update(sa, 0.5).position_m.x, 10.0);
}

TEST(EntityLifecycle, RegistryRejectsUnknownFrameTierAndModel) {
  EntityModelRegistry registry;
  EntityConfig entity;
  entity.entity_id = "test";
  entity.model = "unknown_test";

  EXPECT_THROW(registry.create(entity, "enu-wgs84", "fast"), std::invalid_argument);
  entity.model = "stationary_test";
  entity.kind = "test";
  EXPECT_THROW(registry.create(entity, "ecef", "fast"), std::invalid_argument);
  EXPECT_THROW(registry.create(entity, "enu-wgs84", "hifi"), std::invalid_argument);
}

TEST(EntityLifecycle, RegistryRejectsKindModelMismatchForEveryDomain) {
  EntityModelRegistry registry;
  const std::pair<const char*, const char*> incompatible_models[] = {
      {"fixed_wing_3dof", "rotorcraft"},   {"fixed_wing_6dof", "rotorcraft"},
      {"kinematic_bicycle", "rotorcraft"}, {"surface_vessel_kinematic", "rotorcraft"},
      {"stationary_test", "rotorcraft"},   {"constant_velocity_test", "rotorcraft"},
      {"quadrotor_6dof", "aircraft"},
  };
  for (const auto& [model, kind] : incompatible_models) {
    EntityConfig entity;
    entity.entity_id = "mismatch";
    entity.model = model;
    entity.kind = kind;
    EXPECT_THROW(registry.create(entity, "enu-wgs84", "fast"), std::invalid_argument)
        << model << " must reject kind " << kind;
  }
}

TEST(EntityLifecycle, MetadataAndScheduledScenario) {
  EntityModelRegistry registry;
  const auto models = registry.metadata();
  const std::set<std::string> expected_models = {
      "constant_velocity_test", "fixed_wing_3dof", "fixed_wing_6dof",          "kinematic_bicycle",
      "quadrotor_6dof",         "stationary_test", "surface_vessel_kinematic", "two_body"};
  std::set<std::string> model_ids;
  for (const EntityModelMetadata& model : models) {
    model_ids.insert(model.model_id);
    EXPECT_EQ(model.fidelity_tier, model.model_id == "fixed_wing_6dof" ? "hifi" : "fast");
    EXPECT_FALSE(model.evidence.empty());
    EXPECT_EQ(model.supported_frame, "enu-wgs84");
  }
  EXPECT_EQ(model_ids, expected_models);

  SimConfig config;
  config.schema_version = kConfigSchemaVersion;
  config.scenario_id = "lifecycle-fixture";
  config.frame = "enu-wgs84";
  config.seed = 42;
  config.start_time_s = 0.0;
  config.dt = 0.1;
  config.t_end = 0.3;
  config.entities = {
      {"stationary", "test", "stationary_test", {{10.0, 20.0, 30.0}, {0.0, 0.0, 0.0}}},
      {"moving", "test", "constant_velocity_test", {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}}}};

  const SimResult result = runSimulation(config);
  ASSERT_EQ(result.entities.size(), 2u);
  ASSERT_EQ(result.entities[0].position_m.size(), 4u);
  EXPECT_DOUBLE_EQ(result.entities[0].position_m.back().x, 10.0);
  EXPECT_NEAR(result.entities[1].position_m.back().x, 0.6, 1e-12);
  EXPECT_TRUE(result.entities[0].terminated);
  EXPECT_EQ(result.entities[0].terminal.code, "simulation_end");
  EXPECT_DOUBLE_EQ(result.entities[0].terminal.time_s, 0.3);
  EXPECT_TRUE(result.entities[1].terminated);
  EXPECT_EQ(result.entities[1].terminal.code, "simulation_end");
}
