#include <gtest/gtest.h>

#include <cmath>
#include <nlohmann/json.hpp>
#include <stdexcept>

#include "gncsim/core/Config.hpp"
#include "gncsim/core/Schema.hpp"
#include "gncsim/core/Serialize.hpp"
#include "gncsim/env/EntityAdapters.hpp"
#include "gncsim/env/Frames.hpp"
#include "gncsim/model/EntityRegistry.hpp"
#include "gncsim/scenario/Runner.hpp"

using namespace gncsim;

namespace {

EntityConfig circularEntity(double radius_m = 7000000.0) {
  EntityConfig entity;
  entity.entity_id = "sat";
  entity.kind = "spacecraft";
  entity.model = "two_body";
  entity.initial.eci_initial = true;
  entity.initial.position_eci_m = {radius_m, 0.0, 0.0};
  entity.initial.velocity_eci_mps = {0.0, std::sqrt(wgs84::kGM / radius_m), 0.0};
  return entity;
}

Vector3 angularMomentum(const Vector3& r, const Vector3& v) { return r.cross(v); }

double specificEnergy(const Vector3& r, const Vector3& v) {
  return 0.5 * v.normSq() - wgs84::kGM / r.norm();
}

EntityRuntimeState propagateTo(const IEntityModel& model, EntityRuntimeState state,
                               double target_time_s, double max_dt_s) {
  while (state.time_s < target_time_s - 1e-12) {
    const double dt_s = std::min(max_dt_s, target_time_s - state.time_s);
    state = model.update(state, dt_s);
  }
  return state;
}

}  // namespace

TEST(TwoBodyOrbit, CircularOrbitMatchesClosedForm) {
  EntityModelRegistry registry;
  const EntityConfig entity = circularEntity();
  auto model = registry.create(entity, "enu-wgs84", "fast");
  EntityRuntimeState state = model->initialize(entity);
  const Vector3 r0 = state.position_eci_m;
  const double period_s = 2.0 * M_PI * std::sqrt(r0.normSq() * r0.norm() / wgs84::kGM);
  state = propagateTo(*model, state, period_s, 1.0);

  EXPECT_NEAR(state.position_eci_m.norm(), r0.norm(), 1e-2);
  EXPECT_NEAR((state.position_eci_m - r0).norm(), 0.0, 5.0);
}

TEST(TwoBodyOrbit, CircularOrbitQuarterPeriodMatchesAnalyticPosition) {
  EntityModelRegistry registry;
  EntityConfig entity = circularEntity();
  auto model = registry.create(entity, "enu-wgs84", "fast");
  EntityRuntimeState state = model->initialize(entity);
  const double radius_m = state.position_eci_m.norm();
  const double period_s = 2.0 * M_PI * std::sqrt(radius_m * radius_m * radius_m / wgs84::kGM);
  state = propagateTo(*model, state, 0.25 * period_s, 1.0);

  const double angle_rad = 0.25 * 2.0 * M_PI;
  EXPECT_NEAR(state.position_eci_m.x, radius_m * std::cos(angle_rad), 5.0);
  EXPECT_NEAR(state.position_eci_m.y, radius_m * std::sin(angle_rad), 5.0);
  EXPECT_NEAR(state.position_eci_m.z, 0.0, 1e-9);
}

TEST(TwoBodyOrbit, EllipticalOrbitPreservesEnergyAndAngularMomentum) {
  EntityModelRegistry registry;
  const double rp_m = 7000000.0;
  const double ra_m = 9000000.0;
  const double a_m = 0.5 * (rp_m + ra_m);
  EntityConfig entity;
  entity.entity_id = "ellipse";
  entity.kind = "spacecraft";
  entity.model = "two_body";
  entity.initial.eci_initial = true;
  entity.initial.position_eci_m = {rp_m, 0.0, 0.0};
  entity.initial.velocity_eci_mps = {0.0, std::sqrt(wgs84::kGM * (2.0 / rp_m - 1.0 / a_m)), 0.0};

  auto model = registry.create(entity, "enu-wgs84", "fast");
  EntityRuntimeState state = model->initialize(entity);
  const double energy0 = specificEnergy(state.position_eci_m, state.velocity_eci_mps);
  const Vector3 h0 = angularMomentum(state.position_eci_m, state.velocity_eci_mps);
  const double period_s = 2.0 * M_PI * std::sqrt(a_m * a_m * a_m / wgs84::kGM);
  state = propagateTo(*model, state, 0.5 * period_s, 10.0);

  EXPECT_NEAR(state.position_eci_m.x, -ra_m, 50.0);
  EXPECT_NEAR(state.position_eci_m.y, 0.0, 50.0);
  EXPECT_NEAR(state.position_eci_m.z, 0.0, 1e-9);
  const double apogee_speed_mps = std::sqrt(wgs84::kGM * (2.0 / ra_m - 1.0 / a_m));
  EXPECT_NEAR(state.velocity_eci_mps.y, -apogee_speed_mps, 0.05);
  EXPECT_NEAR(specificEnergy(state.position_eci_m, state.velocity_eci_mps), energy0,
              1e-5 * std::fabs(energy0));
  EXPECT_NEAR((angularMomentum(state.position_eci_m, state.velocity_eci_mps) - h0).norm(), 0.0,
              0.2);
}

TEST(TwoBodyOrbit, FrameConversionAndDeterministicPlayback) {
  const EntityConfig entity = circularEntity();
  EntityModelRegistry registry;
  auto a = registry.create(entity, "enu-wgs84", "fast");
  auto b = registry.create(entity, "enu-wgs84", "fast");

  EntityRuntimeState sa = a->initialize(entity);
  EntityRuntimeState sb = b->initialize(entity);
  for (int i = 0; i < 100; ++i) {
    sa = a->update(sa, 1.0);
    sb = b->update(sb, 1.0);
  }

  EXPECT_DOUBLE_EQ(sa.position_eci_m.x, sb.position_eci_m.x);
  EXPECT_DOUBLE_EQ(sa.position_eci_m.y, sb.position_eci_m.y);
  EXPECT_DOUBLE_EQ(sa.position_eci_m.z, sb.position_eci_m.z);
  EXPECT_DOUBLE_EQ(sa.velocity_eci_mps.x, sb.velocity_eci_mps.x);
  EXPECT_DOUBLE_EQ(sa.velocity_eci_mps.y, sb.velocity_eci_mps.y);
  EXPECT_DOUBLE_EQ(sa.velocity_eci_mps.z, sb.velocity_eci_mps.z);
  EXPECT_DOUBLE_EQ(sa.position_m.x, sb.position_m.x);
  EXPECT_DOUBLE_EQ(sa.position_m.y, sb.position_m.y);
  EXPECT_DOUBLE_EQ(sa.position_m.z, sb.position_m.z);

  const Vector3 back_eci = entityPositionEnuToEci(sa.position_m, GeodeticOrigin{}, sa.time_s);
  EXPECT_GT(back_eci.norm(), 6000000.0);

  const Vector3 enu_velocity =
      entityVelocityEciToEnu(sa.position_eci_m, sa.velocity_eci_mps, GeodeticOrigin{}, sa.time_s);
  const Vector3 roundtrip_eci =
      entityVelocityEnuToEci(sa.position_m, enu_velocity, GeodeticOrigin{}, sa.time_s);
  EXPECT_NEAR((roundtrip_eci - sa.velocity_eci_mps).norm(), 0.0, 1e-6);
}

TEST(TwoBodyOrbit, EciOnlyConfigAndTimeOrdering) {
  const SimConfig config = loadConfigFromString(R"({
    "schema_version":2,
    "scenario_id":"eci-only",
    "frame":"enu-wgs84",
    "start_time_s":25.0,
    "dt":1.0,
    "end_time_s":27.0,
    "entities":[{"entity_id":"sat","kind":"spacecraft","model":"two_body",
      "initial":{"eci_position_m":[7000000,0,0],"eci_velocity_mps":[0,7475,0]}}]
  })");
  ASSERT_EQ(config.entities.size(), 1u);
  EXPECT_TRUE(config.entities[0].initial.eci_initial);
  const SimResult result = runSimulation(config);
  ASSERT_EQ(result.entities.size(), 1u);
  ASSERT_EQ(result.timestamps_s.size(), 3u);
  EXPECT_DOUBLE_EQ(result.timestamps_s[0], 25.0);
  EXPECT_DOUBLE_EQ(result.timestamps_s[1], 26.0);
  EXPECT_DOUBLE_EQ(result.timestamps_s[2], 27.0);
  EXPECT_EQ(result.entities[0].position_m.size(), result.timestamps_s.size());
  ASSERT_FALSE(result.events.empty());
  EXPECT_EQ(result.events.front().tick, 25000000000ull);
  EXPECT_DOUBLE_EQ(result.events.front().time_s, 25.0);
  EXPECT_EQ(result.events.front().type, "scenario_start");
  EXPECT_EQ(result.entities[0].terminal.code, "simulation_end");
  const auto manifest = nlohmann::json::parse(toManifestJson(result));
  EXPECT_EQ(manifest["entities"][0]["terminal"]["code"], "simulation_end");
  EXPECT_DOUBLE_EQ(manifest["entities"][0]["terminal"]["time_s"].get<double>(), 27.0);
}

TEST(TwoBodyOrbit, RegistryRequiresEciInitialStateAndCompatibleKind) {
  EntityConfig entity;
  entity.entity_id = "sat";
  entity.kind = "spacecraft";
  entity.model = "two_body";
  entity.initial.position_m = {0.0, 0.0, 700000.0};
  entity.initial.velocity_mps = {std::sqrt(wgs84::kGM / (wgs84::kA + 700000.0)), 0.0, 0.0};

  EntityModelRegistry registry;
  EXPECT_THROW(registry.create(entity, "enu-wgs84", "fast"), std::invalid_argument);

  entity.initial.eci_initial = true;
  entity.kind = "aircraft";
  EXPECT_THROW(registry.create(entity, "enu-wgs84", "fast"), std::invalid_argument);

  entity.kind = "spacecraft";
  auto model = registry.create(entity, "enu-wgs84", "fast");
  ASSERT_NE(model, nullptr);
}

TEST(TwoBodyOrbit, ConfigRejectsInvalidKindModelAndRequiresEciForSpacecraft) {
  EXPECT_THROW(loadConfigFromString(R"({
    "schema_version":2,"scenario_id":"ambiguous","frame":"enu-wgs84",
    "entities":[{"entity_id":"sat","kind":"spacecraft","model":"two_body","initial":{
      "position_m":[0,0,700000],"velocity_mps":[7546,0,0],
      "eci_position_m":[7000000,0,0],"eci_velocity_mps":[0,7546,0]}}]
  })"),
               std::runtime_error);

  EXPECT_THROW(loadConfigFromString(R"({
    "schema_version":2,"scenario_id":"wrong-spacecraft-model","frame":"enu-wgs84",
    "entities":[{"entity_id":"sat","kind":"spacecraft","model":"fixed_wing_3dof","initial":{
      "position_m":[7000000,0,0],"velocity_mps":[0,7546,0]}}]
  })"),
               std::runtime_error);

  EXPECT_THROW(loadConfigFromString(R"({
    "schema_version":2,"scenario_id":"wrong-orbit-kind","frame":"enu-wgs84",
    "entities":[{"entity_id":"plane","kind":"aircraft","model":"two_body","initial":{
      "eci_position_m":[7000000,0,0],"eci_velocity_mps":[0,7546,0]}}]
  })"),
               std::runtime_error);

  EXPECT_THROW(loadConfigFromString(R"({
    "schema_version":2,"scenario_id":"orbit-needs-eci","frame":"enu-wgs84",
    "entities":[{"entity_id":"sat","kind":"spacecraft","model":"two_body","initial":{
      "position_m":[0,0,700000],"velocity_mps":[7546,0,0]}}]
  })"),
               std::runtime_error);
}

TEST(TwoBodyOrbit, SchedulerUsesExactFinalPartialStep) {
  SimConfig config;
  config.schema_version = kConfigSchemaVersion;
  config.scenario_id = "partial-step";
  config.frame = "enu-wgs84";
  config.start_time_s = 100.0;
  config.dt = 1.25;
  config.t_end = 102.0;
  config.entities = {circularEntity()};

  const SimResult result = runSimulation(config);
  ASSERT_EQ(result.timestamps_s.size(), 3u);
  EXPECT_DOUBLE_EQ(result.timestamps_s[0], 100.0);
  EXPECT_DOUBLE_EQ(result.timestamps_s[1], 101.25);
  EXPECT_DOUBLE_EQ(result.timestamps_s[2], 102.0);
  ASSERT_EQ(result.entities[0].position_m.size(), 3u);
  EXPECT_EQ(result.entities[0].terminal.code, "simulation_end");
}

TEST(TwoBodyOrbit, CircularTrackMatchesSimulationLifecycle) {
  SimConfig config;
  config.schema_version = kConfigSchemaVersion;
  config.scenario_id = "orbit-fixture";
  config.frame = "enu-wgs84";
  config.seed = 7;
  config.start_time_s = 0.0;
  config.dt = 10.0;
  config.t_end = 100.0;
  config.entities = {circularEntity()};

  const SimResult first = runSimulation(config);
  const SimResult second = runSimulation(config);
  ASSERT_EQ(first.entities.size(), 1u);
  EXPECT_EQ(first.entities[0].model, "two_body");
  ASSERT_EQ(first.entities[0].position_m.size(), second.entities[0].position_m.size());
  for (std::size_t i = 0; i < first.entities[0].position_m.size(); ++i) {
    EXPECT_DOUBLE_EQ(first.entities[0].position_m[i].x, second.entities[0].position_m[i].x);
  }
}
