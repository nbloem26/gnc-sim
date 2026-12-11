#include <gtest/gtest.h>

#include <cmath>

#include "gncsim/core/Config.hpp"
#include "gncsim/env/Environment.hpp"
#include "gncsim/model/Aircraft6dof.hpp"
#include "gncsim/model/EntityRegistry.hpp"
#include "gncsim/scenario/Runner.hpp"

using namespace gncsim;

TEST(Aircraft6dof, GenericArchetypesAndLevelTrim) {
  const auto& transport = aircraft6dofArchetype("generic_transport");
  const auto& trainer = aircraft6dofArchetype("generic_trainer");
  EXPECT_GT(transport.max_speed_mps, trainer.max_speed_mps);
  EXPECT_GT(transport.ref_area_m2, trainer.ref_area_m2);

  Aircraft6dofEntityModel model("generic_trainer");
  const AircraftTrimState trim = model.levelTrim(70.0, 1000.0);
  EXPECT_GT(trim.angle_of_attack_rad, 0.0);
  EXPECT_LE(std::fabs(trim.angle_of_attack_rad), 0.30);
  EXPECT_LE(std::fabs(trim.elevator_deflection_rad), 0.30);

  const AtmSample atm = atmosphereUSSA76(1000.0);
  const double dynamic_pressure_pa = 0.5 * atm.density * 70.0 * 70.0;
  const double lift_n =
      dynamic_pressure_pa * trainer.ref_area_m2 * trainer.cl_alpha_1rad * trim.angle_of_attack_rad;
  const double drag_n = dynamic_pressure_pa * trainer.ref_area_m2 * trainer.cd0;
  EXPECT_NEAR(lift_n + trim.thrust_n * std::sin(trim.angle_of_attack_rad),
              trainer.mass_kg * 9.80665, 1e-8);
  EXPECT_NEAR(trim.thrust_n * std::cos(trim.angle_of_attack_rad), drag_n, 1e-8);
  const double aero_pitch_nm = dynamic_pressure_pa * trainer.ref_area_m2 * trainer.ref_length_m *
                               (-trainer.cm_alpha_1rad) * trim.angle_of_attack_rad;
  EXPECT_NEAR(
      aero_pitch_nm + trim.elevator_deflection_rad * trainer.control_effectiveness_nm_per_rad, 0.0,
      1e-8);
}

TEST(Aircraft6dof, LevelTrimRemainsBoundedAndDeterministic) {
  Aircraft6dofParameters parameters = aircraft6dofArchetype("generic_trainer");
  Aircraft6dofEntityModel trim_model("generic_trainer", parameters);
  const AircraftTrimState trim = trim_model.levelTrim(70.0, 1000.0);
  parameters.thrust_n = trim.thrust_n;
  Aircraft6dofEntityModel model("generic_trainer", parameters);

  EntityConfig config;
  config.entity_id = "trainer-1";
  config.kind = "aircraft";
  config.model = "fixed_wing_6dof";
  config.initial.archetype = "generic_trainer";
  config.initial.position_m = {0.0, 0.0, 1000.0};
  config.initial.velocity_mps = {70.0, 0.0, 0.0};
  config.initial.angle_of_attack_rad = trim.angle_of_attack_rad;
  config.initial.pitch_deflection_rad = trim.elevator_deflection_rad;

  EntityRuntimeState a = model.initialize(config);
  EntityRuntimeState b = model.initialize(config);
  EXPECT_NEAR(a.attitude.norm(), 1.0, 1e-12);
  for (int i = 0; i < 500; ++i) {
    a = model.update(a, 0.01);
    b = model.update(b, 0.01);
    EXPECT_NEAR(a.attitude.norm(), 1.0, 1e-10);
    EXPECT_NEAR(a.position_m.x, b.position_m.x, 1e-12);
    EXPECT_NEAR(a.velocity_mps.z, b.velocity_mps.z, 1e-12);
  }
  EXPECT_NEAR(a.position_m.x, 350.0, 0.5);
  EXPECT_NEAR(a.position_m.z, 1000.0, 0.2);
  EXPECT_NEAR(a.speed_mps, 70.0, 0.02);
  EXPECT_LT(a.angular_velocity_radps.norm(), 1e-3);
}

TEST(Aircraft6dof, ActuatorsAreRateAndTravelLimitedAndProduceManeuver) {
  EntityConfig config;
  config.initial.archetype = "generic_trainer";
  config.initial.position_m = {0.0, 0.0, 1000.0};
  config.initial.velocity_mps = {70.0, 0.0, 0.0};
  Aircraft6dofEntityModel model("generic_trainer");
  EntityRuntimeState state = model.initialize(config);
  state.roll_command_rad = 10.0;

  const double dt_s = 0.01;
  const EntityRuntimeState next = model.update(state, dt_s);
  EXPECT_GT(next.roll_deflection_rad, 0.0);
  EXPECT_LE(next.roll_deflection_rad,
            aircraft6dofArchetype("generic_trainer").actuator_rate_limit_radps * dt_s + 1e-12);
  const Aircraft6dofParameters& parameters = aircraft6dofArchetype("generic_trainer");
  const double expected_roll_rate_radps = parameters.control_effectiveness_nm_per_rad *
                                          next.roll_deflection_rad / parameters.ixx_kgm2 * dt_s;
  EXPECT_NEAR(next.angular_velocity_radps.x, expected_roll_rate_radps, 1e-12);

  state = next;
  for (int i = 0; i < 100; ++i) {
    const double previous_rad = state.roll_deflection_rad;
    state = model.update(state, dt_s);
    EXPECT_LE(std::fabs(state.roll_deflection_rad - previous_rad),
              aircraft6dofArchetype("generic_trainer").actuator_rate_limit_radps * dt_s + 1e-12);
    EXPECT_LE(std::fabs(state.roll_deflection_rad),
              aircraft6dofArchetype("generic_trainer").actuator_deflection_limit_rad + 1e-12);
  }
}

TEST(Aircraft6dof, BankedWingProducesEndToEndLateralTurn) {
  Aircraft6dofParameters parameters = aircraft6dofArchetype("generic_trainer");
  Aircraft6dofEntityModel trim_model("generic_trainer", parameters);
  const AircraftTrimState trim = trim_model.levelTrim(70.0, 1000.0);

  const auto run = [&](double roll_deflection_rad) {
    SimConfig config;
    config.schema_version = 2;
    config.scenario_id = "aircraft-bank-turn";
    config.frame = "enu-wgs84";
    config.fidelity_tier = "hifi";
    config.dt = 0.01;
    config.t_end = 3.0;
    EntityConfig entity;
    entity.entity_id = "trainer";
    entity.kind = "aircraft";
    entity.model = "fixed_wing_6dof";
    entity.initial.archetype = "generic_trainer";
    entity.initial.position_m = {0.0, 0.0, 1000.0};
    entity.initial.velocity_mps = {70.0, 0.0, 0.0};
    entity.initial.angle_of_attack_rad = trim.angle_of_attack_rad;
    entity.initial.pitch_deflection_rad = trim.elevator_deflection_rad;
    entity.initial.thrust_n = trim.thrust_n;
    entity.initial.roll_deflection_rad = roll_deflection_rad;
    config.entities.push_back(entity);
    return runSimulation(config);
  };

  const SimResult level = run(0.0);
  const SimResult banked = run(0.15);
  const Vector3 level_velocity_mps = level.entities.front().velocity_mps.back();
  const Vector3 banked_velocity_mps = banked.entities.front().velocity_mps.back();
  const double level_heading_rad = std::atan2(level_velocity_mps.y, level_velocity_mps.x);
  const double banked_heading_rad = std::atan2(banked_velocity_mps.y, banked_velocity_mps.x);
  EXPECT_NEAR(level_velocity_mps.y, 0.0, 1e-9);
  EXPECT_GT(std::fabs(banked_velocity_mps.y), 1.0);
  EXPECT_GT(std::fabs(banked_heading_rad - level_heading_rad), 0.01);
}

TEST(Aircraft6dof, ConfigOmissionUsesGenericTransportDefault) {
  const SimConfig parsed = loadConfigFromString(R"({
    "schema_version": 2,
    "scenario_id": "aircraft-defaults",
    "fidelity_tier": "hifi",
    "end_time_s": 1.0,
    "dt_s": 0.1,
    "entities": [{
      "entity_id": "transport",
      "kind": "aircraft",
      "model": "fixed_wing_6dof",
      "initial": {
        "position_m": [0, 0, 1000],
        "velocity_mps": [100, 0, 0]
      }
    }]
  })");
  EXPECT_TRUE(parsed.entities.front().initial.archetype.empty());
  EntityModelRegistry registry;
  auto model = registry.create(parsed.entities.front(), parsed.frame, parsed.fidelity_tier);
  EXPECT_EQ(model->initialize(parsed.entities.front()).archetype, "generic_transport");
}

TEST(Aircraft6dof, RegistryAndInvalidCoefficients) {
  EntityModelRegistry registry;
  EntityConfig config;
  config.entity_id = "transport-1";
  config.kind = "aircraft";
  config.model = "fixed_wing_6dof";
  config.initial.archetype = "generic_transport";
  config.initial.position_m = {0.0, 0.0, 2000.0};
  config.initial.velocity_mps = {100.0, 0.0, 0.0};

  auto model = registry.create(config, "enu-wgs84", "hifi");
  EXPECT_EQ(model->metadata().model_id, "fixed_wing_6dof");
  EXPECT_THROW(registry.create(config, "enu-wgs84", "fast"), std::invalid_argument);

  Aircraft6dofParameters bad = aircraft6dofArchetype("generic_trainer");
  bad.mass_kg = 0.0;
  EXPECT_THROW(Aircraft6dofEntityModel("bad", bad), std::invalid_argument);
  bad = aircraft6dofArchetype("generic_trainer");
  bad.ixy_kgm2 = 10000.0;
  EXPECT_THROW(Aircraft6dofEntityModel("bad", bad), std::invalid_argument);
  bad = aircraft6dofArchetype("generic_trainer");
  bad.cl_alpha_1rad = 0.0;
  EXPECT_THROW(Aircraft6dofEntityModel("bad", bad), std::invalid_argument);

  config.initial.mass_kg = 0.0;
  EXPECT_THROW(registry.create(config, "enu-wgs84", "hifi"), std::invalid_argument);
  config.initial.mass_kg = -1.0;
  config.initial.velocity_mps = {5.0, 0.0, 0.0};
  Aircraft6dofEntityModel slow("generic_trainer");
  EXPECT_THROW(slow.initialize(config), std::invalid_argument);
}
