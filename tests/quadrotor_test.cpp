#include "gncsim/model/Quadrotor.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "gncsim/core/Config.hpp"
#include "gncsim/model/EntityRegistry.hpp"
#include "gncsim/scenario/Runner.hpp"

using namespace gncsim;

namespace {
constexpr double kGravityMps2 = 9.80665;
constexpr double kPi = 3.14159265358979323846;

EntityConfig hoverConfig(const std::string& archetype = "small") {
  EntityConfig config;
  config.entity_id = archetype;
  config.kind = "rotorcraft";
  config.model = "quadrotor_6dof";
  config.initial.archetype = archetype;
  config.initial.position_m = {0.0, 0.0, 100.0};
  return config;
}

EntityRuntimeState advance(const QuadrotorEntityModel& model, EntityRuntimeState state,
                           double duration_s, double dt_s) {
  const int steps = static_cast<int>(std::llround(duration_s / dt_s));
  for (int i = 0; i < steps; ++i) state = model.update(state, dt_s);
  return state;
}

void expectActuatorsBounded(const EntityRuntimeState& state, const QuadrotorArchetype& archetype) {
  double sum_n = 0.0;
  for (double thrust_n : state.rotor_thrust_n) {
    EXPECT_GE(thrust_n, 0.0);
    EXPECT_LE(thrust_n, archetype.max_thrust_n + 1e-12);
    sum_n += thrust_n;
  }
  EXPECT_NEAR(sum_n, state.total_thrust_n, 1e-12);
  EXPECT_LE(sum_n, archetype.max_total_thrust_n + 1e-12);
}
}  // namespace

TEST(Quadrotor, ArchetypesHaveDistinctPhysicalBounds) {
  const QuadrotorArchetype& small = quadrotorArchetype("small");
  const QuadrotorArchetype& utility = quadrotorArchetype("utility");
  EXPECT_LT(small.mass_kg, utility.mass_kg);
  EXPECT_LT(small.arm_m, utility.arm_m);
  EXPECT_GT(utility.inertia_xx_kgm2, small.inertia_xx_kgm2);
  EXPECT_GT(utility.max_total_thrust_n, small.max_total_thrust_n);
  EXPECT_GT(small.max_tilt_rad, utility.max_tilt_rad);
  EXPECT_GT(small.max_yaw_radps, utility.max_yaw_radps);
}

TEST(Quadrotor, HoverMatchesStaticAnalyticSolution) {
  const QuadrotorArchetype& archetype = quadrotorArchetype("small");
  const EntityConfig config = hoverConfig();
  QuadrotorEntityModel model(archetype);
  EntityRuntimeState state = advance(model, model.initialize(config), 2.0, 0.01);

  EXPECT_NEAR(state.position_m.x, 0.0, 1e-12);
  EXPECT_NEAR(state.position_m.y, 0.0, 1e-12);
  EXPECT_NEAR(state.position_m.z, 100.0, 1e-12);
  EXPECT_NEAR(state.velocity_mps.norm(), 0.0, 1e-12);
  EXPECT_NEAR(state.roll_rad, 0.0, 1e-12);
  EXPECT_NEAR(state.pitch_rad, 0.0, 1e-12);
  EXPECT_NEAR(state.total_thrust_n, archetype.mass_kg * kGravityMps2, 1e-12);
  expectActuatorsBounded(state, archetype);
}

TEST(Quadrotor, ConstantAccelerationMatchesAnalyticTranslation) {
  EntityConfig config = hoverConfig();
  constexpr double desired_accel_mps2 = 2.0;
  config.initial.desired_accel_e_mps2 = desired_accel_mps2;
  QuadrotorEntityModel model("small");
  EntityRuntimeState state = model.initialize(config);
  state.pitch_rad = std::atan(desired_accel_mps2 / kGravityMps2);
  state.angular_velocity_radps = {};

  constexpr double duration_s = 1.0;
  state = advance(model, state, duration_s, 0.01);
  EXPECT_NEAR(state.velocity_mps.x, desired_accel_mps2 * duration_s, 2e-10);
  EXPECT_NEAR(state.position_m.x, 0.5 * desired_accel_mps2 * duration_s * duration_s, 2e-10);
  EXPECT_NEAR(state.velocity_mps.z, 0.0, 2e-10);
  EXPECT_NEAR(state.position_m.z, 100.0, 2e-10);
  EXPECT_NEAR(state.pitch_rad, std::atan(desired_accel_mps2 / kGravityMps2), 1e-11);
}

TEST(Quadrotor, CombinedAccelerationPreservesEnuDirectionAndUsesRadialTiltLimit) {
  EntityConfig config = hoverConfig();
  config.initial.desired_accel_e_mps2 = 4.0;
  config.initial.desired_accel_n_mps2 = 4.0;

  QuadrotorArchetype enlarged_tilt = quadrotorArchetype("small");
  enlarged_tilt.max_tilt_rad = 0.6;
  QuadrotorEntityModel model(enlarged_tilt);
  EntityRuntimeState state = model.initialize(config);
  const QuadrotorControllerCommand command = QuadrotorController::command(enlarged_tilt, state);
  state.roll_rad = command.target_roll_rad;
  state.pitch_rad = command.target_pitch_rad;

  constexpr double duration_s = 1.0;
  state = advance(model, state, duration_s, 0.01);
  EXPECT_NEAR(state.velocity_mps.x, 4.0, 2e-10);
  EXPECT_NEAR(state.velocity_mps.y, 4.0, 2e-10);
  EXPECT_NEAR(state.velocity_mps.z, 0.0, 2e-10);
  EXPECT_NEAR(state.velocity_mps.x / state.velocity_mps.y, 1.0, 1e-12);

  const QuadrotorArchetype limited = quadrotorArchetype("small");
  const QuadrotorControllerCommand limited_command =
      QuadrotorController::command(limited, model.initialize(config));
  const double combined_tilt_rad = std::acos(std::cos(limited_command.target_roll_rad) *
                                             std::cos(limited_command.target_pitch_rad));
  EXPECT_NEAR(combined_tilt_rad, limited.max_tilt_rad, 1e-12);
  const double limited_body_east =
      std::cos(limited_command.target_roll_rad) * std::sin(limited_command.target_pitch_rad);
  const double limited_body_north = -std::sin(limited_command.target_roll_rad);
  EXPECT_NEAR(limited_body_east / limited_body_north, 1.0, 1e-12);
}

TEST(Quadrotor, NegativeDesiredHeadingFromConfigIsHonoredAsPresent) {
  const SimConfig config = loadConfigFromString(R"({
    "schema_version":2,"scenario_id":"negative-heading","frame":"enu-wgs84",
    "end_time_s":1.0,"dt_s":0.01,
    "entities":[{"entity_id":"q","kind":"rotorcraft","model":"quadrotor_6dof",
      "initial":{"position_m":[0,0,100],"velocity_mps":[0,0,0],
                  "desired_heading_rad":-0.7853981633974483}}]})");
  ASSERT_EQ(config.entities.size(), 1u);
  EXPECT_TRUE(config.entities[0].initial.desired_heading_rad_set);

  EntityModelRegistry registry;
  const auto model = registry.create(config.entities[0], config.frame, "fast");
  EntityRuntimeState state = model->initialize(config.entities[0]);
  EXPECT_DOUBLE_EQ(state.desired_heading_rad, -0.7853981633974483);
  state = model->update(state, 0.01);
  EXPECT_LT(state.yaw_rad, 0.0);
}

TEST(Quadrotor, ControllerSettlesTranslationAndHeadingTurnWithinEnvelope) {
  EntityConfig config = hoverConfig();
  config.initial.desired_accel_e_mps2 = 2.0;
  config.initial.desired_heading_rad = 0.5 * kPi;
  QuadrotorEntityModel model("small");
  EntityRuntimeState state = model.initialize(config);
  const QuadrotorControllerCommand initial_command =
      QuadrotorController::command(quadrotorArchetype("small"), state);
  EXPECT_DOUBLE_EQ(initial_command.target_yaw_rate_radps,
                   quadrotorArchetype("small").max_yaw_radps);
  state = advance(model, state, 4.0, 0.005);

  EXPECT_GT(state.velocity_mps.x, 3.0);
  EXPECT_NEAR(state.pitch_rad, 0.0, 1e-3);
  EXPECT_NEAR(state.yaw_rad, 0.5 * kPi, 1e-3);
  EXPECT_LE(std::fabs(state.roll_rad), quadrotorArchetype("small").max_tilt_rad + 0.01);
  EXPECT_LE(std::fabs(state.pitch_rad), quadrotorArchetype("small").max_tilt_rad + 0.01);
  expectActuatorsBounded(state, quadrotorArchetype("small"));
}

TEST(Quadrotor, XMixingReproducesIndependentMomentEquationsAndSaturates) {
  const QuadrotorArchetype& archetype = quadrotorArchetype("small");
  const std::array<double, 4> mixed =
      quadrotorMixThrust(archetype, archetype.mass_kg * kGravityMps2, {0.1, -0.05, 0.01});
  const Vector3 actual_moment_nm = quadrotorRotorMoment(archetype, mixed);
  EXPECT_NEAR(actual_moment_nm.x, 0.1, 1e-12);
  EXPECT_NEAR(actual_moment_nm.y, -0.05, 1e-12);
  EXPECT_NEAR(actual_moment_nm.z, 0.01, 1e-12);

  const std::array<double, 4> no_thrust = quadrotorMixThrust(archetype, 0.0, {});
  for (double thrust_n : no_thrust) EXPECT_DOUBLE_EQ(thrust_n, 0.0);

  const std::array<double, 4> saturated =
      quadrotorMixThrust(archetype, 1000.0, {100.0, -100.0, 100.0});
  double sum_n = 0.0;
  for (double thrust_n : saturated) {
    EXPECT_GE(thrust_n, 0.0);
    EXPECT_LE(thrust_n, archetype.max_thrust_n + 1e-12);
    sum_n += thrust_n;
  }
  EXPECT_LE(sum_n, archetype.max_total_thrust_n + 1e-12);
}

TEST(Quadrotor, RegistrySelectsBothArchetypesAndRejectsInvalidConfigurations) {
  EntityModelRegistry registry;
  const EntityConfig small = hoverConfig("small");
  const EntityConfig utility = hoverConfig("utility");
  EXPECT_EQ(registry.create(small, "enu-wgs84", "fast")->initialize(small).archetype, "small");
  EXPECT_EQ(registry.create(utility, "enu-wgs84", "fast")->initialize(utility).archetype,
            "utility");

  EntityConfig wrong_kind = small;
  wrong_kind.kind = "aircraft";
  EXPECT_THROW(registry.create(wrong_kind, "enu-wgs84", "fast"), std::invalid_argument);
  EntityConfig no_mass = small;
  no_mass.initial.mass_kg = 0.0;
  EXPECT_THROW(registry.create(no_mass, "enu-wgs84", "fast"), std::invalid_argument);
  no_mass.initial.mass_kg = -1.0;
  no_mass.initial.max_total_thrust_n = 1.0;
  EXPECT_THROW(registry.create(no_mass, "enu-wgs84", "fast"), std::invalid_argument);
  EXPECT_THROW(quadrotorArchetype("not-an-archetype"), std::invalid_argument);

  QuadrotorArchetype invalid = quadrotorArchetype("small");
  invalid.inertia_zz_kgm2 = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((void)QuadrotorEntityModel(invalid), std::invalid_argument);
  invalid = quadrotorArchetype("small");
  invalid.max_total_thrust_n = 4.1 * invalid.max_thrust_n;
  EXPECT_THROW((void)QuadrotorEntityModel(invalid), std::invalid_argument);
}

TEST(Quadrotor, SchemaAcceptsRotorcraftAndInvalidOverridesFailAtExecution) {
  const SimConfig valid = loadConfigFromString(R"({
    "schema_version":2,"scenario_id":"quad-valid","frame":"enu-wgs84",
    "end_time_s":0.01,"dt_s":0.01,
    "entities":[{"entity_id":"q","kind":"rotorcraft","model":"quadrotor_6dof",
      "initial":{"position_m":[0,0,100],"velocity_mps":[0,0,0]}}]})");
  EXPECT_NO_THROW(runSimulation(valid));

  const SimConfig invalid = loadConfigFromString(R"({
    "schema_version":2,"scenario_id":"quad-invalid","frame":"enu-wgs84",
    "end_time_s":0.01,"dt_s":0.01,
    "entities":[{"entity_id":"q","kind":"rotorcraft","model":"quadrotor_6dof",
      "initial":{"position_m":[0,0,100],"velocity_mps":[0,0,0],"mass_kg":0}}]})");
  EXPECT_THROW(runSimulation(invalid), std::invalid_argument);
}

TEST(Quadrotor, IntegrationIsDeterministicAndRejectsInvalidStep) {
  EntityConfig config = hoverConfig();
  config.initial.desired_accel_e_mps2 = 1.0;
  config.initial.desired_accel_n_mps2 = -0.5;
  QuadrotorEntityModel model("small");
  EntityRuntimeState a = model.initialize(config);
  EntityRuntimeState b = model.initialize(config);
  for (int i = 0; i < 100; ++i) {
    a = model.update(a, 0.002);
    b = model.update(b, 0.002);
  }
  EXPECT_DOUBLE_EQ(a.position_m.x, b.position_m.x);
  EXPECT_DOUBLE_EQ(a.position_m.y, b.position_m.y);
  EXPECT_DOUBLE_EQ(a.position_m.z, b.position_m.z);
  EXPECT_DOUBLE_EQ(a.roll_rad, b.roll_rad);
  EXPECT_DOUBLE_EQ(a.pitch_rad, b.pitch_rad);
  for (std::size_t i = 0; i < a.rotor_thrust_n.size(); ++i) {
    EXPECT_DOUBLE_EQ(a.rotor_thrust_n[i], b.rotor_thrust_n[i]);
  }
  EXPECT_THROW(model.update(a, 0.0), std::invalid_argument);
  EXPECT_THROW(model.update(a, -0.01), std::invalid_argument);
}
