#include "gncsim/model/EntityRegistry.hpp"

#include <stdexcept>
#include <utility>

#include "gncsim/model/Aircraft6dof.hpp"
#include "gncsim/model/FixedWing.hpp"
#include "gncsim/model/KinematicBicycle.hpp"
#include "gncsim/model/SurfaceVessel.hpp"

namespace gncsim {

namespace {

class StationaryTestModel final : public IEntityModel {
 public:
  EntityModelMetadata metadata() const override {
    return {"stationary_test", "test", "position_m velocity_mps",
            "enu-wgs84",       "fast", "tests/entity_lifecycle_test.cpp"};
  }

  EntityRuntimeState initialize(const EntityConfig& entity) const override {
    EntityRuntimeState state;
    state.position_m = entity.initial.position_m;
    state.velocity_mps = {0.0, 0.0, 0.0};
    return state;
  }

  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override {
    EntityRuntimeState next = state;
    next.time_s += dt_s;
    return next;
  }

  EntityTelemetry telemetry(const EntityRuntimeState& state) const override {
    return {state.position_m, {0.0, 0.0, 0.0}};
  }

  EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                    double end_time_s) const override {
    return state.time_s >= end_time_s
               ? EntityModelTerminalState{true, "simulation_end", "shared simulation horizon"}
               : EntityModelTerminalState{};
  }
};

class PassthroughEntityModel final : public IEntityModel {
 public:
  explicit PassthroughEntityModel(std::string model_id) : model_id_(std::move(model_id)) {}

  EntityModelMetadata metadata() const override {
    return {model_id_,   "heterogeneous", "position_m velocity_mps",
            "enu-wgs84", "fast",          "tests/entity_lifecycle_test.cpp"};
  }

  EntityRuntimeState initialize(const EntityConfig& entity) const override {
    EntityRuntimeState state;
    state.position_m = entity.initial.position_m;
    state.velocity_mps = entity.initial.velocity_mps;
    return state;
  }

  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override {
    EntityRuntimeState next = state;
    next.time_s += dt_s;
    next.position_m = state.position_m + state.velocity_mps * dt_s;
    return next;
  }

  EntityTelemetry telemetry(const EntityRuntimeState& state) const override {
    return {state.position_m, state.velocity_mps};
  }

  EntityModelTerminalState terminal(const EntityRuntimeState&, double) const override { return {}; }

 private:
  std::string model_id_;
};

class ConstantVelocityTestModel final : public IEntityModel {
 public:
  EntityModelMetadata metadata() const override {
    return {
        "constant_velocity_test",         "test", "position_m velocity_mps", "enu-wgs84", "fast",
        "tests/entity_lifecycle_test.cpp"};
  }

  EntityRuntimeState initialize(const EntityConfig& entity) const override {
    EntityRuntimeState state;
    state.position_m = entity.initial.position_m;
    state.velocity_mps = entity.initial.velocity_mps;
    return state;
  }

  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override {
    EntityRuntimeState next = state;
    next.time_s += dt_s;
    next.position_m = state.position_m + state.velocity_mps * dt_s;
    return next;
  }

  EntityTelemetry telemetry(const EntityRuntimeState& state) const override {
    return {state.position_m, state.velocity_mps};
  }

  EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                    double end_time_s) const override {
    return state.time_s >= end_time_s
               ? EntityModelTerminalState{true, "simulation_end", "shared simulation horizon"}
               : EntityModelTerminalState{};
  }
};

}  // namespace

EntityModelRegistry::EntityModelRegistry() = default;

std::unique_ptr<IEntityModel> EntityModelRegistry::create(const EntityConfig& entity,
                                                          const std::string& frame,
                                                          const std::string& tier) const {
  if (entity.model == "stationary_test") {
    auto model = std::make_unique<StationaryTestModel>();
    const auto metadata = model->metadata();
    if (metadata.supported_frame != frame) {
      throw std::invalid_argument("entity model 'stationary_test' does not support frame '" +
                                  frame + "'");
    }
    if (metadata.fidelity_tier != tier) {
      throw std::invalid_argument("entity model 'stationary_test' is tier '" +
                                  metadata.fidelity_tier + "', not '" + tier + "'");
    }
    return model;
  }
  if (entity.model == "fixed_wing_3dof") {
    const std::string archetype =
        entity.initial.archetype.empty() ? "transport" : entity.initial.archetype;
    auto model = std::make_unique<FixedWingEntityModel>(archetype);
    const auto metadata = model->metadata();
    if (metadata.supported_frame != frame) {
      throw std::invalid_argument("entity model 'fixed_wing_3dof' does not support frame '" +
                                  frame + "'");
    }
    if (metadata.fidelity_tier != tier) {
      throw std::invalid_argument("entity model 'fixed_wing_3dof' is tier '" +
                                  metadata.fidelity_tier + "', not '" + tier + "'");
    }
    return model;
  }
  if (entity.model == "fixed_wing_6dof") {
    const std::string archetype =
        entity.initial.archetype.empty() ? "generic_transport" : entity.initial.archetype;
    Aircraft6dofParameters parameters = aircraft6dofArchetype(archetype);
    const auto apply = [](double value, double& target) {
      if (value != -1.0) target = value;
    };
    apply(entity.initial.min_speed_mps, parameters.min_speed_mps);
    apply(entity.initial.max_speed_mps_6dof, parameters.max_speed_mps);
    apply(entity.initial.mass_kg, parameters.mass_kg);
    apply(entity.initial.ixx_kgm2, parameters.ixx_kgm2);
    apply(entity.initial.iyy_kgm2, parameters.iyy_kgm2);
    apply(entity.initial.izz_kgm2, parameters.izz_kgm2);
    parameters.ixy_kgm2 = entity.initial.ixy_kgm2;
    parameters.ixz_kgm2 = entity.initial.ixz_kgm2;
    parameters.iyz_kgm2 = entity.initial.iyz_kgm2;
    apply(entity.initial.ref_area_m2, parameters.ref_area_m2);
    apply(entity.initial.ref_length_m, parameters.ref_length_m);
    apply(entity.initial.cd0, parameters.cd0);
    apply(entity.initial.cl_alpha_1rad, parameters.cl_alpha_1rad);
    apply(entity.initial.cm_alpha_1rad, parameters.cm_alpha_1rad);
    apply(entity.initial.cm_q_1rad, parameters.cm_q_1rad);
    apply(entity.initial.cl_p_1rad, parameters.cl_p_1rad);
    apply(entity.initial.thrust_n, parameters.thrust_n);
    apply(entity.initial.actuator_time_constant_s, parameters.actuator_time_constant_s);
    apply(entity.initial.actuator_deflection_limit_rad, parameters.actuator_deflection_limit_rad);
    apply(entity.initial.actuator_rate_limit_radps, parameters.actuator_rate_limit_radps);
    apply(entity.initial.control_effectiveness_nm_per_rad,
          parameters.control_effectiveness_nm_per_rad);
    auto model = std::make_unique<Aircraft6dofEntityModel>(archetype, parameters);
    const auto metadata = model->metadata();
    if (metadata.supported_frame != frame) {
      throw std::invalid_argument("entity model 'fixed_wing_6dof' does not support frame '" +
                                  frame + "'");
    }
    if (metadata.fidelity_tier != tier) {
      throw std::invalid_argument("entity model 'fixed_wing_6dof' is tier '" +
                                  metadata.fidelity_tier + "', not '" + tier + "'");
    }
    return model;
  }
  if (entity.model == "kinematic_bicycle") {
    KinematicBicycleParameters parameters;
    parameters.wheelbase_m =
        entity.initial.wheelbase_m > 0.0 ? entity.initial.wheelbase_m : parameters.wheelbase_m;
    parameters.max_steering_rad = entity.initial.max_steering_rad > 0.0
                                      ? entity.initial.max_steering_rad
                                      : parameters.max_steering_rad;
    parameters.max_speed_mps = entity.initial.max_speed_mps > 0.0 ? entity.initial.max_speed_mps
                                                                  : parameters.max_speed_mps;
    parameters.max_accel_mps2 = entity.initial.max_accel_mps2 > 0.0 ? entity.initial.max_accel_mps2
                                                                    : parameters.max_accel_mps2;
    auto model = std::make_unique<KinematicBicycleEntityModel>(parameters);
    const auto metadata = model->metadata();
    if (metadata.supported_frame != frame) {
      throw std::invalid_argument("entity model 'kinematic_bicycle' does not support frame '" +
                                  frame + "'");
    }
    if (metadata.fidelity_tier != tier) {
      throw std::invalid_argument("entity model 'kinematic_bicycle' is tier '" +
                                  metadata.fidelity_tier + "', not '" + tier + "'");
    }
    return model;
  }
  if (entity.model == "surface_vessel_kinematic") {
    SurfaceVesselParameters parameters;
    parameters.max_speed_mps = entity.initial.max_speed_mps_vessel;
    parameters.max_turn_radps = entity.initial.max_turn_radps;
    parameters.current_east_mps = entity.initial.current_east_mps;
    parameters.current_north_mps = entity.initial.current_north_mps;
    auto model = std::make_unique<SurfaceVesselEntityModel>(parameters);
    const auto metadata = model->metadata();
    if (metadata.supported_frame != frame) {
      throw std::invalid_argument(
          "entity model 'surface_vessel_kinematic' does not support frame '" + frame + "'");
    }
    if (metadata.fidelity_tier != tier) {
      throw std::invalid_argument("entity model 'surface_vessel_kinematic' is tier '" +
                                  metadata.fidelity_tier + "', not '" + tier + "'");
    }
    return model;
  }
  if (entity.model == "constant_velocity_test") {
    auto model = std::make_unique<ConstantVelocityTestModel>();
    const auto metadata = model->metadata();
    if (metadata.supported_frame != frame) {
      throw std::invalid_argument("entity model 'constant_velocity_test' does not support frame '" +
                                  frame + "'");
    }
    if (metadata.fidelity_tier != tier) {
      throw std::invalid_argument("entity model 'constant_velocity_test' is tier '" +
                                  metadata.fidelity_tier + "', not '" + tier + "'");
    }
    return model;
  }
  throw std::invalid_argument("unknown entity model ID '" + entity.model + "'");
}

std::vector<EntityModelMetadata> EntityModelRegistry::metadata() const {
  return {{"fixed_wing_3dof", "aircraft", "position_m velocity_mps", "enu-wgs84", "fast",
           "tests/entity_lifecycle_test.cpp"},
          {"surface_vessel_kinematic", "surface_vessel",
           "position_m velocity_mps heading_rad speed_mps", "enu-wgs84", "fast",
           "tests/surface_vessel_test.cpp"},
          {"kinematic_bicycle", "ground_vehicle", "position_m velocity_mps heading_rad speed_mps",
           "enu-wgs84", "fast", "tests/entity_lifecycle_test.cpp"},
          {"stationary_test", "test", "position_m velocity_mps", "enu-wgs84", "fast",
           "tests/entity_lifecycle_test.cpp"},
          {"constant_velocity_test", "test", "position_m velocity_mps", "enu-wgs84", "fast",
           "tests/entity_lifecycle_test.cpp"}};
}

}  // namespace gncsim
