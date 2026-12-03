#include "gncsim/model/EntityRegistry.hpp"

#include <stdexcept>
#include <utility>

#include "gncsim/model/FixedWing.hpp"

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

  EntityModelTerminalState terminal(const EntityRuntimeState&, double) const override { return {}; }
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
  if (entity.model == "kinematic_bicycle") {
    auto model = std::make_unique<PassthroughEntityModel>(entity.model);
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
          {"kinematic_bicycle", "ground_vehicle", "position_m velocity_mps", "enu-wgs84", "fast",
           "tests/entity_lifecycle_test.cpp"},
          {"stationary_test", "test", "position_m velocity_mps", "enu-wgs84", "fast",
           "tests/entity_lifecycle_test.cpp"},
          {"constant_velocity_test", "test", "position_m velocity_mps", "enu-wgs84", "fast",
           "tests/entity_lifecycle_test.cpp"}};
}

}  // namespace gncsim
