#pragma once

#include <string>

#include "gncsim/model/EntityLifecycle.hpp"

namespace gncsim {

struct FixedWingArchetype {
  std::string name;
  double min_speed_mps = 0.0;
  double max_speed_mps = 0.0;
  double max_accel_mps2 = 0.0;
  double max_turn_radps = 0.0;
  double max_climb_radps = 0.0;
};

const FixedWingArchetype& fixedWingArchetype(const std::string& name);

class FixedWingEntityModel final : public IEntityModel {
 public:
  explicit FixedWingEntityModel(std::string archetype);

  EntityModelMetadata metadata() const override;
  EntityRuntimeState initialize(const EntityConfig& entity) const override;
  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override;
  EntityTelemetry telemetry(const EntityRuntimeState& state) const override;
  EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                    double end_time_s) const override;

 private:
  FixedWingArchetype archetype_;
};

}  // namespace gncsim
