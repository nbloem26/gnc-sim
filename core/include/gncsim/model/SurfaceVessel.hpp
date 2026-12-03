#pragma once

#include "gncsim/model/EntityLifecycle.hpp"

namespace gncsim {

struct SurfaceVesselParameters {
  double max_speed_mps = 25.0;
  double max_turn_radps = 0.25;
  double current_east_mps = 0.0;
  double current_north_mps = 0.0;
};

class SurfaceVesselEntityModel final : public IEntityModel {
 public:
  explicit SurfaceVesselEntityModel(SurfaceVesselParameters parameters = {});

  EntityModelMetadata metadata() const override;
  EntityRuntimeState initialize(const EntityConfig& entity) const override;
  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override;
  EntityTelemetry telemetry(const EntityRuntimeState& state) const override;
  EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                    double end_time_s) const override;

 private:
  SurfaceVesselParameters parameters_;
};

}  // namespace gncsim
