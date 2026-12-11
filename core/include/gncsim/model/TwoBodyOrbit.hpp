// gnc-sim — deterministic two-body spacecraft entity model.
#pragma once

#include <string>

#include "gncsim/env/EntityAdapters.hpp"
#include "gncsim/model/EntityLifecycle.hpp"

namespace gncsim {

class TwoBodyOrbitEntityModel final : public IEntityModel {
 public:
  explicit TwoBodyOrbitEntityModel(GeodeticOrigin origin = {}, double epoch_time_s = 0.0)
      : origin_(origin), epoch_time_s_(epoch_time_s) {}

  EntityModelMetadata metadata() const override;
  EntityRuntimeState initialize(const EntityConfig& entity) const override;
  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override;
  EntityTelemetry telemetry(const EntityRuntimeState& state) const override;
  EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                    double end_time_s) const override;

 private:
  GeodeticOrigin origin_;
  double epoch_time_s_;
};

}  // namespace gncsim
