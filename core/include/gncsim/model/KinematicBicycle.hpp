#pragma once

#include <string>
#include <vector>

#include "gncsim/model/EntityLifecycle.hpp"

namespace gncsim {

struct KinematicBicycleParameters {
  double wheelbase_m = 2.7;
  double max_steering_rad = 0.6;
  double max_speed_mps = 35.0;
  double max_accel_mps2 = 3.0;
};

class KinematicBicycleEntityModel final : public IEntityModel {
 public:
  explicit KinematicBicycleEntityModel(KinematicBicycleParameters parameters = {});

  EntityModelMetadata metadata() const override;
  EntityRuntimeState initialize(const EntityConfig& entity) const override;
  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override;
  EntityTelemetry telemetry(const EntityRuntimeState& state) const override;
  EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                    double end_time_s) const override;

 private:
  KinematicBicycleParameters parameters_;
};

}  // namespace gncsim
