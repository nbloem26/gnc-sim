#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "gncsim/core/Config.hpp"
#include "gncsim/math/Vector3.hpp"

namespace gncsim {

struct EntityRuntimeState {
  double time_s = 0.0;
  Vector3 position_m;
  Vector3 velocity_mps;
};

struct EntityModelTerminalState {
  bool terminated = false;
  std::string code;
  std::string reason;
};

struct EntityTelemetry {
  Vector3 position_m;
  Vector3 velocity_mps;
};

struct EntityModelMetadata {
  std::string model_id;
  std::string domain;
  std::string state_schema;
  std::string supported_frame;
  std::string fidelity_tier;
  std::string evidence;
};

class IEntityModel {
 public:
  virtual ~IEntityModel() = default;
  virtual EntityModelMetadata metadata() const = 0;
  virtual EntityRuntimeState initialize(const EntityConfig& entity) const = 0;
  virtual EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const = 0;
  virtual EntityTelemetry telemetry(const EntityRuntimeState& state) const = 0;
  virtual EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                            double end_time_s) const = 0;
};

}  // namespace gncsim
