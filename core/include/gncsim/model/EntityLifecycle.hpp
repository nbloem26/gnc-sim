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
  double speed_mps = 0.0;
  double heading_rad = 0.0;
  double flight_path_angle_rad = 0.0;
  std::string archetype;
  std::vector<Vector3> waypoints_m;
  double max_speed_mps_vessel = 25.0;
  double max_turn_radps = 0.25;
  double current_east_mps = 0.0;
  double current_north_mps = 0.0;
  std::size_t waypoint_index = 0;
  double desired_speed_mps = -1.0;
  double desired_heading_rad = -1.0;
  double desired_fpa_rad = -1.0;

  // Generic fixed-wing 6DOF state (issue #151).
  Quaternion attitude;
  Vector3 angular_velocity_radps;
  double mass_kg = 1.0;
  double mach = 0.0;
  double roll_deflection_rad = 0.0;
  double pitch_deflection_rad = 0.0;
  double yaw_deflection_rad = 0.0;
  double roll_command_rad = 0.0;
  double pitch_command_rad = 0.0;
  double yaw_command_rad = 0.0;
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
