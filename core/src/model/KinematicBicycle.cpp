#include "gncsim/model/KinematicBicycle.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gncsim {

namespace {
double clamp(double value, double low, double high) { return std::max(low, std::min(high, value)); }
}  // namespace

KinematicBicycleEntityModel::KinematicBicycleEntityModel(KinematicBicycleParameters parameters)
    : parameters_(parameters) {}

EntityModelMetadata KinematicBicycleEntityModel::metadata() const {
  return {"kinematic_bicycle", "ground_vehicle", "position_m velocity_mps heading_rad speed_mps",
          "enu-wgs84",         "fast",           "tests/kinematic_bicycle_test.cpp docs/MODELS.md"};
}

EntityRuntimeState KinematicBicycleEntityModel::initialize(const EntityConfig& entity) const {
  if (parameters_.wheelbase_m <= 0.0) {
    throw std::invalid_argument("kinematic bicycle wheelbase_m must be positive");
  }
  if (entity.initial.wheelbase_m > 0.0) {
    // Per-entity parameters are validated and copied by this adapter.
  }

  EntityRuntimeState state;
  state.position_m = entity.initial.position_m;
  state.velocity_mps = entity.initial.velocity_mps;
  state.speed_mps = state.velocity_mps.norm();
  state.heading_rad = entity.initial.heading_rad;
  if (std::hypot(state.velocity_mps.x, state.velocity_mps.y) > 1e-12) {
    state.heading_rad = std::atan2(state.velocity_mps.y, state.velocity_mps.x);
  }
  state.archetype = "kinematic_bicycle";
  return state;
}

EntityRuntimeState KinematicBicycleEntityModel::update(const EntityRuntimeState& state,
                                                       double dt_s) const {
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {
    throw std::invalid_argument("kinematic bicycle dt_s must be finite and positive");
  }

  EntityRuntimeState next = state;
  next.time_s += dt_s;

  const double target_speed_mps =
      state.desired_speed_mps >= 0.0
          ? clamp(state.desired_speed_mps, -parameters_.max_speed_mps, parameters_.max_speed_mps)
          : state.speed_mps;
  const double speed_delta_mps =
      clamp(target_speed_mps - state.speed_mps, -parameters_.max_accel_mps2 * dt_s,
            parameters_.max_accel_mps2 * dt_s);
  next.speed_mps = clamp(state.speed_mps + speed_delta_mps, -parameters_.max_speed_mps,
                         parameters_.max_speed_mps);

  const double steering_rad =
      clamp(state.desired_heading_rad, -parameters_.max_steering_rad, parameters_.max_steering_rad);
  const double yaw_rate_radps = next.speed_mps * std::tan(steering_rad) / parameters_.wheelbase_m;
  next.heading_rad = state.heading_rad + yaw_rate_radps * dt_s;
  next.velocity_mps = {next.speed_mps * std::cos(next.heading_rad),
                       next.speed_mps * std::sin(next.heading_rad), 0.0};
  next.position_m = state.position_m + next.velocity_mps * dt_s;
  return next;
}

EntityTelemetry KinematicBicycleEntityModel::telemetry(const EntityRuntimeState& state) const {
  return {state.position_m, state.velocity_mps};
}

EntityModelTerminalState KinematicBicycleEntityModel::terminal(const EntityRuntimeState& state,
                                                               double end_time_s) const {
  if (state.time_s >= end_time_s) {
    return {true, "simulation_end", "shared simulation horizon"};
  }
  return {};
}

}  // namespace gncsim
