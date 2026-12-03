#include "gncsim/model/SurfaceVessel.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gncsim {

namespace {
constexpr double kPi = 3.14159265358979323846;

double wrapPi(double angle_rad) {
  while (angle_rad > kPi) angle_rad -= 2.0 * kPi;
  while (angle_rad < -kPi) angle_rad += 2.0 * kPi;
  return angle_rad;
}

double clamp(double value, double low, double high) { return std::max(low, std::min(high, value)); }
}  // namespace

SurfaceVesselEntityModel::SurfaceVesselEntityModel(SurfaceVesselParameters parameters)
    : parameters_(parameters) {}

EntityModelMetadata SurfaceVesselEntityModel::metadata() const {
  return {"surface_vessel_kinematic",
          "surface_vessel",
          "position_m velocity_mps heading_rad speed_mps",
          "enu-wgs84",
          "fast",
          "tests/surface_vessel_test.cpp docs/MODELS.md"};
}

EntityRuntimeState SurfaceVesselEntityModel::initialize(const EntityConfig& entity) const {
  EntityRuntimeState state;
  state.position_m = entity.initial.position_m;
  state.velocity_mps = entity.initial.velocity_mps;
  state.speed_mps = std::hypot(state.velocity_mps.x, state.velocity_mps.y);
  state.heading_rad = entity.initial.heading_rad;
  if (std::hypot(state.velocity_mps.x, state.velocity_mps.y) > 1e-12) {
    state.heading_rad = std::atan2(state.velocity_mps.y, state.velocity_mps.x);
  }
  state.desired_speed_mps =
      entity.initial.desired_speed_mps >= 0.0
          ? clamp(entity.initial.desired_speed_mps, 0.0, parameters_.max_speed_mps)
          : clamp(state.speed_mps, 0.0, parameters_.max_speed_mps);
  state.desired_heading_rad = entity.initial.desired_heading_rad >= 0.0
                                  ? entity.initial.desired_heading_rad
                                  : state.heading_rad;
  state.archetype = "surface_vessel";
  return state;
}

EntityRuntimeState SurfaceVesselEntityModel::update(const EntityRuntimeState& state,
                                                    double dt_s) const {
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {
    throw std::invalid_argument("surface vessel dt_s must be finite and positive");
  }

  EntityRuntimeState next = state;
  next.time_s += dt_s;

  const double target_speed_mps = clamp(state.desired_speed_mps, 0.0, parameters_.max_speed_mps);
  next.speed_mps = target_speed_mps;

  const double heading_error_rad = wrapPi(state.desired_heading_rad - state.heading_rad);
  next.heading_rad =
      wrapPi(state.heading_rad + clamp(heading_error_rad, -parameters_.max_turn_radps * dt_s,
                                       parameters_.max_turn_radps * dt_s));

  const Vector3 vessel_velocity_mps{next.speed_mps * std::cos(next.heading_rad),
                                    next.speed_mps * std::sin(next.heading_rad), 0.0};
  next.velocity_mps = {vessel_velocity_mps.x + parameters_.current_east_mps,
                       vessel_velocity_mps.y + parameters_.current_north_mps, 0.0};
  next.position_m = state.position_m + next.velocity_mps * dt_s;
  return next;
}

EntityTelemetry SurfaceVesselEntityModel::telemetry(const EntityRuntimeState& state) const {
  return {state.position_m, state.velocity_mps};
}

EntityModelTerminalState SurfaceVesselEntityModel::terminal(const EntityRuntimeState& state,
                                                            double end_time_s) const {
  if (state.time_s >= end_time_s) {
    return {true, "simulation_end", "shared simulation horizon"};
  }
  return {};
}

}  // namespace gncsim
