#include "gncsim/model/FixedWing.hpp"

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

const FixedWingArchetype& fixedWingArchetype(const std::string& name) {
  static const FixedWingArchetype transport{"transport", 45.0, 260.0, 8.0, 0.15, 0.12};
  static const FixedWingArchetype trainer{"trainer", 25.0, 120.0, 5.0, 0.35, 0.20};
  static const FixedWingArchetype small_uav{"small_uav", 12.0, 55.0, 3.0, 0.60, 0.35};
  if (name == "transport") return transport;
  if (name == "trainer") return trainer;
  if (name == "small_uav") return small_uav;
  throw std::invalid_argument("unknown fixed-wing archetype '" + name + "'");
}

FixedWingEntityModel::FixedWingEntityModel(std::string archetype)
    : archetype_(fixedWingArchetype(archetype)) {}

EntityModelMetadata FixedWingEntityModel::metadata() const {
  return {
      "fixed_wing_3dof", "aircraft", "position_m velocity_mps heading_rad flight_path_angle_rad",
      "enu-wgs84",       "fast",     "tests/fixed_wing_test.cpp docs/MODELS.md"};
}

EntityRuntimeState FixedWingEntityModel::initialize(const EntityConfig& entity) const {
  EntityRuntimeState state;
  state.position_m = entity.initial.position_m;
  state.velocity_mps = entity.initial.velocity_mps;
  state.speed_mps = state.velocity_mps.norm();
  state.heading_rad = entity.initial.heading_rad;
  if (state.heading_rad == 0.0 && std::hypot(state.velocity_mps.x, state.velocity_mps.y) > 1e-12) {
    state.heading_rad = std::atan2(state.velocity_mps.y, state.velocity_mps.x);
  }
  state.flight_path_angle_rad = entity.initial.flight_path_angle_rad;
  if (entity.initial.desired_speed_mps >= 0.0) {
    state.desired_speed_mps =
        clamp(entity.initial.desired_speed_mps, archetype_.min_speed_mps, archetype_.max_speed_mps);
  } else {
    state.desired_speed_mps =
        clamp(state.speed_mps, archetype_.min_speed_mps, archetype_.max_speed_mps);
  }
  state.desired_heading_rad =
      entity.initial.desired_heading_rad_set || entity.initial.desired_heading_rad >= 0.0
          ? entity.initial.desired_heading_rad
          : state.heading_rad;
  state.desired_fpa_rad = entity.initial.desired_fpa_rad >= 0.0 ? entity.initial.desired_fpa_rad
                                                                : state.flight_path_angle_rad;
  state.archetype = archetype_.name;
  return state;
}

EntityRuntimeState FixedWingEntityModel::update(const EntityRuntimeState& state,
                                                double dt_s) const {
  EntityRuntimeState next = state;
  next.time_s += dt_s;

  double speed_mps = state.speed_mps;
  const double speed_error = state.desired_speed_mps - speed_mps;
  speed_mps +=
      clamp(speed_error, -archetype_.max_accel_mps2 * dt_s, archetype_.max_accel_mps2 * dt_s);
  speed_mps = clamp(speed_mps, archetype_.min_speed_mps, archetype_.max_speed_mps);

  const double heading_error = wrapPi(state.desired_heading_rad - state.heading_rad);
  const double heading_rad =
      state.heading_rad +
      clamp(heading_error, -archetype_.max_turn_radps * dt_s, archetype_.max_turn_radps * dt_s);

  const double fpa_error = state.desired_fpa_rad - state.flight_path_angle_rad;
  const double fpa_rad =
      state.flight_path_angle_rad +
      clamp(fpa_error, -archetype_.max_climb_radps * dt_s, archetype_.max_climb_radps * dt_s);

  next.speed_mps = speed_mps;
  next.heading_rad = wrapPi(heading_rad);
  next.flight_path_angle_rad = fpa_rad;
  next.velocity_mps = {speed_mps * std::cos(fpa_rad) * std::cos(next.heading_rad),
                       speed_mps * std::cos(fpa_rad) * std::sin(next.heading_rad),
                       speed_mps * std::sin(fpa_rad)};
  next.position_m = state.position_m + next.velocity_mps * dt_s;
  return next;
}

EntityTelemetry FixedWingEntityModel::telemetry(const EntityRuntimeState& state) const {
  return {state.position_m, state.velocity_mps};
}

EntityModelTerminalState FixedWingEntityModel::terminal(const EntityRuntimeState& state,
                                                        double end_time_s) const {
  if (state.position_m.z <= 0.0) {
    return {true, "ground_impact", "fixed-wing state reached ground altitude"};
  }
  if (state.time_s >= end_time_s) {
    return {true, "simulation_end", "shared simulation horizon"};
  }
  return {};
}

}  // namespace gncsim
