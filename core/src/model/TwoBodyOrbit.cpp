#include "gncsim/model/TwoBodyOrbit.hpp"

#include <cmath>
#include <stdexcept>

#include "gncsim/env/Frames.hpp"

namespace gncsim {

namespace {

void rk4Derivative(const Vector3& position_m, const Vector3& velocity_mps, Vector3& dr_mps,
                   Vector3& dv_mps2) {
  dr_mps = velocity_mps;
  dv_mps2 = centralGravity(position_m, false);
}

}  // namespace

EntityModelMetadata TwoBodyOrbitEntityModel::metadata() const {
  return {"two_body",  "spacecraft", "position_m velocity_mps (ECI internally)",
          "enu-wgs84", "fast",       "tests/two_body_orbit_test.cpp docs/MODELS.md"};
}

EntityRuntimeState TwoBodyOrbitEntityModel::initialize(const EntityConfig& entity) const {
  EntityRuntimeState state;
  state.time_s = epoch_time_s_;
  if (entity.initial.eci_initial) {
    state.position_eci_m = entity.initial.position_eci_m;
    state.velocity_eci_mps = entity.initial.velocity_eci_mps;
  } else {
    state.position_eci_m =
        entityPositionEnuToEci(entity.initial.position_m, origin_, epoch_time_s_);
    state.velocity_eci_mps = entityVelocityEnuToEci(
        entity.initial.position_m, entity.initial.velocity_mps, origin_, epoch_time_s_);
  }
  const EntityTelemetry output = telemetry(state);
  state.position_m = output.position_m;
  state.velocity_mps = output.velocity_mps;
  return state;
}

EntityRuntimeState TwoBodyOrbitEntityModel::update(const EntityRuntimeState& state,
                                                   double dt_s) const {
  if (dt_s < 0.0) throw std::invalid_argument("two-body propagation requires dt_s >= 0");

  const Vector3 r0_m = state.position_eci_m;
  const Vector3 v0_mps = state.velocity_eci_mps;

  Vector3 k1r_mps, k1v_mps2;
  rk4Derivative(r0_m, v0_mps, k1r_mps, k1v_mps2);

  Vector3 k2r_mps, k2v_mps2;
  rk4Derivative(r0_m + k1r_mps * (0.5 * dt_s), v0_mps + k1v_mps2 * (0.5 * dt_s), k2r_mps, k2v_mps2);

  Vector3 k3r_mps, k3v_mps2;
  rk4Derivative(r0_m + k2r_mps * (0.5 * dt_s), v0_mps + k2v_mps2 * (0.5 * dt_s), k3r_mps, k3v_mps2);

  Vector3 k4r_mps, k4v_mps2;
  rk4Derivative(r0_m + k3r_mps * dt_s, v0_mps + k3v_mps2 * dt_s, k4r_mps, k4v_mps2);

  EntityRuntimeState next = state;
  next.position_eci_m = r0_m + (k1r_mps + k2r_mps * 2.0 + k3r_mps * 2.0 + k4r_mps) * (dt_s / 6.0);
  next.velocity_eci_mps =
      v0_mps + (k1v_mps2 + k2v_mps2 * 2.0 + k3v_mps2 * 2.0 + k4v_mps2) * (dt_s / 6.0);
  next.time_s = state.time_s + dt_s;
  const EntityTelemetry output = telemetry(next);
  next.position_m = output.position_m;
  next.velocity_mps = output.velocity_mps;
  return next;
}

EntityTelemetry TwoBodyOrbitEntityModel::telemetry(const EntityRuntimeState& state) const {
  return {
      entityPositionEciToEnu(state.position_eci_m, origin_, state.time_s),
      entityVelocityEciToEnu(state.position_eci_m, state.velocity_eci_mps, origin_, state.time_s)};
}

EntityModelTerminalState TwoBodyOrbitEntityModel::terminal(const EntityRuntimeState& state,
                                                           double end_time_s) const {
  if (state.time_s >= end_time_s) {
    return {true, "simulation_end", "shared simulation horizon"};
  }
  return {};
}

}  // namespace gncsim
