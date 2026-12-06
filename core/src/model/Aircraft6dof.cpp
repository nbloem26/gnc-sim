#include "gncsim/model/Aircraft6dof.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <utility>

#include "gncsim/aero/Aero.hpp"
#include "gncsim/dynamics/Dynamics6dofHiFi.hpp"
#include "gncsim/env/Environment.hpp"
#include "gncsim/math/Quaternion.hpp"

namespace gncsim {

namespace {
constexpr double kGravityMps2 = 9.80665;

double clamp(double value, double low, double high) { return std::max(low, std::min(high, value)); }

Vector3 aircraftForce(const EntityState& state, const AtmSample& atmosphere,
                      const Aircraft6dofParameters& parameters) {
  const double speed_mps = state.vel.norm();
  if (speed_mps <= 1e-9) return state.att.rotate(Vector3{1.0, 0.0, 0.0}) * parameters.thrust_n;

  const Vector3 velocity_dir = state.vel / speed_mps;
  const Vector3 wind_body = state.att.conjugate().rotate(velocity_dir);
  const double alpha_rad = std::atan2(-wind_body.z, wind_body.x);
  const Vector3 right_wing_world = state.att.rotate(Vector3{0.0, 1.0, 0.0});
  const Vector3 lift_axis = velocity_dir.cross(right_wing_world);
  const double lift_axis_norm = lift_axis.norm();
  if (lift_axis_norm <= 1e-9) {
    const double drag_n =
        0.5 * atmosphere.density * speed_mps * speed_mps * parameters.ref_area_m2 * parameters.cd0;
    return velocity_dir * (-drag_n) +
           state.att.rotate(Vector3{1.0, 0.0, 0.0}) * parameters.thrust_n;
  }

  const double dynamic_pressure_pa = 0.5 * atmosphere.density * speed_mps * speed_mps;
  const double drag_n = dynamic_pressure_pa * parameters.ref_area_m2 * parameters.cd0;
  const double lift_n =
      dynamic_pressure_pa * parameters.ref_area_m2 * parameters.cl_alpha_1rad * alpha_rad;
  return velocity_dir * (-drag_n) + (lift_axis / lift_axis_norm) * lift_n +
         state.att.rotate(Vector3{1.0, 0.0, 0.0}) * parameters.thrust_n;
}

double advanceActuator(double current_rad, double command_rad, double dt_s,
                       const Aircraft6dofParameters& parameters) {
  const double command_limited_rad = clamp(command_rad, -parameters.actuator_deflection_limit_rad,
                                           parameters.actuator_deflection_limit_rad);
  const double blend = std::min(dt_s / parameters.actuator_time_constant_s, 1.0);
  const double unconstrained_rad = current_rad + (command_limited_rad - current_rad) * blend;
  const double max_change_rad = parameters.actuator_rate_limit_radps * dt_s;
  return clamp(unconstrained_rad, current_rad - max_change_rad, current_rad + max_change_rad);
}

void requireFinite(const std::initializer_list<double> values, const char* description) {
  for (const double value : values) {
    if (!std::isfinite(value)) throw std::invalid_argument(description);
  }
}

void validateParameters(const Aircraft6dofParameters& p) {
  requireFinite({p.min_speed_mps,
                 p.max_speed_mps,
                 p.mass_kg,
                 p.ixx_kgm2,
                 p.iyy_kgm2,
                 p.izz_kgm2,
                 p.ixy_kgm2,
                 p.ixz_kgm2,
                 p.iyz_kgm2,
                 p.ref_area_m2,
                 p.ref_length_m,
                 p.cd0,
                 p.cl_alpha_1rad,
                 p.cm_alpha_1rad,
                 p.cm_q_1rad,
                 p.cl_p_1rad,
                 p.thrust_n,
                 p.actuator_time_constant_s,
                 p.actuator_deflection_limit_rad,
                 p.actuator_rate_limit_radps,
                 p.control_effectiveness_nm_per_rad},
                "aircraft 6DOF parameters must be finite");
  if (!(p.min_speed_mps > 0.0 && p.max_speed_mps > p.min_speed_mps))
    throw std::invalid_argument("aircraft 6DOF speed envelope must be positive and increasing");
  if (p.mass_kg <= 0.0 || p.ixx_kgm2 <= 0.0 || p.iyy_kgm2 <= 0.0 || p.izz_kgm2 <= 0.0)
    throw std::invalid_argument("aircraft 6DOF mass and principal moments must be positive");
  const double det = p.ixx_kgm2 * p.iyy_kgm2 * p.izz_kgm2 -
                     2.0 * p.ixy_kgm2 * p.ixz_kgm2 * p.iyz_kgm2 -
                     p.ixx_kgm2 * p.iyz_kgm2 * p.iyz_kgm2 - p.iyy_kgm2 * p.ixz_kgm2 * p.ixz_kgm2 -
                     p.izz_kgm2 * p.ixy_kgm2 * p.ixy_kgm2;
  if (p.ixx_kgm2 * p.iyy_kgm2 <= p.ixy_kgm2 * p.ixy_kgm2 ||
      p.ixx_kgm2 * p.izz_kgm2 <= p.ixz_kgm2 * p.ixz_kgm2 ||
      p.iyy_kgm2 * p.izz_kgm2 <= p.iyz_kgm2 * p.iyz_kgm2 || det <= 0.0)
    throw std::invalid_argument("aircraft 6DOF inertia tensor must be positive definite");
  if (p.ref_area_m2 <= 0.0 || p.ref_length_m <= 0.0)
    throw std::invalid_argument("aircraft 6DOF reference area and length must be positive");
  if (p.cd0 < 0.0 || p.cl_alpha_1rad <= 0.0)
    throw std::invalid_argument("aircraft 6DOF drag must be non-negative and lift slope positive");
  if (p.cm_alpha_1rad >= 0.0 || p.cm_q_1rad >= 0.0 || p.cl_p_1rad >= 0.0)
    throw std::invalid_argument("aircraft 6DOF static and rate moment coefficients must be stable");
  if (p.thrust_n < 0.0 || p.control_effectiveness_nm_per_rad <= 0.0)
    throw std::invalid_argument("aircraft 6DOF thrust and control effectiveness are invalid");
  if (p.actuator_time_constant_s <= 0.0 || p.actuator_deflection_limit_rad <= 0.0 ||
      p.actuator_rate_limit_radps <= 0.0)
    throw std::invalid_argument("aircraft 6DOF actuator parameters must be positive");
}

void validateFiniteEntity(const EntityConfig& entity) {
  if (!std::isfinite(entity.initial.position_m.x) || !std::isfinite(entity.initial.position_m.y) ||
      !std::isfinite(entity.initial.position_m.z) ||
      !std::isfinite(entity.initial.velocity_mps.x) ||
      !std::isfinite(entity.initial.velocity_mps.y) ||
      !std::isfinite(entity.initial.velocity_mps.z) || !std::isfinite(entity.initial.heading_rad) ||
      !std::isfinite(entity.initial.flight_path_angle_rad) ||
      !std::isfinite(entity.initial.angle_of_attack_rad) ||
      !std::isfinite(entity.initial.roll_deflection_rad) ||
      !std::isfinite(entity.initial.pitch_deflection_rad) ||
      !std::isfinite(entity.initial.yaw_deflection_rad))
    throw std::invalid_argument("aircraft 6DOF initial state and control inputs must be finite");
}
}  // namespace

const Aircraft6dofParameters& aircraft6dofArchetype(const std::string& name) {
  static const Aircraft6dofParameters transport = [] {
    Aircraft6dofParameters p;
    p.name = "generic_transport";
    p.min_speed_mps = 45.0;
    p.max_speed_mps = 260.0;
    p.mass_kg = 12000.0;
    p.ixx_kgm2 = 90000.0;
    p.iyy_kgm2 = 150000.0;
    p.izz_kgm2 = 220000.0;
    p.ref_area_m2 = 40.0;
    p.ref_length_m = 2.5;
    p.cd0 = 0.025;
    p.cl_alpha_1rad = 5.2;
    p.cm_alpha_1rad = -1.0;
    p.cm_q_1rad = -12.0;
    p.cl_p_1rad = -0.8;
    p.thrust_n = 12000.0;
    p.actuator_time_constant_s = 0.15;
    p.actuator_deflection_limit_rad = 0.35;
    p.actuator_rate_limit_radps = 2.0;
    p.control_effectiveness_nm_per_rad = 120000.0;
    return p;
  }();
  static const Aircraft6dofParameters trainer = [] {
    Aircraft6dofParameters p;
    p.name = "generic_trainer";
    p.min_speed_mps = 25.0;
    p.max_speed_mps = 120.0;
    p.mass_kg = 750.0;
    p.ixx_kgm2 = 600.0;
    p.iyy_kgm2 = 900.0;
    p.izz_kgm2 = 1300.0;
    p.ref_area_m2 = 12.0;
    p.ref_length_m = 1.8;
    p.cd0 = 0.028;
    p.cl_alpha_1rad = 5.0;
    p.cm_alpha_1rad = -0.9;
    p.cm_q_1rad = -10.0;
    p.cl_p_1rad = -0.7;
    p.thrust_n = 1000.0;
    p.actuator_time_constant_s = 0.08;
    p.actuator_deflection_limit_rad = 0.30;
    p.actuator_rate_limit_radps = 2.5;
    p.control_effectiveness_nm_per_rad = 12000.0;
    return p;
  }();
  if (name == "generic_transport") return transport;
  if (name == "generic_trainer") return trainer;
  throw std::invalid_argument("unknown aircraft 6DOF archetype '" + name + "'");
}

Aircraft6dofEntityModel::Aircraft6dofEntityModel(std::string archetype)
    : parameters_(aircraft6dofArchetype(archetype)) {
  validateParameters(parameters_);
}

Aircraft6dofEntityModel::Aircraft6dofEntityModel(std::string archetype,
                                                 Aircraft6dofParameters overrides)
    : parameters_(std::move(overrides)) {
  parameters_.name = archetype;
  validateParameters(parameters_);
}

EntityModelMetadata Aircraft6dofEntityModel::metadata() const {
  return {"fixed_wing_6dof",
          "aircraft",
          "position_m velocity_mps attitude angular_velocity_radps mass_kg mach",
          "enu-wgs84",
          "hifi",
          "tests/aircraft_6dof_test.cpp docs/MODELS.md"};
}

EntityRuntimeState Aircraft6dofEntityModel::initialize(const EntityConfig& entity) const {
  validateFiniteEntity(entity);
  if (entity.initial.position_m.z < 0.0)
    throw std::invalid_argument("aircraft 6DOF initial altitude_m must be non-negative");
  const double speed_mps = entity.initial.velocity_mps.norm();
  if (speed_mps < parameters_.min_speed_mps)
    throw std::invalid_argument("aircraft 6DOF initial speed is below the archetype minimum");
  if (speed_mps > parameters_.max_speed_mps)
    throw std::invalid_argument("aircraft 6DOF initial speed exceeds the archetype maximum");
  const double horizontal_speed_mps =
      std::hypot(entity.initial.velocity_mps.x, entity.initial.velocity_mps.y);
  if (horizontal_speed_mps <= 1e-9)
    throw std::invalid_argument("aircraft 6DOF initial state must have horizontal airspeed");
  if (std::fabs(entity.initial.angle_of_attack_rad) > 0.30)
    throw std::invalid_argument(
        "aircraft 6DOF initial angle of attack exceeds documented envelope");

  EntityRuntimeState state;
  state.position_m = entity.initial.position_m;
  state.velocity_mps = entity.initial.velocity_mps;
  state.speed_mps = speed_mps;
  state.heading_rad = std::atan2(entity.initial.velocity_mps.y, entity.initial.velocity_mps.x);
  state.flight_path_angle_rad = std::atan2(entity.initial.velocity_mps.z, horizontal_speed_mps);
  state.attitude = Quaternion::fromEuler(
      0.0, -(state.flight_path_angle_rad + entity.initial.angle_of_attack_rad), state.heading_rad);
  state.angular_velocity_radps = {0.0, 0.0, 0.0};
  state.mass_kg = parameters_.mass_kg;
  state.archetype = parameters_.name;
  state.roll_deflection_rad =
      clamp(entity.initial.roll_deflection_rad, -parameters_.actuator_deflection_limit_rad,
            parameters_.actuator_deflection_limit_rad);
  state.pitch_deflection_rad =
      clamp(entity.initial.pitch_deflection_rad, -parameters_.actuator_deflection_limit_rad,
            parameters_.actuator_deflection_limit_rad);
  state.yaw_deflection_rad =
      clamp(entity.initial.yaw_deflection_rad, -parameters_.actuator_deflection_limit_rad,
            parameters_.actuator_deflection_limit_rad);
  state.roll_command_rad = state.roll_deflection_rad;
  state.pitch_command_rad = state.pitch_deflection_rad;
  state.yaw_command_rad = state.yaw_deflection_rad;
  const AtmSample atm = atmosphereUSSA76(state.position_m.z);
  state.mach = atm.speed_of_sound > 0.0 ? speed_mps / atm.speed_of_sound : 0.0;
  return state;
}

EntityRuntimeState Aircraft6dofEntityModel::update(const EntityRuntimeState& state,
                                                   double dt_s) const {
  if (!(dt_s > 0.0) || !std::isfinite(dt_s))
    throw std::invalid_argument("aircraft 6DOF dt_s must be positive and finite");

  const double roll_deflection_rad =
      advanceActuator(state.roll_deflection_rad, state.roll_command_rad, dt_s, parameters_);
  const double pitch_deflection_rad =
      advanceActuator(state.pitch_deflection_rad, state.pitch_command_rad, dt_s, parameters_);
  const double yaw_deflection_rad =
      advanceActuator(state.yaw_deflection_rad, state.yaw_command_rad, dt_s, parameters_);

  EntityState rigid;
  rigid.t = state.time_s;
  rigid.pos = state.position_m;
  rigid.vel = state.velocity_mps;
  rigid.att = state.attitude;
  rigid.angVel = state.angular_velocity_radps;
  rigid.mass = state.mass_kg;
  rigid.mach = state.mach;

  const AtmSample atm = atmosphereUSSA76(rigid.pos.z);
  AeroConfig aero;
  aero.ref_area = parameters_.ref_area_m2;
  aero.ref_length = parameters_.ref_length_m;
  aero.cd0 = parameters_.cd0;
  aero.cn_alpha = parameters_.cl_alpha_1rad;
  aero.cm_alpha = parameters_.cm_alpha_1rad;
  aero.cm_q = parameters_.cm_q_1rad;
  aero.cl_p = parameters_.cl_p_1rad;
  AeroModel aerodynamics(aero);
  const Vector3 force_world = aircraftForce(rigid, atm, parameters_);
  Vector3 moment_body = aerodynamics.momentAero(rigid.vel, rigid.att, rigid.angVel, atm);
  moment_body.x += roll_deflection_rad * parameters_.control_effectiveness_nm_per_rad;
  moment_body.y += pitch_deflection_rad * parameters_.control_effectiveness_nm_per_rad;
  moment_body.z += yaw_deflection_rad * parameters_.control_effectiveness_nm_per_rad;

  const Vector3 gravity{0.0, 0.0, -kGravityMps2};
  const InertiaTensor inertia = InertiaTensor::fromComponents(
      parameters_.ixx_kgm2, parameters_.iyy_kgm2, parameters_.izz_kgm2, parameters_.ixy_kgm2,
      parameters_.ixz_kgm2, parameters_.iyz_kgm2);
  const EntityState next =
      step6dofHiFi(rigid, force_world, moment_body, inertia, gravity, dt_s, Integrator::RK4);

  EntityRuntimeState out = state;
  out.time_s = state.time_s + dt_s;
  out.position_m = next.pos;
  out.velocity_mps = next.vel;
  out.attitude = next.att.normalized();
  out.angular_velocity_radps = next.angVel;
  out.speed_mps = next.vel.norm();
  out.heading_rad = std::atan2(out.velocity_mps.y, out.velocity_mps.x);
  out.flight_path_angle_rad =
      std::atan2(out.velocity_mps.z, std::hypot(out.velocity_mps.x, out.velocity_mps.y));
  out.roll_deflection_rad = roll_deflection_rad;
  out.pitch_deflection_rad = pitch_deflection_rad;
  out.yaw_deflection_rad = yaw_deflection_rad;
  out.mass_kg = next.mass;
  out.mach = atm.speed_of_sound > 0.0 ? out.speed_mps / atm.speed_of_sound : 0.0;
  return out;
}

EntityTelemetry Aircraft6dofEntityModel::telemetry(const EntityRuntimeState& state) const {
  return {state.position_m, state.velocity_mps};
}

EntityModelTerminalState Aircraft6dofEntityModel::terminal(const EntityRuntimeState& state,
                                                           double end_time_s) const {
  if (state.position_m.z <= 0.0)
    return {true, "ground_impact", "generic fixed-wing state reached ground altitude"};
  if (state.time_s >= end_time_s) return {true, "simulation_end", "shared simulation horizon"};
  return {};
}

AircraftTrimState Aircraft6dofEntityModel::levelTrim(double speed_mps, double altitude_m) const {
  if (speed_mps < parameters_.min_speed_mps || speed_mps > parameters_.max_speed_mps)
    throw std::invalid_argument("aircraft 6DOF trim speed outside the archetype envelope");
  if (altitude_m < 0.0)
    throw std::invalid_argument("aircraft 6DOF trim altitude_m must be non-negative");
  const AtmSample atm = atmosphereUSSA76(altitude_m);
  const double q_pa = 0.5 * atm.density * speed_mps * speed_mps;
  const double weight_n = parameters_.mass_kg * kGravityMps2;
  const double drag_n = q_pa * parameters_.ref_area_m2 * parameters_.cd0;
  const double lift_per_rad_n = q_pa * parameters_.ref_area_m2 * parameters_.cl_alpha_1rad;
  double alpha_rad = weight_n / lift_per_rad_n;
  for (int i = 0; i < 8; ++i) {
    alpha_rad = (weight_n - drag_n * std::tan(alpha_rad)) / lift_per_rad_n;
  }
  if (!(alpha_rad > 0.0 && alpha_rad <= 0.30))
    throw std::invalid_argument(
        "aircraft 6DOF level trim requires angle of attack outside envelope");

  const double aero_pitch_moment_nm = q_pa * parameters_.ref_area_m2 * parameters_.ref_length_m *
                                      (-parameters_.cm_alpha_1rad) * alpha_rad;
  const double elevator_rad = -aero_pitch_moment_nm / parameters_.control_effectiveness_nm_per_rad;
  if (std::fabs(elevator_rad) > parameters_.actuator_deflection_limit_rad)
    throw std::invalid_argument("aircraft 6DOF level trim exceeds elevator authority");
  const double thrust_n = drag_n / std::cos(alpha_rad);
  return {alpha_rad, elevator_rad, thrust_n};
}

}  // namespace gncsim
