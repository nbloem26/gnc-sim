#include "gncsim/model/Quadrotor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace gncsim {

namespace {
constexpr double kGravityMps2 = 9.80665;
constexpr double kPi = 3.14159265358979323846;
constexpr double kSqrt2 = 1.4142135623730950488;
constexpr double kAttitudeProportionalS2 = 36.0;
constexpr double kAttitudeDerivativeS = 12.0;
constexpr double kYawProportionalS = 2.0;
constexpr double kYawDerivative = 4.0;

double wrapPi(double angle_rad) {
  while (angle_rad > kPi) angle_rad -= 2.0 * kPi;
  while (angle_rad < -kPi) angle_rad += 2.0 * kPi;
  return angle_rad;
}

double clamp(double value, double low, double high) { return std::max(low, std::min(high, value)); }

bool positiveFinite(double value) { return std::isfinite(value) && value > 0.0; }

struct QuadrotorDynamicsState {
  Vector3 position_m;
  Vector3 velocity_mps;
  double roll_rad = 0.0;
  double pitch_rad = 0.0;
  double yaw_rad = 0.0;
  Vector3 angular_velocity_radps;
};

using StateArray = std::array<double, 12>;

StateArray toArray(const QuadrotorDynamicsState& state) {
  return {state.position_m.x,
          state.position_m.y,
          state.position_m.z,
          state.velocity_mps.x,
          state.velocity_mps.y,
          state.velocity_mps.z,
          state.roll_rad,
          state.pitch_rad,
          state.yaw_rad,
          state.angular_velocity_radps.x,
          state.angular_velocity_radps.y,
          state.angular_velocity_radps.z};
}

QuadrotorDynamicsState fromArray(const StateArray& state) {
  return {
      {state[0], state[1], state[2]},  {state[3], state[4], state[5]}, state[6], state[7], state[8],
      {state[9], state[10], state[11]}};
}

StateArray addScaled(const StateArray& state, const StateArray& derivative, double scale) {
  StateArray result{};
  for (std::size_t i = 0; i < result.size(); ++i) {
    result[i] = state[i] + derivative[i] * scale;
  }
  return result;
}

EntityRuntimeState withDynamics(const EntityRuntimeState& state,
                                const QuadrotorDynamicsState& dynamics) {
  EntityRuntimeState result = state;
  result.position_m = dynamics.position_m;
  result.velocity_mps = dynamics.velocity_mps;
  result.roll_rad = dynamics.roll_rad;
  result.pitch_rad = dynamics.pitch_rad;
  result.yaw_rad = wrapPi(dynamics.yaw_rad);
  result.heading_rad = result.yaw_rad;
  result.angular_velocity_radps = dynamics.angular_velocity_radps;
  return result;
}

Vector3 bodyUpInEnu(double roll_rad, double pitch_rad, double yaw_rad) {
  const double cr = std::cos(roll_rad);
  const double sr = std::sin(roll_rad);
  const double cp = std::cos(pitch_rad);
  const double sp = std::sin(pitch_rad);
  const double cy = std::cos(yaw_rad);
  const double sy = std::sin(yaw_rad);
  return {cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp};
}

StateArray dynamicsDerivative(const QuadrotorArchetype& archetype, const EntityRuntimeState& state,
                              const StateArray& values) {
  const QuadrotorDynamicsState dynamics = fromArray(values);
  const QuadrotorControllerCommand command =
      QuadrotorController::command(archetype, withDynamics(state, dynamics));
  double rotor_sum_n = 0.0;
  for (double thrust_n : command.rotor_thrust_n) rotor_sum_n += thrust_n;

  const Vector3 force_mps2 = bodyUpInEnu(dynamics.roll_rad, dynamics.pitch_rad, dynamics.yaw_rad) *
                                 (rotor_sum_n / archetype.mass_kg) -
                             Vector3{0.0, 0.0, kGravityMps2};

  const double cr = std::cos(dynamics.roll_rad);
  const double sr = std::sin(dynamics.roll_rad);
  const double cp = std::cos(dynamics.pitch_rad);
  const double tan_pitch = std::tan(dynamics.pitch_rad);
  const Vector3 angular_velocity_body_radps = dynamics.angular_velocity_radps;
  const double roll_rate_radps = angular_velocity_body_radps.x;
  const double pitch_rate_radps = angular_velocity_body_radps.y;
  const double yaw_rate_radps = angular_velocity_body_radps.z;
  const Vector3 euler_rate_radps = {
      roll_rate_radps + sr * tan_pitch * pitch_rate_radps + cr * tan_pitch * yaw_rate_radps,
      cr * pitch_rate_radps - sr * yaw_rate_radps,
      (sr / cp) * pitch_rate_radps + (cr / cp) * yaw_rate_radps};

  const Vector3 inertia_omega = {archetype.inertia_xx_kgm2 * angular_velocity_body_radps.x,
                                 archetype.inertia_yy_kgm2 * angular_velocity_body_radps.y,
                                 archetype.inertia_zz_kgm2 * angular_velocity_body_radps.z};
  const Vector3 gyroscopic_nm = angular_velocity_body_radps.cross(inertia_omega);
  const Vector3 angular_accel_radps2 = {
      (command.realized_moment_nm.x - gyroscopic_nm.x) / archetype.inertia_xx_kgm2,
      (command.realized_moment_nm.y - gyroscopic_nm.y) / archetype.inertia_yy_kgm2,
      (command.realized_moment_nm.z - gyroscopic_nm.z) / archetype.inertia_zz_kgm2};

  return {dynamics.velocity_mps.x,
          dynamics.velocity_mps.y,
          dynamics.velocity_mps.z,
          force_mps2.x,
          force_mps2.y,
          force_mps2.z,
          euler_rate_radps.x,
          euler_rate_radps.y,
          euler_rate_radps.z,
          angular_accel_radps2.x,
          angular_accel_radps2.y,
          angular_accel_radps2.z};
}
}  // namespace

const QuadrotorArchetype& quadrotorArchetype(const std::string& name) {
  static const QuadrotorArchetype small{"small", 1.20, 0.125, 0.012, 0.012, 0.024,
                                        0.012,   5.50, 22.0,  0.52,  1.50,  8.0};
  static const QuadrotorArchetype utility{"utility", 5.00, 0.300, 0.120, 0.120, 0.220,
                                          0.020,     25.0, 100.0, 0.40,  0.80,  12.0};
  if (name == "small") return small;
  if (name == "utility") return utility;
  throw std::invalid_argument("unknown quadrotor archetype '" + name + "'");
}

std::array<double, 4> quadrotorMixThrust(const QuadrotorArchetype& archetype, double total_thrust_n,
                                         const Vector3& moment_nm) {
  if (!std::isfinite(total_thrust_n) || total_thrust_n < 0.0 || !positiveFinite(archetype.arm_m) ||
      !positiveFinite(archetype.rotor_yaw_moment_coefficient_m) || !std::isfinite(moment_nm.x) ||
      !std::isfinite(moment_nm.y) || !std::isfinite(moment_nm.z)) {
    throw std::invalid_argument("quadrotor mixing requires nonnegative finite thrust and moments");
  }
  const double base_n = total_thrust_n / 4.0;
  const double roll_n = moment_nm.x * kSqrt2 / (4.0 * archetype.arm_m);
  const double pitch_n = moment_nm.y * kSqrt2 / (4.0 * archetype.arm_m);
  const double yaw_n = moment_nm.z / (4.0 * archetype.rotor_yaw_moment_coefficient_m);
  std::array<double, 4> rotor_n = {
      base_n - roll_n - pitch_n + yaw_n, base_n - roll_n + pitch_n - yaw_n,
      base_n + roll_n + pitch_n + yaw_n, base_n + roll_n - pitch_n - yaw_n};
  double sum_n = 0.0;
  for (double& thrust_n : rotor_n) {
    thrust_n = clamp(thrust_n, 0.0, archetype.max_thrust_n);
    sum_n += thrust_n;
  }
  if (sum_n > archetype.max_total_thrust_n) {
    const double scale = archetype.max_total_thrust_n / sum_n;
    for (double& thrust_n : rotor_n) thrust_n *= scale;
  }
  return rotor_n;
}

Vector3 quadrotorRotorMoment(const QuadrotorArchetype& archetype,
                             const std::array<double, 4>& rotor_thrust_n) {
  const double& t1_n = rotor_thrust_n[0];
  const double& t2_n = rotor_thrust_n[1];
  const double& t3_n = rotor_thrust_n[2];
  const double& t4_n = rotor_thrust_n[3];
  const double arm_over_sqrt2_m = archetype.arm_m / kSqrt2;
  return {arm_over_sqrt2_m * (-t1_n - t2_n + t3_n + t4_n),
          arm_over_sqrt2_m * (-t1_n + t2_n + t3_n - t4_n),
          archetype.rotor_yaw_moment_coefficient_m * (t1_n - t2_n + t3_n - t4_n)};
}

QuadrotorControllerCommand QuadrotorController::command(const QuadrotorArchetype& archetype,
                                                        const EntityRuntimeState& state) {
  Vector3 desired_accel_mps2 = {state.desired_accel_e_mps2, state.desired_accel_n_mps2,
                                state.desired_accel_up_mps2};
  const double desired_accel_norm_mps2 = desired_accel_mps2.norm();
  if (desired_accel_norm_mps2 > archetype.max_accel_mps2) {
    desired_accel_mps2 *= archetype.max_accel_mps2 / desired_accel_norm_mps2;
  }
  const double vertical_specific_force_mps2 =
      std::max(0.1 * kGravityMps2, kGravityMps2 + desired_accel_mps2.z);

  const double cy = std::cos(state.yaw_rad);
  const double sy = std::sin(state.yaw_rad);
  double body_accel_x_mps2 = cy * desired_accel_mps2.x + sy * desired_accel_mps2.y;
  double body_accel_y_mps2 = -sy * desired_accel_mps2.x + cy * desired_accel_mps2.y;
  const double desired_horizontal_norm_mps2 = std::hypot(body_accel_x_mps2, body_accel_y_mps2);
  const double desired_tilt_rad =
      std::atan2(desired_horizontal_norm_mps2, vertical_specific_force_mps2);
  if (desired_tilt_rad > archetype.max_tilt_rad && desired_horizontal_norm_mps2 > 0.0) {
    const double horizontal_scale = std::tan(archetype.max_tilt_rad) *
                                    vertical_specific_force_mps2 / desired_horizontal_norm_mps2;
    body_accel_x_mps2 *= horizontal_scale;
    body_accel_y_mps2 *= horizontal_scale;
  }

  // These are the ZYX Euler angles whose body +Z axis equals the requested (combined)
  // specific-force direction in the yaw-rotated frame. Deriving both from the same vector preserves
  // ENU azimuth.
  const double target_pitch_rad = std::atan2(body_accel_x_mps2, vertical_specific_force_mps2);
  const double target_roll_rad =
      std::atan2(-body_accel_y_mps2, std::hypot(body_accel_x_mps2, vertical_specific_force_mps2));

  const double heading_error_rad = wrapPi(state.desired_heading_rad - state.yaw_rad);
  const double target_yaw_rate_radps = clamp(kYawProportionalS * heading_error_rad,
                                             -archetype.max_yaw_radps, archetype.max_yaw_radps);

  const double cos_tilt = std::max(0.1, std::cos(target_roll_rad) * std::cos(target_pitch_rad));
  const double total_thrust_n = clamp(archetype.mass_kg * vertical_specific_force_mps2 / cos_tilt,
                                      0.0, archetype.max_total_thrust_n);
  const Vector3 moment_nm = {
      archetype.inertia_xx_kgm2 *
          (kAttitudeProportionalS2 * wrapPi(target_roll_rad - state.roll_rad) -
           kAttitudeDerivativeS * state.angular_velocity_radps.x),
      archetype.inertia_yy_kgm2 *
          (kAttitudeProportionalS2 * wrapPi(target_pitch_rad - state.pitch_rad) -
           kAttitudeDerivativeS * state.angular_velocity_radps.y),
      archetype.inertia_zz_kgm2 *
          (kYawProportionalS * heading_error_rad +
           kYawDerivative * (target_yaw_rate_radps - state.angular_velocity_radps.z))};

  const std::array<double, 4> rotor_thrust_n =
      quadrotorMixThrust(archetype, total_thrust_n, moment_nm);
  QuadrotorControllerCommand output;
  output.rotor_thrust_n = rotor_thrust_n;
  output.realized_moment_nm = quadrotorRotorMoment(archetype, rotor_thrust_n);
  output.target_roll_rad = target_roll_rad;
  output.target_pitch_rad = target_pitch_rad;
  output.target_yaw_rate_radps = target_yaw_rate_radps;
  for (double thrust_n : rotor_thrust_n) output.commanded_total_thrust_n += thrust_n;
  return output;
}

QuadrotorEntityModel::QuadrotorEntityModel(const std::string& archetype)
    : QuadrotorEntityModel(quadrotorArchetype(archetype)) {}

QuadrotorEntityModel::QuadrotorEntityModel(const QuadrotorArchetype& archetype)
    : archetype_(archetype) {
  const bool positive =
      positiveFinite(archetype_.mass_kg) && positiveFinite(archetype_.arm_m) &&
      positiveFinite(archetype_.inertia_xx_kgm2) && positiveFinite(archetype_.inertia_yy_kgm2) &&
      positiveFinite(archetype_.inertia_zz_kgm2) &&
      positiveFinite(archetype_.rotor_yaw_moment_coefficient_m) &&
      positiveFinite(archetype_.max_thrust_n) && positiveFinite(archetype_.max_total_thrust_n) &&
      positiveFinite(archetype_.max_tilt_rad) && positiveFinite(archetype_.max_yaw_radps) &&
      positiveFinite(archetype_.max_accel_mps2);
  if (!positive) {
    throw std::invalid_argument(
        "invalid quadrotor parameters: positive finite mass, arm, inertia, thrust, mixing, and "
        "envelope limits required");
  }
  if (archetype_.max_total_thrust_n > 4.0 * archetype_.max_thrust_n ||
      archetype_.max_total_thrust_n < archetype_.mass_kg * kGravityMps2) {
    throw std::invalid_argument(
        "invalid quadrotor thrust envelope: total limit must support hover and not exceed four "
        "rotor limits");
  }
  if (archetype_.max_tilt_rad >= 0.5 * kPi) {
    throw std::invalid_argument("invalid quadrotor max_tilt_rad: must be less than pi/2");
  }
}

EntityModelMetadata QuadrotorEntityModel::metadata() const {
  return {"quadrotor_6dof",
          "rotorcraft",
          "position_m velocity_mps roll_rad pitch_rad yaw_rad angular_velocity_radps "
          "rotor_thrust_n",
          "enu-wgs84",
          "fast",
          "tests/quadrotor_test.cpp docs/MODELS.md"};
}

EntityRuntimeState QuadrotorEntityModel::initialize(const EntityConfig& entity) const {
  EntityRuntimeState state;
  state.position_m = entity.initial.position_m;
  state.velocity_mps = entity.initial.velocity_mps;
  state.speed_mps = state.velocity_mps.norm();
  state.heading_rad = entity.initial.heading_rad;
  if (state.heading_rad == 0.0 && std::hypot(state.velocity_mps.x, state.velocity_mps.y) > 1e-12) {
    state.heading_rad = std::atan2(state.velocity_mps.y, state.velocity_mps.x);
  }
  state.yaw_rad = wrapPi(state.heading_rad);
  state.desired_accel_e_mps2 = entity.initial.desired_accel_e_mps2;
  state.desired_accel_n_mps2 = entity.initial.desired_accel_n_mps2;
  state.desired_accel_up_mps2 = entity.initial.desired_accel_up_mps2;
  state.desired_heading_rad =
      entity.initial.desired_heading_rad_set || entity.initial.desired_heading_rad >= 0.0
          ? entity.initial.desired_heading_rad
          : state.yaw_rad;
  state.archetype = archetype_.name;

  const QuadrotorControllerCommand command = QuadrotorController::command(archetype_, state);
  state.rotor_thrust_n = command.rotor_thrust_n;
  state.total_thrust_n = command.commanded_total_thrust_n;
  return state;
}

EntityRuntimeState QuadrotorEntityModel::update(const EntityRuntimeState& state,
                                                double dt_s) const {
  if (!positiveFinite(dt_s)) {
    throw std::invalid_argument("quadrotor integration dt_s must be positive and finite");
  }

  const QuadrotorDynamicsState dynamics = {state.position_m, state.velocity_mps,
                                           state.roll_rad,   state.pitch_rad,
                                           state.yaw_rad,    state.angular_velocity_radps};
  const StateArray y0 = toArray(dynamics);
  const StateArray k1 = dynamicsDerivative(archetype_, state, y0);
  const StateArray k2 = dynamicsDerivative(archetype_, state, addScaled(y0, k1, 0.5 * dt_s));
  const StateArray k3 = dynamicsDerivative(archetype_, state, addScaled(y0, k2, 0.5 * dt_s));
  const StateArray k4 = dynamicsDerivative(archetype_, state, addScaled(y0, k3, dt_s));

  StateArray integrated = y0;
  for (std::size_t i = 0; i < integrated.size(); ++i) {
    integrated[i] += (dt_s / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
  }
  EntityRuntimeState next = withDynamics(state, fromArray(integrated));
  next.time_s += dt_s;
  next.speed_mps = next.velocity_mps.norm();
  const QuadrotorControllerCommand command = QuadrotorController::command(archetype_, next);
  next.rotor_thrust_n = command.rotor_thrust_n;
  next.total_thrust_n = command.commanded_total_thrust_n;
  return next;
}

EntityTelemetry QuadrotorEntityModel::telemetry(const EntityRuntimeState& state) const {
  return {state.position_m, state.velocity_mps};
}

EntityModelTerminalState QuadrotorEntityModel::terminal(const EntityRuntimeState& state,
                                                        double end_time_s) const {
  if (state.position_m.z <= 0.0) {
    return {true, "ground_impact", "quadrotor state reached ground altitude"};
  }
  if (state.time_s >= end_time_s) {
    return {true, "simulation_end", "shared simulation horizon"};
  }
  return {};
}

}  // namespace gncsim
